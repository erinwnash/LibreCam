#include "solve/solve_actions.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "librecam/camera_model.hpp"
#include "librecam/global_sfm.hpp"
#include "librecam/metrics.hpp"
#include "librecam/problem.hpp"
#include "librecam/sfm.hpp"
#include "librecam/solver.hpp"
#include "librecam/staging.hpp"

namespace librecam {

// ---------------------------------------------------------------------------
// CostCurve
// ---------------------------------------------------------------------------

void CostCurve::add_point(CostCurvePoint point) {
  min_cost_ = std::min(min_cost_, point.cost);
  min_rms_ = std::min(min_rms_, point.rms_px);
  max_cost_ = std::max(max_cost_, point.cost);
  max_rms_ = std::max(max_rms_, point.rms_px);
  points_.push_back(std::move(point));
}

void CostCurve::clear() noexcept {
  points_.clear();
  min_cost_ = std::numeric_limits<double>::infinity();
  min_rms_ = std::numeric_limits<double>::infinity();
  max_cost_ = -std::numeric_limits<double>::infinity();
  max_rms_ = -std::numeric_limits<double>::infinity();
}

std::optional<CostCurvePoint> CostCurve::best_point() const noexcept {
  if (points_.empty()) {
    return std::nullopt;
  }
  auto it = std::min_element(
      points_.begin(), points_.end(),
      [](const CostCurvePoint& a, const CostCurvePoint& b) { return a.rms_px < b.rms_px; });
  return *it;
}

std::optional<CostCurvePoint> CostCurve::latest_point() const noexcept {
  if (points_.empty()) {
    return std::nullopt;
  }
  return points_.back();
}

double CostCurve::min_cost() const noexcept {
  return points_.empty() ? 0.0 : min_cost_;
}

double CostCurve::min_rms() const noexcept {
  return points_.empty() ? 0.0 : min_rms_;
}

double CostCurve::max_cost() const noexcept {
  return points_.empty() ? 0.0 : max_cost_;
}

double CostCurve::max_rms() const noexcept {
  return points_.empty() ? 0.0 : max_rms_;
}

std::vector<CostCurvePoint> CostCurve::sample(std::size_t max_points) const {
  if (points_.size() <= max_points || max_points == 0) {
    return points_;
  }
  std::vector<CostCurvePoint> sampled;
  sampled.reserve(max_points);
  const double step = static_cast<double>(points_.size() - 1) / static_cast<double>(max_points - 1);
  for (std::size_t i = 0; i < max_points; ++i) {
    const auto idx = static_cast<std::size_t>(std::round(static_cast<double>(i) * step));
    sampled.push_back(points_[std::min(idx, points_.size() - 1)]);
  }
  return sampled;
}

// ---------------------------------------------------------------------------
// SolveCommand (Undo / Redo)
// ---------------------------------------------------------------------------

SolveCommand::SolveCommand(Project before, Project after)
    : Command(Kind::kNone), before_(std::move(before)), after_(std::move(after)) {}

void SolveCommand::do_edit(Project& project) const {
  project.poses = after_.poses;
  project.points = after_.points;
  project.camera = after_.camera;
}

void SolveCommand::undid_on(Project& project) const {
  project.poses = before_.poses;
  project.points = before_.points;
  project.camera = before_.camera;
}

std::size_t SolveCommand::byte_cost() const noexcept {
  return sizeof(SolveCommand) + (before_.poses.size() + after_.poses.size()) * sizeof(FramePose) +
         (before_.points.size() + after_.points.size()) * sizeof(PointEntry);
}

// ---------------------------------------------------------------------------
// SolveActions
// ---------------------------------------------------------------------------

SolveActions::SolveActions(Project& project, EditStack* edit_stack, LibreCam::JobSystem* job_system,
                           SelectionModel* selection)
    : project_(project), edit_stack_(edit_stack), job_system_(job_system), selection_(selection) {}

SolveActions::~SolveActions() {
  stop();
  wait();
}

SolveActions::SolveActions(SolveActions&& other) noexcept
    : project_(other.project_),
      edit_stack_(other.edit_stack_),
      job_system_(other.job_system_),
      selection_(other.selection_),
      options_(other.options_),
      progress_callback_(std::move(other.progress_callback_)),
      current_progress_(std::move(other.current_progress_)),
      cost_curve_(std::move(other.cost_curve_)),
      best_state_(std::move(other.best_state_)),
      stop_requested_(other.stop_requested_.load()),
      is_running_(other.is_running_.load()),
      active_job_id_(other.active_job_id_) {}

SolveActions& SolveActions::operator=(SolveActions&& other) noexcept {
  if (this != &other) {
    stop();
    wait();
    edit_stack_ = other.edit_stack_;
    job_system_ = other.job_system_;
    selection_ = other.selection_;
    options_ = other.options_;
    progress_callback_ = std::move(other.progress_callback_);
    current_progress_ = std::move(other.current_progress_);
    cost_curve_ = std::move(other.cost_curve_);
    best_state_ = std::move(other.best_state_);
    stop_requested_.store(other.stop_requested_.load());
    is_running_.store(other.is_running_.load());
    active_job_id_ = other.active_job_id_;
  }
  return *this;
}

void SolveActions::set_options(const SolveOptions& options) {
  options_ = options;
}

const SolveOptions& SolveActions::options() const noexcept {
  return options_;
}

SolveOptions& SolveActions::options() noexcept {
  return options_;
}

void SolveActions::set_precision(SolvePrecision precision) {
  options_.precision = precision;
}

SolvePrecision SolveActions::precision() const noexcept {
  return options_.precision;
}

void SolveActions::set_fine_tuning_cycles(int cycles) {
  options_.fine_tuning_cycles = std::max(1, cycles);
}

int SolveActions::fine_tuning_cycles() const noexcept {
  return options_.fine_tuning_cycles;
}

void SolveActions::set_progress_callback(SolveProgressCallback callback) {
  progress_callback_ = std::move(callback);
}

SolveProgress SolveActions::current_progress() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return current_progress_;
}

const CostCurve& SolveActions::cost_curve() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return cost_curve_;
}

const SolvedState& SolveActions::best_state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return best_state_;
}

double SolveActions::best_rms() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return best_state_.rms_px;
}

std::optional<LibreCam::JobId> SolveActions::active_job_id() const noexcept {
  return active_job_id_;
}

bool SolveActions::is_running() const noexcept {
  return is_running_.load();
}

void SolveActions::stop() {
  stop_requested_.store(true);
  if (active_job_id_.has_value() && job_system_ != nullptr) {
    (void)job_system_->cancel(*active_job_id_);
  }
}

void SolveActions::wait() {
  if (job_system_ != nullptr) {
    job_system_->quiesce();
  }
}

bool SolveActions::solve() {
  if (job_system_ != nullptr) {
    return solve_async().has_value();
  }
  return solve_sync().status == SolveResultStatus::kConverged;
}

SolveResult SolveActions::solve_sync() {
  return solve_sync(options_);
}

SolveResult SolveActions::solve_sync(const SolveOptions& options) {
  return solve_internal(options, nullptr);
}

std::optional<LibreCam::JobId> SolveActions::solve_async() {
  return solve_async(options_);
}

std::optional<LibreCam::JobId> SolveActions::solve_async(const SolveOptions& options) {
  if (job_system_ == nullptr) {
    return std::nullopt;
  }
  stop_requested_.store(false);
  is_running_.store(true);

  const LibreCam::JobId id = job_system_->submit(
      [this, options](LibreCam::Job& job, LibreCam::CancellationToken& token) {
        const SolveResult res = solve_internal(options, &token);
        job.progress.fraction = 1.0;
        job.outcome = LibreCam::JobOutcome{
            .succeeded = (res.status == SolveResultStatus::kConverged),
            .message = res.message,
        };
      },
      [this](const LibreCam::Job& job) {
        std::lock_guard<std::mutex> lock(mutex_);
        current_progress_.progress_fraction = job.progress.fraction;
      });

  active_job_id_ = id;
  return id;
}

SolveResult SolveActions::solve_internal(const SolveOptions& options,
                                         LibreCam::CancellationToken* token) {
  const auto start_time = std::chrono::steady_clock::now();
  stop_requested_.store(false);
  is_running_.store(true);

  if (project_.tracks.empty()) {
    is_running_.store(false);
    SolveResult err;
    err.status = SolveResultStatus::kFailed;
    err.message = "Cannot solve: project contains no tracks";
    return err;
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    cost_curve_.clear();
    best_state_ = SolvedState{};
    current_progress_ = SolveProgress{};
    current_progress_.is_running = true;
    current_progress_.stage_name = "init";
    current_progress_.stage_kind = SolveStageKind::kInit;
    current_progress_.stage_index = 0;
    current_progress_.total_stages = 3;
  }

  const Project before_project = project_;
  Project current_proj = project_;
  int total_iterations_run = 0;

  auto check_stop = [&]() -> bool {
    return stop_requested_.load() || (token != nullptr && token->isCancellationRequested());
  };

  auto record_step = [&](SolveStageKind stage, int stage_idx, int iteration, double cost,
                         double rms_px, const Project& proj, const std::string& msg) {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now - start_time).count();
    bool is_new_best = false;
    SolveProgress prog_copy;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!best_state_.is_valid || rms_px < best_state_.rms_px) {
        is_new_best = true;
        best_state_.poses = proj.poses;
        best_state_.points = proj.points;
        best_state_.camera = proj.camera;
        best_state_.rms_px = rms_px;
        best_state_.cost = cost;
        best_state_.iteration = iteration;
        best_state_.stage_name = to_string(stage);
        best_state_.is_valid = true;
      }

      current_progress_.stage_name = to_string(stage);
      current_progress_.stage_kind = stage;
      current_progress_.stage_index = stage_idx;
      current_progress_.total_stages = 3;
      current_progress_.current_rms = rms_px;
      current_progress_.best_rms = best_state_.rms_px;
      current_progress_.current_cost = cost;
      current_progress_.best_cost = best_state_.cost;
      current_progress_.iteration = iteration;
      current_progress_.message = msg;
      current_progress_.is_running = true;
      current_progress_.progress_fraction =
          std::clamp((static_cast<double>(stage_idx) + 0.3) / 3.0, 0.0, 1.0);

      CostCurvePoint pt;
      pt.iteration = iteration;
      pt.stage_name = to_string(stage);
      pt.stage = stage;
      pt.cost = cost;
      pt.rms_px = rms_px;
      pt.is_best = is_new_best;
      pt.elapsed_seconds = elapsed;
      cost_curve_.add_point(pt);

      prog_copy = current_progress_;
    }
    if (progress_callback_) {
      progress_callback_(prog_copy);
    }
  };

  auto make_stopped_result = [&]() -> SolveResult {
    SolveResult res;
    res.status = SolveResultStatus::kStopped;
    res.was_stopped = true;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (best_state_.is_valid) {
        project_.poses = best_state_.poses;
        project_.points = best_state_.points;
        project_.camera = best_state_.camera;
        project_.camera.source = ParamSource::kSolved;
      }
      res.best_state = best_state_;
      res.rms_px = best_state_.rms_px;
      res.cost = best_state_.cost;
      res.total_iterations = total_iterations_run;
      res.cost_curve = cost_curve_.points();
      current_progress_.is_running = false;
      current_progress_.is_finished = true;
      current_progress_.stopped_early = true;
    }
    if (edit_stack_ != nullptr && best_state_.is_valid) {
      edit_stack_->record(project_, std::make_unique<SolveCommand>(before_project, project_));
    }
    is_running_.store(false);
    res.message = "Solve stopped by user; returned best state so far (" +
                  std::to_string(best_state_.rms_px) + " px RMS)";
    return res;
  };

  // =========================================================================
  // Stage 1: "init"
  // =========================================================================
  if (check_stop()) {
    return make_stopped_result();
  }

  if (current_proj.poses.empty() || current_proj.points.empty()) {
    StrategyOptions strat;
    strat.strategy = SolveStrategy::kAuto;
    if (options.precision == SolvePrecision::kFast) {
      strat.sfm.ba_every = 8;
      strat.sfm.ba_iterations = 15;
    } else if (options.precision == SolvePrecision::kMedium) {
      strat.sfm.ba_every = 4;
      strat.sfm.ba_iterations = 25;
    } else {
      strat.sfm.ba_every = 4;
      strat.sfm.ba_iterations = 40;
    }
    strat.sfm.loss = options.loss;

    SolveStrategy used = SolveStrategy::kIncremental;
    const auto solved = solve_shot(current_proj, strat, &used);
    if (!solved.ok()) {
      is_running_.store(false);
      SolveResult err;
      err.status = SolveResultStatus::kFailed;
      err.message = "Init stage failed: " + solved.error().message;
      return err;
    }

    current_proj = solved.value().project;
    const double rms = solved.value().rms_px;
    record_step(SolveStageKind::kInit, 0, ++total_iterations_run, rms * rms, rms, current_proj,
                "Init: structure-from-motion reconstruction complete");
  } else {
    // Project already has poses and points: optimize poses and points with held intrinsics
    auto prob = build_problem(current_proj, librecam::ProblemOptions{.ignore_unplaced_frames = true});
    if (!prob.ok()) {
      is_running_.store(false);
      SolveResult err;
      err.status = SolveResultStatus::kFailed;
      err.message = "Init stage failed: " + prob.error().message;
      return err;
    }

    SolveProblem sp = prob.value();
    for (int i = 0; i < 4; ++i) {
      sp.intrinsics.fix(i);
    }
    if (sp.lens.model) {
      for (int i = 0; i < sp.lens.parameter_count(); ++i) {
        sp.lens.fix(i);
      }
    }

    SolverOptions opt;
    opt.loss = options.loss;
    opt.max_iterations = (options.precision == SolvePrecision::kFast)     ? 15
                         : (options.precision == SolvePrecision::kMedium) ? 25
                                                                          : 40;

    const auto solved = ::librecam::solve(sp, opt);
    if (solved.ok()) {
      current_proj = apply_solution(current_proj, solved.value());
      record_step(SolveStageKind::kInit, 0, ++total_iterations_run,
                  solved.value().summary.final_cost, solved.value().summary.rms_px, current_proj,
                  "Init: initial pose and point bundle adjustment");
    } else {
      const auto eval = reprojection_rms(current_proj);
      const double rms = eval.ok() ? eval.value() : 1.0;
      record_step(SolveStageKind::kInit, 0, ++total_iterations_run, rms * rms, rms, current_proj,
                  "Init: baseline state");
    }
  }

  if (check_stop()) {
    return make_stopped_result();
  }

  // =========================================================================
  // Stage 2: "calibrate"
  // =========================================================================
  if (check_stop()) {
    return make_stopped_result();
  }

  if (options.self_calibrate) {
    auto prob = build_problem(current_proj, librecam::ProblemOptions{.ignore_unplaced_frames = true});
    if (prob.ok()) {
      SolveProblem sp = prob.value();

      // Step 2a: Release focal length fx and fy
      sp.intrinsics.states[0].state = ParamState::kFree;
      sp.intrinsics.states[1].state = ParamState::kFree;
      sp.intrinsics.fix(2);  // Keep cx fixed initially
      sp.intrinsics.fix(3);  // Keep cy fixed initially
      if (sp.lens.model) {
        for (int i = 0; i < sp.lens.parameter_count(); ++i) {
          sp.lens.fix(i);
        }
      }

      SolverOptions cal_opt;
      cal_opt.loss = options.loss;
      cal_opt.max_iterations = (options.precision == SolvePrecision::kFast) ? 20 : 40;

      const auto solved_focal = ::librecam::solve(sp, cal_opt);
      if (solved_focal.ok()) {
        current_proj = apply_solution(current_proj, solved_focal.value());
        record_step(SolveStageKind::kCalibrate, 1, ++total_iterations_run,
                    solved_focal.value().summary.final_cost, solved_focal.value().summary.rms_px,
                    current_proj, "Calibrate: focal length self-calibration");
      }

      if (check_stop()) {
        return make_stopped_result();
      }

      // Step 2b: Lens distortion if lens model is present
      if (sp.lens.model && sp.lens.parameter_count() > 0) {
        auto prob_lens = build_problem(current_proj, librecam::ProblemOptions{.ignore_unplaced_frames = true});
        if (prob_lens.ok()) {
          SolveProblem sp_lens = prob_lens.value();
          sp_lens.intrinsics.fix(2);  // the lens centre stays where it was; step 2c frees it when asked
          sp_lens.intrinsics.fix(3);
          for (int i = 0; i < sp_lens.lens.parameter_count(); ++i) {
            sp_lens.lens.parameters.states[static_cast<std::size_t>(i)].state = ParamState::kFree;
          }
          const auto solved_lens = ::librecam::solve(sp_lens, cal_opt);
          if (solved_lens.ok()) {
            current_proj = apply_solution(current_proj, solved_lens.value());
            record_step(SolveStageKind::kCalibrate, 1, ++total_iterations_run,
                        solved_lens.value().summary.final_cost, solved_lens.value().summary.rms_px,
                        current_proj, "Calibrate: lens distortion parameter release");
          }
        }
      }

      if (check_stop()) {
        return make_stopped_result();
      }

      // Step 2c: Principal point (cx, cy) if requested
      if (sp.intrinsics.states.size() >= 4 && sp.intrinsics.states[2].state != ParamState::kFixed) {
        auto prob_pp = build_problem(current_proj, librecam::ProblemOptions{.ignore_unplaced_frames = true});
        if (prob_pp.ok()) {
          SolveProblem sp_pp = prob_pp.value();
          sp_pp.intrinsics.states[2].state = ParamState::kFree;
          sp_pp.intrinsics.states[3].state = ParamState::kFree;
          const auto solved_pp = ::librecam::solve(sp_pp, cal_opt);
          if (solved_pp.ok()) {
            current_proj = apply_solution(current_proj, solved_pp.value());
            record_step(SolveStageKind::kCalibrate, 1, ++total_iterations_run,
                        solved_pp.value().summary.final_cost, solved_pp.value().summary.rms_px,
                        current_proj, "Calibrate: principal point adjustment");
          }
        }
      }
    }
  } else {
    // Self-calibration skipped; record calibrate stage pass-through
    record_step(SolveStageKind::kCalibrate, 1, ++total_iterations_run, best_state_.cost,
                best_state_.rms_px, current_proj, "Calibrate: intrinsics held fixed");
  }

  if (check_stop()) {
    return make_stopped_result();
  }

  // =========================================================================
  // Stage 3: "refine"
  // =========================================================================
  const int cycles = std::max(1, options.fine_tuning_cycles);
  for (int cycle = 1; cycle <= cycles; ++cycle) {
    if (check_stop()) {
      return make_stopped_result();
    }

    auto prob = build_problem(current_proj, librecam::ProblemOptions{.ignore_unplaced_frames = true});
    if (!prob.ok()) {
      break;
    }

    SolveProblem sp = prob.value();
    sp.intrinsics.fix(2);  // refining never walks the lens centre
    sp.intrinsics.fix(3);
    SolverOptions ref_opt;
    ref_opt.loss = options.loss;
    // Progressively tighten robust scale in fine-tuning cycles
    ref_opt.loss.scale_px =
        std::max(0.5, options.loss.scale_px / (1.0 + 0.15 * static_cast<double>(cycle - 1)));
    ref_opt.max_iterations = options.max_iterations_per_stage;

    const auto solved = ::librecam::solve(sp, ref_opt);
    if (solved.ok()) {
      current_proj = apply_solution(current_proj, solved.value());
      record_step(
          SolveStageKind::kRefine, 2, ++total_iterations_run, solved.value().summary.final_cost,
          solved.value().summary.rms_px, current_proj,
          "Refine: fine-tuning cycle " + std::to_string(cycle) + "/" + std::to_string(cycles));
    } else {
      record_step(SolveStageKind::kRefine, 2, ++total_iterations_run, best_state_.cost,
                  best_state_.rms_px, current_proj,
                  "Refine: cycle " + std::to_string(cycle) + " completed");
    }

    if (check_stop()) {
      return make_stopped_result();
    }
  }

  // =========================================================================
  // Finalize: Apply best state so far
  // =========================================================================
  SolveResult final_res;
  final_res.status = SolveResultStatus::kConverged;
  final_res.was_stopped = false;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (best_state_.is_valid) {
      project_.poses = best_state_.poses;
      project_.points = best_state_.points;
      project_.camera = best_state_.camera;
      project_.camera.source = ParamSource::kSolved;
    }
    final_res.best_state = best_state_;
    final_res.rms_px = best_state_.rms_px;
    final_res.cost = best_state_.cost;
    final_res.total_iterations = total_iterations_run;
    final_res.cost_curve = cost_curve_.points();
    final_res.message = "Solve converged; final RMS: " + std::to_string(best_state_.rms_px) + " px";

    current_progress_.is_running = false;
    current_progress_.is_finished = true;
    current_progress_.progress_fraction = 1.0;
  }

  if (edit_stack_ != nullptr && best_state_.is_valid) {
    edit_stack_->record(project_, std::make_unique<SolveCommand>(before_project, project_));
  }

  is_running_.store(false);
  return final_res;
}

}  // namespace librecam
