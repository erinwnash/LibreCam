#include "solvers.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <random>
#include <set>

#include "lens/anamorphic.hpp"
#include "lens/brown_conrady.hpp"
#include "lens/division.hpp"
#include "lens/fisheye.hpp"
#include "librecam/covariance.hpp"
#include "librecam/distortion_adjust.hpp"
#include "librecam/focal_init.hpp"
#include "librecam/identifiability.hpp"
#include "librecam/model_select.hpp"
#include "librecam/pipeline.hpp"
#include "librecam/solver.hpp"
#include "librecam/staging.hpp"

namespace librecam::validate {

namespace {

// Portable normal sampler: raw mt19937_64 output is specified by the C++ standard, whereas
// std::normal_distribution differs between standard libraries. Box-Muller keeps results
// reproducible across compilers and platforms.
class Rng {
 public:
  explicit Rng(std::uint64_t seed) : engine_(seed) {}

  double uniform01() {
    // 53 random bits mapped to (0, 1).
    return (static_cast<double>(engine_() >> 11U) + 0.5) * (1.0 / 9007199254740992.0);
  }

  double normal() {
    const double u1 = uniform01();
    const double u2 = uniform01();
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * 3.14159265358979323846 * u2);
  }

  Vec3 normal3() {
    const double x = normal();
    const double y = normal();
    const double z = normal();
    return Vec3(x, y, z);
  }

 private:
  std::mt19937_64 engine_;
};

Project truth_as_project(const Project& input, const Truth& truth) {
  Project out = input;
  out.camera.fx = truth.intrinsics.fx;
  out.camera.fy = truth.intrinsics.fy;
  out.camera.cx = truth.intrinsics.cx;
  out.camera.cy = truth.intrinsics.cy;
  out.camera.source = ParamSource::kSolved;
  out.poses.clear();
  for (const auto& [frame, pose] : truth.poses) {
    out.poses.push_back(FramePose{frame, pose});
  }
  out.points.clear();
  std::set<int> track_ids;
  for (const Track& t : input.tracks) {
    track_ids.insert(t.id);
  }
  for (const auto& [id, x] : truth.points) {
    // The generator drops tracks that are too short; their points have nothing to be solved from.
    if (track_ids.empty() || track_ids.count(id) != 0) {
      out.points.push_back(PointEntry{id, x});
    }
  }
  return out;
}

Result<librecam::SolverOptions> make_solver_options(const SolverOptions& options) {
  librecam::SolverOptions so;
  so.max_iterations = options.max_iterations;
  const std::string& l = options.loss;
  if (l == "huber") {
    so.loss = LossConfig{LossKind::kHuber, options.loss_scale_px};
  } else if (l == "cauchy") {
    so.loss = LossConfig{LossKind::kCauchy, options.loss_scale_px};
  } else if (l == "tukey") {
    so.loss = LossConfig{LossKind::kTukey, options.loss_scale_px};
  } else if (l != "none") {
    return Error{"unknown loss \"" + l + "\" (none, huber, cauchy or tukey)"};
  }
  return so;
}

Result<Project> run_bundle_adjust(const SolverOptions& options, const Project& start) {
  const auto problem = build_problem(start);
  if (!problem.ok()) {
    return Error{problem.error().message};
  }
  SolveProblem sp = problem.value();
  if (options.fix_intrinsics) {
    for (int i = 0; i < 4; ++i) {
      sp.intrinsics.fix(i);
    }
  }
  const auto so_result = make_solver_options(options);
  if (!so_result.ok()) {
    return Error{so_result.error().message};
  }
  const librecam::SolverOptions& so = so_result.value();
  const auto solved = librecam::solve(sp, so);
  if (!solved.ok()) {
    return Error{solved.error().message};
  }
  return apply_solution(start, solved.value());
}

Project perturb(Project out, const SolverOptions& options) {
  Rng rng(options.seed);
  for (FramePose& fp : out.poses) {
    const Vec3 center = fp.camera_from_world.inverse().translation();
    const Vec3 new_center = center + options.noise * rng.normal3();
    const Sophus::SO3d dr = Sophus::SO3d::exp(0.1 * options.noise * rng.normal3());
    const Sophus::SO3d r = dr * fp.camera_from_world.so3();
    fp.camera_from_world = Sophus::SE3d(r, -(r * new_center));
  }
  for (PointEntry& p : out.points) {
    p.position += 2.0 * options.noise * rng.normal3();
  }
  return out;
}

// How far, in pixels, the estimated camera (focal length, principal point and lens) places the
// rays of a lattice over the central 90% of the image from where the true camera places them.
void field_error(const LensModel& est_model, const std::vector<double>& est_params,
                 const Intrinsics& est_k, const LensModel& true_model,
                 const std::vector<double>& true_params, const Intrinsics& true_k, int width,
                 int height, double& max_px, double& rms_px) {
  double sum = 0.0;
  int count = 0;
  max_px = 0.0;
  for (int j = 0; j <= 14; ++j) {
    for (int i = 0; i <= 20; ++i) {
      const Vec2 pixel(0.05 * width + (0.9 * width * i / 20.0),
                       0.05 * height + (0.9 * height * j / 14.0));
      Vec2 ray;
      Vec2 estimated;
      if (!true_model.undistort(true_params.data(), pixel_to_normalized(true_k, pixel), ray) ||
          !est_model.distort(est_params.data(), ray, estimated)) {
        continue;
      }
      const double error = (normalized_to_pixel(est_k, estimated) - pixel).norm();
      max_px = std::max(max_px, error);
      sum += error * error;
      ++count;
    }
  }
  rms_px = count > 0 ? std::sqrt(sum / count) : 0.0;
}

}  // namespace

Result<std::shared_ptr<const LensModel>> make_lens_by_id(const std::string& id) {
  if (id == "identity") {
    return std::shared_ptr<const LensModel>(make_identity_lens_model());
  }
  if (id == "brown_conrady") {
    auto m = make_brown_conrady_lens_model(2);
    if (!m.ok()) return Error{m.error().message};
    return std::shared_ptr<const LensModel>(std::move(m.value()));
  }
  if (id == "anamorphic") {
    return std::shared_ptr<const LensModel>(make_anamorphic_lens_model(2));
  }
  if (id == "division") {
    auto m = make_division_lens_model(3);
    if (!m.ok()) return Error{m.error().message};
    return std::shared_ptr<const LensModel>(std::move(m.value()));
  }
  if (id == "fisheye_equidistant") {
    return std::shared_ptr<const LensModel>(make_fisheye_lens_model(FisheyeBase::kEquidistant));
  }
  if (id == "fisheye_equisolid") {
    return std::shared_ptr<const LensModel>(make_fisheye_lens_model(FisheyeBase::kEquisolid));
  }
  return Error{"unknown lens family \"" + id + "\""};
}

Result<LensRecovery> run_lens_recovery(const SolverOptions& options, const Project& input,
                                       const Truth& truth) {
  if (!truth.lens) {
    return Error{"truth file has no lens entry"};
  }
  const LensTruth& lt = *truth.lens;
  auto model = make_lens_by_id(lt.id);
  if (!model.ok()) {
    return Error{model.error().message};
  }
  LensBlock block = make_lens_block(model.value());
  const int n = block.parameter_count();
  if (static_cast<int>(lt.parameters.size()) != n) {
    return Error{"truth lens \"" + lt.id + "\" has " + std::to_string(lt.parameters.size()) +
                 " parameters, the model needs " + std::to_string(n)};
  }
  std::vector<std::string> names;
  for (int i = 0; i < n; ++i) {
    names.emplace_back(block.model->parameters()[static_cast<std::size_t>(i)].name);
  }
  for (const std::string& f : lt.fixed) {
    const auto it = std::find(names.begin(), names.end(), f);
    if (it == names.end()) {
      return Error{"truth lens fixes unknown parameter \"" + f + "\""};
    }
    // A fixed parameter is held at its true value; the others start at the ideal lens.
    const int idx = static_cast<int>(it - names.begin());
    block.parameters.values[static_cast<std::size_t>(idx)] =
        lt.parameters[static_cast<std::size_t>(idx)];
    block.fix(idx);
  }

  const Project start = perturb(truth_as_project(input, truth), options);
  const auto problem = build_problem(start);
  if (!problem.ok()) {
    return Error{problem.error().message};
  }
  SolveProblem sp = problem.value();
  for (int i = 0; i < 4; ++i) {
    sp.intrinsics.fix(i);
  }
  sp.lens = block;
  const auto so_result = make_solver_options(options);
  if (!so_result.ok()) {
    return Error{so_result.error().message};
  }
  const auto solved = librecam::solve(sp, so_result.value());
  if (!solved.ok()) {
    return Error{solved.error().message};
  }
  const auto cov = compute_covariance(solved.value(), so_result.value());
  if (!cov.ok()) {
    return Error{cov.error().message};
  }
  const LensBlock& out_block = solved.value().problem.lens;
  LensRecovery r;
  r.lens_id = lt.id;
  r.noise_sigma_px = cov.value().noise_sigma_px;
  r.rank_deficient = cov.value().rank_deficient;
  r.iterations = solved.value().summary.iterations;
  r.converged = solved.value().summary.status == SolveStatus::kConverged;
  for (int i = 0; i < n; ++i) {
    const auto u = static_cast<std::size_t>(i);
    LensParameterResult p;
    p.name = names[u];
    p.truth = lt.parameters[u];
    p.estimate = out_block.parameters.values[u];
    p.free = out_block.parameters.states[u].state != ParamState::kFixed;
    p.sigma = p.free ? std::sqrt(std::max(0.0, cov.value().lens(i, i))) : 0.0;
    r.parameters.push_back(p);
  }
  return r;
}

Result<UnknownLensResult> run_unknown_lens(const SolverOptions& options, const Project& input,
                                           const Truth& truth) {
  if (!truth.lens) {
    return Error{"truth file has no lens entry"};
  }
  const LensTruth& lt = *truth.lens;
  auto truth_model = make_lens_by_id(lt.id);
  if (!truth_model.ok()) {
    return Error{truth_model.error().message};
  }
  const int width = input.camera.image_width;
  const int height = input.camera.image_height;
  UnknownLensResult result;
  result.focal_truth_px = truth.intrinsics.fx;

  // Focal length from the tracks alone; the image centre as principal point.
  Project start = perturb(truth_as_project(input, truth), options);
  const auto focal = estimate_focal_from_tracks(input.tracks, width, height);
  double focal_px = std::max(width, height);
  result.focal_low_confidence = true;
  result.focal_note = "no estimate; assumed a focal length equal to the larger image side";
  if (focal.ok() && focal.value().focal_px > 0.0) {
    focal_px = focal.value().focal_px;
    result.focal_low_confidence = focal.value().low_confidence;
    result.focal_note = focal.value().note;
  }
  start.camera.fx = focal_px;
  start.camera.fy = focal_px;
  start.camera.cx = 0.5 * width;  // The generators put the centre at w/2.
  start.camera.cy = 0.5 * height;
  start.camera.source = ParamSource::kEstimated;
  result.estimated = {"focal_length_px", "principal_point", "lens"};

  auto generic = make_lens_by_id("brown_conrady");
  if (!generic.ok()) {
    return Error{generic.error().message};
  }
  auto problem = build_problem(start);
  if (!problem.ok()) {
    return Error{problem.error().message};
  }
  SolveProblem sp = problem.value();
  sp.lens = make_lens_block(generic.value());
  // Without data the sensible lens is a weakly distorting one: pull each term towards zero with the
  // model's own default sigma, which tames the focal length / distortion trade-off under noise.
  for (int i = 0; i < sp.lens.parameter_count(); ++i) {
    sp.lens.set_prior(i, 0.0, sp.lens.model->parameter_meta(i).default_prior_sigma);
  }
  sp.intrinsics.fix(2);
  sp.intrinsics.fix(3);
  sp.pixel_aspect_sigma = 1e-3;  // Square pixels unless the data insist otherwise.
  const auto so_result = make_solver_options(options);
  if (!so_result.ok()) {
    return Error{so_result.error().message};
  }
  // Stage 1: focal length alone with the ideal lens; stage 2: model selection over nested lens
  // parameter sets, each started from the ideal lens.
  StageSchedule schedule;
  schedule.stages.push_back(Stage{"focal", {"fx", "fy"}});
  const auto staged = solve_staged(sp, schedule, so_result.value());
  if (!staged.ok()) {
    return Error{staged.error().message};
  }
  SolveProblem selected_start = staged.value().output.problem;
  for (double& v : selected_start.lens.parameters.values) {
    v = 0.0;
  }
  const std::vector<ModelCandidate> candidates = {
      {"k1", {"k1"}}, {"k1_k2", {"k1", "k2"}}, {"k1_k2_p1_p2", {"k1", "k2", "p1", "p2"}}};
  const auto selection = select_lens_model(selected_start, candidates, so_result.value());
  if (!selection.ok()) {
    return Error{selection.error().message};
  }
  const SolveOutput& out = selection.value().output;
  result.selected_model = candidates[selection.value().selected].name;
  result.converged = out.summary.status == SolveStatus::kConverged;
  result.rms_px = out.summary.rms_px;
  result.focal_estimate_px = out.problem.intrinsics.values[0];
  for (std::size_t i = 0; i < out.problem.lens.parameters.values.size(); ++i) {
    result.lens_parameters.emplace_back(out.problem.lens.model->parameters()[i].name);
    result.lens_estimate.push_back(out.problem.lens.parameters.values[i]);
  }
  const Intrinsics est_k{out.problem.intrinsics.values[0], out.problem.intrinsics.values[1],
                         out.problem.intrinsics.values[2], out.problem.intrinsics.values[3]};
  field_error(*generic.value(), result.lens_estimate, est_k, *truth_model.value(), lt.parameters,
              truth.intrinsics, width, height, result.field_error_max_px,
              result.field_error_rms_px);

  const auto cov = compute_covariance(out, so_result.value());
  if (cov.ok()) {
    result.focal_sigma_px = std::sqrt(std::max(0.0, cov.value().intrinsics(0, 0)));
  }
  const auto ident = analyze_identifiability(out, so_result.value());
  if (ident.ok()) {
    result.median_parallax_deg = ident.value().median_parallax_deg;
    for (const IdentifiabilityWarning& w : ident.value().warnings) {
      result.warnings.push_back({w.code, to_string(w.severity)});
    }
  }

  // The oracle: the true family with the true intrinsics, only the lens unknown.
  SolverOptions oracle_options = options;
  const auto oracle = run_lens_recovery(oracle_options, input, truth);
  if (oracle.ok()) {
    std::vector<double> estimate;
    for (const LensParameterResult& p : oracle.value().parameters) {
      estimate.push_back(p.estimate);
    }
    double rms = 0.0;
    field_error(*truth_model.value(), estimate, truth.intrinsics, *truth_model.value(),
                lt.parameters, truth.intrinsics, width, height, result.oracle_field_error_max_px,
                rms);
    result.oracle_available = true;
  }
  return result;
}

Result<AdjustRun> run_adjust(const SolverOptions& options, const Project& input, const Truth& truth, bool thorough) {
  if (!truth.lens) {
    return Error{"truth file has no lens entry"};
  }
  const LensTruth& lt = *truth.lens;
  auto truth_model = make_lens_by_id(lt.id);
  if (!truth_model.ok()) {
    return Error{truth_model.error().message};
  }
  // The shot solved with no lens, the way a user's first solve is: what the adjustment starts from.
  Project start = perturb(truth_as_project(input, truth), options);
  start.lens.reset();
  start.camera.source = options.fix_intrinsics ? ParamSource::kKnown : ParamSource::kEstimated;
  const auto so = make_solver_options(options);
  if (!so.ok()) {
    return Error{so.error().message};
  }
  // The principal point stays at the image centre, as the application's solve keeps it; free, it drifts to soak up the
  // distortion the no-lens solve cannot explain. A known focal length is held by build_problem itself.
  auto first = build_problem(start);
  if (!first.ok()) {
    return Error{"solve with no lens: " + first.error().message};
  }
  SolveProblem pinhole = first.value();
  pinhole.intrinsics.fix(2);
  pinhole.intrinsics.fix(3);
  const auto pinhole_out = librecam::solve(pinhole, so.value());
  if (!pinhole_out.ok()) {
    return Error{"solve with no lens: " + pinhole_out.error().message};
  }
  const Result<Project> solved = apply_solution(start, pinhole_out.value());
  DistortionAdjustOptions adjust;
  adjust.model = lt.id;
  adjust.solver = so.value();
  adjust.solver.max_iterations = 100;
  const auto began = std::chrono::steady_clock::now();
  auto fitted = thorough ? adjust_distortion_thorough(solved.value(), adjust) : adjust_distortion(solved.value(), adjust);
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
  if (!fitted.ok()) {
    return Error{fitted.error().message};
  }
  const DistortionAdjustResult& r = fitted.value();
  AdjustRun run;
  run.mode = thorough ? "thorough" : "fast";
  run.lens_id = lt.id;
  run.params = r.params;
  run.rms_px = r.rms_px;
  run.rms_pinhole_px = r.rms_pinhole_px;
  run.attempts = static_cast<int>(r.attempts.size());
  run.seconds = seconds;
  run.notes = r.notes;
  run.focal_truth_px = truth.intrinsics.fx;
  if (!r.project.lens) {
    return Error{"the adjustment left no lens"};
  }
  run.lens_version = r.project.lens->version;
  auto est_model = make_lens_model(r.project.lens->model, r.project.lens->version);
  if (!est_model.ok()) {
    return Error{est_model.error().message};
  }
  for (int i = 0; i < est_model.value()->parameter_count(); ++i) {
    run.names.emplace_back(est_model.value()->parameter_name(i));
  }
  const Intrinsics est_k{r.project.camera.fx, r.project.camera.fy, r.project.camera.cx, r.project.camera.cy};
  run.focal_estimate_px = est_k.fx;
  field_error(*est_model.value(), r.params, est_k, *truth_model.value(), lt.parameters, truth.intrinsics,
              input.camera.image_width, input.camera.image_height, run.field_error_max_px, run.field_error_rms_px);
  return run;
}

std::vector<std::string> solver_names() {
  return {"identity-truth", "perturbed-truth", "bundle-adjust", "robust-pipeline"};
}

Result<Project> run_solver(const SolverOptions& options, const Project& input, const Truth& truth) {
  if (options.name == "robust-pipeline") {
    // From the tracks alone: no truth poses or points are used to start.
    PipelineOptions pipeline;
    pipeline.variable_focal = options.variable_focal;
    pipeline.rolling_shutter_readout = options.rolling_shutter_readout;
    pipeline.strategy.sfm.seed = options.seed;
    const auto solved = solve_pipeline(input, pipeline);
    if (!solved.ok()) {
      return Error{solved.error().message};
    }
    return solved.value().project;
  }
  Project out = truth_as_project(input, truth);
  if (options.name == "identity-truth") {
    return out;
  }
  if (options.name == "perturbed-truth" || options.name == "bundle-adjust") {
    out = perturb(std::move(out), options);
    if (options.name == "perturbed-truth") {
      return out;
    }
    return run_bundle_adjust(options, out);
  }
  std::string known;
  for (const std::string& n : solver_names()) {
    known += (known.empty() ? "" : ", ") + n;
  }
  return Error{"unknown solver \"" + options.name + "\" (available: " + known + ")"};
}

}  // namespace librecam::validate
