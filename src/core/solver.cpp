#include "librecam/solver.hpp"

#include <algorithm>
#include <cstdio>
#include <cmath>
#include <memory>

#include "librecam/lens_block.hpp"
#include "librecam/lens_residual.hpp"
#include "librecam/param_state.hpp"
#include "librecam/residuals.hpp"
#include "librecam/solve_terms.hpp"
#include "solver_internal.hpp"

namespace librecam {

const char* to_string(SolveStatus s) {
  switch (s) {
    case SolveStatus::kConverged:
      return "converged";
    case SolveStatus::kNoConvergence:
      return "no_convergence";
    case SolveStatus::kFailed:
      return "failed";
  }
  return "failed";
}

int TermContext::camera_of(int frame) const {
  const auto it = std::find(frames.begin(), frames.end(), frame);
  return it == frames.end() ? -1 : static_cast<int>(it - frames.begin());
}

double* TermContext::intrinsics_of(int camera) const {
  const std::size_t k =
      camera_intrinsics.empty()
          ? 0
          : static_cast<std::size_t>(camera_intrinsics[static_cast<std::size_t>(camera)]);
  return k == 0 ? intrinsics.data() : extra_intrinsics[k - 1].data();
}

int TermContext::point_of(int track) const {
  const auto it = std::find(track_ids.begin(), track_ids.end(), track);
  return it == track_ids.end() ? -1 : static_cast<int>(it - track_ids.begin());
}

namespace detail {

namespace {

// Residual (fy / fx - aspect) / sigma on the pinhole block [fx, fy, cx, cy]. The aspect is 1 for square pixels and
// the squeeze for an anamorphic plate.
struct PixelAspectCost {
  PixelAspectCost(double sigma, double aspect) : sigma_(sigma), aspect_(aspect) {}

  template <typename T>
  bool operator()(const T* intrinsics, T* residual) const {
    residual[0] = (intrinsics[1] / intrinsics[0] - T(aspect_)) / T(sigma_);
    return true;
  }

  static ceres::CostFunction* create(double sigma, double aspect) {
    return new ceres::AutoDiffCostFunction<PixelAspectCost, 1, 4>(new PixelAspectCost(sigma, aspect));
  }

  double sigma_;
  double aspect_;
};

// Hold individual intrinsics fixed: whole block constant, or a subset manifold.
void apply_intrinsics_states(ceres::Problem& problem, std::vector<double>& intrinsics,
                             const ParamBlock& block) {
  std::vector<int> fixed;
  for (std::size_t i = 0; i < block.states.size(); ++i) {
    if (block.states[i].state == ParamState::kFixed) {
      fixed.push_back(static_cast<int>(i));
    }
  }
  if (fixed.empty() || !problem.HasParameterBlock(intrinsics.data())) {
    return;
  }
  if (fixed.size() == block.states.size()) {
    problem.SetParameterBlockConstant(intrinsics.data());
  } else {
    problem.SetManifold(intrinsics.data(),
                        new ceres::SubsetManifold(static_cast<int>(block.states.size()), fixed));
  }
}

}  // namespace

// The reduced camera system has 6 unknowns per camera. It is small, or nearly dense when most
// cameras share points; then a sparse Cholesky is far slower than a dense one (measured by the 02D
// spike: 236 s sparse vs seconds dense on a 300 x 400 dense-coupled problem).
// Above this fraction of coupled camera pairs the reduced system is treated as dense. Measured on
// banded and dense-coupled scenes of 300 to 2000 cameras (docs/perf/solver_scale.md): sparse is up to
// 11 times faster below 0.3, equal between 0.4 and 0.75, and 4 times slower at full coupling.
constexpr double kDenseCouplingDensity = 0.6;

ceres::LinearSolverType choose_linear_solver(const SolveProblem& p, LinearSolver requested) {
  if (requested == LinearSolver::kDenseSchur ||
      !ceres::IsSparseLinearAlgebraLibraryTypeAvailable(ceres::EIGEN_SPARSE)) {
    return ceres::DENSE_SCHUR;
  }
  if (requested == LinearSolver::kSparseSchur) {
    return ceres::SPARSE_SCHUR;
  }
  const std::size_t cameras = p.cameras.size();
  if (cameras * 6 <= 1500) {
    return ceres::DENSE_SCHUR;
  }
  return camera_coupling_density(p) > kDenseCouplingDensity ? ceres::DENSE_SCHUR : ceres::SPARSE_SCHUR;
}

double camera_coupling_density(const SolveProblem& p) {
  const std::size_t cameras = p.cameras.size();
  if (cameras < 2) {
    return 0.0;
  }
  std::vector<std::vector<int>> cams_of_point(p.points.size());
  for (const ProblemObservation& o : p.observations) {
    cams_of_point[static_cast<std::size_t>(o.point_index)].push_back(o.camera_index);
  }
  std::vector<char> coupled(cameras * cameras, 0);
  std::size_t coupled_pairs = 0;
  for (const std::vector<int>& cams : cams_of_point) {
    for (std::size_t i = 0; i < cams.size(); ++i) {
      for (std::size_t j = i + 1; j < cams.size(); ++j) {
        const std::size_t a = static_cast<std::size_t>(std::min(cams[i], cams[j]));
        const std::size_t b = static_cast<std::size_t>(std::max(cams[i], cams[j]));
        char& c = coupled[a * cameras + b];
        if (c == 0) {
          c = 1;
          ++coupled_pairs;
        }
      }
    }
  }
  return static_cast<double>(coupled_pairs) /
         (0.5 * static_cast<double>(cameras) * (static_cast<double>(cameras) - 1.0));
}

std::unique_ptr<BuiltProblem> build_ceres_problem(const SolveProblem& input,
                                                  const SolverOptions& options) {
  auto built = std::make_unique<BuiltProblem>();
  built->cameras.reserve(input.cameras.size());
  for (const Sophus::SE3d& c : input.cameras) {
    built->cameras.push_back(to_params(c));
  }
  built->points = input.points;
  if (input.nodal) {
    for (Vec3& x : built->points) {
      if (x.norm() > 0.0) {
        x.normalize();
      }
    }
  }
  built->intrinsics = input.intrinsics.values;
  built->extra_intrinsics.reserve(input.extra_intrinsics.size());
  for (const ParamBlock& b : input.extra_intrinsics) {
    built->extra_intrinsics.push_back(b.values);
  }
  const auto intrinsics_for = [&](int camera) {
    const std::size_t k =
        input.camera_intrinsics.empty()
            ? 0
            : static_cast<std::size_t>(input.camera_intrinsics[static_cast<std::size_t>(camera)]);
    return k == 0 ? built->intrinsics.data() : built->extra_intrinsics[k - 1].data();
  };
  const bool has_lens = input.lens.model && input.lens.model->parameter_count() > 0;
  if (has_lens) {
    built->lens = input.lens.parameters.values;
  }

  ceres::Problem::Options problem_options;
  problem_options.loss_function_ownership = ceres::TAKE_OWNERSHIP;
  built->problem = std::make_unique<ceres::Problem>(problem_options);
  ceres::Problem& problem = *built->problem;

  if (has_lens) {
    problem.AddParameterBlock(built->lens.data(), static_cast<int>(built->lens.size()));
  }
  for (CameraParams& c : built->cameras) {
    problem.AddParameterBlock(c.q, 4, new ceres::EigenQuaternionManifold);
    problem.AddParameterBlock(c.t, 3);
  }
  built->reprojection_blocks.reserve(input.observations.size());
  const bool rolling = input.rolling_shutter.enabled && input.rolling_shutter.image_height > 0 &&
                       input.cameras.size() >= 2 && !has_lens;
  std::vector<std::size_t> neighbour(input.cameras.size(), 0);
  if (rolling) {
    built->readout = {input.rolling_shutter.readout};
    problem.AddParameterBlock(built->readout.data(), 1);
    if (!input.rolling_shutter.solve_readout) {
      problem.SetParameterBlockConstant(built->readout.data());
    }
    std::vector<std::size_t> order(input.cameras.size());
    for (std::size_t i = 0; i < order.size(); ++i) {
      order[i] = i;
    }
    std::sort(order.begin(), order.end(),
              [&](std::size_t a, std::size_t b) { return input.frames[a] < input.frames[b]; });
    for (std::size_t k = 0; k < order.size(); ++k) {
      neighbour[order[k]] = k + 1 < order.size() ? order[k + 1] : order[k - 1];
    }
  }
  for (const ProblemObservation& o : input.observations) {
    if (rolling) {
      const auto camera = static_cast<std::size_t>(o.camera_index);
      CameraParams& c = built->cameras[camera];
      CameraParams& other = built->cameras[neighbour[camera]];
      Vec3& x = built->points[static_cast<std::size_t>(o.point_index)];
      const double gap =
          static_cast<double>(input.frames[neighbour[camera]] - input.frames[camera]);
      built->reprojection_blocks.push_back(problem.AddResidualBlock(
          RollingShutterReprojectionCost::create(
              o.uv, o.weight, o.uv.y() / input.rolling_shutter.image_height, gap),
          make_loss(options.loss), c.q, c.t, other.q, other.t, x.data(),
          intrinsics_for(o.camera_index), built->readout.data()));
      continue;
    }
    CameraParams& c = built->cameras[static_cast<std::size_t>(o.camera_index)];
    Vec3& x = built->points[static_cast<std::size_t>(o.point_index)];
    if (has_lens) {
      built->reprojection_blocks.push_back(problem.AddResidualBlock(
          LensReprojectionCost::create(input.lens.model, o.uv, o.weight), make_loss(options.loss),
          c.q, c.t, x.data(), intrinsics_for(o.camera_index), built->lens.data()));
    } else {
      built->reprojection_blocks.push_back(problem.AddResidualBlock(
          ReprojectionCost::create(o.uv, o.weight), make_loss(options.loss), c.q, c.t, x.data(),
          intrinsics_for(o.camera_index)));
    }
  }

  // Gaussian priors on intrinsics ("fine adjust") and the square-pixel constraint, per set.
  const auto add_intrinsics_terms = [&](const ParamBlock& block, double* data) {
    for (std::size_t i = 0; i < block.states.size(); ++i) {
      const ParamBlockState& st = block.states[i];
      if (st.state == ParamState::kPrior && st.prior_sigma > 0.0) {
        problem.AddResidualBlock(
            PriorCost::create<4>(static_cast<int>(i), st.prior_value, st.prior_sigma), nullptr,
            data);
      }
    }
    if (input.pixel_aspect_sigma > 0.0) {
      problem.AddResidualBlock(PixelAspectCost::create(input.pixel_aspect_sigma, input.pixel_aspect), nullptr, data);
    }
  };
  add_intrinsics_terms(input.intrinsics, built->intrinsics.data());
  for (std::size_t i = 0; i < input.extra_intrinsics.size(); ++i) {
    add_intrinsics_terms(input.extra_intrinsics[i], built->extra_intrinsics[i].data());
  }
  if (has_lens) {
    for (std::size_t i = 0; i < input.lens.parameters.states.size(); ++i) {
      const ParamBlockState& st = input.lens.parameters.states[i];
      if (st.state == ParamState::kPrior && st.prior_sigma > 0.0) {
        problem.AddResidualBlock(
            LensPriorCost::create(static_cast<int>(built->lens.size()), static_cast<int>(i),
                                  st.prior_value, st.prior_sigma),
            nullptr, built->lens.data());
      }
    }
  }
  {
    TermContext context{problem,           built->cameras,          built->points,
                        built->intrinsics, built->extra_intrinsics, input.camera_intrinsics,
                        input.frames,      input.track_ids};
    for (const std::shared_ptr<const SolveTerm>& term : input.terms) {
      built->term_blocks.emplace_back(term->name(), term->add_to(context));
    }
  }
  if (input.nodal) {
    // No translation exists to solve for; the first camera's rotation fixes the world frame.
    for (CameraParams& c : built->cameras) {
      if (problem.HasParameterBlock(c.t)) {
        problem.SetParameterBlockConstant(c.t);
      }
    }
    if (!built->cameras.empty() && problem.HasParameterBlock(built->cameras.front().q)) {
      problem.SetParameterBlockConstant(built->cameras.front().q);
    }
    for (Vec3& x : built->points) {
      if (problem.HasParameterBlock(x.data())) {
        problem.SetManifold(x.data(), new ceres::SphereManifold<3>);
      }
    }
  } else {
    apply_gauge(problem, built->cameras, options.gauge);
  }
  if (has_lens) {
    apply_lens_states(problem, built->lens.data(), input.lens.parameters.states);
  }
  apply_intrinsics_states(problem, built->intrinsics, input.intrinsics);
  for (std::size_t i = 0; i < input.extra_intrinsics.size(); ++i) {
    apply_intrinsics_states(problem, built->extra_intrinsics[i], input.extra_intrinsics[i]);
  }
  return built;
}

}  // namespace detail

Result<SolveOutput> solve(const SolveProblem& given, const SolverOptions& options) {
  // An observation that cannot be evaluated at the start (its point behind the camera, or where the lens model is
  // not defined, as a wide lens far off axis) made Ceres refuse the whole solve. Such observations are left out and
  // counted; the solve goes on with the rest.
  SolveProblem kept;
  int dropped = 0;
  {
    std::vector<char> bad(given.observations.size(), 0);
    for (std::size_t i = 0; i < given.observations.size(); ++i) {
      const ProblemObservation& o = given.observations[i];
      if (o.camera_index < 0 || o.point_index < 0 || static_cast<std::size_t>(o.camera_index) >= given.cameras.size() ||
          static_cast<std::size_t>(o.point_index) >= given.points.size()) {
        continue;  // malformed: left for the checks below to refuse
      }
      const Vec3 xc = given.cameras[static_cast<std::size_t>(o.camera_index)] * given.points[static_cast<std::size_t>(o.point_index)];
      bool ok = xc.allFinite() && xc.z() > 1e-9;
      if (ok && given.lens.model && !given.rolling_shutter.enabled &&
          given.lens.parameters.values.size() == static_cast<std::size_t>(given.lens.model->parameter_count())) {
        const Vec2 u(xc.x() / xc.z(), xc.y() / xc.z());
        Vec2 d;
        ok = given.lens.model->distort(given.lens.parameters.values.data(), u, d) && d.allFinite();
      }
      if (!ok) {
        bad[i] = 1;
        ++dropped;
      }
    }
    if (dropped > 0) {
      kept = given;
      kept.observations.clear();
      for (std::size_t i = 0; i < given.observations.size(); ++i) {
        if (bad[i] == 0) {
          kept.observations.push_back(given.observations[i]);
        }
      }
    }
  }
  const SolveProblem& input = dropped > 0 ? kept : given;
  if (input.cameras.size() < 2) {
    return Error{"bundle adjustment needs at least 2 cameras"};
  }
  if (input.observations.empty()) {
    return Error{"bundle adjustment needs at least one observation"};
  }
  if (input.lens.model) {
    const int n = input.lens.model->parameter_count();
    if (input.lens.parameters.values.size() != static_cast<std::size_t>(n) ||
        input.lens.parameters.states.size() != static_cast<std::size_t>(n)) {
      return Error{"lens block does not match its model's parameter count"};
    }
    if (n > LensReprojectionCost::kMaxLensParameters) {
      return Error{"lens model has too many parameters for the bundle adjuster"};
    }
  }

  auto built = detail::build_ceres_problem(input, options);
  ceres::Problem& problem = *built->problem;

  ceres::Solver::Options so;
  so.max_num_iterations = options.max_iterations;
  so.num_threads = options.num_threads;
  so.function_tolerance = options.function_tolerance;
  so.gradient_tolerance = options.gradient_tolerance;
  so.parameter_tolerance = options.parameter_tolerance;
  so.minimizer_progress_to_stdout = options.verbose;
  so.logging_type = options.verbose ? ceres::PER_MINIMIZER_ITERATION : ceres::SILENT;
  so.linear_solver_type = detail::choose_linear_solver(input, options.linear_solver);
  so.sparse_linear_algebra_library_type = ceres::EIGEN_SPARSE;
  if (options.verbose) {
    std::fprintf(stderr, "linear solver: %s, camera coupling density %.3f, %zu cameras\n",
                 so.linear_solver_type == ceres::DENSE_SCHUR ? "dense Schur" : "sparse Schur",
                 detail::camera_coupling_density(input), input.cameras.size());
  }

  struct CancelCallback : ceres::IterationCallback {
    CancelCallback(const std::atomic<bool>* flag, const std::function<void(int, int)>& progress, int most)
        : flag_(flag), progress_(progress), most_(most) {}
    ceres::CallbackReturnType operator()(const ceres::IterationSummary& summary) override {
      if (progress_) {
        progress_(summary.iteration, most_);
      }
      return flag_ != nullptr && flag_->load() ? ceres::SOLVER_ABORT : ceres::SOLVER_CONTINUE;
    }
    const std::atomic<bool>* flag_;
    const std::function<void(int, int)>& progress_;
    int most_;
  };
  CancelCallback cancel_callback(options.cancel, options.on_iteration, options.max_iterations);
  if (options.cancel != nullptr || options.on_iteration) {
    so.callbacks.push_back(&cancel_callback);
  }

  ceres::Solver::Summary summary;
  ceres::Solve(so, &problem, &summary);
  if (options.cancel != nullptr && options.cancel->load()) {
    return cancelled_error();
  }

  SolveOutput out;
  out.problem = input;
  out.summary.message = summary.message;
  out.summary.iterations = static_cast<int>(summary.iterations.size());
  out.summary.initial_cost = summary.initial_cost;
  out.summary.final_cost = summary.final_cost;
  out.summary.seconds = summary.total_time_in_seconds;
  for (const ceres::IterationSummary& it : summary.iterations) {
    out.summary.trace.push_back(
        IterationRecord{it.iteration, it.cost, it.gradient_norm, it.step_norm});
  }
  out.summary.camera_count = static_cast<int>(built->cameras.size());
  out.summary.point_count = static_cast<int>(built->points.size());
  out.summary.observation_count = static_cast<int>(input.observations.size());
  out.summary.dropped_observations = dropped;
  switch (summary.termination_type) {
    case ceres::CONVERGENCE:
      out.summary.status = SolveStatus::kConverged;
      break;
    case ceres::NO_CONVERGENCE:
    case ceres::USER_SUCCESS:
      out.summary.status = SolveStatus::kNoConvergence;
      break;
    default:
      out.summary.status = SolveStatus::kFailed;
      break;
  }
  if (out.summary.status == SolveStatus::kFailed) {
    return Error{"solver failed: " + summary.message};
  }

  for (std::size_t i = 0; i < built->cameras.size(); ++i) {
    out.problem.cameras[i] = to_pose(built->cameras[i]);
  }
  out.problem.points = built->points;
  out.problem.intrinsics.values = built->intrinsics;
  if (!built->readout.empty()) {
    out.problem.rolling_shutter.readout = built->readout[0];
  }
  for (std::size_t i = 0; i < built->extra_intrinsics.size(); ++i) {
    out.problem.extra_intrinsics[i].values = built->extra_intrinsics[i];
  }
  if (!built->lens.empty()) {
    out.problem.lens.parameters.values = built->lens;
  }

  // Raw (loss-free) pixel residuals at the solution.
  ceres::Problem::EvaluateOptions eval;
  eval.apply_loss_function = false;
  eval.residual_blocks = built->reprojection_blocks;
  std::vector<double> residuals;
  if (!problem.Evaluate(eval, nullptr, &residuals, nullptr, nullptr)) {
    return Error{"could not evaluate residuals at the solution"};
  }
  double sum = 0.0;
  for (const double r : residuals) {
    sum += r * r;
  }
  for (const auto& [name, blocks] : built->term_blocks) {
    TermSummary t;
    t.name = name;
    t.residual_blocks = static_cast<int>(blocks.size());
    if (!blocks.empty()) {
      ceres::Problem::EvaluateOptions term_eval;
      term_eval.apply_loss_function = false;
      term_eval.residual_blocks = blocks;
      std::vector<double> r;
      if (problem.Evaluate(term_eval, nullptr, &r, nullptr, nullptr)) {
        double ss = 0.0;
        for (const double v : r) {
          ss += v * v;
        }
        t.cost = 0.5 * ss;
        t.rms = r.empty() ? 0.0 : std::sqrt(ss / static_cast<double>(r.size()));
      }
    }
    out.summary.terms.push_back(t);
  }
  out.summary.rms_px =
      residuals.empty() ? 0.0 : std::sqrt(sum / static_cast<double>(residuals.size()));
  out.summary.residuals_px = std::move(residuals);
  return out;
}

Result<SolveProblem> undistort_observations(const SolveProblem& problem) {
  if (problem.intrinsics.values.size() != 4) {
    return Error{"undistort_observations needs pinhole intrinsics [fx, fy, cx, cy]"};
  }
  const std::vector<double>& iv = problem.intrinsics.values;
  const Intrinsics k{iv[0], iv[1], iv[2], iv[3]};
  SolveProblem out = problem;
  const LensModel* model = problem.lens.model.get();
  if (model != nullptr && model->parameter_count() > 0) {
    out.observations.clear();
    for (const ProblemObservation& o : problem.observations) {
      Vec2 restored;
      if (!model->undistort(problem.lens.parameters.values.data(), pixel_to_normalized(k, o.uv),
                            restored)) {
        continue;
      }
      ProblemObservation r = o;
      r.uv = normalized_to_pixel(k, restored);
      out.observations.push_back(r);
    }
    if (out.observations.empty()) {
      return Error{"no observation lies inside the lens validity domain"};
    }
  }
  out.lens = LensBlock{};
  return out;
}

Project apply_solution(const Project& base, const SolveOutput& output) {
  Project p = base;
  const SolveProblem& sp = output.problem;
  p.poses.clear();
  for (std::size_t i = 0; i < sp.frames.size(); ++i) {
    p.poses.push_back(FramePose{sp.frames[i], sp.cameras[i]});
  }
  p.points.clear();
  for (std::size_t i = 0; i < sp.track_ids.size(); ++i) {
    p.points.push_back(PointEntry{sp.track_ids[i], sp.points[i]});
  }
  const std::vector<double>& k = sp.intrinsics.values;
  p.camera.fx = k[0];
  p.camera.fy = k[1];
  p.camera.cx = k[2];
  p.camera.cy = k[3];
  p.camera.source = base.camera.source == ParamSource::kKnown ? ParamSource::kKnown : ParamSource::kSolved;
  // A lens fitted in the solve is carried with the project; a given (known) one is left as it was.
  if (sp.lens.model && sp.lens.model->id() != "identity" &&
      !(p.lens && p.lens->source == ParamSource::kKnown)) {
    p.lens = ProjectLens{std::string(sp.lens.model->id()), sp.lens.model->version(),
                         sp.lens.parameters.values, ParamSource::kEstimated};
  }
  return p;
}

}  // namespace librecam
