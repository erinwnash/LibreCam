#include "librecam/solver.hpp"

#include <algorithm>
#include <cmath>
#include <memory>

#include "librecam/lens_block.hpp"
#include "librecam/param_state.hpp"
#include "librecam/residuals.hpp"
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

namespace detail {

namespace {

// Hold individual intrinsics fixed: whole block constant, or a subset manifold.
void apply_intrinsics_states(ceres::Problem& problem, std::vector<double>& intrinsics,
                             const ParamBlock& block) {
  std::vector<int> fixed;
  for (std::size_t i = 0; i < block.states.size(); ++i) {
    if (block.states[i].state == ParamState::kFixed) {
      fixed.push_back(static_cast<int>(i));
    }
  }
  if (fixed.empty()) {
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
  // Fraction of camera pairs coupled through a shared point (sampled exactly, cheap enough).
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
  const double density =
      static_cast<double>(coupled_pairs) / (0.5 * static_cast<double>(cameras) * (cameras - 1.0));
  return density > 0.25 ? ceres::DENSE_SCHUR : ceres::SPARSE_SCHUR;
}

std::unique_ptr<BuiltProblem> build_ceres_problem(const SolveProblem& input,
                                                  const SolverOptions& options) {
  auto built = std::make_unique<BuiltProblem>();
  built->cameras.reserve(input.cameras.size());
  for (const Sophus::SE3d& c : input.cameras) {
    built->cameras.push_back(to_params(c));
  }
  const std::shared_ptr<const LensModel> lm = input.lens.model ? input.lens.model : nullptr;
  const int nLens =
      lm ? lm->parameter_count() : static_cast<int>(input.lens.parameters.values.size());

  built->points = input.points;
  built->intrinsics = input.intrinsics.values;

  ceres::Problem::Options problem_options;
  problem_options.loss_function_ownership = ceres::TAKE_OWNERSHIP;
  built->problem = std::make_unique<ceres::Problem>(problem_options);
  ceres::Problem& problem = *built->problem;

  // Distortion parameters belong to every reprojection of the shot.
  if (nLens > 0) {
    const std::vector<double>& lv = input.lens.parameters.values;
    built->lens.assign(lv.begin(), lv.end());
    problem.AddParameterBlock(built->lens.data(), nLens);
  }

  for (CameraParams& c : built->cameras) {
    problem.AddParameterBlock(c.q, 4, new ceres::EigenQuaternionManifold);
    problem.AddParameterBlock(c.t, 3);
  }
  built->reprojection_blocks.reserve(input.observations.size());
  for (const ProblemObservation& o : input.observations) {
    CameraParams& c = built->cameras[static_cast<std::size_t>(o.camera_index)];
    Vec3& x = built->points[static_cast<std::size_t>(o.point_index)];
    ceres::CostFunction* cost = nullptr;
    if (nLens == 0 || !lm) {
      cost = ReprojectionCost::create(o.uv, o.weight);
    } else {
      cost = LensReprojectionCost<nLens>::create(o.uv, o.weight, lm);
    }
    if (!cost) {
      continue;
    }
    built->reprojection_blocks.push_back(problem.AddResidualBlock(
        cost, make_loss(options.loss), c.q, c.t, x.data(), built->intrinsics.data(),
        nLens > 0 ? built->lens.data() : nullptr));
  }

  // Gaussian priors on intrinsics ("fine adjust"): extra residuals, weighted by 1/sigma.
  for (std::size_t i = 0; i < input.intrinsics.states.size(); ++i) {
    const ParamBlockState& st = input.intrinsics.states[i];
    if (st.state == ParamState::kPrior && st.prior_sigma > 0.0) {
      problem.AddResidualBlock(
          PriorCost::create<4>(static_cast<int>(i), st.prior_value, st.prior_sigma), nullptr,
          built->intrinsics.data());
    }
  }
  apply_gauge(problem, built->cameras, options.gauge);
  if (!built->intrinsics.empty()) {
    apply_lens_states(problem, built->intrinsics.data(), input.intrinsics.states);
  }
  if (nLens > 0) {
    apply_lens_states(problem, built->lens.data(), input.lens.parameters.states);
  }
  return built;
}

}  // namespace detail

Result<SolveOutput> solve(const SolveProblem& input, const SolverOptions& options) {
  if (input.cameras.size() < 2) {
    return Error{"bundle adjustment needs at least 2 cameras"};
  }
  if (input.observations.empty()) {
    return Error{"bundle adjustment needs at least one observation"};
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

  ceres::Solver::Summary summary;
  ceres::Solve(so, &problem, &summary);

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
  if (!built->lens.empty()) {
    out.problem.lens.parameters.values = built->lens;
    out.problem.lens.model = input.lens.model ? input.lens.model : nullptr;
  } else {
    out.problem.lens = LensBlock{};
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
  out.summary.rms_px =
      residuals.empty() ? 0.0 : std::sqrt(sum / static_cast<double>(residuals.size()));
  out.summary.residuals_px = std::move(residuals);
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
  p.camera.source = ParamSource::kSolved;
  return p;
}

/// Undistort every observation of `src` using its attached lens family and return the equivalent
/// shot that solves the pinhole reprojection residuals on the delivered undistorted plate.
SolveProblem undistortTracks(const SolveProblem& src) {
  SolveProblem out = src;
  const std::vector<double>& iv = src.intrinsics.values;
  const Intrinsics camera{.fx = iv[0], .fy = iv[1], .cx = iv[2], .cy = iv[3]};
  for (ProblemObservation& o : out.observations) {
    Vec2 norm = pixel_to_normalized(camera, Vec2{o.uv.x(), o.uv.y()});
    Vec2 restored{};
    const double* lp =
        src.lens.parameters.values.empty() ? nullptr : src.lens.parameters.values.data();
    if (src.lens.model && !src.lens.model->undistort(lp, norm, restored)) {
      continue;
    }
    o.uv = normalized_to_pixel(camera, restored);
  }
  out.lens = LensBlock{};
  return out;
}

}  // namespace librecam
