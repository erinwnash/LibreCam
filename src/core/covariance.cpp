#include "librecam/covariance.hpp"

#include <cmath>
#include <utility>

#include "solver_internal.hpp"

namespace librecam {

Result<CovarianceResult> compute_covariance(const SolveOutput& solved, const SolverOptions& options,
                                            double noise_sigma_px) {
  const SolveProblem& sp = solved.problem;
  auto built = detail::build_ceres_problem(sp, options);
  ceres::Problem& problem = *built->problem;

  // Free intrinsic parameters (fixed ones sit in a subset manifold and have no covariance).
  std::vector<int> free_params;
  for (std::size_t i = 0; i < sp.intrinsics.states.size(); ++i) {
    if (sp.intrinsics.states[i].state != ParamState::kFixed) {
      free_params.push_back(static_cast<int>(i));
    }
  }

  std::vector<int> free_lens;
  for (std::size_t i = 0; i < built->lens.size(); ++i) {
    if (sp.lens.parameters.states[i].state != ParamState::kFixed) {
      free_lens.push_back(static_cast<int>(i));
    }
  }

  std::vector<std::pair<const double*, const double*>> blocks;
  const bool lens_free = !free_lens.empty();
  if (lens_free) {
    blocks.emplace_back(built->lens.data(), built->lens.data());
  }
  const bool intrinsics_free = !free_params.empty();
  if (intrinsics_free) {
    blocks.emplace_back(built->intrinsics.data(), built->intrinsics.data());
  }
  for (Vec3& x : built->points) {
    blocks.emplace_back(x.data(), x.data());
  }

  ceres::Covariance::Options cov_options;
  cov_options.algorithm_type = ceres::DENSE_SVD;
  cov_options.null_space_rank = 0;  // fail on rank deficiency, then retry with a pseudo-inverse
  auto covariance = std::make_unique<ceres::Covariance>(cov_options);
  bool rank_deficient = false;
  if (!covariance->Compute(blocks, &problem)) {
    cov_options.null_space_rank = -1;  // drop near-null directions automatically
    covariance = std::make_unique<ceres::Covariance>(cov_options);
    if (!covariance->Compute(blocks, &problem)) {
      return Error{"covariance could not be computed (problem is too poorly conditioned)"};
    }
    rank_deficient = true;
  }

  CovarianceResult out;
  out.rank_deficient = rank_deficient;

  // Noise scale: given, or estimated from the residuals.
  double sigma = noise_sigma_px;
  if (!(sigma > 0.0)) {
    const double residual_count = 2.0 * static_cast<double>(sp.observations.size());
    int param_count = 6 * (static_cast<int>(sp.cameras.size()) - 1) - 1 +
                      3 * static_cast<int>(sp.points.size()) +
                      static_cast<int>(free_params.size()) + static_cast<int>(free_lens.size());
    const double dof = residual_count - param_count;
    if (dof <= 0.0) {
      return Error{"too few observations to estimate the noise level"};
    }
    sigma = std::sqrt(2.0 * solved.summary.final_cost / dof);
  }
  out.noise_sigma_px = sigma;
  const double scale = sigma * sigma;

  if (intrinsics_free) {
    const int n = static_cast<int>(free_params.size());
    Eigen::MatrixXd tangent(n, n);
    if (!covariance->GetCovarianceBlockInTangentSpace(built->intrinsics.data(),
                                                      built->intrinsics.data(), tangent.data())) {
      return Error{"intrinsics covariance block is unavailable"};
    }
    for (int r = 0; r < n; ++r) {
      for (int c = 0; c < n; ++c) {
        out.intrinsics(free_params[static_cast<std::size_t>(r)],
                       free_params[static_cast<std::size_t>(c)]) = scale * tangent(r, c);
      }
    }
  }
  out.lens = Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(built->lens.size()),
                                   static_cast<Eigen::Index>(built->lens.size()));
  if (lens_free) {
    const int n = static_cast<int>(free_lens.size());
    Eigen::MatrixXd tangent(n, n);
    if (!covariance->GetCovarianceBlockInTangentSpace(built->lens.data(), built->lens.data(),
                                                      tangent.data())) {
      return Error{"lens covariance block is unavailable"};
    }
    for (int r = 0; r < n; ++r) {
      for (int c = 0; c < n; ++c) {
        out.lens(free_lens[static_cast<std::size_t>(r)], free_lens[static_cast<std::size_t>(c)]) =
            scale * tangent(r, c);
      }
    }
  }
  out.points.reserve(built->points.size());
  for (Vec3& x : built->points) {
    Eigen::Matrix<double, 3, 3, Eigen::RowMajor> block;
    if (!covariance->GetCovarianceBlock(x.data(), x.data(), block.data())) {
      return Error{"point covariance block is unavailable"};
    }
    out.points.push_back(scale * Eigen::Matrix3d(block));
  }
  return out;
}

}  // namespace librecam
