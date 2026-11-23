#include <limits>
#include "librecam/covariance.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Sparse>
#include <cmath>
#include <algorithm>
#include <optional>
#include <thread>
#include <utility>
#include <vector>

#include "solver_internal.hpp"

namespace librecam {

namespace detail {

Result<CovarianceResult> compute_covariance_ceres(const SolveOutput& solved, const SolverOptions& options,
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
    // A point with no observation left (all of them could not be evaluated) is not in the problem.
    if (problem.HasParameterBlock(x.data())) {
      blocks.emplace_back(x.data(), x.data());
    }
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
    if (!problem.HasParameterBlock(x.data())) {
      // Nothing measured it: its uncertainty is not known, and is said so.
      out.points.push_back(Eigen::Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN()));
      continue;
    }
    if (!covariance->GetCovarianceBlock(x.data(), x.data(), block.data())) {
      return Error{"point covariance block is unavailable"};
    }
    out.points.push_back(scale * Eigen::Matrix3d(block));
  }
  return out;
}

}  // namespace detail

namespace {

double noise_sigma_of(const SolveOutput& solved, double given, std::size_t free_params, std::size_t free_lens) {
  if (given > 0.0) {
    return given;
  }
  const SolveProblem& sp = solved.problem;
  const double residual_count = 2.0 * static_cast<double>(sp.observations.size());
  const int param_count = 6 * (static_cast<int>(sp.cameras.size()) - 1) - 1 +
                          3 * static_cast<int>(sp.points.size()) + static_cast<int>(free_params) +
                          static_cast<int>(free_lens);
  const double dof = residual_count - param_count;
  return dof <= 0.0 ? -1.0 : std::sqrt(2.0 * solved.summary.final_cost / dof);
}

// Covariance by Schur marginalisation of the points. The normal matrix H = J^T J has a 3 x 3
// block-diagonal point part, so the cameras, intrinsics and lens are eliminated against it: S = Hcc -
// Hcp Hpp^-1 Hpc is sparse (banded for a real shot) and a sparse Cholesky of S gives the intrinsics
// and lens blocks by a few solves and each point's block by three. The dense SVD of the whole Jacobian
// that Ceres uses is cubic in the number of cameras and points. Returns nullopt, and the caller falls
// back to Ceres, when the structure is not the one assumed (a term couples points to each other) or S
// is not safely positive definite (a gauge left free, an unobservable direction).
std::optional<CovarianceResult> marginal_covariance(const SolveOutput& solved, const SolverOptions& options,
                                                    double noise_sigma_px) {
  const SolveProblem& sp = solved.problem;
  auto built = detail::build_ceres_problem(sp, options);
  ceres::Problem& problem = *built->problem;

  std::vector<double*> order;
  std::size_t m = 0;  // tangent size of everything but the points
  const auto add = [&](double* block) {
    if (problem.HasParameterBlock(block) && !problem.IsParameterBlockConstant(block)) {
      order.push_back(block);
      m += static_cast<std::size_t>(problem.ParameterBlockTangentSize(block));
    }
  };
  for (CameraParams& c : built->cameras) {
    add(c.q);
    add(c.t);
  }
  for (std::vector<double>& extra : built->extra_intrinsics) {
    add(extra.data());
  }
  if (!built->readout.empty()) {
    add(built->readout.data());
  }
  // Remember where the intrinsics and the lens start in the column order.
  const auto offset_of = [&](double* block) -> std::optional<std::size_t> {
    std::size_t at = 0;
    for (double* b : order) {
      if (b == block) {
        return at;
      }
      at += static_cast<std::size_t>(problem.ParameterBlockTangentSize(b));
    }
    return std::nullopt;
  };
  add(built->intrinsics.data());
  if (!built->lens.empty()) {
    add(built->lens.data());
  }
  const auto intrinsics_at = offset_of(built->intrinsics.data());
  const auto lens_at = built->lens.empty() ? std::nullopt : offset_of(built->lens.data());
  std::size_t n_points = 0;
  for (Vec3& x : built->points) {
    if (problem.HasParameterBlock(x.data()) && !problem.IsParameterBlockConstant(x.data())) {
      order.push_back(x.data());
      ++n_points;
    } else {
      return std::nullopt;  // a held point: leave it to the general path
    }
  }
  if (m == 0 || n_points == 0) {
    return std::nullopt;
  }

  ceres::Problem::EvaluateOptions eval;
  eval.parameter_blocks = order;
  eval.apply_loss_function = true;
  eval.num_threads = 1;
  ceres::CRSMatrix crs;
  double cost = 0.0;
  if (!problem.Evaluate(eval, &cost, nullptr, nullptr, &crs)) {
    return std::nullopt;
  }
  const auto rows = static_cast<Eigen::Index>(crs.num_rows);
  const auto cols = static_cast<Eigen::Index>(crs.num_cols);
  const auto mi = static_cast<Eigen::Index>(m);
  if (cols != mi + 3 * static_cast<Eigen::Index>(n_points)) {
    return std::nullopt;
  }
  std::vector<Eigen::Triplet<double>> triplets;
  triplets.reserve(crs.values.size());
  for (Eigen::Index r = 0; r < rows; ++r) {
    for (int k = crs.rows[static_cast<std::size_t>(r)]; k < crs.rows[static_cast<std::size_t>(r) + 1]; ++k) {
      triplets.emplace_back(r, crs.cols[static_cast<std::size_t>(k)], crs.values[static_cast<std::size_t>(k)]);
    }
  }
  Eigen::SparseMatrix<double> j(rows, cols);
  j.setFromTriplets(triplets.begin(), triplets.end());
  const Eigen::SparseMatrix<double> h = (j.transpose() * j).pruned(0.0);

  const Eigen::SparseMatrix<double> hcc = h.topLeftCorner(mi, mi);
  const Eigen::SparseMatrix<double> hcp = h.topRightCorner(mi, 3 * static_cast<Eigen::Index>(n_points));
  const Eigen::SparseMatrix<double> hpp = h.bottomRightCorner(3 * static_cast<Eigen::Index>(n_points),
                                                              3 * static_cast<Eigen::Index>(n_points));
  // The point part must be 3 x 3 block diagonal.
  std::vector<Eigen::Matrix3d> hpp_inv(n_points);
  std::vector<Eigen::Matrix3d> hpp_block(n_points, Eigen::Matrix3d::Zero());
  for (int c = 0; c < hpp.outerSize(); ++c) {
    for (Eigen::SparseMatrix<double>::InnerIterator it(hpp, c); it; ++it) {
      if (it.row() / 3 != it.col() / 3) {
        return std::nullopt;
      }
      hpp_block[static_cast<std::size_t>(it.row() / 3)](it.row() % 3, it.col() % 3) = it.value();
    }
  }
  std::vector<Eigen::Triplet<double>> inv_triplets;
  for (std::size_t i = 0; i < n_points; ++i) {
    const Eigen::LDLT<Eigen::Matrix3d> ldlt(hpp_block[i]);
    if (ldlt.info() != Eigen::Success || !(ldlt.vectorD().minCoeff() > 1e-12 * ldlt.vectorD().maxCoeff())) {
      return std::nullopt;  // a point seen too weakly to have a covariance
    }
    hpp_inv[i] = ldlt.solve(Eigen::Matrix3d::Identity());
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        inv_triplets.emplace_back(static_cast<Eigen::Index>(3 * i) + r, static_cast<Eigen::Index>(3 * i) + c,
                                  hpp_inv[i](r, c));
      }
    }
  }
  Eigen::SparseMatrix<double> hpp_inverse(3 * static_cast<Eigen::Index>(n_points), 3 * static_cast<Eigen::Index>(n_points));
  hpp_inverse.setFromTriplets(inv_triplets.begin(), inv_triplets.end());

  const Eigen::SparseMatrix<double> w = hcp * hpp_inverse;          // m x 3P
  const Eigen::SparseMatrix<double> schur = (hcc - w * hcp.transpose()).pruned(0.0);
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> factor(schur);
  if (factor.info() != Eigen::Success) {
    return std::nullopt;
  }
  const Eigen::VectorXd d = factor.vectorD();
  if (!(d.minCoeff() > 1e-14 * d.maxCoeff())) {
    return std::nullopt;  // near-singular: the general path pseudo-inverts
  }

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
  if ((!free_params.empty() && !intrinsics_at) || (!free_lens.empty() && !lens_at)) {
    return std::nullopt;
  }

  const double sigma = noise_sigma_of(solved, noise_sigma_px, free_params.size(), free_lens.size());
  if (!(sigma > 0.0)) {
    return std::nullopt;
  }
  const double scale = sigma * sigma;
  CovarianceResult out;
  out.noise_sigma_px = sigma;
  out.lens = Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(built->lens.size()),
                                   static_cast<Eigen::Index>(built->lens.size()));

  const auto block_of = [&](std::size_t at, std::size_t n) {
    Eigen::MatrixXd rhs = Eigen::MatrixXd::Zero(mi, static_cast<Eigen::Index>(n));
    for (std::size_t k = 0; k < n; ++k) {
      rhs(static_cast<Eigen::Index>(at + k), static_cast<Eigen::Index>(k)) = 1.0;
    }
    const Eigen::MatrixXd x = factor.solve(rhs);
    return Eigen::MatrixXd(x.middleRows(static_cast<Eigen::Index>(at), static_cast<Eigen::Index>(n)));
  };
  if (!free_params.empty()) {
    const Eigen::MatrixXd c = block_of(*intrinsics_at, free_params.size());
    for (std::size_t r = 0; r < free_params.size(); ++r) {
      for (std::size_t k = 0; k < free_params.size(); ++k) {
        out.intrinsics(free_params[r], free_params[k]) = scale * c(static_cast<Eigen::Index>(r), static_cast<Eigen::Index>(k));
      }
    }
  }
  if (!free_lens.empty()) {
    const Eigen::MatrixXd c = block_of(*lens_at, free_lens.size());
    for (std::size_t r = 0; r < free_lens.size(); ++r) {
      for (std::size_t k = 0; k < free_lens.size(); ++k) {
        out.lens(free_lens[r], free_lens[k]) = scale * c(static_cast<Eigen::Index>(r), static_cast<Eigen::Index>(k));
      }
    }
  }
  // Points: Sigma_i = Hpp_i^-1 + B_i S^-1 B_i^T with B_i = Hpp_i^-1 Hpc_i (three rows over the cameras).
  const Eigen::SparseMatrix<double> b_all = (hpp_inverse * hcp.transpose()).pruned(0.0);  // 3P x m
  const Eigen::SparseMatrix<double> b_t = b_all.transpose();                              // m x 3P, column-major
  out.points.assign(n_points, Eigen::Matrix3d::Zero());
  // Each point is independent, so the solves run on as many threads as the caller allowed; the
  // result does not depend on how they are split.
  const auto one_point = [&](std::size_t i) {
    Eigen::MatrixXd rhs = Eigen::MatrixXd::Zero(mi, 3);
    for (int k = 0; k < 3; ++k) {
      rhs.col(k) = b_t.col(static_cast<Eigen::Index>(3 * i) + k);
    }
    const Eigen::MatrixXd y = factor.solve(rhs);
    out.points[i] = scale * (hpp_inv[i] + Eigen::Matrix3d(rhs.transpose() * y));
  };
  const std::size_t threads = std::max<std::size_t>(1, std::min<std::size_t>(static_cast<std::size_t>(std::max(options.num_threads, 1)), n_points));
  if (threads == 1) {
    for (std::size_t i = 0; i < n_points; ++i) {
      one_point(i);
    }
  } else {
    std::vector<std::thread> pool;
    for (std::size_t t = 0; t < threads; ++t) {
      pool.emplace_back([&, t] {
        for (std::size_t i = t; i < n_points; i += threads) {
          one_point(i);
        }
      });
    }
    for (std::thread& th : pool) {
      th.join();
    }
  }
  return out;
}

}  // namespace

namespace detail {
std::optional<CovarianceResult> try_marginal_covariance(const SolveOutput& solved, const SolverOptions& options,
                                                        double noise_sigma_px) {
  return marginal_covariance(solved, options, noise_sigma_px);
}
}  // namespace detail

Result<CovarianceResult> compute_covariance(const SolveOutput& solved, const SolverOptions& options,
                                            double noise_sigma_px) {
  if (auto fast = marginal_covariance(solved, options, noise_sigma_px)) {
    return *fast;
  }
  return detail::compute_covariance_ceres(solved, options, noise_sigma_px);
}

}  // namespace librecam
