// validate_prior lives apart from prior.cpp so librecam_lens_min (no Ceres) can use it: the smooth-warp
// lens fit validates its prior. prior.cpp, which builds the Ceres cost, stays in librecam_core.
#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <string>

#include "librecam/prior.hpp"

namespace librecam {

Status validate_prior(const Prior& prior) {
  using Matrix = Eigen::MatrixXd;
  const Eigen::Index n = prior.value.size();
  if (n == 0) {
    return Error{"prior needs at least one value"};
  }
  if (prior.covariance.rows() != n || prior.covariance.cols() != n) {
    return Error{"prior covariance must be " + std::to_string(n) + " x " + std::to_string(n) +
                 " to match its value"};
  }
  if (!prior.value.allFinite() || !prior.covariance.allFinite()) {
    return Error{"prior value and covariance must be finite"};
  }
  if (!std::isfinite(prior.confidence) || prior.confidence <= 0.0) {
    return Error{"prior confidence must be a finite number > 0"};
  }
  const double scale = std::max(1.0, prior.covariance.cwiseAbs().maxCoeff());
  if ((prior.covariance - prior.covariance.transpose()).cwiseAbs().maxCoeff() > 1e-9 * scale) {
    return Error{"prior covariance must be symmetric"};
  }
  const Eigen::LLT<Matrix> llt(0.5 * (prior.covariance + prior.covariance.transpose()));
  if (llt.info() != Eigen::Success) {
    return Error{"prior covariance must be positive definite"};
  }
  return ok_status();
}

}  // namespace librecam
