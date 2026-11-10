#pragma once

#include <ceres/cost_function.h>

#include <Eigen/Core>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>

#include "librecam/provenance.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// Soft Gaussian belief about a block of N parameters.
///
/// The belief is `value` with `covariance` (symmetric positive definite, N x N). `confidence` is a
/// positive weight on the whole source: its information (inverse covariance) is multiplied by it,
/// so 0.5 makes the belief as weak as one with twice the variance. `provenance` records where the
/// numbers came from; a guess stays kEstimated.
struct Prior {
  Eigen::VectorXd value;
  Eigen::MatrixXd covariance;
  Provenance provenance = Provenance::kEstimated;
  double confidence = 1.0;
};

/// Priors keyed by the name of the parameter block they describe (e.g. "focal_length_px", "lens").
using PriorMap = std::map<std::string, Prior>;

/// Checks that value and covariance agree in size, are finite, that the covariance is symmetric
/// positive definite and the confidence is finite and > 0.
[[nodiscard]] Status validate_prior(const Prior& prior);

/// Combines two beliefs about the same N parameters in information form.
///
///   L_i = confidence_i * covariance_i^-1            (information of each source)
///   L   = L_1 + L_2,  covariance = L^-1
///   value = covariance * (L_1 * value_1 + L_2 * value_2)
///
/// The result is symmetric in its arguments. The confidences are already inside the fused
/// covariance, so the result carries confidence 1 and combining again does not count them twice.
/// The provenance is that of the source with the larger information (trace of L_i); a tie keeps the
/// first. Fails if either prior is invalid or their sizes differ.
[[nodiscard]] Result<Prior> combine_priors(const Prior& first, const Prior& second);

/// Soft Gaussian residual block over one parameter block of N values. With L L^T = confidence *
/// covariance^-1 the residual is L^T (x - value), so its squared norm is
/// (x - value)^T (confidence * covariance^-1) (x - value) and the Jacobian is L^T. Add it with
/// `problem.AddResidualBlock(cost.release(), nullptr, x)`.
[[nodiscard]] Result<std::unique_ptr<ceres::CostFunction>> make_prior_cost(const Prior& prior);

/// JSON object {value:[N], covariance:[[N x N]], provenance, confidence}.
[[nodiscard]] nlohmann::json prior_to_json(const Prior& prior);
/// Parses and validates the JSON form; `provenance` is required, `confidence` defaults to 1.
[[nodiscard]] Result<Prior> prior_from_json(const nlohmann::json& json);

/// JSON object of named priors; the inverse of `priors_from_json`.
[[nodiscard]] nlohmann::json priors_to_json(const PriorMap& priors);
[[nodiscard]] Result<PriorMap> priors_from_json(const nlohmann::json& json);

}  // namespace librecam
