#include "librecam/prior.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <utility>

namespace librecam {

namespace {

using Matrix = Eigen::MatrixXd;
using Vector = Eigen::VectorXd;

Error fail(const std::string& message) {
  return Error{message};
}

// Information of one source: confidence times the inverse covariance, symmetrised.
Matrix information_of(const Prior& prior) {
  const Eigen::Index n = prior.covariance.rows();
  const Matrix inverse = Eigen::LLT<Matrix>(prior.covariance).solve(Matrix::Identity(n, n));
  return prior.confidence * 0.5 * (inverse + inverse.transpose());
}

// Residual block L^T (x - value) for L L^T = information.
class GaussianPriorCost final : public ceres::CostFunction {
 public:
  GaussianPriorCost(Vector value, Matrix factor_transposed)
      : value_(std::move(value)), factor_t_(std::move(factor_transposed)) {
    set_num_residuals(static_cast<int>(value_.size()));
    mutable_parameter_block_sizes()->push_back(static_cast<int>(value_.size()));
  }

  bool Evaluate(double const* const* parameters, double* residuals,
                double** jacobians) const override {
    const Eigen::Map<const Vector> x(parameters[0], value_.size());
    Eigen::Map<Vector>(residuals, value_.size()) = factor_t_ * (x - value_);
    if (jacobians != nullptr && jacobians[0] != nullptr) {
      Eigen::Map<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>> jac(
          jacobians[0], value_.size(), value_.size());
      jac = factor_t_;
    }
    return true;
  }

 private:
  Vector value_;
  Matrix factor_t_;
};

}  // namespace

Status validate_prior(const Prior& prior) {
  const Eigen::Index n = prior.value.size();
  if (n == 0) {
    return fail("prior needs at least one value");
  }
  if (prior.covariance.rows() != n || prior.covariance.cols() != n) {
    return fail("prior covariance must be " + std::to_string(n) + " x " + std::to_string(n) +
                " to match its value");
  }
  if (!prior.value.allFinite() || !prior.covariance.allFinite()) {
    return fail("prior value and covariance must be finite");
  }
  if (!std::isfinite(prior.confidence) || prior.confidence <= 0.0) {
    return fail("prior confidence must be a finite number > 0");
  }
  const double scale = std::max(1.0, prior.covariance.cwiseAbs().maxCoeff());
  if ((prior.covariance - prior.covariance.transpose()).cwiseAbs().maxCoeff() > 1e-9 * scale) {
    return fail("prior covariance must be symmetric");
  }
  const Eigen::LLT<Matrix> llt(0.5 * (prior.covariance + prior.covariance.transpose()));
  if (llt.info() != Eigen::Success) {
    return fail("prior covariance must be positive definite");
  }
  return ok_status();
}

Result<Prior> combine_priors(const Prior& first, const Prior& second) {
  if (const Status status = validate_prior(first); !status.ok()) {
    return fail("first prior: " + status.error().message);
  }
  if (const Status status = validate_prior(second); !status.ok()) {
    return fail("second prior: " + status.error().message);
  }
  if (first.value.size() != second.value.size()) {
    return fail("cannot combine priors of different size (" + std::to_string(first.value.size()) +
                " and " + std::to_string(second.value.size()) + ")");
  }

  const Matrix info_first = information_of(first);
  const Matrix info_second = information_of(second);
  const Matrix total = info_first + info_second;
  const Eigen::Index n = total.rows();
  const Eigen::LLT<Matrix> llt(total);
  if (llt.info() != Eigen::Success) {
    return fail("combined prior information is not positive definite");
  }
  const Matrix covariance = llt.solve(Matrix::Identity(n, n));

  Prior fused;
  fused.covariance = 0.5 * (covariance + covariance.transpose());
  fused.value = fused.covariance * (info_first * first.value + info_second * second.value);
  fused.provenance =
      info_first.trace() >= info_second.trace() ? first.provenance : second.provenance;
  fused.confidence = 1.0;
  return fused;
}

Result<std::unique_ptr<ceres::CostFunction>> make_prior_cost(const Prior& prior) {
  if (const Status status = validate_prior(prior); !status.ok()) {
    return fail(status.error().message);
  }
  const Eigen::LLT<Matrix> llt(information_of(prior));
  if (llt.info() != Eigen::Success) {
    return fail("prior information is not positive definite");
  }
  return std::unique_ptr<ceres::CostFunction>(
      std::make_unique<GaussianPriorCost>(prior.value, Matrix(llt.matrixU())));
}

nlohmann::json prior_to_json(const Prior& prior) {
  nlohmann::json covariance = nlohmann::json::array();
  for (Eigen::Index r = 0; r < prior.covariance.rows(); ++r) {
    nlohmann::json row = nlohmann::json::array();
    for (Eigen::Index c = 0; c < prior.covariance.cols(); ++c) {
      row.push_back(prior.covariance(r, c));
    }
    covariance.push_back(std::move(row));
  }
  nlohmann::json value = nlohmann::json::array();
  for (Eigen::Index i = 0; i < prior.value.size(); ++i) {
    value.push_back(prior.value(i));
  }
  return {{"value", std::move(value)},
          {"covariance", std::move(covariance)},
          {"provenance", to_string(prior.provenance)},
          {"confidence", prior.confidence}};
}

Result<Prior> prior_from_json(const nlohmann::json& json) {
  if (!json.is_object()) {
    return fail("prior must be a JSON object");
  }
  if (!json.contains("value") || !json["value"].is_array() || json["value"].empty()) {
    return fail("prior needs a non-empty value array");
  }
  Prior prior;
  prior.value.resize(static_cast<Eigen::Index>(json["value"].size()));
  Eigen::Index i = 0;
  for (const nlohmann::json& item : json["value"]) {
    if (!item.is_number()) {
      return fail("prior value entries must be numbers");
    }
    prior.value(i++) = item.get<double>();
  }

  if (!json.contains("covariance") || !json["covariance"].is_array()) {
    return fail("prior needs a covariance matrix (array of rows)");
  }
  const Eigen::Index n = prior.value.size();
  if (std::cmp_not_equal(json["covariance"].size(), n)) {
    return fail("prior covariance must have one row per value");
  }
  prior.covariance.resize(n, n);
  Eigen::Index r = 0;
  for (const nlohmann::json& row : json["covariance"]) {
    if (!row.is_array() || std::cmp_not_equal(row.size(), n)) {
      return fail("prior covariance rows must each have one entry per value");
    }
    Eigen::Index c = 0;
    for (const nlohmann::json& cell : row) {
      if (!cell.is_number()) {
        return fail("prior covariance entries must be numbers");
      }
      prior.covariance(r, c++) = cell.get<double>();
    }
    ++r;
  }

  if (!json.contains("provenance") || !json["provenance"].is_string()) {
    return fail("prior needs a provenance string");
  }
  const Result<Provenance> provenance = parse_provenance(json["provenance"].get<std::string>());
  if (!provenance.ok()) {
    return fail(provenance.error().message);
  }
  prior.provenance = provenance.value();

  if (json.contains("confidence")) {
    if (!json["confidence"].is_number()) {
      return fail("prior confidence must be a number");
    }
    prior.confidence = json["confidence"].get<double>();
  }
  if (const Status status = validate_prior(prior); !status.ok()) {
    return fail(status.error().message);
  }
  return prior;
}

nlohmann::json priors_to_json(const PriorMap& priors) {
  nlohmann::json out = nlohmann::json::object();
  for (const auto& [name, prior] : priors) {
    out[name] = prior_to_json(prior);
  }
  return out;
}

Result<PriorMap> priors_from_json(const nlohmann::json& json) {
  if (!json.is_object()) {
    return fail("priors must be a JSON object of named priors");
  }
  PriorMap out;
  for (auto it = json.begin(); it != json.end(); ++it) {
    Result<Prior> parsed = prior_from_json(it.value());
    if (!parsed.ok()) {
      return fail("prior \"" + it.key() + "\": " + parsed.error().message);
    }
    out.emplace(it.key(), std::move(parsed.value()));
  }
  return out;
}

}  // namespace librecam
