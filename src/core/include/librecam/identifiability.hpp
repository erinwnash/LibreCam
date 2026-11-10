#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "librecam/covariance.hpp"
#include "librecam/result.hpp"
#include "librecam/solver.hpp"

namespace librecam {

/// Severity level for identifiability warnings.
enum class Severity : std::uint8_t {
  kInfo,
  kWarning,
  kCritical,
};

[[nodiscard]] const char* to_string(Severity s);

/// Structured warning describing a specific identifiability or configuration weakness,
/// accompanied by suggested capture improvements.
struct IdentifiabilityWarning {
  Severity severity = Severity::kWarning;
  std::string code;  ///< Identifier (e.g. "focal_depth_ambiguity", "low_parallax", "near_planar")
  std::string message;              ///< Plain-language description of the issue
  std::string capture_improvement;  ///< Actionable advice on how to improve the capture

  [[nodiscard]] const std::string& suggested_improvement() const {
    return capture_improvement;
  }
};

/// Correlation matrix across estimated intrinsic/lens parameters and scene distance.
struct ParameterCorrelationMatrix {
  std::vector<std::string> names;
  Eigen::MatrixXd matrix;

  /// Look up correlation between two parameters by name (e.g. "fx", "distance").
  /// Returns 0.0 if either parameter name is not found.
  [[nodiscard]] double at(const std::string& a, const std::string& b) const;
  [[nodiscard]] double correlation(const std::string& a, const std::string& b) const {
    return at(a, b);
  }
};

/// Weakest direction in parameter space (least constrained combination of parameters).
struct WeakestDirection {
  double eigenvalue = 0.0;  ///< Smallest eigenvalue of the information matrix (0 if unconstrained)
  double condition_number = 1.0;  ///< Ratio of largest to smallest non-zero eigenvalue
  Eigen::VectorXd coefficients;   ///< Unit vector in parameter space along the weakest direction
  std::vector<std::string> parameter_names;

  /// Return the coefficient along this direction for the given parameter (or 0.0 if not found).
  [[nodiscard]] double coefficient(const std::string& name) const;
};

/// Full report of identifiability analysis for a solved bundle adjustment problem.
struct IdentifiabilityReport {
  ParameterCorrelationMatrix correlation;
  ParameterCorrelationMatrix correlation_matrix;  ///< Synonymous access
  WeakestDirection weakest_direction;
  std::vector<IdentifiabilityWarning> warnings;

  // Parallax statistics across the observed 3D points (in degrees)
  double median_parallax_deg = 0.0;
  double mean_parallax_deg = 0.0;
  double max_parallax_deg = 0.0;

  [[nodiscard]] bool has_warning(const std::string& code) const;
  [[nodiscard]] const IdentifiabilityWarning* find_warning(const std::string& code) const;
};

using IdentifiabilityResult = IdentifiabilityReport;

/// Run identifiability analysis on a solved problem.
Result<IdentifiabilityReport> analyze_identifiability(
    const SolveOutput& solved, const SolverOptions& options = SolverOptions{});

/// Overload taking SolveProblem directly.
Result<IdentifiabilityReport> analyze_identifiability(
    const SolveProblem& problem, const SolverOptions& options = SolverOptions{});

}  // namespace librecam
