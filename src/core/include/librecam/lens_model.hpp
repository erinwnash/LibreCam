#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "librecam/camera_model.hpp"
#include "librecam/geometry.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// Metadata describing one scalar parameter of a LensModel.
struct LensParamMeta {
  std::string name;                  ///< Stable identifier within the model (e.g. "k1", "p1").
  std::string unit;                  ///< Unit string ("dimensionless", "rad", "ratio", "mm").
  double default_value = 0.0;        ///< Neutral / identity value.
  double min_value = -1.0;           ///< Sensible lower bound for validation and solving.
  double max_value = 1.0;            ///< Sensible upper bound for validation and solving.
  double default_prior_sigma = 0.1;  ///< Default Gaussian prior sigma (same unit as parameter).
};

/// Region of normalised image space where a LensModel is finite, smooth and invertible
/// (point Jacobian determinant > 0, no folding) for a given parameter vector.
struct ValidityDomain {
  double max_undistorted_radius = 0.0;  ///< Max |u| radius in normalised undistorted coordinates.
  double max_distorted_radius = 0.0;    ///< Max |d| radius in normalised distorted coordinates.
  double max_angle_rad = 0.0;           ///< Max half-field angle from optical axis, in radians.

  /// True if the undistorted normalised point lies inside the valid radius.
  [[nodiscard]] bool contains_undistorted(const Vec2& undistorted) const {
    return undistorted.allFinite() && max_undistorted_radius > 0.0 &&
           undistorted.squaredNorm() <= max_undistorted_radius * max_undistorted_radius;
  }

  /// True if the distorted normalised point lies inside the valid distorted radius.
  [[nodiscard]] bool contains_distorted(const Vec2& distorted) const {
    return distorted.allFinite() && max_distorted_radius > 0.0 &&
           distorted.squaredNorm() <= max_distorted_radius * max_distorted_radius;
  }

  /// True when the model's valid field of view exceeds 180 degrees (half-angle > pi/2).
  [[nodiscard]] bool supports_fov_beyond_180() const {
    constexpr double kHalfPi = 1.57079632679489661923;
    return max_angle_rad > kHalfPi;
  }
};

/// Abstract lens distortion model operating in normalised image coordinates.
///
/// Convention:
/// - Input and output coordinates are normalised image coordinates (x, y), where for a pinhole
///   camera (x, y) = (X / Z, Y / Z) in camera coordinates.
/// - Conversion between normalised coordinates and pixels (u = fx * x + cx, v = fy * y + cy)
///   lives in CameraModel / Intrinsics, never inside LensModel.
/// - Models are stateless with respect to parameter values: `params` (length `parameter_count()`)
///   is passed on every call so a single model instance is thread-safe and reusable across frames.
/// - Analytic Jacobians of `distort` are optional (pass nullptr to skip) and written row-major:
///     d_params: 2 x parameter_count()   [d(xd)/dp_0 ...; d(yd)/dp_0 ...]
///     d_point:  2 x 2                   [d(xd)/d(xu), d(xd)/d(yu); d(yd)/d(xu), d(yd)/d(yu)]
/// - Hot-path methods (`distort`, `undistort`, `validity_domain`, `is_valid_*`) do not allocate.
class LensModel {
 public:
  virtual ~LensModel() = default;

  /// Stable string identifier for registry lookup and serialisation (e.g. "identity").
  [[nodiscard]] virtual std::string_view id() const = 0;

  /// Formulation version of this model (starts at 1).
  [[nodiscard]] virtual int version() const = 0;

  /// Number of scalar parameters consumed by this model.
  [[nodiscard]] virtual int parameter_count() const = 0;

  /// Metadata for all parameters (length == parameter_count()).
  [[nodiscard]] virtual std::span<const LensParamMeta> parameters() const = 0;

  /// Metadata for parameter `index`.
  [[nodiscard]] const LensParamMeta& parameter_meta(int index) const {
    return parameters()[static_cast<std::size_t>(index)];
  }

  /// Name of parameter `index`.
  [[nodiscard]] std::string_view parameter_name(int index) const {
    return parameter_meta(index).name;
  }

  /// Default (neutral/identity) parameter vector of length `parameter_count()`.
  [[nodiscard]] std::vector<double> default_parameters() const;

  /// True if every parameter in `params` is finite and lies within [min_value, max_value].
  bool parameters_within_bounds(const double* params) const;

  /// Validity domain for the given parameter vector.
  virtual ValidityDomain validity_domain(const double* params) const = 0;

  /// True if `undistorted` lies within the invertible validity domain for `params`.
  virtual bool is_valid_undistorted(const double* params, const Vec2& undistorted) const {
    return parameters_within_bounds(params) &&
           validity_domain(params).contains_undistorted(undistorted);
  }

  /// True if `distorted` lies within the invertible validity domain for `params`.
  virtual bool is_valid_distorted(const double* params, const Vec2& distorted) const {
    return parameters_within_bounds(params) &&
           validity_domain(params).contains_distorted(distorted);
  }

  /// Map an undistorted normalised coordinate to a distorted normalised coordinate.
  /// Optionally writes row-major analytic Jacobians:
  ///   d_params: 2 x parameter_count()
  ///   d_point:  2 x 2
  /// Returns false if `undistorted` is outside the validity domain or parameters are invalid.
  virtual bool distort(const double* params, const Vec2& undistorted, Vec2& distorted,
                       double* d_params = nullptr, double* d_point = nullptr) const = 0;

  /// Map a distorted normalised coordinate back to an undistorted normalised coordinate.
  /// Returns false if `distorted` is outside the validity domain or inversion fails to converge.
  virtual bool undistort(const double* params, const Vec2& distorted, Vec2& undistorted) const = 0;
};

/// Build a ParamBlock initialised to `model.default_parameters()`, every parameter free.
ParamBlock make_lens_param_block(const LensModel& model);

/// Convert normalised image coordinates to pixel coordinates using pinhole intrinsics.
inline Vec2 normalized_to_pixel(const Intrinsics& k, const Vec2& norm) {
  return {k.fx * norm.x() + k.cx, k.fy * norm.y() + k.cy};
}

/// Convert pixel coordinates to normalised image coordinates using pinhole intrinsics.
inline Vec2 pixel_to_normalized(const Intrinsics& k, const Vec2& pixel) {
  return {(pixel.x() - k.cx) / k.fx, (pixel.y() - k.cy) / k.fy};
}

/// Wrap a LensModel (operating in normalised image coordinates) into a CameraModel that owns the
/// pixel conversion [fx, fy, cx, cy] followed by the lens parameters [p_0, ..., p_{n-1}].
std::unique_ptr<CameraModel> make_camera_model_with_lens(std::shared_ptr<const LensModel> lens);

/// Descriptor for a registered lens model version.
struct LensModelEntry {
  std::string id;
  int version = 1;
};

/// Thread-safe, value-type registry mapping (id, version) to LensModel factories.
///
/// Lookup supports:
/// - `create(id, version)` for an exact version.
/// - `create(id)` for the highest registered version of `id`, or a specific version when `id`
///   uses the `"<id>@v<version>"` syntax (for example `"identity@v1"`).
class LensModelRegistry {
 public:
  using Factory = std::function<std::unique_ptr<LensModel>()>;

  /// Construct an empty registry.
  LensModelRegistry() = default;

  /// Construct a registry pre-populated with all built-in lens models.
  static LensModelRegistry with_builtins();

  /// Register a model factory under `(id, version)`. Fails if `id` is empty, `version < 1`,
  /// `factory` is empty, or `(id, version)` is already registered.
  Status register_model(std::string_view id, int version, Factory factory);

  /// Register a model factory by inspecting a prototype instance for `id()` and `version()`.
  Status register_model(Factory factory);

  /// True if any version of `id` (or `"<id>@v<version>"`) is registered.
  [[nodiscard]] bool contains(std::string_view id) const;

  /// True if the exact `(id, version)` pair is registered.
  [[nodiscard]] bool contains(std::string_view id, int version) const;

  /// Highest registered version number for `id`, or Error if `id` is unknown.
  [[nodiscard]] Result<int> latest_version(std::string_view id) const;

  /// Instantiate a model by `id` (latest version, or explicit `"<id>@v<version>"`).
  [[nodiscard]] Result<std::unique_ptr<LensModel>> create(std::string_view id) const;

  /// Instantiate a specific `(id, version)` model.
  [[nodiscard]] Result<std::unique_ptr<LensModel>> create(std::string_view id, int version) const;

  /// All registered `(id, version)` entries, sorted by `(id, version)`.
  [[nodiscard]] std::vector<LensModelEntry> entries() const;

 private:
  struct RegisteredFactory {
    std::string id;
    int version = 1;
    Factory factory;
  };
  std::vector<RegisteredFactory> factories_;
};

/// Immutable built-in lens model registry.
const LensModelRegistry& builtin_lens_registry();

/// Create a built-in lens model by string id (latest version or `"<id>@v<version>"`).
Result<std::unique_ptr<LensModel>> make_lens_model(std::string_view id);

/// Create a built-in lens model by string id and explicit version.
Result<std::unique_ptr<LensModel>> make_lens_model(std::string_view id, int version);

/// The latest version of `id` that takes `count` parameters (values saved by an older build carry no version; the
/// count tells which one they were made with). The latest version when none matches.
Result<std::unique_ptr<LensModel>> make_lens_model_for_count(std::string_view id, std::size_t count);

/// Built-in identity (zero-distortion) lens model ("identity", version 1, 0 parameters).
std::unique_ptr<LensModel> make_identity_lens_model();

/// Tolerances and sampling configuration for the lens model conformance test suite.
struct LensConformanceOptions {
  double max_test_radius = 1.5;    ///< Cap on undistorted test radius for wide/unbounded domains.
  double domain_margin = 0.8;      ///< Fraction of max_undistorted_radius sampled in interior.
  double round_trip_tol = 1e-7;    ///< Max L2 norm error on undistort(distort(u)) - u.
  double jacobian_rel_tol = 1e-5;  ///< Relative tolerance vs central finite differences.
  double jacobian_abs_tol = 1e-6;  ///< Absolute tolerance vs central finite differences.
  double fd_step = 1e-6;           ///< Base step size for central finite differences.
};

/// Summary produced by `run_lens_conformance`.
struct LensConformanceReport {
  bool passed = true;
  int points_tested = 0;
  double max_round_trip_error = 0.0;
  double max_point_jacobian_error = 0.0;
  double max_param_jacobian_error = 0.0;
  std::vector<std::string> failures;

  explicit operator bool() const {
    return passed;
  }

  void add_failure(std::string message) {
    passed = false;
    failures.push_back(std::move(message));
  }
};

/// Conformance test-suite template that every LensModel implementation must pass:
/// 1. Parameter metadata & versioning consistency.
/// 2. Validity domain positivity, interior point validity, positive Jacobian determinant (no fold),
///    and rejection of exterior / non-finite points.
/// 3. Round-trip invertibility: undistort(distort(u)) == u and distort(undistort(d)) == d.
/// 4. Analytic Jacobians w.r.t. parameters (d_params) and point (d_point) vs central finite
///    differences.
template <typename ModelT>
LensConformanceReport run_lens_conformance(const ModelT& model, std::span<const double> params,
                                           const LensConformanceOptions& options = {}) {
  LensConformanceReport report;

  if (model.id().empty()) {
    report.add_failure("model id() must not be empty");
  }
  if (model.version() < 1) {
    report.add_failure("model version() must be >= 1");
  }
  const int np = model.parameter_count();
  if (np < 0) {
    report.add_failure("parameter_count() must be >= 0");
    return report;
  }
  const auto np_sz = static_cast<std::size_t>(np);
  const auto metas = model.parameters();
  if (metas.size() != np_sz) {
    report.add_failure("parameters().size() does not match parameter_count()");
    return report;
  }
  if (params.size() != np_sz) {
    report.add_failure("supplied parameter vector length does not match parameter_count()");
    return report;
  }

  for (int i = 0; i < np; ++i) {
    const LensParamMeta& m = model.parameter_meta(i);
    if (m.name.empty()) {
      report.add_failure("parameter " + std::to_string(i) + " has empty name");
    }
    if (m.unit.empty()) {
      report.add_failure("parameter '" + m.name + "' has empty unit");
    }
    if (!(m.min_value <= m.default_value && m.default_value <= m.max_value)) {
      report.add_failure("parameter '" + m.name + "' default_value outside [min_value, max_value]");
    }
    if (!(m.default_prior_sigma > 0.0) || !std::isfinite(m.default_prior_sigma)) {
      report.add_failure("parameter '" + m.name + "' default_prior_sigma must be finite and > 0");
    }
  }

  const double* raw_params = params.data();
  if (!model.parameters_within_bounds(raw_params)) {
    report.add_failure("supplied conformance parameters are outside model bounds");
    return report;
  }

  const ValidityDomain dom = model.validity_domain(raw_params);
  if (!(dom.max_undistorted_radius > 0.0) || !std::isfinite(dom.max_undistorted_radius)) {
    report.add_failure("validity_domain().max_undistorted_radius must be finite and > 0");
    return report;
  }
  if (!(dom.max_distorted_radius > 0.0) || !std::isfinite(dom.max_distorted_radius)) {
    report.add_failure("validity_domain().max_distorted_radius must be finite and > 0");
    return report;
  }
  if (!(dom.max_angle_rad > 0.0) || !std::isfinite(dom.max_angle_rad)) {
    report.add_failure("validity_domain().max_angle_rad must be finite and > 0");
    return report;
  }

  // Exterior / out-of-domain checks.
  const std::array<Vec2, 2> exterior_undistorted = {
      Vec2(1.25 * dom.max_undistorted_radius, 0.0),
      Vec2(0.0, -1.25 * dom.max_undistorted_radius),
  };
  for (const Vec2& u_out : exterior_undistorted) {
    if (dom.contains_undistorted(u_out)) {
      report.add_failure("ValidityDomain::contains_undistorted accepted point outside max radius");
    }
    if (model.is_valid_undistorted(raw_params, u_out)) {
      report.add_failure("is_valid_undistorted accepted point outside max_undistorted_radius");
    }
    Vec2 d_out = Vec2::Zero();
    if (model.distort(raw_params, u_out, d_out, nullptr, nullptr)) {
      report.add_failure("distort succeeded for point outside validity domain");
    }
  }

  const Vec2 d_out_test(1.25 * dom.max_distorted_radius, 0.0);
  if (dom.contains_distorted(d_out_test)) {
    report.add_failure("ValidityDomain::contains_distorted accepted point outside max radius");
  }
  if (model.is_valid_distorted(raw_params, d_out_test)) {
    report.add_failure("is_valid_distorted accepted point outside max_distorted_radius");
  }
  {
    Vec2 u_out = Vec2::Zero();
    if (model.undistort(raw_params, d_out_test, u_out)) {
      report.add_failure("undistort succeeded for point outside validity domain");
    }
  }

  // Deterministic sample grid inside the validity domain.
  const double max_r =
      options.domain_margin * std::min(dom.max_undistorted_radius, options.max_test_radius);
  constexpr std::array<double, 4> kRadialFractions = {0.1, 0.3, 0.6, 0.95};
  constexpr int kNumAngles = 8;
  constexpr double kTwoPi = 6.28318530717958647692;

  std::vector<Vec2> sample_points;
  sample_points.reserve(1 + kRadialFractions.size() * static_cast<std::size_t>(kNumAngles));
  sample_points.emplace_back(0.0, 0.0);
  for (const double frac : kRadialFractions) {
    const double r = frac * max_r;
    for (int a = 0; a < kNumAngles; ++a) {
      const double theta = (kTwoPi * static_cast<double>(a)) / static_cast<double>(kNumAngles);
      sample_points.emplace_back(r * std::cos(theta), r * std::sin(theta));
    }
  }

  std::vector<double> d_params(2U * std::max<std::size_t>(np_sz, 1U), 0.0);
  std::array<double, 4> d_point{};

  for (const Vec2& u : sample_points) {
    if (!model.is_valid_undistorted(raw_params, u)) {
      report.add_failure("interior sample point rejected by is_valid_undistorted");
      continue;
    }

    Vec2 d = Vec2::Zero();
    double* dp_ptr = np > 0 ? d_params.data() : nullptr;
    if (!model.distort(raw_params, u, d, dp_ptr, d_point.data())) {
      report.add_failure("distort failed at valid interior point");
      continue;
    }
    if (!d.allFinite()) {
      report.add_failure("distort produced non-finite coordinates at interior point");
      continue;
    }

    Vec2 d_no_jac = Vec2::Zero();
    if (!model.distort(raw_params, u, d_no_jac, nullptr, nullptr) ||
        (d_no_jac - d).norm() > 1e-12) {
      report.add_failure("distort output differs when Jacobian pointers are nullptr");
    }

    if (!model.is_valid_distorted(raw_params, d)) {
      report.add_failure(
          "distorted point from valid interior point rejected by is_valid_distorted");
    }

    // Jacobian determinant must be strictly positive (no folding inside validity domain).
    const double det_j = d_point[0] * d_point[3] - d_point[1] * d_point[2];
    if (!(det_j > 0.0) || !std::isfinite(det_j)) {
      report.add_failure("point Jacobian determinant is non-positive inside validity domain");
    }

    // Round-trip: undistort(distort(u)) == u and distort(undistort(d)) == d.
    Vec2 u_rt = Vec2::Zero();
    if (!model.undistort(raw_params, d, u_rt)) {
      report.add_failure("undistort failed on distorted interior point");
      continue;
    }
    const double rt_err_u = (u_rt - u).norm();
    report.max_round_trip_error = std::max(report.max_round_trip_error, rt_err_u);
    if (rt_err_u > options.round_trip_tol) {
      report.add_failure("round-trip error ||undistort(distort(u)) - u|| = " +
                         std::to_string(rt_err_u) + " exceeds tolerance");
    }

    Vec2 d_rt = Vec2::Zero();
    if (!model.distort(raw_params, u_rt, d_rt, nullptr, nullptr)) {
      report.add_failure("re-distort failed on undistorted point");
      continue;
    }
    const double rt_err_d = (d_rt - d).norm();
    report.max_round_trip_error = std::max(report.max_round_trip_error, rt_err_d);
    if (rt_err_d > options.round_trip_tol) {
      report.add_failure("round-trip error ||distort(undistort(d)) - d|| = " +
                         std::to_string(rt_err_d) + " exceeds tolerance");
    }

    // Point Jacobian vs central finite differences.
    for (int col = 0; col < 2; ++col) {
      Vec2 u_plus = u;
      Vec2 u_minus = u;
      const double h = options.fd_step;
      u_plus[col] += h;
      u_minus[col] -= h;
      Vec2 d_plus = Vec2::Zero();
      Vec2 d_minus = Vec2::Zero();
      if (!model.distort(raw_params, u_plus, d_plus, nullptr, nullptr) ||
          !model.distort(raw_params, u_minus, d_minus, nullptr, nullptr)) {
        report.add_failure("finite-difference point perturbation failed inside validity domain");
        continue;
      }
      const Vec2 fd = (d_plus - d_minus) / (2.0 * h);
      const auto col_sz = static_cast<std::size_t>(col);
      for (int row = 0; row < 2; ++row) {
        const auto row_sz = static_cast<std::size_t>(row);
        const double analytic = d_point[row_sz * 2U + col_sz];
        const double err = std::abs(analytic - fd[row]);
        report.max_point_jacobian_error = std::max(report.max_point_jacobian_error, err);
        const double tol = options.jacobian_abs_tol + options.jacobian_rel_tol * std::abs(fd[row]);
        if (err > tol || !std::isfinite(analytic)) {
          report.add_failure("d_point(" + std::to_string(row) + "," + std::to_string(col) +
                             ") mismatch: analytic=" + std::to_string(analytic) +
                             " fd=" + std::to_string(fd[row]));
        }
      }
    }

    // Parameter Jacobian vs central finite differences.
    std::vector<double> p_plus(params.begin(), params.end());
    std::vector<double> p_minus(params.begin(), params.end());
    for (int p = 0; p < np; ++p) {
      const auto idx = static_cast<std::size_t>(p);
      const double h = options.fd_step * std::max(1.0, std::abs(params[idx]));
      p_plus[idx] = params[idx] + h;
      p_minus[idx] = params[idx] - h;
      Vec2 d_plus = Vec2::Zero();
      Vec2 d_minus = Vec2::Zero();
      if (!model.distort(p_plus.data(), u, d_plus, nullptr, nullptr) ||
          !model.distort(p_minus.data(), u, d_minus, nullptr, nullptr)) {
        report.add_failure("finite-difference parameter perturbation failed for '" +
                           std::string(model.parameter_name(p)) + "'");
        p_plus[idx] = params[idx];
        p_minus[idx] = params[idx];
        continue;
      }
      const Vec2 fd = (d_plus - d_minus) / (2.0 * h);
      for (int row = 0; row < 2; ++row) {
        const auto row_sz = static_cast<std::size_t>(row);
        const double analytic = d_params[row_sz * np_sz + idx];
        const double err = std::abs(analytic - fd[row]);
        report.max_param_jacobian_error = std::max(report.max_param_jacobian_error, err);
        const double tol = options.jacobian_abs_tol + options.jacobian_rel_tol * std::abs(fd[row]);
        if (err > tol || !std::isfinite(analytic)) {
          report.add_failure("d_params(" + std::to_string(row) + "," +
                             std::string(model.parameter_name(p)) + ") mismatch: analytic=" +
                             std::to_string(analytic) + " fd=" + std::to_string(fd[row]));
        }
      }
      p_plus[idx] = params[idx];
      p_minus[idx] = params[idx];
    }

    ++report.points_tested;
  }

  return report;
}

/// Overload running the conformance suite at `model.default_parameters()`.
template <typename ModelT>
LensConformanceReport run_lens_conformance(const ModelT& model,
                                           const LensConformanceOptions& options = {}) {
  const std::vector<double> defaults = model.default_parameters();
  return run_lens_conformance(model, std::span<const double>(defaults), options);
}

}  // namespace librecam
