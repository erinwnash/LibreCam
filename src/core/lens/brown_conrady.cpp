#include "lens/brown_conrady.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>
#include <utility>

namespace librecam {

namespace {

using Mat2 = Eigen::Matrix2d;

constexpr int kMaxOrder = kBrownConradyMaxRadialOrder;
constexpr std::size_t kMaxParams = static_cast<std::size_t>(kMaxOrder) + 2U;

constexpr double kMaxRadius = 2.0;        // Cap on the undistorted validity radius.
constexpr double kScanStep = 0.01;        // Radial scan step for the monotonicity horizon.
constexpr double kDomainSafety = 0.9;     // Fraction of the first bad radius that is kept.
constexpr double kMonotoneMargin = 0.02;  // Required positive margin of the symmetric Jacobian.
constexpr double kTangentialJacobianBound = 12.0;  // Frobenius bound of tangential Jacobian / r.
constexpr double kTangentialValueBound = 3.0;      // Norm bound of tangential displacement / r^2.
constexpr int kMaxNewtonIterations = 60;
constexpr double kNewtonTol = 1e-14;

class BrownConradyLensModel final : public LensModel {
 public:
  explicit BrownConradyLensModel(int order, int version = 1) : order_(order), version_(version) {
    const auto n = static_cast<std::size_t>(order);
    constexpr std::array<double, kMaxOrder> kSigmas = {0.1, 0.05, 0.03, 0.02, 0.01, 0.01};
    for (std::size_t i = 0; i < n; ++i) {
      metas_[i] = LensParamMeta{.name = "k" + std::to_string(i + 1),
                                .unit = "dimensionless",
                                .default_value = 0.0,
                                .min_value = -1.0,
                                .max_value = 1.0,
                                .default_prior_sigma = kSigmas[i]};
    }
    metas_[n] = LensParamMeta{.name = "p1",
                              .unit = "dimensionless",
                              .default_value = 0.0,
                              .min_value = -0.1,
                              .max_value = 0.1,
                              .default_prior_sigma = 0.005};
    metas_[n + 1U] = LensParamMeta{.name = "p2",
                                   .unit = "dimensionless",
                                   .default_value = 0.0,
                                   .min_value = -0.1,
                                   .max_value = 0.1,
                                   .default_prior_sigma = 0.005};
  }

  [[nodiscard]] std::string_view id() const override {
    return "brown_conrady";
  }

  [[nodiscard]] int version() const override {
    return version_;
  }

  [[nodiscard]] int parameter_count() const override {
    return order_ + 2;
  }

  [[nodiscard]] std::span<const LensParamMeta> parameters() const override {
    return {metas_.data(), static_cast<std::size_t>(order_) + 2U};
  }

  ValidityDomain validity_domain(const double* params) const override {
    if (params == nullptr) {
      return ValidityDomain{};
    }
    // The scan below depends only on the parameter values, and distort() asks for it for every point at every solver
    // iteration: remember the last answer. It is kept per thread, so the model stays safe to share.
    thread_local std::array<double, kMaxParams> cached_key{};
    thread_local int cached_count = -1;
    thread_local ValidityDomain cached_value{};
    const int count = order_ + 2;
    if (cached_count == count && std::equal(cached_key.begin(), cached_key.begin() + count, params)) {
      return cached_value;
    }
    cached_value = scan_validity_domain(params);
    std::copy(params, params + count, cached_key.begin());
    cached_count = count;
    return cached_value;
  }

  /// The radial scan for the largest disc on which the lens map stays invertible.
  ValidityDomain scan_validity_domain(const double* params) const {
    const double p_sum = std::abs(tangential1(params)) + std::abs(tangential2(params));
    double last_good = 0.0;
    for (int step = 1; step * kScanStep <= kMaxRadius + 1e-12; ++step) {
      const double r = step * kScanStep;
      const double r2 = r * r;
      double gain = 1.0;   // g(r)
      double slope = 1.0;  // d(r g)/dr
      double rpow = 1.0;
      for (int i = 0; i < order_; ++i) {
        rpow *= r2;
        gain += params[i] * rpow;
        slope += (2.0 * (i + 1) + 1.0) * params[i] * rpow;
      }
      const double min_eig = std::min(gain, slope);
      if (min_eig - kTangentialJacobianBound * p_sum * r < kMonotoneMargin) {
        break;
      }
      last_good = r;
    }
    const double max_u = last_good >= kMaxRadius - 1e-9 ? kMaxRadius : kDomainSafety * last_good;
    const double max_u2 = max_u * max_u;
    double gain = 1.0;
    double rpow = 1.0;
    for (int i = 0; i < order_; ++i) {
      rpow *= max_u2;
      gain += params[i] * rpow;
    }
    const double max_d = max_u * gain + kTangentialValueBound * p_sum * max_u2;
    return ValidityDomain{
        .max_undistorted_radius = max_u,
        .max_distorted_radius = max_d,
        .max_angle_rad = std::atan(max_u),
    };
  }

  bool distort(const double* params, const Vec2& undistorted, Vec2& distorted,
               double* d_params = nullptr, double* d_point = nullptr) const override {
    if (!is_valid_undistorted(params, undistorted)) {
      return false;
    }
    distorted = evaluate(params, undistorted);
    const double x = undistorted.x();
    const double y = undistorted.y();
    const double r2 = x * x + y * y;

    if (d_params != nullptr) {
      const auto np = static_cast<std::size_t>(order_) + 2U;
      double rpow = 1.0;
      for (std::size_t i = 0; i < static_cast<std::size_t>(order_); ++i) {
        rpow *= r2;
        d_params[i] = x * rpow;
        d_params[np + i] = y * rpow;
      }
      const auto p1 = static_cast<std::size_t>(order_);
      d_params[p1] = 2.0 * x * y;
      d_params[p1 + 1U] = r2 + 2.0 * x * x;
      d_params[np + p1] = r2 + 2.0 * y * y;
      d_params[np + p1 + 1U] = 2.0 * x * y;
    }

    if (d_point != nullptr) {
      const Mat2 jac = point_jacobian(params, undistorted);
      d_point[0] = jac(0, 0);
      d_point[1] = jac(0, 1);
      d_point[2] = jac(1, 0);
      d_point[3] = jac(1, 1);
    }
    return true;
  }

  bool undistort(const double* params, const Vec2& distorted, Vec2& undistorted) const override {
    if (!is_valid_distorted(params, distorted)) {
      return false;
    }
    const ValidityDomain dom = validity_domain(params);
    const double max_u = dom.max_undistorted_radius;
    Vec2 u = distorted;
    if (u.norm() > max_u) {
      u *= max_u / u.norm();
    }
    for (int iter = 0; iter < kMaxNewtonIterations; ++iter) {
      const Vec2 residual = evaluate(params, u) - distorted;
      if (residual.norm() < kNewtonTol) {
        undistorted = u;
        return true;
      }
      const Mat2 jac = point_jacobian(params, u);
      const double det = jac.determinant();
      if (!(det > 1e-12)) {
        return false;
      }
      u -= jac.inverse() * residual;
      if (!u.allFinite()) {
        return false;
      }
      // Keep iterates inside the strongly monotone disc.
      if (u.norm() > max_u) {
        u *= max_u / u.norm();
      }
    }
    // Accept a slightly looser final residual (round-off near the rim).
    if ((evaluate(params, u) - distorted).norm() < 1e-12) {
      undistorted = u;
      return true;
    }
    return false;
  }

 private:
  [[nodiscard]] double tangential1(const double* params) const {
    return params[order_];
  }

  [[nodiscard]] double tangential2(const double* params) const {
    return params[order_ + 1];
  }

  /// Raw forward map without domain checks.
  [[nodiscard]] Vec2 evaluate(const double* params, const Vec2& u) const {
    const double x = u.x();
    const double y = u.y();
    const double r2 = x * x + y * y;
    double gain = 1.0;
    double rpow = 1.0;
    for (int i = 0; i < order_; ++i) {
      rpow *= r2;
      gain += params[i] * rpow;
    }
    const double p1 = tangential1(params);
    const double p2 = tangential2(params);
    return {x * gain + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x),
            y * gain + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y};
  }

  /// Raw analytic point Jacobian without domain checks.
  [[nodiscard]] Mat2 point_jacobian(const double* params, const Vec2& u) const {
    const double x = u.x();
    const double y = u.y();
    const double r2 = x * x + y * y;
    double gain = 1.0;
    double dgain = 0.0;  // d g / d(r^2)
    double rpow = 1.0;
    for (int i = 0; i < order_; ++i) {
      dgain += (i + 1) * params[i] * rpow;
      rpow *= r2;
      gain += params[i] * rpow;
    }
    const double p1 = tangential1(params);
    const double p2 = tangential2(params);
    Mat2 jac;
    jac(0, 0) = gain + 2.0 * x * x * dgain + 2.0 * p1 * y + 6.0 * p2 * x;
    jac(0, 1) = 2.0 * x * y * dgain + 2.0 * p1 * x + 2.0 * p2 * y;
    jac(1, 0) = 2.0 * x * y * dgain + 2.0 * p1 * x + 2.0 * p2 * y;
    jac(1, 1) = gain + 2.0 * y * y * dgain + 6.0 * p1 * y + 2.0 * p2 * x;
    return jac;
  }

  int order_;
  int version_ = 1;
  std::array<LensParamMeta, kMaxParams> metas_{};
};

}  // namespace

Result<std::unique_ptr<LensModel>> make_brown_conrady_lens_model(int radial_order) {
  if (radial_order < kBrownConradyMinRadialOrder || radial_order > kBrownConradyMaxRadialOrder) {
    return Error{"brown_conrady radial order must be in [1, 6], got " +
                 std::to_string(radial_order)};
  }
  return std::unique_ptr<LensModel>(std::make_unique<BrownConradyLensModel>(radial_order));
}

std::unique_ptr<LensModel> make_brown_conrady_v2_lens_model() {
  return std::make_unique<BrownConradyLensModel>(kBrownConradyV2Order, 2);
}

}  // namespace librecam
