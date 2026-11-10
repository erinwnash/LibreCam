#include "lens/division.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>

namespace librecam {

namespace {

// Bracketed Newton solve of a strictly increasing radial profile f(x) = target on [0, hi],
// safeguarded by bisection. To be superseded by the shared inverse of plan 03H.
constexpr int kSolveMaxIterations = 100;
constexpr double kSolveTol = 1e-15;

/// `profile(x, value, slope)` evaluates f(x) and f'(x). Returns false if `target` is outside
/// [0, f(hi)] (beyond round-off) or the iteration does not converge.
template <typename Profile>
bool solve_increasing_radial(const Profile& profile, double target, double hi, double& x_out) {
  if (!(target >= 0.0) || !std::isfinite(target)) {
    return false;
  }
  double value = 0.0;
  double slope = 1.0;
  profile(hi, value, slope);
  const double scale = std::max(1.0, target);
  if (target > value + (1e-12 * scale)) {
    return false;
  }
  double lo = 0.0;
  double up = hi;
  double x = std::min(target, hi);
  for (int iter = 0; iter < kSolveMaxIterations; ++iter) {
    profile(x, value, slope);
    const double err = value - target;
    if (std::abs(err) <= kSolveTol * scale) {
      x_out = x;
      return true;
    }
    if (err > 0.0) {
      up = x;
    } else {
      lo = x;
    }
    double next = x - (err / slope);
    if (!(slope > 0.0) || !std::isfinite(next) || next <= lo || next >= up) {
      next = 0.5 * (lo + up);
    }
    if (std::abs(next - x) <= kSolveTol * std::max(1.0, x)) {
      x_out = next;
      return true;
    }
    x = next;
  }
  return false;
}

using Mat2 = Eigen::Matrix2d;

constexpr int kMaxOrder = kDivisionMaxRadialOrder;
constexpr double kMaxRadius = 2.0;     // Cap on the distorted validity radius.
constexpr double kScanStep = 0.01;     // Radial scan step for the monotonicity horizon.
constexpr double kDomainSafety = 0.9;  // Fraction of the first bad radius that is kept.
constexpr double kMinFactor = 0.02;    // Required minimum of h and of the radial slope.

class DivisionLensModel final : public LensModel {
 public:
  explicit DivisionLensModel(int order) : order_(order) {
    constexpr std::array<double, kMaxOrder> kSigmas = {0.1, 0.05, 0.03};
    for (std::size_t i = 0; i < static_cast<std::size_t>(order); ++i) {
      metas_[i] = LensParamMeta{.name = "k" + std::to_string(i + 1),
                                .unit = "dimensionless",
                                .default_value = 0.0,
                                .min_value = -1.0,
                                .max_value = 1.0,
                                .default_prior_sigma = kSigmas[i]};
    }
  }

  [[nodiscard]] std::string_view id() const override {
    return "division";
  }

  [[nodiscard]] int version() const override {
    return 1;
  }

  [[nodiscard]] int parameter_count() const override {
    return order_;
  }

  [[nodiscard]] std::span<const LensParamMeta> parameters() const override {
    return {metas_.data(), static_cast<std::size_t>(order_)};
  }

  ValidityDomain validity_domain(const double* params) const override {
    if (params == nullptr) {
      return ValidityDomain{};
    }
    double last_good = 0.0;
    for (int step = 1; step * kScanStep <= kMaxRadius + 1e-12; ++step) {
      const double r = step * kScanStep;
      double h = 1.0;
      double dh = 0.0;
      eval_h(params, r * r, h, dh);
      const double radial = (h - (2.0 * r * r * dh)) / (h * h);
      if (h < kMinFactor || radial < kMinFactor) {
        break;
      }
      last_good = r;
    }
    const double max_d = last_good >= kMaxRadius - 1e-9 ? kMaxRadius : kDomainSafety * last_good;
    double h = 1.0;
    double dh = 0.0;
    eval_h(params, max_d * max_d, h, dh);
    const double max_u = max_d / h;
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
    const ValidityDomain dom = validity_domain(params);
    const double ru = undistorted.norm();
    double rd = 0.0;
    const auto profile = [&](double r, double& value, double& slope) {
      double h = 1.0;
      double dh = 0.0;
      eval_h(params, r * r, h, dh);
      value = r / h;
      slope = (h - (2.0 * r * r * dh)) / (h * h);
    };
    if (!solve_increasing_radial(profile, ru, dom.max_distorted_radius, rd)) {
      return false;
    }
    // Scale the direction exactly; at the origin the map is the identity.
    distorted = ru > 0.0 ? Vec2(undistorted * (rd / ru)) : Vec2(Vec2::Zero());

    const double s = rd * rd;
    double h = 1.0;
    double dh = 0.0;
    eval_h(params, s, h, dh);
    const double radial_denominator = h - (2.0 * s * dh);  // h^2 * radial slope of undistort.
    if (d_params != nullptr) {
      // Implicit differentiation of d / h(d; k) = u: dd/dk_i = d s^i / (h - 2 s h').
      double spow = 1.0;
      const auto n = static_cast<std::size_t>(order_);
      for (std::size_t i = 0; i < n; ++i) {
        spow *= s;
        const double f = spow / radial_denominator;
        d_params[i] = distorted.x() * f;
        d_params[n + i] = distorted.y() * f;
      }
    }
    if (d_point != nullptr) {
      // Jacobian of the exact undistort map, inverted.
      Mat2 ju = Mat2::Identity() / h;
      ju -= (2.0 * dh / (h * h)) * (distorted * distorted.transpose());
      const Mat2 jd = ju.inverse();
      d_point[0] = jd(0, 0);
      d_point[1] = jd(0, 1);
      d_point[2] = jd(1, 0);
      d_point[3] = jd(1, 1);
    }
    return true;
  }

  bool undistort(const double* params, const Vec2& distorted, Vec2& undistorted) const override {
    if (!is_valid_distorted(params, distorted)) {
      return false;
    }
    // Closed form: u = d / h(|d|^2).
    double h = 1.0;
    double dh = 0.0;
    eval_h(params, distorted.squaredNorm(), h, dh);
    undistorted = distorted / h;
    return true;
  }

 private:
  /// h(s) = 1 + k1 s + ... + kN s^N and its derivative dh/ds.
  void eval_h(const double* params, double s, double& h, double& dh) const {
    h = 1.0;
    dh = 0.0;
    double spow = 1.0;
    for (int i = 0; i < order_; ++i) {
      dh += (i + 1) * params[i] * spow;
      spow *= s;
      h += params[i] * spow;
    }
  }

  int order_;
  std::array<LensParamMeta, kMaxOrder> metas_;
};

}  // namespace

Result<std::unique_ptr<LensModel>> make_division_lens_model(int radial_order) {
  if (radial_order < kDivisionMinRadialOrder || radial_order > kDivisionMaxRadialOrder) {
    return Error{"division lens model radial order must be in 1..3"};
  }
  return std::unique_ptr<LensModel>(std::make_unique<DivisionLensModel>(radial_order));
}

}  // namespace librecam
