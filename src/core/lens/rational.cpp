#include "lens/rational.hpp"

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

constexpr std::size_t kCount = kRationalParameterCount;
constexpr double kMaxRadius = 2.0;     // Cap on the undistorted validity radius.
constexpr double kScanStep = 0.01;     // Radial scan step for the monotonicity horizon.
constexpr double kDomainSafety = 0.9;  // Fraction of the first bad radius that is kept.
constexpr double kMinFactor = 0.02;    // Required minimum of D, gain and radial slope.

/// Numerator/denominator polynomials of the rational gain at s = r^2.
struct Gain {
  double num = 1.0;
  double den = 1.0;
  double dnum = 0.0;  // d num / d s
  double dden = 0.0;  // d den / d s

  [[nodiscard]] double value() const {
    return num / den;
  }

  /// d(gain)/ds.
  [[nodiscard]] double slope() const {
    return ((dnum * den) - (num * dden)) / (den * den);
  }
};

Gain eval_gain(const double* params, double s) {
  Gain g;
  double spow = 1.0;
  for (int i = 0; i < 3; ++i) {
    const double kn = params[i];
    const double kd = params[3 + i];
    g.dnum += (i + 1) * kn * spow;
    g.dden += (i + 1) * kd * spow;
    spow *= s;
    g.num += kn * spow;
    g.den += kd * spow;
  }
  return g;
}

class RationalLensModel final : public LensModel {
 public:
  RationalLensModel() {
    constexpr std::array<double, kCount> kSigmas = {0.1, 0.05, 0.03, 0.1, 0.05, 0.03};
    for (std::size_t i = 0; i < kCount; ++i) {
      metas_[i] = LensParamMeta{.name = "k" + std::to_string(i + 1),
                                .unit = "dimensionless",
                                .default_value = 0.0,
                                .min_value = -1.0,
                                .max_value = 1.0,
                                .default_prior_sigma = kSigmas[i]};
    }
  }

  [[nodiscard]] std::string_view id() const override {
    return "rational";
  }

  [[nodiscard]] int version() const override {
    return 1;
  }

  [[nodiscard]] int parameter_count() const override {
    return kRationalParameterCount;
  }

  [[nodiscard]] std::span<const LensParamMeta> parameters() const override {
    return {metas_.data(), kCount};
  }

  ValidityDomain validity_domain(const double* params) const override {
    if (params == nullptr) {
      return ValidityDomain{};
    }
    double last_good = 0.0;
    for (int step = 1; step * kScanStep <= kMaxRadius + 1e-12; ++step) {
      const double r = step * kScanStep;
      const double s = r * r;
      const Gain g = eval_gain(params, s);
      const double gain = g.value();
      const double radial = gain + (2.0 * s * g.slope());
      if (g.den < kMinFactor || gain < kMinFactor || radial < kMinFactor) {
        break;
      }
      last_good = r;
    }
    const double max_u = last_good >= kMaxRadius - 1e-9 ? kMaxRadius : kDomainSafety * last_good;
    const double max_d = max_u * eval_gain(params, max_u * max_u).value();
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
    const double s = undistorted.squaredNorm();
    const Gain g = eval_gain(params, s);
    const double gain = g.value();
    distorted = undistorted * gain;

    if (d_params != nullptr) {
      // d(gain)/dk for numerator terms (s^i / D) and denominator terms (-N s^i / D^2).
      double spow = 1.0;
      for (std::size_t i = 0; i < 3U; ++i) {
        spow *= s;
        const double dn = spow / g.den;
        const double dd = -g.num * spow / (g.den * g.den);
        d_params[i] = undistorted.x() * dn;
        d_params[kCount + i] = undistorted.y() * dn;
        d_params[3U + i] = undistorted.x() * dd;
        d_params[kCount + 3U + i] = undistorted.y() * dd;
      }
    }
    if (d_point != nullptr) {
      const double gp = 2.0 * g.slope();
      const double x = undistorted.x();
      const double y = undistorted.y();
      d_point[0] = gain + (gp * x * x);
      d_point[1] = gp * x * y;
      d_point[2] = gp * x * y;
      d_point[3] = gain + (gp * y * y);
    }
    return true;
  }

  bool undistort(const double* params, const Vec2& distorted, Vec2& undistorted) const override {
    if (!is_valid_distorted(params, distorted)) {
      return false;
    }
    const ValidityDomain dom = validity_domain(params);
    const double rd = distorted.norm();
    double ru = 0.0;
    const auto profile = [&](double r, double& value, double& slope) {
      const double s = r * r;
      const Gain g = eval_gain(params, s);
      value = r * g.value();
      slope = g.value() + (2.0 * s * g.slope());
    };
    if (!solve_increasing_radial(profile, rd, dom.max_undistorted_radius, ru)) {
      return false;
    }
    undistorted = rd > 0.0 ? Vec2(distorted * (ru / rd)) : Vec2(Vec2::Zero());
    return true;
  }

 private:
  std::array<LensParamMeta, kCount> metas_;
};

}  // namespace

std::unique_ptr<LensModel> make_rational_lens_model() {
  return std::make_unique<RationalLensModel>();
}

}  // namespace librecam
