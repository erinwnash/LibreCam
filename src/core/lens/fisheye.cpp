#include "lens/fisheye.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>

namespace librecam {

namespace {

// Bracketed Newton solve of a strictly increasing profile f(x) = target on [0, hi], safeguarded
// by bisection. To be superseded by the shared inverse of plan 03H.
constexpr int kSolveMaxIterations = 100;
constexpr double kSolveTol = 1e-15;

/// `profile(x, value, slope)` evaluates f(x) and f'(x). Returns false if `target` is outside
/// [0, f(hi)] (beyond round-off) or the iteration does not converge.
template <typename Profile>
bool solve_increasing(const Profile& profile, double target, double hi, double& x_out) {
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

constexpr double kPi = 3.14159265358979323846;
constexpr double kPlanarMaxRadius = 10.0;  // Cap on tan(theta) reachable via the perspective plane.
constexpr double kScanStep = 0.005;        // Angular scan step for the monotonicity horizon.
constexpr double kDomainSafety = 0.9;      // Fraction of the first bad angle that is kept.
constexpr double kMinSlope = 0.02;         // Required minimum of the profile and its slope.
constexpr int kTerms = kFisheyeParameterCount;

/// Largest angle the family can represent, before any correction folds the profile.
double family_limit(FisheyeBase base) {
  switch (base) {
    case FisheyeBase::kEquidistant:
    case FisheyeBase::kEquisolid:
      return kPi;
    case FisheyeBase::kStereographic:
      return 0.9 * kPi;  // 2 tan(theta / 2) diverges at pi.
    case FisheyeBase::kOrthographic:
      return 0.5 * kPi;  // sin(theta) folds at pi / 2.
  }
  return 0.0;
}

std::string_view family_id(FisheyeBase base) {
  switch (base) {
    case FisheyeBase::kEquidistant:
      return "fisheye_equidistant";
    case FisheyeBase::kEquisolid:
      return "fisheye_equisolid";
    case FisheyeBase::kStereographic:
      return "fisheye_stereographic";
    case FisheyeBase::kOrthographic:
      return "fisheye_orthographic";
  }
  return "fisheye";
}

/// Base projection b(theta) and its derivative.
void eval_base(FisheyeBase base, double theta, double& b, double& db) {
  switch (base) {
    case FisheyeBase::kEquidistant:
      b = theta;
      db = 1.0;
      return;
    case FisheyeBase::kEquisolid:
      b = 2.0 * std::sin(0.5 * theta);
      db = std::cos(0.5 * theta);
      return;
    case FisheyeBase::kStereographic: {
      const double c = std::cos(0.5 * theta);
      b = 2.0 * std::tan(0.5 * theta);
      db = 1.0 / (c * c);
      return;
    }
    case FisheyeBase::kOrthographic:
      b = std::sin(theta);
      db = std::cos(theta);
      return;
  }
}

/// Angular limits of a parameter vector.
struct Limits {
  double theta_max = 0.0;     // Full valid half-angle.
  double theta_planar = 0.0;  // Part of it reachable through the perspective plane.
  double r_planar = 0.0;      // Distorted radius at theta_planar.
};

class FisheyeModel final : public FisheyeLensModel {
 public:
  explicit FisheyeModel(FisheyeBase base) : base_(base) {
    constexpr std::array<double, kTerms> kBounds = {1.0, 0.5, 0.2, 0.1};
    constexpr std::array<double, kTerms> kSigmas = {0.1, 0.05, 0.02, 0.01};
    for (std::size_t i = 0; i < metas_.size(); ++i) {
      metas_[i] = LensParamMeta{.name = "k" + std::to_string(i + 1),
                                .unit = "dimensionless",
                                .default_value = 0.0,
                                .min_value = -kBounds[i],
                                .max_value = kBounds[i],
                                .default_prior_sigma = kSigmas[i]};
    }
  }

  [[nodiscard]] std::string_view id() const override {
    return family_id(base_);
  }

  [[nodiscard]] int version() const override {
    return 1;
  }

  [[nodiscard]] int parameter_count() const override {
    return kTerms;
  }

  [[nodiscard]] std::span<const LensParamMeta> parameters() const override {
    return {metas_.data(), metas_.size()};
  }

  [[nodiscard]] FisheyeBase base() const override {
    return base_;
  }

  ValidityDomain validity_domain(const double* params) const override {
    if (params == nullptr) {
      return ValidityDomain{};
    }
    const Limits lim = limits(params);
    return ValidityDomain{
        .max_undistorted_radius = std::tan(lim.theta_planar),
        .max_distorted_radius = lim.r_planar,
        .max_angle_rad = lim.theta_max,
    };
  }

  bool distort(const double* params, const Vec2& undistorted, Vec2& distorted,
               double* d_params = nullptr, double* d_point = nullptr) const override {
    if (!is_valid_undistorted(params, undistorted)) {
      return false;
    }
    const double ru = undistorted.norm();
    const double theta = std::atan(ru);
    double r = 0.0;
    double dr = 1.0;
    profile(params, theta, r, dr);
    if (!(ru > 0.0)) {
      // The map is the identity to first order at the optical axis.
      distorted = Vec2::Zero();
      if (d_params != nullptr) {
        std::fill_n(d_params, 2 * kTerms, 0.0);
      }
      if (d_point != nullptr) {
        d_point[0] = dr;
        d_point[1] = 0.0;
        d_point[2] = 0.0;
        d_point[3] = dr;
      }
      return true;
    }
    const Vec2 dir = undistorted / ru;
    distorted = dir * r;
    if (d_params != nullptr) {
      // dr/dk_i = b(theta) theta^(2i).
      double b = 0.0;
      double db = 0.0;
      eval_base(base_, theta, b, db);
      double even = 1.0;
      for (std::size_t i = 0; i < static_cast<std::size_t>(kTerms); ++i) {
        even *= theta * theta;
        d_params[i] = dir.x() * b * even;
        d_params[kTerms + i] = dir.y() * b * even;
      }
    }
    if (d_point != nullptr) {
      // Radial gain dr/dru = r'(theta) / (1 + ru^2), tangential gain r / ru.
      const double radial = dr / (1.0 + (ru * ru));
      const double tangential = r / ru;
      const Eigen::Matrix2d jac = (tangential * Eigen::Matrix2d::Identity()) +
                                  ((radial - tangential) * (dir * dir.transpose()));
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
    const Limits lim = limits(params);
    double theta = 0.0;
    if (!solve_angle(params, distorted.norm(), lim.theta_planar, theta)) {
      return false;
    }
    const double rd = distorted.norm();
    undistorted = rd > 0.0 ? Vec2(distorted * (std::tan(theta) / rd)) : Vec2(Vec2::Zero());
    return true;
  }

  bool project_ray(const double* params, const Vec3& ray, Vec2& distorted) const override {
    if (!parameters_within_bounds(params) || !ray.allFinite()) {
      return false;
    }
    const double rho = std::hypot(ray.x(), ray.y());
    if (!(rho > 0.0)) {
      if (!(ray.z() > 0.0)) {
        return false;  // Zero ray, or the direction exactly opposite the optical axis.
      }
      distorted = Vec2::Zero();
      return true;
    }
    const double theta = std::atan2(rho, ray.z());
    if (theta > limits(params).theta_max) {
      return false;
    }
    double r = 0.0;
    double dr = 0.0;
    profile(params, theta, r, dr);
    distorted = Vec2(ray.x(), ray.y()) * (r / rho);
    return true;
  }

  bool unproject_ray(const double* params, const Vec2& distorted, Vec3& ray) const override {
    if (!parameters_within_bounds(params) || !distorted.allFinite()) {
      return false;
    }
    const Limits lim = limits(params);
    const double rd = distorted.norm();
    double theta = 0.0;
    if (!solve_angle(params, rd, lim.theta_max, theta)) {
      return false;
    }
    if (!(rd > 0.0)) {
      ray = Vec3(0.0, 0.0, 1.0);
      return true;
    }
    const double s = std::sin(theta) / rd;
    ray = Vec3(distorted.x() * s, distorted.y() * s, std::cos(theta));
    return true;
  }

 private:
  /// r(theta) and r'(theta).
  void profile(const double* params, double theta, double& r, double& dr) const {
    double b = 0.0;
    double db = 0.0;
    eval_base(base_, theta, b, db);
    double poly = 1.0;
    double dpoly = 0.0;
    double odd = theta;  // theta^(2i - 1)
    for (int i = 1; i <= kTerms; ++i) {
      const double k = params[i - 1];
      const double even = odd * theta;
      poly += k * even;
      dpoly += 2.0 * i * k * odd;
      odd = even * theta;
    }
    r = b * poly;
    dr = (db * poly) + (b * dpoly);
  }

  bool solve_angle(const double* params, double radius, double hi, double& theta) const {
    const auto fn = [&](double angle, double& value, double& slope) {
      profile(params, angle, value, slope);
    };
    return solve_increasing(fn, radius, hi, theta);
  }

  [[nodiscard]] Limits limits(const double* params) const {
    const double family = family_limit(base_);
    const auto steps = static_cast<int>(std::floor((family / kScanStep) + 1e-9));
    double last_good = 0.0;
    for (int i = 1; i <= steps; ++i) {
      const double theta = i * kScanStep;
      double r = 0.0;
      double dr = 0.0;
      profile(params, theta, r, dr);
      if (!std::isfinite(r) || r < kMinSlope * theta || dr < kMinSlope) {
        break;
      }
      last_good = theta;
    }
    Limits lim;
    lim.theta_max = last_good >= family - kScanStep ? family : kDomainSafety * last_good;
    lim.theta_planar = std::min(lim.theta_max, std::atan(kPlanarMaxRadius));
    double dr = 0.0;
    profile(params, lim.theta_planar, lim.r_planar, dr);
    return lim;
  }

  FisheyeBase base_;
  std::array<LensParamMeta, kTerms> metas_;
};

}  // namespace

std::unique_ptr<FisheyeLensModel> make_fisheye_lens_model(FisheyeBase base) {
  return std::make_unique<FisheyeModel>(base);
}

}  // namespace librecam
