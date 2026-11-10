#include "lens/tilt_shift.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace librecam {

namespace {

using Mat2 = Eigen::Matrix2d;
using Mat3 = Eigen::Matrix3d;

constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kMaxRadius = 4.0;       // Cap on the stage validity radius.
constexpr double kMinZ = 0.1;            // Minimum rotated depth w_z accepted by the stage.
constexpr double kDomainSafety = 0.95;   // Fraction of a limiting radius that is kept.
constexpr double kImageSlack = 1.02;     // Margin on the sampled circumscribed radius.
constexpr int kBoundarySamples = 64;     // Angular samples for the circumscribed radius.
constexpr int kScanAngles = 16;          // Angular samples for the composed validity scan.
constexpr int kBisectionSteps = 14;      // Radius bisection steps for the composed domain.
constexpr double kScanFloor = 1e-6;      // Smallest radius the composed scan must accept.
constexpr int kMaxComponentParams = 32;  // Largest component parameter count a Composed accepts.
// Rows (2) x kMaxComponentParams, as an array extent.
constexpr std::size_t kDerivativeBufferSize = 64;
static_assert(kDerivativeBufferSize == 2U * static_cast<std::size_t>(kMaxComponentParams));

/// Largest |d| over the image of the circle |u| = radius, inflated by `kImageSlack`.
/// `forward(u, d)` returns false for rejected points, which are skipped.
template <typename Forward>
double circumscribed_radius(double radius, const Forward& forward) {
  double best = 0.0;
  for (int i = 0; i < kBoundarySamples; ++i) {
    const double theta = (kTwoPi * static_cast<double>(i)) / static_cast<double>(kBoundarySamples);
    Vec2 d = Vec2::Zero();
    if (forward(Vec2(radius * std::cos(theta), radius * std::sin(theta)), d)) {
      best = std::max(best, d.norm());
    }
  }
  return kImageSlack * best;
}

/// Rotation R = Rx(tilt_x) * Ry(tilt_y) and its partial derivatives.
struct Rotation {
  Mat3 r;
  Mat3 d_tilt_x;
  Mat3 d_tilt_y;
};

Rotation make_rotation(double tilt_x, double tilt_y) {
  const double cx = std::cos(tilt_x);
  const double sx = std::sin(tilt_x);
  const double cy = std::cos(tilt_y);
  const double sy = std::sin(tilt_y);
  Mat3 rx;
  rx << 1.0, 0.0, 0.0, 0.0, cx, -sx, 0.0, sx, cx;
  Mat3 d_rx;
  d_rx << 0.0, 0.0, 0.0, 0.0, -sx, -cx, 0.0, cx, -sx;
  Mat3 ry;
  ry << cy, 0.0, sy, 0.0, 1.0, 0.0, -sy, 0.0, cy;
  Mat3 d_ry;
  d_ry << -sy, 0.0, cy, 0.0, 0.0, 0.0, -cy, 0.0, -sy;
  return Rotation{.r = rx * ry, .d_tilt_x = d_rx * ry, .d_tilt_y = rx * d_ry};
}

constexpr std::size_t idx(TiltShiftParam p) {
  return static_cast<std::size_t>(p);
}

class TiltShiftLensModel final : public LensModel {
 public:
  TiltShiftLensModel() {
    const auto tilt = [](const char* name) {
      return LensParamMeta{.name = name,
                           .unit = "rad",
                           .default_value = 0.0,
                           .min_value = -0.5,
                           .max_value = 0.5,
                           .default_prior_sigma = 0.01};
    };
    const auto shift = [](const char* name) {
      return LensParamMeta{.name = name,
                           .unit = "normalised",
                           .default_value = 0.0,
                           .min_value = -0.5,
                           .max_value = 0.5,
                           .default_prior_sigma = 0.01};
    };
    metas_[idx(TiltShiftParam::kTiltX)] = tilt("tilt_x");
    metas_[idx(TiltShiftParam::kTiltY)] = tilt("tilt_y");
    metas_[idx(TiltShiftParam::kShiftX)] = shift("shift_x");
    metas_[idx(TiltShiftParam::kShiftY)] = shift("shift_y");
  }

  [[nodiscard]] std::string_view id() const override {
    return "tilt_shift";
  }

  [[nodiscard]] int version() const override {
    return 1;
  }

  [[nodiscard]] int parameter_count() const override {
    return kTiltShiftParameterCount;
  }

  [[nodiscard]] std::span<const LensParamMeta> parameters() const override {
    return {metas_.data(), metas_.size()};
  }

  ValidityDomain validity_domain(const double* params) const override {
    if (params == nullptr) {
      return ValidityDomain{};
    }
    const Rotation rot =
        make_rotation(params[idx(TiltShiftParam::kTiltX)], params[idx(TiltShiftParam::kTiltY)]);
    // w_z = a . (x, y) + c must stay above kMinZ: |u| <= (c - kMinZ) / |a|.
    const double c = rot.r(2, 2);
    const double a = std::hypot(rot.r(2, 0), rot.r(2, 1));
    double max_u = kMaxRadius;
    if (a > 1e-12) {
      max_u = std::min(kMaxRadius, kDomainSafety * std::max(c - kMinZ, 0.0) / a);
    }
    if (!(max_u > 0.0)) {
      return ValidityDomain{};
    }
    const double max_d = circumscribed_radius(
        max_u, [&](const Vec2& u, Vec2& d) { return forward(params, u, d, nullptr, nullptr); });
    return ValidityDomain{
        .max_undistorted_radius = max_u,
        .max_distorted_radius = max_d,
        .max_angle_rad = std::atan(max_u),
    };
  }

  [[nodiscard]] bool is_valid_distorted(const double* params,
                                        const Vec2& distorted) const override {
    if (!parameters_within_bounds(params)) {
      return false;
    }
    Vec2 u = Vec2::Zero();
    return invert(params, validity_domain(params), distorted, u);
  }

  bool distort(const double* params, const Vec2& undistorted, Vec2& distorted,
               double* d_params = nullptr, double* d_point = nullptr) const override {
    if (!is_valid_undistorted(params, undistorted)) {
      return false;
    }
    return forward(params, undistorted, distorted, d_params, d_point);
  }

  bool undistort(const double* params, const Vec2& distorted, Vec2& undistorted) const override {
    if (!parameters_within_bounds(params)) {
      return false;
    }
    return invert(params, validity_domain(params), distorted, undistorted);
  }

 private:
  /// Homography without any domain check beyond the depth margin.
  static bool forward(const double* params, const Vec2& u, Vec2& d, double* d_params,
                      double* d_point) {
    const Rotation rot =
        make_rotation(params[idx(TiltShiftParam::kTiltX)], params[idx(TiltShiftParam::kTiltY)]);
    const Eigen::Vector3d p(u.x(), u.y(), 1.0);
    const Eigen::Vector3d w = rot.r * p;
    if (!(w.z() >= kMinZ) || !w.allFinite()) {
      return false;
    }
    d = Vec2(w.x() / w.z() + params[idx(TiltShiftParam::kShiftX)],
             w.y() / w.z() + params[idx(TiltShiftParam::kShiftY)]);
    if (d_params == nullptr && d_point == nullptr) {
      return true;
    }
    // dd/dw = (1 / w_z) [1 0 -w_x/w_z; 0 1 -w_y/w_z].
    Eigen::Matrix<double, 2, 3> dd_dw;
    dd_dw << 1.0, 0.0, -w.x() / w.z(), 0.0, 1.0, -w.y() / w.z();
    dd_dw /= w.z();
    if (d_params != nullptr) {
      const Vec2 d_tx = dd_dw * (rot.d_tilt_x * p);
      const Vec2 d_ty = dd_dw * (rot.d_tilt_y * p);
      constexpr auto kCount = static_cast<std::size_t>(kTiltShiftParameterCount);
      for (std::size_t row = 0; row < 2; ++row) {
        const auto r = static_cast<Eigen::Index>(row);
        d_params[(row * kCount) + idx(TiltShiftParam::kTiltX)] = d_tx[r];
        d_params[(row * kCount) + idx(TiltShiftParam::kTiltY)] = d_ty[r];
        d_params[(row * kCount) + idx(TiltShiftParam::kShiftX)] = row == 0 ? 1.0 : 0.0;
        d_params[(row * kCount) + idx(TiltShiftParam::kShiftY)] = row == 1 ? 1.0 : 0.0;
      }
    }
    if (d_point != nullptr) {
      const Mat2 jac = dd_dw * rot.r.leftCols<2>();
      d_point[0] = jac(0, 0);
      d_point[1] = jac(0, 1);
      d_point[2] = jac(1, 0);
      d_point[3] = jac(1, 1);
    }
    return true;
  }

  /// Closed-form inverse; succeeds only if `distorted` lies in the domain and maps back into it.
  static bool invert(const double* params, const ValidityDomain& dom, const Vec2& distorted,
                     Vec2& undistorted) {
    if (!dom.contains_distorted(distorted)) {
      return false;
    }
    const Rotation rot =
        make_rotation(params[idx(TiltShiftParam::kTiltX)], params[idx(TiltShiftParam::kTiltY)]);
    const Eigen::Vector3d e(distorted.x() - params[idx(TiltShiftParam::kShiftX)],
                            distorted.y() - params[idx(TiltShiftParam::kShiftY)], 1.0);
    const Eigen::Vector3d q = rot.r.transpose() * e;
    if (!(q.z() > 0.0)) {
      return false;
    }
    const Vec2 u(q.x() / q.z(), q.y() / q.z());
    if (!dom.contains_undistorted(u)) {
      return false;
    }
    undistorted = u;
    return true;
  }

  std::array<LensParamMeta, kTiltShiftParameterCount> metas_;
};

class ComposedLensModel final : public LensModel {
 public:
  ComposedLensModel(std::shared_ptr<const LensModel> stage, std::shared_ptr<const LensModel> lens)
      : stage_(std::move(stage)),
        lens_(std::move(lens)),
        stage_count_(stage_->parameter_count()),
        lens_count_(lens_->parameter_count()),
        id_("composed(" + std::string(stage_->id()) + "," + std::string(lens_->id()) + ")") {
    const auto stage_metas = stage_->parameters();
    const auto lens_metas = lens_->parameters();
    metas_.reserve(stage_metas.size() + lens_metas.size());
    metas_.insert(metas_.end(), stage_metas.begin(), stage_metas.end());
    metas_.insert(metas_.end(), lens_metas.begin(), lens_metas.end());
  }

  [[nodiscard]] std::string_view id() const override {
    return id_;
  }

  [[nodiscard]] int version() const override {
    return 1;
  }

  [[nodiscard]] int parameter_count() const override {
    return stage_count_ + lens_count_;
  }

  [[nodiscard]] std::span<const LensParamMeta> parameters() const override {
    return {metas_.data(), metas_.size()};
  }

  ValidityDomain validity_domain(const double* params) const override {
    if (params == nullptr) {
      return ValidityDomain{};
    }
    const ValidityDomain lens_dom = lens_->validity_domain(lens_params(params));
    const double hi = lens_dom.max_undistorted_radius;
    if (!(hi > 0.0)) {
      return ValidityDomain{};
    }
    double max_u = hi;
    double max_angle = lens_dom.max_angle_rad;
    if (!accepts_circle(params, hi)) {
      // The stage limits the domain: bisect for the largest accepted radius.
      if (!accepts_circle(params, kScanFloor)) {
        return ValidityDomain{};
      }
      double lo = kScanFloor;
      double up = hi;
      for (int i = 0; i < kBisectionSteps; ++i) {
        const double mid = 0.5 * (lo + up);
        (accepts_circle(params, mid) ? lo : up) = mid;
      }
      max_u = kDomainSafety * lo;
      max_angle = std::atan(max_u);
    }
    const double max_d = circumscribed_radius(
        max_u, [&](const Vec2& u, Vec2& d) { return forward(params, u, d, nullptr, nullptr); });
    if (!(max_d > 0.0)) {
      return ValidityDomain{};
    }
    return ValidityDomain{
        .max_undistorted_radius = max_u,
        .max_distorted_radius = max_d,
        .max_angle_rad = max_angle,
    };
  }

  [[nodiscard]] bool is_valid_distorted(const double* params,
                                        const Vec2& distorted) const override {
    if (!parameters_within_bounds(params)) {
      return false;
    }
    Vec2 u = Vec2::Zero();
    return invert(params, validity_domain(params), distorted, u);
  }

  bool distort(const double* params, const Vec2& undistorted, Vec2& distorted,
               double* d_params = nullptr, double* d_point = nullptr) const override {
    if (!is_valid_undistorted(params, undistorted)) {
      return false;
    }
    return forward(params, undistorted, distorted, d_params, d_point);
  }

  bool undistort(const double* params, const Vec2& distorted, Vec2& undistorted) const override {
    if (!parameters_within_bounds(params)) {
      return false;
    }
    return invert(params, validity_domain(params), distorted, undistorted);
  }

 private:
  [[nodiscard]] const double* lens_params(const double* params) const {
    return params + stage_count_;
  }

  /// True if every sampled point of the circle of `radius` passes both components.
  [[nodiscard]] bool accepts_circle(const double* params, double radius) const {
    for (int i = 0; i < kScanAngles; ++i) {
      const double theta = (kTwoPi * static_cast<double>(i)) / static_cast<double>(kScanAngles);
      Vec2 d = Vec2::Zero();
      if (!forward(params, Vec2(radius * std::cos(theta), radius * std::sin(theta)), d, nullptr,
                   nullptr)) {
        return false;
      }
    }
    return true;
  }

  /// stage(lens(u)) with chain-rule Jacobians; each component enforces its own domain.
  bool forward(const double* params, const Vec2& u, Vec2& d, double* d_params,
               double* d_point) const {
    const bool want_jacobian = d_params != nullptr || d_point != nullptr;
    std::array<double, kDerivativeBufferSize> lens_dp{};
    std::array<double, kDerivativeBufferSize> stage_dp{};
    std::array<double, 4> lens_dpt{};
    std::array<double, 4> stage_dpt{};
    Vec2 v = Vec2::Zero();
    if (!lens_->distort(lens_params(params), u, v, want_jacobian ? lens_dp.data() : nullptr,
                        want_jacobian ? lens_dpt.data() : nullptr)) {
      return false;
    }
    if (!stage_->distort(params, v, d, want_jacobian ? stage_dp.data() : nullptr,
                         want_jacobian ? stage_dpt.data() : nullptr)) {
      return false;
    }
    if (!want_jacobian) {
      return true;
    }
    const Mat2 js =
        Eigen::Map<const Eigen::Matrix<double, 2, 2, Eigen::RowMajor>>(stage_dpt.data());
    if (d_point != nullptr) {
      const Mat2 jl =
          Eigen::Map<const Eigen::Matrix<double, 2, 2, Eigen::RowMajor>>(lens_dpt.data());
      const Mat2 jc = js * jl;
      d_point[0] = jc(0, 0);
      d_point[1] = jc(0, 1);
      d_point[2] = jc(1, 0);
      d_point[3] = jc(1, 1);
    }
    if (d_params != nullptr) {
      const auto total = static_cast<std::size_t>(parameter_count());
      const auto ns = static_cast<std::size_t>(stage_count_);
      const auto nl = static_cast<std::size_t>(lens_count_);
      for (std::size_t row = 0; row < 2; ++row) {
        for (std::size_t i = 0; i < ns; ++i) {
          d_params[(row * total) + i] = stage_dp[(row * ns) + i];
        }
        for (std::size_t j = 0; j < nl; ++j) {
          d_params[(row * total) + ns + j] =
              (js(static_cast<Eigen::Index>(row), 0) * lens_dp[j]) +
              (js(static_cast<Eigen::Index>(row), 1) * lens_dp[nl + j]);
        }
      }
    }
    return true;
  }

  /// lens^-1(stage^-1(d)); succeeds only if `distorted` lies in the composed domain and maps
  /// back into it.
  bool invert(const double* params, const ValidityDomain& dom, const Vec2& distorted,
              Vec2& undistorted) const {
    if (!dom.contains_distorted(distorted)) {
      return false;
    }
    Vec2 v = Vec2::Zero();
    Vec2 u = Vec2::Zero();
    if (!stage_->undistort(params, distorted, v) || !lens_->undistort(lens_params(params), v, u) ||
        !dom.contains_undistorted(u)) {
      return false;
    }
    undistorted = u;
    return true;
  }

  std::shared_ptr<const LensModel> stage_;
  std::shared_ptr<const LensModel> lens_;
  int stage_count_;
  int lens_count_;
  std::string id_;
  std::vector<LensParamMeta> metas_;
};

}  // namespace

std::unique_ptr<LensModel> make_tilt_shift_lens_model() {
  return std::make_unique<TiltShiftLensModel>();
}

Result<std::unique_ptr<LensModel>> make_composed_lens_model(std::shared_ptr<const LensModel> stage,
                                                            std::shared_ptr<const LensModel> lens) {
  if (stage == nullptr || lens == nullptr) {
    return Error{"composed lens model requires a stage and a lens"};
  }
  if (stage->parameter_count() > kMaxComponentParams ||
      lens->parameter_count() > kMaxComponentParams) {
    return Error{"composed lens model components may have at most " +
                 std::to_string(kMaxComponentParams) + " parameters"};
  }
  return std::unique_ptr<LensModel>(
      std::make_unique<ComposedLensModel>(std::move(stage), std::move(lens)));
}

}  // namespace librecam
