#include "lens/anamorphic.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <span>
#include <string>
#include <string_view>
#include <utility>

namespace librecam {

namespace {

using Mat2 = Eigen::Matrix2d;

constexpr double kMaxRadius = 2.0;        // Cap on the undistorted validity radius.
constexpr double kScanStep = 0.05;        // Radial scan step for the validity horizon.
constexpr int kScanAngles = 16;           // Angular samples per scanned radius.
constexpr double kDomainSafety = 0.9;     // Fraction of the first bad radius that is kept.
constexpr double kJacobianMargin = 0.05;  // Required minimum desqueezed Jacobian determinant.
constexpr double kDistortedMargin = 1.1;  // Inflation of the sampled distorted radius.
constexpr double kMinSqueeze = 0.5;       // Bounds of the effective squeeze ratio.
constexpr double kMaxSqueeze = 3.0;
constexpr int kMaxNewtonIterations = 60;
constexpr double kNewtonTol = 1e-14;
constexpr double kTwoPi = 6.28318530717958647692;
constexpr std::size_t kMaxParams = kAnamorphicV2ParameterCount;

constexpr auto idx(AnamorphicParam p) {
  return static_cast<std::size_t>(p);
}

double cube(double v) {
  return v * v * v;
}

/// Parameters unpacked for the maths. The version 2 terms are zero for a version 1 lens.
struct Unpacked {
  double squeeze;
  double kx1, kx2, ky1, ky2;
  double cyl_x, cyl_y, axis_x, axis_y;
  double cx, cy;
  double kx3 = 0.0, ky3 = 0.0;
  double ex1 = 0.0, ex2 = 0.0, ex3 = 0.0;
  double ey1 = 0.0, ey2 = 0.0, ey3 = 0.0;
};

Unpacked unpack(const double* p, bool extended) {
  using P = AnamorphicParam;
  Unpacked a{
      .squeeze = anamorphic_effective_squeeze(p),
      .kx1 = p[idx(P::kKx1)],
      .kx2 = p[idx(P::kKx2)],
      .ky1 = p[idx(P::kKy1)],
      .ky2 = p[idx(P::kKy2)],
      .cyl_x = p[idx(P::kCylX)],
      .cyl_y = p[idx(P::kCylY)],
      .axis_x = p[idx(P::kAxisX)],
      .axis_y = p[idx(P::kAxisY)],
      .cx = p[idx(P::kCenterX)],
      .cy = p[idx(P::kCenterY)],
  };
  if (extended) {
    a.kx3 = p[idx(P::kKx3)];
    a.ky3 = p[idx(P::kKy3)];
    a.ex1 = p[idx(P::kEx1)];
    a.ex2 = p[idx(P::kEx2)];
    a.ex3 = p[idx(P::kEx3)];
    a.ey1 = p[idx(P::kEy1)];
    a.ey2 = p[idx(P::kEy2)];
    a.ey3 = p[idx(P::kEy3)];
  }
  return a;
}

/// The per-axis gains Px, Py of the offset q and their partial derivatives.
struct Gains {
  double px, py;            // Px, Py
  double dpx_dqx, dpx_dqy;  // dPx/dqx, dPx/dqy
  double dpy_dqx, dpy_dqy;  // dPy/dqx, dPy/dqy
};

Gains gains(const Unpacked& a, double qx, double qy) {
  const double qx2 = qx * qx;
  const double qy2 = qy * qy;
  const double r2 = qx2 + qy2;
  const double r4 = r2 * r2;
  Gains g{};
  g.px = 1.0 + (a.kx1 * r2) + (a.kx2 * r4) + (a.kx3 * r4 * r2) + (a.ex1 * qx2) + (a.ex2 * r2 * qx2) + (a.ex3 * qx2 * qx2);
  g.py = 1.0 + (a.ky1 * r2) + (a.ky2 * r4) + (a.ky3 * r4 * r2) + (a.ey1 * qy2) + (a.ey2 * r2 * qy2) + (a.ey3 * qy2 * qy2);
  // d(radial part)/dq_i = q_i * (2 k1 + 4 k2 r2 + 6 k3 r2^2).
  const double ax = (2.0 * a.kx1) + (4.0 * a.kx2 * r2) + (6.0 * a.kx3 * r4);
  const double ay = (2.0 * a.ky1) + (4.0 * a.ky2 * r2) + (6.0 * a.ky3 * r4);
  g.dpx_dqx = qx * (ax + (2.0 * a.ex1) + (2.0 * a.ex2 * (qx2 + r2)) + (4.0 * a.ex3 * qx2));
  g.dpx_dqy = qy * (ax + (2.0 * a.ex2 * qx2));
  g.dpy_dqx = qx * (ay + (2.0 * a.ey2 * qy2));
  g.dpy_dqy = qy * (ay + (2.0 * a.ey1) + (2.0 * a.ey2 * (qy2 + r2)) + (4.0 * a.ey3 * qy2));
  return g;
}

/// Desqueezed forward map F(u) = c + D(u - c), no domain checks.
Vec2 desqueezed(const Unpacked& a, const Vec2& u) {
  const double qx = u.x() - a.cx;
  const double qy = u.y() - a.cy;
  const Gains g = gains(a, qx, qy);
  return {a.cx + (qx * g.px) + (a.cyl_x * (cube(qx - a.axis_x) + cube(a.axis_x))),
          a.cy + (qy * g.py) + (a.cyl_y * (cube(qy - a.axis_y) + cube(a.axis_y)))};
}

/// Jacobian of D with respect to q (equal to the Jacobian of F with respect to u).
Mat2 desqueezed_jacobian(const Unpacked& a, const Vec2& u) {
  const double qx = u.x() - a.cx;
  const double qy = u.y() - a.cy;
  const Gains g = gains(a, qx, qy);
  Mat2 jac;
  jac(0, 0) = g.px + (qx * g.dpx_dqx) + (3.0 * a.cyl_x * (qx - a.axis_x) * (qx - a.axis_x));
  jac(0, 1) = qx * g.dpx_dqy;
  jac(1, 0) = qy * g.dpy_dqx;
  jac(1, 1) = g.py + (qy * g.dpy_dqy) + (3.0 * a.cyl_y * (qy - a.axis_y) * (qy - a.axis_y));
  return jac;
}

class AnamorphicLensModel final : public LensModel {
 public:
  explicit AnamorphicLensModel(int version)
      : version_(version), count_(version >= 2 ? kAnamorphicV2ParameterCount : kAnamorphicParameterCount) {
    using P = AnamorphicParam;
    metas_[idx(P::kSqueeze)] = {.name = "squeeze",
                                .unit = "ratio",
                                .default_value = 1.0,
                                .min_value = kMinSqueeze,
                                .max_value = kMaxSqueeze,
                                .default_prior_sigma = 0.05};
    metas_[idx(P::kSqueezeFocusSlope)] = {.name = "squeeze_focus_slope",
                                          .unit = "ratio*m",
                                          .default_value = 0.0,
                                          .min_value = -0.5,
                                          .max_value = 0.5,
                                          .default_prior_sigma = 0.01};
    metas_[idx(P::kSqueezeFocalSlope)] = {.name = "squeeze_focal_slope",
                                          .unit = "ratio/mm",
                                          .default_value = 0.0,
                                          .min_value = -0.01,
                                          .max_value = 0.01,
                                          .default_prior_sigma = 0.0005};
    metas_[idx(P::kFocusDistance)] = {.name = "focus_distance",
                                      .unit = "m",
                                      .default_value = 1000.0,
                                      .min_value = 0.2,
                                      .max_value = 100000.0,
                                      .default_prior_sigma = 1.0};
    metas_[idx(P::kFocalLength)] = {.name = "focal_length",
                                    .unit = "mm",
                                    .default_value = kAnamorphicReferenceFocalLengthMm,
                                    .min_value = 8.0,
                                    .max_value = 1000.0,
                                    .default_prior_sigma = 1.0};
    const std::array<std::pair<const char*, double>, 4> radial = {
        {{"kx1", 0.1}, {"kx2", 0.05}, {"ky1", 0.1}, {"ky2", 0.05}}};
    for (std::size_t i = 0; i < radial.size(); ++i) {
      metas_[idx(P::kKx1) + i] = {.name = radial[i].first,
                                  .unit = "dimensionless",
                                  .default_value = 0.0,
                                  .min_value = -1.0,
                                  .max_value = 1.0,
                                  .default_prior_sigma = radial[i].second};
    }
    metas_[idx(P::kCylX)] = {.name = "cyl_x",
                             .unit = "dimensionless",
                             .default_value = 0.0,
                             .min_value = -0.5,
                             .max_value = 0.5,
                             .default_prior_sigma = 0.02};
    metas_[idx(P::kCylY)] = {.name = "cyl_y",
                             .unit = "dimensionless",
                             .default_value = 0.0,
                             .min_value = -0.5,
                             .max_value = 0.5,
                             .default_prior_sigma = 0.02};
    metas_[idx(P::kAxisX)] = {.name = "axis_x",
                              .unit = "normalised",
                              .default_value = 0.0,
                              .min_value = -1.0,
                              .max_value = 1.0,
                              .default_prior_sigma = 0.05};
    metas_[idx(P::kAxisY)] = {.name = "axis_y",
                              .unit = "normalised",
                              .default_value = 0.0,
                              .min_value = -1.0,
                              .max_value = 1.0,
                              .default_prior_sigma = 0.05};
    metas_[idx(P::kCenterX)] = {.name = "cx",
                                .unit = "normalised",
                                .default_value = 0.0,
                                .min_value = -0.5,
                                .max_value = 0.5,
                                .default_prior_sigma = 0.01};
    metas_[idx(P::kCenterY)] = {.name = "cy",
                                .unit = "normalised",
                                .default_value = 0.0,
                                .min_value = -0.5,
                                .max_value = 0.5,
                                .default_prior_sigma = 0.01};
    const std::array<std::pair<const char*, double>, 8> shape = {{{"kx3", 0.02},
                                                                  {"ky3", 0.02},
                                                                  {"ex1", 0.05},
                                                                  {"ex2", 0.03},
                                                                  {"ex3", 0.03},
                                                                  {"ey1", 0.05},
                                                                  {"ey2", 0.03},
                                                                  {"ey3", 0.03}}};
    for (std::size_t i = 0; i < shape.size(); ++i) {
      metas_[idx(P::kKx3) + i] = {.name = shape[i].first,
                                  .unit = "dimensionless",
                                  .default_value = 0.0,
                                  .min_value = -1.0,
                                  .max_value = 1.0,
                                  .default_prior_sigma = shape[i].second};
    }
  }

  [[nodiscard]] std::string_view id() const override {
    return "anamorphic";
  }

  [[nodiscard]] int version() const override {
    return version_;
  }

  [[nodiscard]] int parameter_count() const override {
    return count_;
  }

  [[nodiscard]] std::span<const LensParamMeta> parameters() const override {
    return {metas_.data(), static_cast<std::size_t>(count_)};
  }

  ValidityDomain validity_domain(const double* params) const override {
    if (params == nullptr || !squeeze_ok(params)) {
      return ValidityDomain{};
    }
    // The scan below depends only on the parameter values, and distort() asks for it once for every point at every
    // solver iteration: remember the last answer. It is kept per thread, so the model stays safe to share.
    thread_local std::array<double, kMaxParams> cached_key{};
    thread_local int cached_count = 0;
    thread_local ValidityDomain cached_value{};
    if (cached_count == count_ && std::equal(cached_key.begin(), cached_key.begin() + count_, params)) {
      return cached_value;
    }
    cached_value = scan_validity_domain(params);
    std::copy(params, params + count_, cached_key.begin());
    cached_count = count_;
    return cached_value;
  }

  /// The radial and angular scan for the largest disc on which the lens map stays invertible.
  [[nodiscard]] ValidityDomain scan_validity_domain(const double* params) const {
    const Unpacked a = unpack(params, extended());
    double last_good = 0.0;
    double max_d = 0.0;
    bool bad = false;
    for (int step = 1; step * kScanStep <= kMaxRadius + 1e-12 && !bad; ++step) {
      const double r = step * kScanStep;
      double ring_max_d = 0.0;
      for (int k = 0; k < kScanAngles; ++k) {
        const double phi = kTwoPi * k / kScanAngles;
        const Vec2 u(r * std::cos(phi), r * std::sin(phi));
        const double det = desqueezed_jacobian(a, u).determinant();
        const Vec2 f = desqueezed(a, u);
        if (!(det > kJacobianMargin) || !f.allFinite()) {
          bad = true;
          break;
        }
        ring_max_d = std::max(ring_max_d, Vec2(f.x() / a.squeeze, f.y()).norm());
      }
      if (!bad) {
        last_good = r;
        max_d = std::max(max_d, ring_max_d);
      }
    }
    if (last_good <= 0.0) {
      return ValidityDomain{};
    }
    // Keep the safety factor only when the scan stopped early; distorted radius covers the
    // sampled rings, which are all at or inside the kept radius.
    const double max_u = last_good >= kMaxRadius - 1e-9 ? kMaxRadius : kDomainSafety * last_good;
    return ValidityDomain{
        .max_undistorted_radius = max_u,
        .max_distorted_radius = kDistortedMargin * max_d,
        .max_angle_rad = std::atan(max_u),
    };
  }

  bool distort(const double* params, const Vec2& undistorted, Vec2& distorted, double* d_params = nullptr,
               double* d_point = nullptr) const override {
    if (!is_valid_undistorted(params, undistorted)) {
      return false;
    }
    const Unpacked a = unpack(params, extended());
    const Vec2 f = desqueezed(a, undistorted);
    distorted = {f.x() / a.squeeze, f.y()};

    if (d_params != nullptr || d_point != nullptr) {
      const Mat2 jac = desqueezed_jacobian(a, undistorted);
      if (d_point != nullptr) {
        d_point[0] = jac(0, 0) / a.squeeze;
        d_point[1] = jac(0, 1) / a.squeeze;
        d_point[2] = jac(1, 0);
        d_point[3] = jac(1, 1);
      }
      if (d_params != nullptr) {
        fill_param_jacobian(params, a, undistorted, f, jac, d_params);
      }
    }
    return true;
  }

  bool undistort(const double* params, const Vec2& distorted, Vec2& undistorted) const override {
    if (!is_valid_distorted(params, distorted)) {
      return false;
    }
    const Unpacked a = unpack(params, extended());
    const double max_u = validity_domain(params).max_undistorted_radius;
    const Vec2 target(distorted.x() * a.squeeze, distorted.y());  // Desqueezed target of F.
    Vec2 u = target;
    if (u.norm() > max_u) {
      u *= max_u / u.norm();
    }
    for (int iter = 0; iter < kMaxNewtonIterations; ++iter) {
      const Vec2 residual = desqueezed(a, u) - target;
      if (residual.norm() < kNewtonTol) {
        undistorted = u;
        return true;
      }
      const Mat2 jac = desqueezed_jacobian(a, u);
      if (!(jac.determinant() > 1e-12)) {
        return false;
      }
      u -= jac.inverse() * residual;
      if (!u.allFinite()) {
        return false;
      }
      if (u.norm() > max_u) {
        u *= max_u / u.norm();
      }
    }
    if ((desqueezed(a, u) - target).norm() < 1e-12) {
      undistorted = u;
      return true;
    }
    return false;
  }

 private:
  [[nodiscard]] bool extended() const {
    return version_ >= 2;
  }

  static bool squeeze_ok(const double* params) {
    const double s = anamorphic_effective_squeeze(params);
    return std::isfinite(s) && s >= kMinSqueeze && s <= kMaxSqueeze;
  }

  /// Row-major 2 x parameter_count() parameter Jacobian of the distorted point.
  void fill_param_jacobian(const double* params, const Unpacked& a, const Vec2& u, const Vec2& f, const Mat2& jac,
                           double* out) const {
    using P = AnamorphicParam;
    const auto n = static_cast<std::size_t>(count_);
    std::fill(out, out + (2U * n), 0.0);
    double* row_x = out;
    double* row_y = out + n;

    const double qx = u.x() - a.cx;
    const double qy = u.y() - a.cy;
    const double r2 = qx * qx + qy * qy;
    const double inv_s = 1.0 / a.squeeze;

    // Squeeze and its dependence on focus distance and focal length (x row only).
    const double ds_dsqueeze_chain = -f.x() * inv_s * inv_s;
    const double slope_focus = params[idx(P::kSqueezeFocusSlope)];
    const double slope_focal = params[idx(P::kSqueezeFocalSlope)];
    const double focus = params[idx(P::kFocusDistance)];
    const double focal = params[idx(P::kFocalLength)];
    row_x[idx(P::kSqueeze)] = ds_dsqueeze_chain;
    row_x[idx(P::kSqueezeFocusSlope)] = ds_dsqueeze_chain / focus;
    row_x[idx(P::kSqueezeFocalSlope)] = ds_dsqueeze_chain * (focal - kAnamorphicReferenceFocalLengthMm);
    row_x[idx(P::kFocusDistance)] = ds_dsqueeze_chain * (-slope_focus / (focus * focus));
    row_x[idx(P::kFocalLength)] = ds_dsqueeze_chain * slope_focal;

    // Per-axis radial polynomials.
    row_x[idx(P::kKx1)] = qx * r2 * inv_s;
    row_x[idx(P::kKx2)] = qx * r2 * r2 * inv_s;
    row_y[idx(P::kKy1)] = qy * r2;
    row_y[idx(P::kKy2)] = qy * r2 * r2;

    // Cylindrical terms and their decentred axes.
    row_x[idx(P::kCylX)] = (cube(qx - a.axis_x) + cube(a.axis_x)) * inv_s;
    row_y[idx(P::kCylY)] = cube(qy - a.axis_y) + cube(a.axis_y);
    row_x[idx(P::kAxisX)] = a.cyl_x * 3.0 * ((a.axis_x * a.axis_x) - ((qx - a.axis_x) * (qx - a.axis_x))) * inv_s;
    row_y[idx(P::kAxisY)] = a.cyl_y * 3.0 * ((a.axis_y * a.axis_y) - ((qy - a.axis_y) * (qy - a.axis_y)));

    // Optical centre: d = S (c + D(u - c)), so dD/dc = -dD/dq.
    row_x[idx(P::kCenterX)] = (1.0 - jac(0, 0)) * inv_s;
    row_x[idx(P::kCenterY)] = -jac(0, 1) * inv_s;
    row_y[idx(P::kCenterX)] = -jac(1, 0);
    row_y[idx(P::kCenterY)] = 1.0 - jac(1, 1);

    if (extended()) {
      const double qx2 = qx * qx;
      const double qy2 = qy * qy;
      const double r6 = r2 * r2 * r2;
      row_x[idx(P::kKx3)] = qx * r6 * inv_s;
      row_x[idx(P::kEx1)] = qx * qx2 * inv_s;
      row_x[idx(P::kEx2)] = qx * qx2 * r2 * inv_s;
      row_x[idx(P::kEx3)] = qx * qx2 * qx2 * inv_s;
      row_y[idx(P::kKy3)] = qy * r6;
      row_y[idx(P::kEy1)] = qy * qy2;
      row_y[idx(P::kEy2)] = qy * qy2 * r2;
      row_y[idx(P::kEy3)] = qy * qy2 * qy2;
    }
  }

  int version_ = 1;
  int count_ = kAnamorphicParameterCount;
  std::array<LensParamMeta, kMaxParams> metas_{};
};

}  // namespace

double anamorphic_effective_squeeze(const double* params) {
  if (params == nullptr) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  using P = AnamorphicParam;
  return params[idx(P::kSqueeze)] + (params[idx(P::kSqueezeFocusSlope)] / params[idx(P::kFocusDistance)]) +
         (params[idx(P::kSqueezeFocalSlope)] * (params[idx(P::kFocalLength)] - kAnamorphicReferenceFocalLengthMm));
}

std::unique_ptr<LensModel> make_anamorphic_lens_model(int version) {
  return std::make_unique<AnamorphicLensModel>(version >= 2 ? 2 : 1);
}

}  // namespace librecam
