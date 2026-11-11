#include "lens/smooth_warp.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <string>
#include <string_view>

namespace librecam {

namespace {

constexpr double kMaxControl = 0.5;  // Bound on a control, normalised units.
constexpr int kRadialSteps = 24;
constexpr int kAngularSteps = 24;
constexpr double kDomainSafety = 0.9;
constexpr double kMinDeterminant = 0.25;
constexpr int kNewtonIterations = 60;
constexpr double kNewtonTolerance = 1e-15;

// The 4 x 4 controls around a point with their weights and the weights' derivatives with respect
// to the normalised coordinates.
struct Stencil {
  int i0 = 0;  // First control column.
  int j0 = 0;  // First control row.
  std::array<double, 4> wx{};
  std::array<double, 4> wy{};
  std::array<double, 4> dwx{};
  std::array<double, 4> dwy{};
};

void basis(double s, std::array<double, 4>& w, std::array<double, 4>& dw) {
  const double s2 = s * s;
  const double s3 = s2 * s;
  const double r = 1.0 - s;
  w = {r * r * r / 6.0, (3.0 * s3 - 6.0 * s2 + 4.0) / 6.0,
       (-3.0 * s3 + 3.0 * s2 + 3.0 * s + 1.0) / 6.0, s3 / 6.0};
  dw = {-0.5 * r * r, 0.5 * (3.0 * s2 - 4.0 * s), 0.5 * (-3.0 * s2 + 2.0 * s + 1.0), 0.5 * s2};
}

Stencil make_stencil(int grid, double extent, const Vec2& u) {
  Stencil s;
  const double scale = (grid - 3) / (2.0 * extent);
  const double segments = grid - 3;
  const auto locate = [&](double x, int& first, std::array<double, 4>& w,
                          std::array<double, 4>& dw) {
    const double t = std::clamp((x + extent) * scale, 0.0, segments - 1e-12);
    first = std::min(static_cast<int>(t), grid - 4);
    basis(t - first, w, dw);
    for (double& v : dw) {
      v *= scale;
    }
  };
  locate(u.x(), s.i0, s.wx, s.dwx);
  locate(u.y(), s.j0, s.wy, s.dwy);
  return s;
}

class SmoothWarpLensModel final : public LensModel {
 public:
  SmoothWarpLensModel(int grid, double extent) : grid_(grid), extent_(extent) {
    const int count = 2 * grid * grid;
    metas_.reserve(static_cast<std::size_t>(count));
    for (int axis = 0; axis < 2; ++axis) {
      for (int j = 0; j < grid; ++j) {
        for (int i = 0; i < grid; ++i) {
          metas_.push_back(LensParamMeta{.name = std::string(axis == 0 ? "cx" : "cy") + "_" +
                                                 std::to_string(j) + "_" + std::to_string(i),
                                         .unit = "normalised",
                                         .default_value = 0.0,
                                         .min_value = -kMaxControl,
                                         .max_value = kMaxControl,
                                         .default_prior_sigma = kSmoothWarpDefaultPriorSigma});
        }
      }
    }
  }

  [[nodiscard]] std::string_view id() const override {
    return "smooth_warp";
  }

  [[nodiscard]] int version() const override {
    return 1;
  }

  [[nodiscard]] int parameter_count() const override {
    return 2 * grid_ * grid_;
  }

  [[nodiscard]] std::span<const LensParamMeta> parameters() const override {
    return metas_;
  }

  ValidityDomain validity_domain(const double* params) const override {
    if (params == nullptr) {
      return ValidityDomain{};
    }
    int good = 0;
    for (int k = 1; k <= kRadialSteps && good == k - 1; ++k) {
      const double r = extent_ * k / kRadialSteps;
      bool folds = false;
      for (int a = 0; a < kAngularSteps && !folds; ++a) {
        const double angle = 2.0 * std::numbers::pi * a / kAngularSteps;
        const Vec2 u(r * std::cos(angle), r * std::sin(angle));
        Vec2 shift;
        std::array<double, 4> jac{};
        evaluate(params, u, shift, jac.data(), nullptr);
        const double det = ((1.0 + jac[0]) * (1.0 + jac[3])) - (jac[1] * jac[2]);
        folds = !(det >= kMinDeterminant) || !shift.allFinite();
      }
      if (!folds) {
        good = k;
      }
    }
    const double max_u = good == 0 ? 0.01 * extent_ : kDomainSafety * extent_ * good / kRadialSteps;
    double max_d = max_u;
    for (int a = 0; a < kAngularSteps; ++a) {
      const double angle = 2.0 * std::numbers::pi * a / kAngularSteps;
      const Vec2 u(max_u * std::cos(angle), max_u * std::sin(angle));
      Vec2 shift;
      evaluate(params, u, shift, nullptr, nullptr);
      max_d = std::min(max_d, (u + shift).norm());
    }
    return ValidityDomain{.max_undistorted_radius = max_u,
                          .max_distorted_radius = max_d,
                          .max_angle_rad = std::atan(max_u)};
  }

  bool distort(const double* params, const Vec2& undistorted, Vec2& distorted,
               double* d_params = nullptr, double* d_point = nullptr) const override {
    if (!is_valid_undistorted(params, undistorted)) {
      return false;
    }
    Vec2 shift;
    std::array<double, 4> jac{};
    evaluate(params, undistorted, shift, jac.data(), d_params);
    distorted = undistorted + shift;
    if (d_point != nullptr) {
      d_point[0] = 1.0 + jac[0];
      d_point[1] = jac[1];
      d_point[2] = jac[2];
      d_point[3] = 1.0 + jac[3];
    }
    return true;
  }

  bool undistort(const double* params, const Vec2& distorted, Vec2& undistorted) const override {
    if (!distorted.allFinite() || !parameters_within_bounds(params) ||
        !validity_domain(params).contains_distorted(distorted)) {
      return false;
    }
    Vec2 u = distorted;
    for (int iteration = 0; iteration < kNewtonIterations; ++iteration) {
      Vec2 shift;
      std::array<double, 4> jac{};
      evaluate(params, u, shift, jac.data(), nullptr);
      const Vec2 error = u + shift - distorted;
      if (error.norm() <= kNewtonTolerance * std::max(1.0, u.norm())) {
        undistorted = u;
        return true;
      }
      Eigen::Matrix2d j;
      j << 1.0 + jac[0], jac[1], jac[2], 1.0 + jac[3];
      const double det = j.determinant();
      if (!(det > 1e-9)) {
        return false;
      }
      u -= j.inverse() * error;
      if (!u.allFinite()) {
        return false;
      }
    }
    Vec2 shift;
    evaluate(params, u, shift, nullptr, nullptr);
    if ((u + shift - distorted).norm() > 1e-12) {
      return false;
    }
    undistorted = u;
    return true;
  }

 private:
  [[nodiscard]] Stencil stencil(const Vec2& u) const {
    return make_stencil(grid_, extent_, u);
  }

  // The displacement at `u`, its Jacobian (row-major 2 x 2) and its derivative with respect to
  // the parameters (row-major 2 x parameter_count()), each optional.
  void evaluate(const double* params, const Vec2& u, Vec2& shift, double* d_point,
                double* d_params) const {
    const Stencil s = stencil(u);
    const int plane = grid_ * grid_;
    std::array<double, 2> value{};
    std::array<double, 4> jac{};
    if (d_params != nullptr) {
      std::fill_n(d_params, std::ptrdiff_t{2} * parameter_count(), 0.0);
    }
    for (int b = 0; b < 4; ++b) {
      for (int a = 0; a < 4; ++a) {
        const int index = ((s.j0 + b) * grid_) + s.i0 + a;
        const double w = s.wx[a] * s.wy[b];
        const double wdx = s.dwx[a] * s.wy[b];
        const double wdy = s.wx[a] * s.dwy[b];
        for (int axis = 0; axis < 2; ++axis) {
          const double c = params[(std::ptrdiff_t{axis} * plane) + index];
          value[static_cast<std::size_t>(axis)] += w * c;
          jac[std::size_t{2} * axis] += wdx * c;
          jac[(std::size_t{2} * axis) + 1] += wdy * c;
        }
        if (d_params != nullptr) {
          d_params[index] = w;
          d_params[parameter_count() + plane + index] = w;
        }
      }
    }
    shift = Vec2(value[0], value[1]);
    if (d_point != nullptr) {
      std::copy(jac.begin(), jac.end(), d_point);
    }
  }

  int grid_;
  double extent_;
  std::vector<LensParamMeta> metas_;
};

}  // namespace

Result<std::unique_ptr<LensModel>> make_smooth_warp_lens_model(int grid, double extent) {
  if (grid < kSmoothWarpMinGrid || grid > kSmoothWarpMaxGrid) {
    return Error{"smooth warp grid must be between " + std::to_string(kSmoothWarpMinGrid) +
                 " and " + std::to_string(kSmoothWarpMaxGrid)};
  }
  if (!(extent > 0.0) || !std::isfinite(extent)) {
    return Error{"smooth warp extent must be positive"};
  }
  return std::unique_ptr<LensModel>(std::make_unique<SmoothWarpLensModel>(grid, extent));
}

Result<Prior> smooth_warp_prior(int grid, double sigma) {
  if (grid < kSmoothWarpMinGrid || grid > kSmoothWarpMaxGrid || !(sigma > 0.0)) {
    return Error{"smooth warp prior needs a grid of 4..12 and a positive sigma"};
  }
  const int count = 2 * grid * grid;
  Prior prior;
  prior.value = Eigen::VectorXd::Zero(count);
  prior.covariance = Eigen::MatrixXd::Identity(count, count) * (sigma * sigma);
  prior.provenance = Provenance::kEstimated;
  return prior;
}

Result<std::vector<double>> fit_smooth_warp(int grid, double extent, std::span<const Vec2> at,
                                            std::span<const Vec2> base,
                                            std::span<const Vec2> target, const Prior& prior,
                                            double noise_sigma) {
  auto model = make_smooth_warp_lens_model(grid, extent);
  if (!model.ok()) {
    return model.error();
  }
  const int count = model.value()->parameter_count();
  if (at.size() != base.size() || at.size() != target.size() || at.empty()) {
    return Error{"smooth warp fit needs the same non-zero number of points, bases and targets"};
  }
  if (prior.value.size() != count || !validate_prior(prior).ok() || !(noise_sigma > 0.0)) {
    return Error{"smooth warp fit needs a valid prior of the right size and a positive noise"};
  }
  // The weights of the controls at a point are the same for both axes, so the normal matrix is
  // block diagonal, M for x and for y; the prior adds its information on top.
  const int plane = grid * grid;
  Eigen::MatrixXd m = Eigen::MatrixXd::Zero(plane, plane);
  Eigen::VectorXd bx = Eigen::VectorXd::Zero(plane);
  Eigen::VectorXd by = Eigen::VectorXd::Zero(plane);
  for (std::size_t n = 0; n < at.size(); ++n) {
    const Stencil s = make_stencil(grid, extent, at[n]);
    const Vec2 residual = target[n] - base[n];
    std::array<int, 16> index{};
    std::array<double, 16> w{};
    for (int b = 0; b < 4; ++b) {
      for (int a = 0; a < 4; ++a) {
        index[(4 * b) + a] = ((s.j0 + b) * grid) + s.i0 + a;
        w[(4 * b) + a] = s.wx[a] * s.wy[b];
      }
    }
    for (int p = 0; p < 16; ++p) {
      bx(index[p]) += w[p] * residual.x();
      by(index[p]) += w[p] * residual.y();
      for (int q = 0; q < 16; ++q) {
        m(index[p], index[q]) += w[p] * w[q];
      }
    }
  }
  const double inverse_noise = 1.0 / (noise_sigma * noise_sigma);
  Eigen::MatrixXd system = prior.confidence * prior.covariance.inverse();
  Eigen::VectorXd rhs = system * prior.value;
  system.topLeftCorner(plane, plane) += inverse_noise * m;
  system.bottomRightCorner(plane, plane) += inverse_noise * m;
  rhs.head(plane) += inverse_noise * bx;
  rhs.tail(plane) += inverse_noise * by;
  const Eigen::LDLT<Eigen::MatrixXd> solver(system);
  if (solver.info() != Eigen::Success) {
    return Error{"smooth warp fit failed to factorise"};
  }
  const Eigen::VectorXd solution = solver.solve(rhs);
  if (!solution.allFinite()) {
    return Error{"smooth warp fit is not finite"};
  }
  return std::vector<double>(solution.data(), solution.data() + count);
}

}  // namespace librecam
