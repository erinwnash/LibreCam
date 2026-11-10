#include "librecam/lens_residual.hpp"

#include <array>
#include <cstring>
#include <utility>

namespace librecam {

namespace {

Eigen::Matrix3d hat(const Vec3& a) {
  Eigen::Matrix3d m;
  m << 0.0, -a.z(), a.y(), a.z(), 0.0, -a.x(), -a.y(), a.x(), 0.0;
  return m;
}

}  // namespace

LensReprojectionCost::LensReprojectionCost(std::shared_ptr<const LensModel> model, Vec2 observed,
                                           double weight)
    : model_(std::move(model)), observed_(std::move(observed)), weight_(weight) {
  set_num_residuals(2);
  mutable_parameter_block_sizes()->assign({4, 3, 3, 4, model_->parameter_count()});
}

bool LensReprojectionCost::Evaluate(double const* const* parameters, double* residuals,
                                    double** jacobians) const {
  const Eigen::Quaterniond q(parameters[0][3], parameters[0][0], parameters[0][1],
                             parameters[0][2]);
  const Vec3 point(parameters[2][0], parameters[2][1], parameters[2][2]);
  const Vec3 t(parameters[1][0], parameters[1][1], parameters[1][2]);
  const Vec3 xc = q * point + t;
  if (xc.z() <= 1e-9) {
    return false;
  }
  const double* k = parameters[3];  // fx, fy, cx, cy
  const double* lens = parameters[4];
  const int n = model_->parameter_count();

  const Vec2 un(xc.x() / xc.z(), xc.y() / xc.z());
  const bool want_jacobians = jacobians != nullptr;
  std::array<double, 2 * static_cast<std::size_t>(kMaxLensParameters)> d_lens{};
  std::array<double, 4> d_point{};
  Vec2 d;
  if (!model_->distort(lens, un, d, want_jacobians ? d_lens.data() : nullptr,
                       want_jacobians ? d_point.data() : nullptr)) {
    return false;
  }
  residuals[0] = weight_ * (k[0] * d.x() + k[2] - observed_.x());
  residuals[1] = weight_ * (k[1] * d.y() + k[3] - observed_.y());
  if (!want_jacobians) {
    return true;
  }

  // d residual / d xc  (2 x 3) = w * diag(fx, fy) * d_point * d un / d xc.
  Eigen::Matrix<double, 2, 3> dun;
  dun << 1.0 / xc.z(), 0.0, -xc.x() / (xc.z() * xc.z()), 0.0, 1.0 / xc.z(),
      -xc.y() / (xc.z() * xc.z());
  Eigen::Matrix2d dd =
      Eigen::Map<const Eigen::Matrix<double, 2, 2, Eigen::RowMajor>>(d_point.data());
  const Eigen::Vector2d scale(weight_ * k[0], weight_ * k[1]);
  const Eigen::Matrix<double, 2, 3> a = scale.asDiagonal() * dd * dun;

  using RowMajor = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
  if (jacobians[0] != nullptr) {
    // xc = v + w * (2 u x v) + u x (2 u x v) for the unit quaternion (u, w) and v = point.
    const Vec3 u(q.x(), q.y(), q.z());
    const Vec3 tv = 2.0 * u.cross(point);
    const Eigen::Matrix3d hv = hat(point);
    const Eigen::Matrix3d hu = hat(u);
    Eigen::Matrix<double, 3, 4> dxc;
    dxc.leftCols<3>() = -2.0 * q.w() * hv - hat(tv) - 2.0 * hu * hv;
    dxc.col(3) = tv;
    Eigen::Map<Eigen::Matrix<double, 2, 4, Eigen::RowMajor>> j_q(jacobians[0]);
    j_q = a * dxc;
  }
  if (jacobians[1] != nullptr) {
    Eigen::Map<Eigen::Matrix<double, 2, 3, Eigen::RowMajor>> j_t(jacobians[1]);
    j_t = a;
  }
  if (jacobians[2] != nullptr) {
    Eigen::Map<Eigen::Matrix<double, 2, 3, Eigen::RowMajor>> j_x(jacobians[2]);
    j_x = a * q.toRotationMatrix();
  }
  if (jacobians[3] != nullptr) {
    Eigen::Matrix<double, 2, 4, Eigen::RowMajor> dk;
    dk << weight_ * d.x(), 0.0, weight_, 0.0, 0.0, weight_ * d.y(), 0.0, weight_;
    Eigen::Map<Eigen::Matrix<double, 2, 4, Eigen::RowMajor>> j_k(jacobians[3]);
    j_k = dk;
  }
  if (jacobians[4] != nullptr) {
    Eigen::Map<RowMajor> jl(jacobians[4], 2, n);
    for (int c = 0; c < n; ++c) {
      jl(0, c) = weight_ * k[0] * d_lens[static_cast<std::size_t>(c)];
      jl(1, c) = weight_ * k[1] * d_lens[static_cast<std::size_t>(n) + static_cast<std::size_t>(c)];
    }
  }
  return true;
}

LensPriorCost::LensPriorCost(int block_size, int index, double value, double sigma)
    : block_size_(block_size), index_(index), value_(value), inv_sigma_(1.0 / sigma) {
  set_num_residuals(1);
  mutable_parameter_block_sizes()->assign({block_size});
}

bool LensPriorCost::Evaluate(double const* const* parameters, double* residuals,
                             double** jacobians) const {
  residuals[0] = (parameters[0][index_] - value_) * inv_sigma_;
  if (jacobians != nullptr && jacobians[0] != nullptr) {
    std::memset(jacobians[0], 0, sizeof(double) * static_cast<std::size_t>(block_size_));
    jacobians[0][index_] = inv_sigma_;
  }
  return true;
}

}  // namespace librecam
