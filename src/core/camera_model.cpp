#include "librecam/camera_model.hpp"

#include <array>

namespace librecam {

ParamBlock ParamBlock::from_intrinsics(const Intrinsics& k) {
  ParamBlock b;
  b.values = {k.fx, k.fy, k.cx, k.cy};
  b.states.assign(4, ParamBlockState{});
  return b;
}

void ParamBlock::fix(int index) {
  states.at(static_cast<std::size_t>(index)).state = ParamState::kFixed;
}

void ParamBlock::set_prior(int index, double value, double sigma) {
  ParamBlockState& s = states.at(static_cast<std::size_t>(index));
  s.state = ParamState::kPrior;
  s.prior_value = value;
  s.prior_sigma = sigma;
}

int ParamBlock::free_count() const {
  int n = 0;
  for (const ParamBlockState& s : states) {
    if (s.state != ParamState::kFixed) {
      ++n;
    }
  }
  return n;
}

namespace {

class PinholeModel final : public CameraModel {
 public:
  std::string_view id() const override {
    return "pinhole";
  }
  int parameter_count() const override {
    return 4;
  }

  std::string_view parameter_name(int index) const override {
    static constexpr std::array<std::string_view, 4> kNames = {"fx", "fy", "cx", "cy"};
    return kNames.at(static_cast<std::size_t>(index));
  }

  bool project(const double* p, const Vec3& x, Vec2& pixel, double* d_params,
               double* d_point) const override {
    if (x.z() <= 0.0) {
      return false;
    }
    const double fx = p[0];
    const double fy = p[1];
    const double inv_z = 1.0 / x.z();
    const double nx = x.x() * inv_z;
    const double ny = x.y() * inv_z;
    pixel = Vec2(fx * nx + p[2], fy * ny + p[3]);

    if (d_params != nullptr) {
      // Rows: u, v. Columns: fx, fy, cx, cy.
      d_params[0] = nx;
      d_params[1] = 0.0;
      d_params[2] = 1.0;
      d_params[3] = 0.0;
      d_params[4] = 0.0;
      d_params[5] = ny;
      d_params[6] = 0.0;
      d_params[7] = 1.0;
    }
    if (d_point != nullptr) {
      // Rows: u, v. Columns: x, y, z.
      d_point[0] = fx * inv_z;
      d_point[1] = 0.0;
      d_point[2] = -fx * x.x() * inv_z * inv_z;
      d_point[3] = 0.0;
      d_point[4] = fy * inv_z;
      d_point[5] = -fy * x.y() * inv_z * inv_z;
    }
    return true;
  }

  Vec3 unproject(const double* p, const Vec2& pixel) const override {
    return Vec3((pixel.x() - p[2]) / p[0], (pixel.y() - p[3]) / p[1], 1.0).normalized();
  }
};

}  // namespace

std::unique_ptr<CameraModel> make_pinhole_model() {
  return std::make_unique<PinholeModel>();
}

}  // namespace librecam
