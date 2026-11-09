#pragma once

#include <memory>
#include <string_view>
#include <vector>

#include "librecam/geometry.hpp"

namespace librecam {

/// How the solver treats one camera parameter. Maps to the user-facing control:
/// fixed (known), prior (fine adjust: optimised near a stated value), free (unknown).
enum class ParamState { kFixed, kPrior, kFree };

struct ParamBlockState {
  ParamState state = ParamState::kFree;
  double prior_value = 0.0;
  double prior_sigma = 0.0;  ///< Meaningful only for kPrior; same unit as the parameter.
};

/// Parameter values plus per-parameter state for one camera model instance.
struct ParamBlock {
  std::vector<double> values;
  std::vector<ParamBlockState> states;

  /// Pinhole layout: [fx, fy, cx, cy], every parameter free.
  static ParamBlock from_intrinsics(const Intrinsics& k);

  void fix(int index);
  void set_prior(int index, double value, double sigma);
  /// Number of parameters the optimiser may change (free or prior).
  int free_count() const;
};

/// Abstract camera model mapping a point in camera coordinates to pixels.
///
/// Models are stateless: parameters are passed in on every call, so one model object can serve
/// many parameter blocks and the solver can differentiate with respect to them. Jacobians are
/// optional (pass nullptr to skip) and written row-major:
///   d_params: 2 x parameter_count()      d_point: 2 x 3
/// Hot-path methods do not allocate.
class CameraModel {
 public:
  virtual ~CameraModel() = default;

  virtual std::string_view id() const = 0;
  virtual int parameter_count() const = 0;
  virtual std::string_view parameter_name(int index) const = 0;

  /// Project a camera-frame point. Returns false when it cannot be projected (behind camera).
  virtual bool project(const double* params, const Vec3& point_cam, Vec2& pixel, double* d_params,
                       double* d_point) const = 0;

  /// Unit ray in camera coordinates through a pixel.
  virtual Vec3 unproject(const double* params, const Vec2& pixel) const = 0;
};

/// Ideal pinhole camera, parameters [fx, fy, cx, cy] in pixels.
std::unique_ptr<CameraModel> make_pinhole_model();

}  // namespace librecam
