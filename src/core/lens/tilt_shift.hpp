#pragma once

// Homography-based sensor tilt and lens shift stage, plus a wrapper that composes it (or any
// other stage) with an arbitrary lens model.
//
// Tilt / shift stage. A point p = (x, y, 1) of the incoming normalised plane is mapped by the
// plane homography H = T(shift) * R, with R = Rx(tilt_x) * Ry(tilt_y) a pure rotation of the
// image plane, followed by the perspective division and the shift:
//   w = R p,    d = (w_x / w_z + shift_x, w_y / w_z + shift_y).
// At all-zero parameters the stage is the identity. The inverse is closed form:
//   q = R^T (d - shift, 1),    u = (q_x / q_z, q_y / q_z).
// Because det(R) = 1 the point Jacobian determinant is 1 / w_z^3, positive wherever w_z > 0, so
// the only fold is the horizon (w_z <= 0); the validity domain keeps w_z above a margin.
//
// Parameter layout (see TiltShiftParam): tilt_x, tilt_y [rad], shift_x, shift_y [normalised
// image units].
//
// Composition. `make_composed_lens_model(stage, lens)` builds the model
//   distort(u) = stage(lens(u)),    undistort(d) = lens^-1(stage^-1(d))
// i.e. the lens acts first and the stage (sensor tilt / shift) acts on its output. The
// parameter vector is the concatenation [stage parameters..., lens parameters...]; both
// Jacobians follow from the chain rule:
//   d_point  = J_stage_point * J_lens_point
//   d_params = [ J_stage_params | J_stage_point * J_lens_params ].
// Any two LensModels compose, so the wrapper is not tied to the tilt / shift stage.
//
// Validity domain of a composed model: the largest disc (about the image origin) on which both
// components accept the point, found by bisection on the radius over an angular scan and shrunk
// by a safety factor when the stage is the limiting component.

#include <memory>

#include "librecam/lens_model.hpp"

namespace librecam {

/// Index of each parameter in a tilt / shift parameter vector.
enum class TiltShiftParam : int {
  kTiltX = 0,
  kTiltY,
  kShiftX,
  kShiftY,
};

inline constexpr int kTiltShiftParameterCount = 4;

/// Create the homography tilt / shift stage (id "tilt_shift", 4 parameters).
std::unique_ptr<LensModel> make_tilt_shift_lens_model();

/// Compose `stage` after `lens`: distort(u) = stage(lens(u)). The composed parameter vector is
/// [stage parameters..., lens parameters...]. Fails if either component is null.
Result<std::unique_ptr<LensModel>> make_composed_lens_model(std::shared_ptr<const LensModel> stage,
                                                            std::shared_ptr<const LensModel> lens);

}  // namespace librecam
