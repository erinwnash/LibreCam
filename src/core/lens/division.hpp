#pragma once

// Division-model radial lens distortion.
//
// Formulation (public literature):
//   - A. W. Fitzgibbon, "Simultaneous linear estimation of multiple view geometry and lens
//     distortion", CVPR 2001.
//
// For a distorted normalised point d with s = |d|^2 the undistorted point is
//   u = d / (1 + k1 s + k2 s^2 + ... + kN s^N)                          (radial order N, 1..3)
// so undistort is closed-form and exact; distort inverts it with a bracketed Newton solve on the
// radial profile. Parameter layout: [k1 ... kN].
//
// Validity domain: the distorted radius up to which the radial profile rd / h(rd^2) is strictly
// increasing and h stays positive, shrunk by a safety factor.

#include <memory>

#include "librecam/lens_model.hpp"

namespace librecam {

inline constexpr int kDivisionMinRadialOrder = 1;
inline constexpr int kDivisionDefaultOrder = 2;
inline constexpr int kDivisionMaxRadialOrder = 3;

/// Create a division lens model with `radial_order` terms (k1..k_order). Fails if
/// `radial_order` is outside 1..3.
Result<std::unique_ptr<LensModel>> make_division_lens_model(int radial_order);

}  // namespace librecam
