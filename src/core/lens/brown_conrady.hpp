#pragma once

// Brown-Conrady radial + tangential ("decentering") lens distortion.
//
// Formulation (public literature):
//   - A. E. Conrady, "Decentered lens systems", Monthly Notices of the Royal Astronomical
//     Society 79 (1919), 384-390.
//   - D. C. Brown, "Decentering distortion of lenses", Photogrammetric Engineering 32(3)
//     (1966), 444-462.
//   - D. C. Brown, "Close-range camera calibration", Photogrammetric Engineering 37(8)
//     (1971), 855-866.
//
// For an undistorted normalised point (x, y) with r^2 = x^2 + y^2 the distorted point is
//   g    = 1 + k1 r^2 + k2 r^4 + ... + kN r^(2N)                       (radial order N, 1..6)
//   xd   = x g + 2 p1 x y + p2 (r^2 + 2 x^2)
//   yd   = y g + p1 (r^2 + 2 y^2) + 2 p2 x y
// Parameter layout: [k1 ... kN, p1, p2].
//
// Validity domain: the radius up to which the radial profile r*g(r) is strictly increasing
// and the tangential terms cannot make the symmetric part of the point Jacobian indefinite
// (which makes the map injective on the convex disc), shrunk by a safety factor.

#include <memory>

#include "librecam/lens_model.hpp"

namespace librecam {

inline constexpr int kBrownConradyMinRadialOrder = 1;
inline constexpr int kBrownConradyMaxRadialOrder = 6;
inline constexpr int kBrownConradyDefaultOrder = 2;  ///< k1, k2, p1, p2

/// Create a Brown-Conrady lens model with `radial_order` radial terms (k1..k_order) plus the
/// two tangential terms p1, p2. Fails if `radial_order` is outside 1..6.
Result<std::unique_ptr<LensModel>> make_brown_conrady_lens_model(int radial_order);

/// The registry's "brown_conrady" version 2: the same formulation with three radial terms (k1, k2, k3, p1, p2),
/// what new fits use. Version 1 (k1, k2, p1, p2) stays for projects and profiles saved with it.
inline constexpr int kBrownConradyV2Order = 3;
std::unique_ptr<LensModel> make_brown_conrady_v2_lens_model();

}  // namespace librecam
