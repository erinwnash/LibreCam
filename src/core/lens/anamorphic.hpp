#pragma once

// Anamorphic lens family: independent x/y squeeze, per-axis radial polynomials, decentred
// cylindrical distortion and an optional per-axis optical centre.
//
// Squeeze versus distortion anisotropy (the two are deliberately kept apart):
//   - Squeeze is a PHYSICAL RATIO: the anamorphic group compresses the horizontal field by the
//     factor s (1.33, 1.5, 2.0, ...), so the film / pixel footprint of an unsqueezed point is
//     s times narrower in x. It is a linear map, exactly diag(1/s, 1), identical at every image
//     point and carries no shape. It therefore belongs to the pixel / film aspect. This model
//     applies it as the final linear stage and exposes the effective value through
//     anamorphic_effective_squeeze() so a caller that already folds the squeeze into the pixel
//     aspect (fx / fy) can pin `squeeze` to 1 and avoid double counting.
//   - Distortion anisotropy is the NON-LINEAR, position dependent difference between the two
//     axes (different radial polynomials in x and y, cylindrical bending). It vanishes at the
//     optical centre to first order, is solved for like any other distortion coefficient and is
//     applied in the desqueezed (spherical equivalent) space, before the squeeze stage.
//   A lens with squeeze 2 and all distortion terms zero is a pure aspect change; a spherical
//   lens with strong barrel distortion has squeeze 1 and non-zero k terms. Neither can
//   masquerade as the other, which keeps the squeeze observable and stable in a solve.
//
// Formulation. With the optical centre c = (cx, cy), q = u - c, r2 = qx^2 + qy^2:
//   gx = 1 + kx1 r2 + kx2 r2^2          gy = 1 + ky1 r2 + ky2 r2^2
//   Dx = qx gx + cyl_x ((qx - axis_x)^3 + axis_x^3)
//   Dy = qy gy + cyl_y ((qy - axis_y)^3 + axis_y^3)
//   d  = ((cx + Dx) / s, cy + Dy)
// The cylindrical terms bend lines parallel to one image axis only (displacement depends on a
// single coordinate). axis_x / axis_y decentre the cylinder axis; the constant keeps the
// image origin fixed.
//
// Squeeze as a function of focus and focal length (breathing). The effective squeeze is
//   s = squeeze + squeeze_focus_slope / focus_distance
//               + squeeze_focal_slope * (focal_length - 50 mm)
// where focus_distance (m) and focal_length (mm) are lens settings recorded per shot. They
// are ordinary parameters of the model so they can be held fixed (typical) or solved for.
//
// Parameter layout (see AnamorphicParam) and units:
//   squeeze [ratio], squeeze_focus_slope [ratio*m], squeeze_focal_slope [ratio/mm],
//   focus_distance [m], focal_length [mm], kx1 kx2 ky1 ky2 [dimensionless],
//   cyl_x cyl_y [dimensionless], axis_x axis_y cx cy [normalised image units].
//
// Validity domain: the largest disc (about the image origin) found by a radial / angular scan on
// which the desqueezed Jacobian determinant stays above a margin, shrunk by a safety factor.

#include <memory>

#include "librecam/lens_model.hpp"

namespace librecam {

/// Index of each parameter in an anamorphic parameter vector.
enum class AnamorphicParam : int {
  kSqueeze = 0,
  kSqueezeFocusSlope,
  kSqueezeFocalSlope,
  kFocusDistance,
  kFocalLength,
  kKx1,
  kKx2,
  kKy1,
  kKy2,
  kCylX,
  kCylY,
  kAxisX,
  kAxisY,
  kCenterX,
  kCenterY,
};

inline constexpr int kAnamorphicParameterCount = 15;

/// Focal length (mm) at which `squeeze_focal_slope` has no effect.
inline constexpr double kAnamorphicReferenceFocalLengthMm = 50.0;

/// Effective horizontal squeeze ratio for `params` (focus and focal length applied).
/// Does not validate bounds; returns NaN for a null pointer.
double anamorphic_effective_squeeze(const double* params);

/// Create the anamorphic lens model ("anamorphic", 15 parameters).
std::unique_ptr<LensModel> make_anamorphic_lens_model();

}  // namespace librecam
