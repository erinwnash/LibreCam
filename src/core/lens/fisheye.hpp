#pragma once

// Fisheye lens families with a Kannala-Brandt style polynomial correction.
//
// Formulation (public literature):
//   - J. Kannala and S. S. Brandt, "A generic camera model and calibration method for
//     conventional, wide-angle, and fish-eye lenses", IEEE TPAMI 28(8), 2006.
//   - Standard fisheye projection functions (equidistant, equisolid, stereographic,
//     orthographic), e.g. M. M. Fleck, "Perspective projection: the wrong imaging model", 1995.
//
// For a ray at angle theta from the optical axis the distorted radius (focal length 1) is
//   r(theta) = b(theta) * (1 + k1 theta^2 + k2 theta^4 + k3 theta^6 + k4 theta^8)
// with the base projection b one of
//   equidistant   b = theta            (with the correction this is the Kannala-Brandt model)
//   equisolid     b = 2 sin(theta / 2)
//   stereographic b = 2 tan(theta / 2)
//   orthographic  b = sin(theta)
// Parameter layout: [k1 k2 k3 k4].
//
// The LensModel interface works on the perspective plane: the undistorted normalised point has
// radius tan(theta), so it can only represent rays with theta < pi / 2. Distort is closed form;
// undistort uses a bracketed Newton solve on r(theta). Fields of view beyond 180 degrees (where
// the family allows it) are handled by the ray interface, project_ray / unproject_ray, which
// works on 3D directions and covers the full angular domain.
//
// Validity domain: max_angle_rad is the largest half-angle on which r(theta) is strictly
// increasing (finite family limit: pi for equidistant and equisolid, 0.9 pi for stereographic,
// pi / 2 for orthographic), shrunk by a safety factor when the profile folds first. It exceeds
// pi / 2 when the lens covers more than 180 degrees. The radii describe the part of that domain
// reachable through the perspective plane, i.e. up to min(max_angle_rad, atan(10)).

#include <memory>

#include "librecam/lens_model.hpp"

namespace librecam {

inline constexpr int kFisheyeParameterCount = 4;

/// Base projection of a fisheye family.
enum class FisheyeBase {
  kEquidistant,
  kEquisolid,
  kStereographic,
  kOrthographic,
};

/// Fisheye lens model; adds the ray interface that reaches beyond a 180 degree field of view.
class FisheyeLensModel : public LensModel {
 public:
  /// Base projection of this model.
  [[nodiscard]] virtual FisheyeBase base() const = 0;

  /// Project a camera-space direction (need not be normalised) to a distorted normalised point.
  /// Returns false if the angle from the optical axis exceeds `max_angle_rad`, the direction is
  /// degenerate (zero or non-finite, or exactly opposite the axis), or `params` are invalid.
  virtual bool project_ray(const double* params, const Vec3& ray, Vec2& distorted) const = 0;

  /// Inverse of project_ray: map a distorted normalised point to a unit camera-space direction.
  /// Returns false if the point lies beyond r(max_angle_rad) or `params` are invalid.
  virtual bool unproject_ray(const double* params, const Vec2& distorted, Vec3& ray) const = 0;
};

/// Create a fisheye lens model for the given base projection (4 parameters).
std::unique_ptr<FisheyeLensModel> make_fisheye_lens_model(FisheyeBase base);

}  // namespace librecam
