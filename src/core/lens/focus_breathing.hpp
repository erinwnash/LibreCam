#pragma once

// Focus breathing (chunk 13G): the focal length and the distortion of a lens change with the
// distance it is focused at. The model wraps Brown-Conrady radial and tangential distortion and
// adds the two effects, both linear in the focus inverse s = 1 / distance:
//
//   magnification  m = 1 + breathing * s          the image grows or shrinks as focus moves
//   radial term    k1 = k1_inf + k1_slope * s     the first radial coefficient follows focus
//   distort(u)     = m * BrownConrady(k1, k2, p1, p2)(u)
//
// Parameter layout: [inv_focus, breathing, k1_inf, k1_slope, k2, p1, p2].
//   inv_focus  1/m, the focus distance's inverse (0 = infinity). It is the lens state of the
//              frame, not something to solve: hold it fixed and set it per frame from the focus
//              data or the focus curve.
//   breathing  m. A thin lens focused at distance d magnifies by about d / (d - f), which is
//              1 + f / d for d >> f, so `breathing` starts near the focal length in metres
//              (`thin_lens_breathing`). That is a starting guess, estimated until a fit replaces
//              it.
//   k1_inf, k1_slope, k2, p1, p2  as Brown-Conrady, with k1 following s.
// At inv_focus = 0 the model is plain Brown-Conrady (k1 = k1_inf, magnification 1).
//
// The magnification multiplies the focal length of the camera it sits in: do not solve both it and
// fx unless focus data pins one of them.
//
// Entrance pupil. The point a camera rotates about without parallax moves along the optical axis
// with focus. `NodalOffset` gives that offset (a constant plus a part linear in s), and
// `shift_to_entrance_pupil` moves a camera pose from the reference point of the body to the
// pupil, which is where a nodal pan should be judged.

#include <cstdint>
#include <memory>
#include <vector>

#include "librecam/lens_model.hpp"

namespace librecam {

enum class FocusBreathingParam : std::uint8_t {
  kInvFocus = 0,
  kBreathing,
  kK1Inf,
  kK1Slope,
  kK2,
  kP1,
  kP2,
  kCount,
};

[[nodiscard]] std::unique_ptr<LensModel> make_focus_breathing_lens_model();

/// Starting value of `breathing` for a thin lens of the given focal length: the focal length in
/// metres. An estimate, not a measurement.
[[nodiscard]] inline double thin_lens_breathing(double focal_length_mm) {
  return focal_length_mm / 1000.0;
}

/// A calibration observation: at focus inverse `inv_focus` the undistorted point `undistorted`
/// was seen at `distorted` (both normalised).
struct BreathingSample {
  double inv_focus = 0.0;
  Vec2 undistorted = Vec2::Zero();
  Vec2 distorted = Vec2::Zero();
};

struct BreathingFit {
  std::vector<double> parameters;  ///< Full vector; inv_focus entry is 0 (set per frame).
  double rms = 0.0;                ///< Normalised-coordinate residual.
  bool converged = false;
};

/// Least-squares fit of breathing, k1_inf, k1_slope, k2, p1 and p2 to samples taken at several
/// focus distances (at least two different ones, or the slopes cannot be told from the constants).
/// `start` is the full parameter vector to begin from (the default neutral vector if empty).
[[nodiscard]] Result<BreathingFit> fit_focus_breathing(const std::vector<BreathingSample>& samples,
                                                       std::vector<double> start = {});

/// Entrance pupil position along the optical axis relative to the body's reference point, in the
/// units of the scene: offset = constant + slope * inv_focus. Positive moves toward the scene.
struct NodalOffset {
  double constant = 0.0;
  double slope = 0.0;

  [[nodiscard]] double at(double inv_focus) const {
    return constant + slope * inv_focus;
  }
};

/// The pose of the entrance pupil: the camera centre moved `offset` along its optical axis. The
/// orientation is unchanged.
[[nodiscard]] Sophus::SE3d shift_to_entrance_pupil(const Sophus::SE3d& camera_from_world,
                                                   double offset);

}  // namespace librecam
