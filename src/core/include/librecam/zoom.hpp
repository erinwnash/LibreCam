// Zoom and focus-dependent behaviour (chunk 07J). On a zoom shot the focal length is a function
// of time: each camera gets its own focal, tied to its neighbours by a smoothness term, and the
// resulting curve can be filtered and edited like a camera path.

#pragma once

#include <vector>

#include "librecam/problem.hpp"

namespace librecam {

/// Focal length (pixels) per frame.
struct ZoomCurve {
  std::vector<int> frames;    ///< Ascending.
  std::vector<double> focal;  ///< Same length.

  /// Linear interpolation, held beyond the ends. 0 for an empty curve.
  [[nodiscard]] double at(int frame) const;
  /// Gaussian low-pass in time. `strength` 0..1 sets the width as a fraction of a quarter of the
  /// shot; 0 returns the curve unchanged. Ends are mirrored so they do not sag.
  [[nodiscard]] ZoomCurve filtered(double strength) const;
  /// Set `frame` to `value` and pull the neighbours within `falloff_frames` along smoothly.
  [[nodiscard]] ZoomCurve edited(int frame, double value, int falloff_frames) const;
};

/// Give every camera of the problem its own focal (fx = fy tied by the square-pixel prior), with
/// the principal point held. Camera 0 keeps the main set.
void give_each_camera_own_focal(SolveProblem& problem);

/// Penalise the second difference of the focal length over consecutive frames (pixels per frame
/// squared). Call after give_each_camera_own_focal.
void add_focal_smoothness(SolveProblem& problem, double sigma_px);

/// The focal length of every camera of a solved problem, as a curve.
[[nodiscard]] ZoomCurve zoom_curve_of(const SolveProblem& problem);

/// Lens breathing: focal length changes with focus distance, f = f_ref (1 + c (1/d - 1/d_ref)).
struct FocusBreathing {
  double coefficient = 0.0;      ///< c, in metres.
  double reference_focal = 0.0;  ///< f_ref at the reference distance.
  double rms_px = 0.0;           ///< Of the fit.
};

/// Fit breathing to a focal curve and the focus distance (metres) of each of its frames. The
/// reference distance is the farthest one. Needs at least three frames with differing distances.
[[nodiscard]] FocusBreathing fit_focus_breathing(const ZoomCurve& curve,
                                                 const std::vector<double>& focus_distance_m);

}  // namespace librecam
