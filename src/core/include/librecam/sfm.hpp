// Incremental structure from motion from tracks alone: no poses, no points, no truth. An initial
// pair is chosen and solved with the two-view initialiser, further frames are registered by PnP,
// tracks are triangulated as they gain views, and bundle adjustment runs between registrations.
// Failures are reported as structured diagnostics, never as a bare "failed".

#pragma once

#include <atomic>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "librecam/loss.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

struct SfmOptions {
  unsigned seed = 1;
  double reprojection_threshold_px =
      4.0;                            ///< Largest error a triangulated or registered view may have.
  int min_pair_matches = 30;          ///< Tracks shared by the initial pair.
  double min_parallax_degrees = 1.0;  ///< Smallest median parallax of the initial pair.
  int min_registration_points = 10;   ///< 3D points a frame needs to be registered.
  int ba_every = 4;                   ///< Bundle adjust after this many registrations.
  bool refine_intrinsics = false;     ///< Free fx = fy and the principal point in the final solve.
  int ba_iterations = 40;
  LossConfig loss{LossKind::kCauchy, 2.0};
  /// Polled between registrations and inside the bundle adjustment; true stops with a cancelled error.
  const std::atomic<bool>* cancel = nullptr;
  /// Residual weight per track id for the bundle adjustment; tracks not listed weigh 1.
  std::map<int, double> track_weights;
  /// Called after each registered frame with how far the solve is (0..1), so a person can watch it.
  /// May be called from the solving thread only.
  std::function<void(double fraction)> progress;
};

/// One thing that went wrong or was worth saying.
struct SfmDiagnostic {
  std::string code;     ///< e.g. "frame_unregistered", "weak_initial_pair".
  std::string message;  ///< For people.
  int frame = -1;       ///< Frame concerned, or -1.
  int track = -1;       ///< Track concerned, or -1.
};

struct SfmResult {
  Project project;  ///< The input with poses and points filled in (registered frames only).
  int pair_first = -1;
  int pair_second = -1;
  std::vector<int> registered;    ///< Frames with a pose, in registration order.
  std::vector<int> unregistered;  ///< Frames that could not be registered.
  int points = 0;                 ///< Tracks with a 3D point.
  double rms_px = 0.0;            ///< Final reprojection RMS over the registered observations.
  std::vector<SfmDiagnostic> diagnostics;
};

struct ExtendSolveResult {
  Project project;                ///< The input with poses and points for the extended shot.
  std::vector<int> added;         ///< Frames that got a pose now.
  std::vector<int> unregistered;  ///< Frames with observations that still have no pose.
  int new_points = 0;             ///< Points added for tracks that had none.
  double rms_px = 0.0;            ///< Reprojection RMS of the final fit, all frames.
  /// How far the earlier solve moved, measured after the result is aligned back onto it: the
  /// largest camera rotation change in degrees, and the largest camera centre move as a fraction of
  /// the extent of the earlier camera path. Small values mean the working camera was kept.
  double max_rotation_drift_deg = 0.0;
  double max_centre_drift = 0.0;
  bool aligned = false;  ///< The result was aligned back onto the earlier solve.
  std::vector<SfmDiagnostic> diagnostics;
};

/// Extends an earlier solve to frames it did not cover (tracks grown into new frames). `solved`
/// carries the earlier poses and points and the tracks as they are now. The earlier camera guides
/// the new one: new frames are registered against the points already solved, new points are
/// triangulated from them, everything is bundle adjusted, and the result is aligned back onto the
/// earlier cameras and points so the part that was solved stays where it was. Intrinsics are kept.
/// Observations must be on the ideal (undistorted) plate.
[[nodiscard]] Result<ExtendSolveResult> extend_solve(const Project& solved, const SfmOptions& options);

/// Solve a shot from its tracks. The camera of the project supplies the intrinsics (a guess is
/// fine; see refine_intrinsics). An error carries the diagnostics in its message when no initial
/// pair can be found.
[[nodiscard]] Result<SfmResult> solve_from_tracks(const Project& project,
                                                  const SfmOptions& options);

}  // namespace librecam
