// End-to-end robust pipeline (chunk 07Q): tracks in, solved project and a health report out, in
// one call. It looks at the shot, picks a strategy (nodal, planar, general), runs the solve with
// self-calibration, and measures how trustworthy the result is. Tracks are never removed unless
// the caller asks: bad ones are reported for the user to review, and the robust loss keeps them
// from harming the fit.

#pragma once

#include <atomic>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "librecam/bad_tracks.hpp"
#include "librecam/constraints.hpp"
#include "librecam/degenerate.hpp"
#include "librecam/global_sfm.hpp"
#include "librecam/param_state.hpp"
#include "librecam/problem.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/zoom.hpp"

namespace librecam {

enum class PipelineMode { kGeneral, kPlanar, kNodal };

[[nodiscard]] const char* to_string(PipelineMode mode);

/// What the solver may change about the camera, parameter by parameter. Fixed holds the value as
/// entered, fine-adjust refines it near the entered value (a 2 % prior), unknown frees it with only
/// a very weak prior. Anything left unset keeps the pipeline's own behaviour.
struct CameraStates {
  /// Focal length. Unset: `self_calibrate` decides. Fixed: held. Fine-adjust: refined in the final
  /// fit. Unknown: self-calibrated.
  std::optional<ParamPreset> focal;
  ParamPreset pixel_aspect = ParamPreset::kFixed;  ///< fy against fx.
  ParamPreset lens_centre = ParamPreset::kFixed;   ///< Principal point.

  [[nodiscard]] bool refines_in_final_fit() const {
    return pixel_aspect != ParamPreset::kFixed || lens_centre != ParamPreset::kFixed ||
           (focal && *focal == ParamPreset::kFineAdjust);
  }
};

struct PipelineOptions {
  CameraStates camera;
  /// Fade each track's weight near the frame edge and at the ends of its life in the final fit.
  WeightBlend blend;             ///< Per-parameter camera states (see CameraStates).
  StrategyOptions strategy;        ///< Incremental / global / auto for the general case.
  bool self_calibrate = true;      ///< Solve the focal length when the shot can tell.
  bool remove_bad_tracks = false;  ///< Opt in: re-solve without the tracks judged bad.
  BadTrackOptions bad_tracks;
  /// The sequence is flagged as having a changing focal length (a zoom): every frame gets its own,
  /// smooth in time. The curve is returned in the health report.
  bool variable_focal = false;
  /// Rows are exposed at different times; the readout (frame periods, top to bottom row) is known.
  /// 0 means a global shutter.
  double rolling_shutter_readout = 0.0;
  /// Force a mode instead of classifying the shot.
  bool force_mode = false;
  PipelineMode mode = PipelineMode::kGeneral;
  /// Survey points, known distances, planes, axes and camera constraints taken into the final fit
  /// as named, weighted residuals. When they pin the world the result is in the survey's own
  /// coordinates (scale, orientation, position); the health notes say how well each was met.
  /// Ignored, with a note, for a nodal solve (no depth to constrain).
  ConstraintSet constraints;
  /// Further residual terms for the final fit (cues the user opted into, such as a depth pass). They are not used to
  /// start the solve, only to polish it, and each is named in the health notes.
  std::vector<std::shared_ptr<const SolveTerm>> extra_terms;
  /// Polled throughout; true stops the solve with a cancelled error and changes nothing.
  const std::atomic<bool>* cancel = nullptr;
  /// What the solve is doing and how far along it is (0..1); called from the solving thread.
  std::function<void(const std::string& stage, double fraction)> progress;
};

struct ParallaxDistribution {
  double minimum = 0.0;  ///< Degrees, over the solved points (their widest ray angle).
  double median = 0.0;
  double p90 = 0.0;
  double maximum = 0.0;
};

struct HealthReport {
  PipelineMode mode = PipelineMode::kGeneral;
  SolveStrategy strategy = SolveStrategy::kIncremental;
  ShotKind classified_as = ShotKind::kUnknown;
  int frames = 0;
  int registered_frames = 0;
  int points = 0;
  double rms_px = 0.0;
  ParallaxDistribution parallax;
  /// Median and 90th percentile of the relative depth uncertainty sigma_z / z, estimated from the
  /// residual RMS and each point's parallax (a first-order triangulation model, not a covariance).
  double depth_uncertainty_median = 0.0;
  double depth_uncertainty_p90 = 0.0;
  std::vector<IdentifiabilityWarning> warnings;  ///< From the identifiability analysis.
  std::vector<TrackVerdict> bad_tracks;          ///< Only the tracks judged bad.
  std::vector<TrackVerdict> track_stats;         ///< Every solved track: its fit error at the solution.
  int tracks_removed = 0;                        ///< Nonzero only with remove_bad_tracks.
  ZoomCurve zoom;                                ///< Focal length per frame when variable_focal.
  std::vector<std::string> notes;                ///< What the pipeline did, in order.
};

struct PipelineResult {
  Project project;  ///< Poses and points (unit-sphere directions for a nodal shot).
  HealthReport health;
};

/// Tracks to solved project. The camera's focal length may be a guess.
[[nodiscard]] Result<PipelineResult> solve_pipeline(const Project& tracks,
                                                    const PipelineOptions& options = {});

}  // namespace librecam
