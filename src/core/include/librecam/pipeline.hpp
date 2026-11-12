// End-to-end robust pipeline (chunk 07Q): tracks in, solved project and a health report out, in
// one call. It looks at the shot, picks a strategy (nodal, planar, general), runs the solve with
// self-calibration, and measures how trustworthy the result is. Tracks are never removed unless
// the caller asks: bad ones are reported for the user to review, and the robust loss keeps them
// from harming the fit.

#pragma once

#include <string>
#include <vector>

#include "librecam/bad_tracks.hpp"
#include "librecam/degenerate.hpp"
#include "librecam/global_sfm.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

enum class PipelineMode { kGeneral, kPlanar, kNodal };

[[nodiscard]] const char* to_string(PipelineMode mode);

struct PipelineOptions {
  StrategyOptions strategy;        ///< Incremental / global / auto for the general case.
  bool self_calibrate = true;      ///< Solve the focal length when the shot can tell.
  bool remove_bad_tracks = false;  ///< Opt in: re-solve without the tracks judged bad.
  BadTrackOptions bad_tracks;
  /// Force a mode instead of classifying the shot.
  bool force_mode = false;
  PipelineMode mode = PipelineMode::kGeneral;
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
  int tracks_removed = 0;                        ///< Nonzero only with remove_bad_tracks.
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
