// Making a side-loaded depth pass agree with the solve (docs/future/depth-passes.md, step 2). Per frame, the solved
// sparse points (depth in solve units, from the camera) are matched to the pass at the pixels where they were tracked,
// and a scale (and a shift, for inverse and relative depth) is fitted with a robust loss so outliers, moving things and
// bad edges do not pull it. The result says how well the pass fits, how the scale moves over the shot, and what a
// wrongly labelled pass looks like. Everything here is an estimate and says so; nothing changes the solve.

#pragma once

#include <optional>
#include <string>
#include <vector>

#include "librecam/depth_pass.hpp"
#include "librecam/project.hpp"

namespace librecam {

/// One solved point seen in one frame: where it was tracked, and how far it is in solve units.
struct DepthSample {
  double x = 0.0;      ///< Plate pixel.
  double y = 0.0;
  double z = 0.0;      ///< Depth along the optical axis, solve units (> 0).
  double ray = 0.0;    ///< Distance along the ray, solve units (> 0).
  double value = 0.0;  ///< The pass at that pixel (metres, or as stored for inverse and relative).
  int track_id = -1;   ///< The track this sample is, when built from a project.
};

/// The fit of one frame under one meaning: `value = scale * model + shift`, where model is z (Z, relative), ray (ray
/// distance) or 1/z (inverse). `shift` is 0 for the two absolute meanings.
struct DepthFit {
  bool ok = false;
  std::string note;  ///< Why not, when it is not ok; otherwise empty.
  double scale = 0.0;
  double shift = 0.0;
  int samples = 0;
  int inliers = 0;
  /// Spread of the inliers around the fit, as a fraction of the typical value (0 = exact). The pass's noise and the
  /// solve's error together.
  double relative_residual = 0.0;
};

/// Fits one frame under one meaning. Needs at least 6 samples (8 for the two-parameter meanings).
[[nodiscard]] DepthFit fit_depth_frame(DepthMeaning meaning, const std::vector<DepthSample>& samples);

struct DepthFrameReport {
  int frame = 0;
  DepthFit fit;
  /// This frame's scale is far from the shot's (only set when the shot has enough good frames).
  bool scale_jump = false;
};

struct DepthAlignment {
  DepthMeaning meaning = DepthMeaning::kZ;
  std::vector<DepthFrameReport> frames;  ///< Frames that had a pass frame and solved points; others are left out.
  int frames_ok = 0;
  /// Middle value of the scale over the good frames: solve units per metre for the absolute meanings reads as
  /// `1 / median_scale`, because value = scale * z.
  double median_scale = 0.0;
  /// Robust spread of ln(scale) over the good frames: 0.05 is about 5 % wander. 0 with fewer than 3 good frames.
  double scale_spread = 0.0;
  bool scale_wanders = false;
  /// What to say to the user, one sentence per finding; empty when nothing stands out.
  std::vector<std::string> findings;
  /// When another meaning fits clearly better than the declared one: the likely mislabel.
  std::optional<DepthMeaning> likely_meaning;
  /// Always "estimated": a depth pass is a cue, not a measurement.
  std::string provenance = "estimated";
};

/// Summarises per-frame fits: the scale over the shot, jumps, wander, and findings. Pure; no files.
[[nodiscard]] DepthAlignment summarise_depth_fits(DepthMeaning meaning, std::vector<DepthFrameReport> frames);

/// The samples of one frame: every track observed in `frame` that has a solved point and a pose, with its depth in the
/// camera and the pass under its tracked pixel. The pass is sampled at the plate size given.
[[nodiscard]] std::vector<DepthSample> depth_samples_for_frame(const Project& project, int frame, const DepthMap& map,
                                                               int plate_width, int plate_height);

/// The meaning a set of alignments (one per meaning, the same pass) points to: the simplest that fits. Z and ray
/// distance (a scale only) are preferred to inverse and relative depth (a scale and a shift, which fit anything a
/// little better), unless one of those fits clearly better (under 0.7 of the mismatch). A meaning has to fit at least
/// half its frames, and 3 or more, to count. None when nothing fits.
[[nodiscard]] std::optional<DepthMeaning> pick_depth_meaning(const std::vector<DepthAlignment>& candidates);

/// Every meaning tried on the pass, and the alignment under the one pick_depth_meaning chooses (with a finding saying
/// so). With nothing fitting, the alignment under the pass's declared meaning, which then says why.
[[nodiscard]] DepthAlignment detect_depth_meaning(const Project& project, const DepthPass& pass, int plate_width,
                                                  int plate_height);

/// The whole shot: fits every frame the pass and the solve both cover, and tries the other meanings to catch a
/// wrongly labelled pass. Frames the pass lacks, or with no solved points, are left out of the report. A pass set to
/// detect its meaning is handed to detect_depth_meaning.
[[nodiscard]] DepthAlignment align_depth_pass(const Project& project, const DepthPass& pass, int plate_width,
                                              int plate_height);
// ---- Step 3: cues per track (no change to the solve) -------------------------------------------------------------

/// What the aligned pass says about one track over the frames it was seen in.
struct DepthTrackCue {
  int track_id = 0;
  int frames = 0;              ///< Frames that went into the verdict.
  double median_offset = 0.0;  ///< Signed mismatch against the frame's fit, as a fraction of the typical value.
  /// The pass and the solve disagree about this track in most frames: a track drifting off its feature, a wrong
  /// match, glass or a reflection, or a pass that is wrong there.
  bool disagrees = false;
  /// The mismatch changes over the track's life while the rest of the scene stays fitted: the depth changes against
  /// the static scene, which is what a moving person or vehicle looks like. Only a cue.
  bool moving_like = false;
  std::string note;
};

struct DepthTrackCues {
  std::vector<DepthTrackCue> tracks;  ///< Tracks with enough frames for a verdict (at least 5).
  int disagreeing = 0;
  int moving_like = 0;
  double threshold = 0.0;  ///< The mismatch (fraction of the typical value) that was called a disagreement.
  std::string provenance = "estimated";
};

/// Per-track cues from an alignment made with `align_depth_pass` (same project and pass). Frames whose fit failed are
/// not used. Reads the pass frames again.
[[nodiscard]] DepthTrackCues depth_track_cues(const Project& project, const DepthPass& pass, int plate_width,
                                              int plate_height, const DepthAlignment& alignment);

}  // namespace librecam
