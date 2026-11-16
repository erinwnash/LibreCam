// Finding tracks that sit on things that move by themselves (a person, a car), before a solve.
//
// A rigid scene seen by a moving camera obeys one geometry between any two frames, whatever the
// depths: a point in the first frame lies on a line (its epipolar line) in the second. Parallax
// moves a point along that line, so it is never mistaken for independent motion. A track on
// something that moves of its own leaves the line, frame pair after frame pair. Pairs spread over
// the whole shot are tested with a robust fit of that geometry, and the tracks that keep falling
// outside it are reported. Nothing is changed here; the caller decides what to switch off.
#pragma once

#include <string>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/tracker.hpp"

namespace librecam {

struct MovingTrackOptions {
  /// How far (pixels) a point may be from its epipolar line and still count as part of the static
  /// scene. Scale it with the image size (1.5 suits an HD plate).
  double threshold_px = 1.5;
  int pairs = 40;                       ///< Frame pairs tested, spread over the shot.
  int min_pair_tracks = 24;             ///< A pair needs this many tracks seen in both frames.
  double min_inlier_fraction = 0.5;     ///< A pair is believed only if its fit explains this share.
  double outlier_fraction = 0.6;        ///< A track outside the fit in this share of its pairs is moving.
  int min_tests = 4;                    ///< Pairs a track must be in before it is judged.
  int min_flagged_pairs = 2;            ///< Overlapping bad pairs needed to call a stretch moving.
  /// If more than this share of the judged tracks come out moving the camera model is not to be
  /// trusted (a nodal pan, a mostly moving scene), and nothing is reported.
  double max_flagged_fraction = 0.45;
  unsigned seed = 1;
};

struct MovingTrack {
  int track_id = 0;
  bool whole = false;                ///< The whole track moves by itself.
  std::vector<FrameRange> frames;    ///< Otherwise the stretches that do (the rest is static).
  double outlier_fraction = 0.0;
  int tests = 0;
};

struct MovingTrackReport {
  std::vector<MovingTrack> moving;
  int tracks_tested = 0;
  int pairs_used = 0;
  int pairs_skipped = 0;
  std::string note;  ///< Why nothing was reported, or what was found, in a line.
};

/// Tracks with weight 0 (switched off) are left out of the test.
[[nodiscard]] Result<MovingTrackReport> detect_moving_tracks(const Project& project,
                                                             const MovingTrackOptions& options = {});

}  // namespace librecam
