#pragma once

#include <cstddef>
#include <utility>
#include <vector>

#include "librecam/problem.hpp"
#include "librecam/result.hpp"
#include "librecam/solver.hpp"

namespace librecam {

struct BadTrackOptions {
  /// 1 is the default strictness; 2 flags tracks half as far from the typical track, 0.5 only
  /// those twice as far. Must be positive.
  double sensitivity = 1.0;
  /// A track is bad when its RMS residual, or its largest frame-to-frame change of residual, is
  /// more than this many times the median of that statistic over all tracks (at sensitivity 1).
  double rms_ratio = 3.0;
  double jump_ratio = 3.0;
  /// Nothing under this many pixels is flagged, however clean the other tracks are.
  double floor_px = 0.25;
};

struct TrackVerdict {
  int track_id = 0;
  int length = 0;        ///< Observations of the track.
  double rms_px = 0.0;   ///< RMS residual length over the track's observations.
  double max_px = 0.0;   ///< Largest residual length.
  double jump_px = 0.0;  ///< Largest change of residual between observations on successive frames.
  /// Largest of the statistics relative to its limit: over 1 is bad.
  double badness = 0.0;
  bool bad = false;
};

/// Judge every track of a solved problem from its residuals. One verdict per track, in track
/// order. A robust loss in the solve keeps bad tracks from spreading their error to good ones.
[[nodiscard]] std::vector<TrackVerdict> detect_bad_tracks(const SolveOutput& solved,
                                                          const BadTrackOptions& options = {});

/// The fit error of every track of a solved project at the values it has now; nothing is moved.
/// Tracks without a 3D point have no fit and are left out. For reading a project back after a
/// step that changed the solution (a lens fit, an edit) without solving it again.
[[nodiscard]] Result<std::vector<TrackVerdict>> measure_tracks(const Project& solved,
                                                               const BadTrackOptions& options = {});

/// Everything needed to put removed tracks back.
struct TrackChangeSet {
  struct RemovedTrack {
    std::size_t point_index = 0;  ///< Where the track sat before removal.
    int track_id = 0;
    Vec3 point = Vec3::Zero();
  };
  struct RemovedObservation {
    std::size_t index = 0;  ///< Where the observation sat before removal.
    int camera_index = 0;
    int track_id = 0;
    Vec2 uv = Vec2::Zero();
    double weight = 1.0;
  };
  std::vector<RemovedTrack> tracks;              ///< Ascending point_index.
  std::vector<RemovedObservation> observations;  ///< Ascending index.

  [[nodiscard]] bool empty() const {
    return tracks.empty();
  }
};

/// Remove the listed tracks (ids the problem does not have are ignored) with their observations.
[[nodiscard]] std::pair<SolveProblem, TrackChangeSet> remove_tracks(
    const SolveProblem& problem, const std::vector<int>& track_ids);

/// Put removed tracks back into a problem they were removed from. Cameras, intrinsics and the
/// remaining points keep their current values, so this also works after a re-solve. Fails when
/// the problem no longer matches the change set.
[[nodiscard]] Result<SolveProblem> restore_tracks(const SolveProblem& problem,
                                                  const TrackChangeSet& changes);

struct CleanOutput {
  SolveOutput output;                ///< The re-solve without the removed tracks.
  TrackChangeSet changes;            ///< Undo with `restore_tracks(output.problem, changes)`.
  std::vector<TrackVerdict> before;  ///< Verdicts the removal was chosen from.
};

/// Remove the worst `percent` of tracks by badness (rounded down, 0..100) and solve again from
/// the given solution. With `only_bad` set, tracks not judged bad are kept even if that removes
/// fewer.
[[nodiscard]] Result<CleanOutput> remove_worst_and_resolve(const SolveOutput& solved,
                                                           double percent,
                                                           const SolverOptions& solver,
                                                           const BadTrackOptions& options = {},
                                                           bool only_bad = false);

}  // namespace librecam
