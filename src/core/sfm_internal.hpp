#pragma once
// Private to the core library: the pieces of incremental SfM that the global strategy reuses, so
// both finish with the same triangulation and bundle adjustment.

#include <map>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/sfm.hpp"
#include "librecam/two_view.hpp"

namespace librecam::detail {

struct SfmModel {
  std::map<int, Sophus::SE3d> cameras;  // frame -> camera_from_world
  std::map<int, Vec3> points;           // track id -> world position
};

using TrackViews = std::map<int, std::vector<std::pair<int, Vec2>>>;  // track -> (frame, pixel)
using FrameObservationMap = std::map<int, std::map<int, Vec2>>;       // frame -> track -> pixel

/// Rebuild every point from all its registered views (robust to a bad view).
void sfm_retriangulate(const TrackViews& by_track, SfmModel& model, const Intrinsics& k,
                       const SfmOptions& options);

/// Bundle adjust every registered camera and point. False when the problem cannot be solved.
bool sfm_bundle_adjust(const FrameObservationMap& observations, SfmModel& model,
                       const Intrinsics& k, const SfmOptions& options, bool free_intrinsics,
                       Intrinsics* refined, double* rms);

/// How much parallax a frame pair shows, in degrees: the median distance of the matches from the homography that
/// best explains them (RANSAC), over the focal length. A camera that only turned (or a flat scene) shows none however
/// far it turned; a camera that moved shows the depth differences. 0 when no homography can be fitted.
double residual_parallax_degrees(const std::vector<Match>& matches, const Intrinsics& k);

}  // namespace librecam::detail
