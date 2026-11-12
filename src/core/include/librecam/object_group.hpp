// Camera group plus object groups (chunk 07I). The tracks of a shot belong to groups: one camera
// group (the static world the camera moves through) and any number of object groups, each a rigid
// body that moves. An object's motion is solved relative to the solved camera, so a car crossing
// the shot gets its own path next to the camera's.

#pragma once

#include <string>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/sfm.hpp"

namespace librecam {

enum class GroupKind { kCamera, kObject };

struct TrackGroup {
  std::string name;
  GroupKind kind = GroupKind::kObject;
  std::vector<int> tracks;
};

/// A known size for an object: the distance between two of its tracks, in world units.
struct ObjectScale {
  int track_a = 0;
  int track_b = 0;
  double distance = 0.0;
};

struct ObjectMotionFrame {
  int frame = 0;
  /// Object frame to world, at this frame. The object frame is the one the object's own structure
  /// is solved in (its first usable view), so this is absolute up to that choice.
  Sophus::SE3d world_from_object;
};

struct ObjectSolution {
  std::string name;
  std::vector<ObjectMotionFrame> motion;  ///< Frames in which the object was placed.
  std::vector<PointEntry> points;         ///< Track positions in the object frame.
  /// True when a known size fixed the scale; false means scale 1 was assumed (a guess, kept
  /// flagged: a car's size and distance trade off in a single view).
  bool scale_known = false;
  double scale = 1.0;
  double rms_px = 0.0;

  /// Motion between two frames, in the world: it takes the object as it was at `from` to where it
  /// is at `to`. Empty optional when either frame is missing.
  [[nodiscard]] std::optional<Sophus::SE3d> relative_motion(int from, int to) const;
};

/// Group definitions are valid when there is at most one camera group, no track is in two groups,
/// and every object group has tracks. The message names the first problem.
struct GroupValidation {
  bool ok = true;
  std::string message;
};

[[nodiscard]] GroupValidation validate_groups(const std::vector<TrackGroup>& groups);

struct ObjectOptions {
  /// An object has fewer tracks than a whole scene, so the thresholds start lower.
  SfmOptions sfm = [] {
    SfmOptions o;
    o.min_pair_matches = 12;
    o.min_registration_points = 8;
    return o;
  }();
  std::vector<ObjectScale> scales;  ///< Per object group name is not needed: matched by track.
};

/// Solve every object group. `project` carries the solved camera (a pose per frame, intrinsics)
/// and the tracks of all groups.
[[nodiscard]] Result<std::vector<ObjectSolution>> solve_objects(
    const Project& project, const std::vector<TrackGroup>& groups, const ObjectOptions& options);

}  // namespace librecam
