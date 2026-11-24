// World alignment and dummy objects (chunk 07O). A solved shot lives in an arbitrary world; this
// puts it where an artist expects: a ground plane at z = 0 with +Z up, an origin, a +X axis and
// real-world scale, from tracked points or survey. The alignment is one similarity transform,
// recorded in the project, and dummies mark places in the aligned world for preview and export.

#pragma once

#include <optional>
#include <string>
#include <vector>

#include "librecam/metrics.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

struct AlignmentSpec {
  std::vector<int> ground_tracks;       ///< At least three, not collinear: they define z = 0.
  std::optional<int> origin_track;      ///< Becomes (0, 0, 0). Default: the ground points' centroid.
  std::optional<std::pair<int, int>> x_axis_tracks;  ///< Direction a -> b becomes +X (on the ground).
  struct Scale {
    int track_a = 0;
    int track_b = 0;
    double distance = 1.0;
  };
  std::optional<Scale> scale;           ///< A known distance fixes the scale.
};

/// The similarity that realises the spec on the project's points (x' = s R x + t).
[[nodiscard]] Result<Similarity> compute_alignment(const Project& project, const AlignmentSpec& spec);

/// The ground found in the solved points: the largest set that lies on one plane with every camera on the same
/// side of it (a ground is under the camera; a plane the cameras pass through is not one, unless asked).
struct GroundGuess {
  std::vector<int> tracks;  ///< The points on it.
  Vec3 normal;              ///< Unit, pointing to the side the cameras are on.
  Vec3 centroid;
  double rms = 0.0;         ///< How far its points lie off the plane, root mean square, in world units.
  double tolerance = 0.0;   ///< The distance within which a point counted as on it.
};

/// Finds the ground in the solved points: RANSAC over point triples (repeatable for a seed), then a least-squares
/// refit. A plane needs at least six points and a sixth of all of them. With `cameras_one_side` (the default) a plane
/// some cameras are above and some below is not a ground; turn it off for a shot whose camera passes through the
/// floor. Either way the normal points to the side the cameras are on, on average. An error says why none was found.
[[nodiscard]] Result<GroundGuess> find_ground(const Project& project, unsigned seed = 1, bool cameras_one_side = true);

/// Move poses and points by the similarity and record it (and the history) in `project.extra`.
void apply_alignment(Project& project, const Similarity& alignment);

/// Alignments applied so far, oldest first, as stored in the project.
[[nodiscard]] std::vector<Similarity> alignment_history(const Project& project);

/// A marker in the aligned world, for preview and export.
struct Dummy {
  std::string name;
  /// "locator", "plane", "box", "cone" (point down, circle up) or "mesh" (imported geometry).
  std::string kind;
  Sophus::SE3d world_from_dummy;
  /// Extent for plane, box and cone (x and z the width, y the height; a box and a cone are centred on their
  /// transform); the scale on each axis for a mesh, whose own origin is the middle of its base; ignored for a
  /// locator.
  Vec3 size = Vec3::Ones();
  std::string asset;                 ///< A mesh's file (OBJ, FBX or Alembic) the geometry is read from.
};

void set_dummies(Project& project, const std::vector<Dummy>& dummies);
[[nodiscard]] std::vector<Dummy> dummies_of(const Project& project);

}  // namespace librecam
