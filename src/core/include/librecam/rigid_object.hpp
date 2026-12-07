// Hard-surface (rigid) object tracking: the motion of a rigid object through the shot, from its tracks, with the
// solved camera held. Builds on the object groups (object_group.hpp), whose first estimate comes from structure from
// motion on the object's tracks alone. That estimate places only the frames it could register and trusts every
// observation; this module makes it hold up on real hard surfaces:
//
//   1. Every frame that sees enough of the object's points is placed by RANSAC PnP, so the object has a pose wherever
//      it can be measured, not only where the incremental solve reached.
//   2. A robust bundle adjustment refines the object's poses and its points together (the camera is fixed), with an
//      optional smoothness term on the object's motion in the world for frames that see few points.
//   3. Observations far off the fit (a robust multiple of the median deviation, never under a floor) are set aside
//      and the fit is run again; runs of them on one track become gate-range proposals for the user. Nothing is
//      removed from the project: the proposals are only proposals.
//   4. Known geometry: points on the object whose positions are known in its own frame (a survey, a CAD or scan of
//      the part) seed the object directly when the tracks alone cannot be solved (a hard surface seen with little
//      parallax), fix the object's scale, and can be held while the rest is refined.
//
// The predictions (predict_object_track) give where a tracker's point is on any frame from the solved motion, for
// re-acquiring a feature lost behind something (DriverOptions::predict) and for checking a track against its object.
//
// Observations must be on the ideal (undistorted) plate, as for the camera solve.

#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "librecam/loss.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

struct RigidObjectOptions {
  /// RANSAC threshold for placing a frame by PnP, pixels.
  double ransac_threshold_px = 3.0;
  /// Points a frame must see to be placed by PnP (at least 4).
  int min_points_per_frame = 5;
  LossConfig loss{LossKind::kCauchy, 1.0};
  int iterations = 60;
  /// An observation further off the fit than this many robust standard deviations (1.4826 x the median deviation)
  /// is set aside, but never one within `outlier_floor_px`.
  double outlier_sigmas = 4.0;
  double outlier_floor_px = 1.5;
  /// Fit, set aside, fit again: how many times.
  int rounds = 2;
  /// Weight of the smoothness term on the object's motion in the world (second difference of its position, in
  /// world units, and of its rotation, in radians, per frame, both scaled by this). 0 leaves it out.
  double smoothness = 0.0;
  /// Refine the object's points (true) or hold them where they are (false: a known shape).
  bool refine_points = true;
  /// Points known in the object's own frame (track id -> position). They seed the object when the tracks cannot be
  /// solved, fix its scale and frame, and are held during refinement when `hold_known` is set.
  std::map<int, Vec3> known_points;
  bool hold_known = true;
  /// Shortest run of consecutive set-aside frames on one track that becomes a gate-range proposal.
  int min_gate_frames = 3;
};

/// An observation the fit set aside.
struct RigidOutlier {
  int track = 0;
  int frame = 0;
  double deviation_px = 0.0;
};

/// A proposed gate range: a stretch of one track the fit disagrees with (a tracker sliding off the surface, a
/// reflection, an occluder). For the user to apply or not.
struct RigidGateProposal {
  int track = 0;
  int first = 0;
  int last = 0;
  double worst_px = 0.0;
};

struct RigidObjectReport {
  std::vector<int> placed_by_pnp;  ///< Frames the first estimate did not place and PnP did.
  std::vector<int> unplaced;       ///< Frames that see the object's tracks but could not be placed.
  std::vector<RigidOutlier> outliers;
  std::vector<RigidGateProposal> gate_proposals;
  std::map<int, double> frame_rms_px;  ///< Over the observations kept.
  std::map<int, double> track_rms_px;  ///< Over the observations kept.
  double rms_px = 0.0;
  bool used_known_geometry = false;  ///< Known points seeded the object or fixed its frame and scale.
  bool seeded_from_known = false;    ///< The tracks alone could not be solved; the known points stood in.
  double aligned_scale = 1.0;        ///< The scale the alignment onto the known points applied (1 when none).
  double outlier_threshold_px = 0.0;  ///< The threshold of the last round.
};

/// Camera-relative poses and the points of one rigid object, as this module works on them.
struct RigidObjectState {
  std::map<int, Sophus::SE3d> camera_from_object;  ///< By frame.
  std::map<int, Vec3> points;                      ///< By track id, in the object's frame.
};

/// Refine a rigid object. `project` gives the intrinsics, the solved camera (one pose per frame, world) and the
/// tracks; `tracks` are the object's. `state` holds the first estimate (points; poses where known) and receives the
/// result. An error when too little is left to place the object on any frame.
[[nodiscard]] Result<RigidObjectReport> refine_rigid_object(const Project& project, const std::vector<int>& tracks,
                                                            RigidObjectState& state,
                                                            const RigidObjectOptions& options);

/// The object seeded from known points alone: every frame placed by PnP on them. An error when no frame sees enough.
[[nodiscard]] Result<RigidObjectState> seed_from_known_points(const Project& project, const std::vector<int>& tracks,
                                                              const RigidObjectOptions& options);

/// Moves an object's estimate onto the known points (a similarity fitted on the tracks that have both, at least
/// three): points are mapped into the known frame and scale, and the poses follow. Returns the scale applied, or
/// nothing when fewer than three tracks have both.
[[nodiscard]] std::optional<double> align_to_known_points(RigidObjectState& state, const std::map<int, Vec3>& known);

/// World pose of the object at `frame` from its solved motion (world_from_object by frame): the frame's own, or
/// interpolated between the nearest frames either side, or carried on at the last motion for up to `extrapolate`
/// frames past either end. Nothing beyond that.
[[nodiscard]] std::optional<Sophus::SE3d> object_pose_at(const std::map<int, Sophus::SE3d>& world_from_object,
                                                         int frame, int extrapolate = 3);

/// Where a point of the object (object frame) is on the plate at `frame`: through the object's motion and the
/// camera at that frame (pinhole, ideal plate). Nothing when either is missing or the point is behind the camera.
[[nodiscard]] std::optional<Vec2> predict_object_track(const std::map<int, Sophus::SE3d>& world_from_object,
                                                       const Vec3& object_point, const CameraDef& camera,
                                                       const std::map<int, Sophus::SE3d>& camera_from_world,
                                                       int frame, int extrapolate = 3);

}  // namespace librecam
