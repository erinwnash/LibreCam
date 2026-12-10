// The rotomation rig out of LibreCam and a mocap clip into it.
//
// A fitted rig is a skeleton in motion, so it leaves through the same writers as mocap (BVH, USD). A deforming
// object's points leave as a USD point cache. Going the other way, a BVH clip in the solved world becomes a rig with
// keys every few frames, which the animator then edits and Fit the Rig fills in. A position-only clip cannot: it does
// not say how a bone is twisted.

#pragma once

#include <map>
#include <string>
#include <utility>
#include <vector>

#include "librecam/articulated.hpp"
#include "librecam/mocap.hpp"
#include "librecam/mocap_align.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// The rig's hierarchy as a clip (BVH channels in the rig's own rotation order), for motion_bvh and motion_usda.
[[nodiscard]] MocapClip rig_clip(const Rig& rig);
/// The rig posed on each frame, as a motion.
[[nodiscard]] MocapMotion rig_motion(const Rig& rig, const std::map<int, RigPose>& poses);
/// The poses of a fit as the project keeps it (roto_solution_to_json).
[[nodiscard]] std::map<int, RigPose> rig_poses(const nlohmann::json& solution);

/// Like joint_angles, but of the angle sets that give `rotation` the one nearest `near` (degrees), so a sequence of
/// frames turns without jumping by 180 or 360 degrees.
[[nodiscard]] Vec3 joint_angles_near(const Eigen::Matrix3d& rotation, const Vec3& near);

/// A rig made from a BVH clip in the solved world: one joint per clip joint (same index, end sites locked), offsets at
/// the world's size, keys of every joint and the root every `key_stride` frames, and `bindings` carried over.
[[nodiscard]] Result<RotoSetup> rig_from_mocap(const MocapClip& clip, const MocapMotion& motion,
                                               const std::vector<MocapBinding>& bindings, int key_stride = 12);

/// Turns the joint above `joint` so that `joint` moves to `target` (a world point), by the smallest turn of the bone;
/// returns the parent and its new angles. Dragging a joint on the plate poses the rig with this.
[[nodiscard]] Result<std::pair<int, Vec3>> pose_towards(const Rig& rig, const RigPose& pose, int joint,
                                                        const Vec3& target);

/// Points moving over frames as a USD point cache (UsdGeomPoints, one time sample per frame, ids kept). `frames`:
/// frame -> track -> world position; a track missing on a frame holds its last place.
[[nodiscard]] Result<std::string> points_usda(const std::map<int, std::map<int, Vec3>>& frames, double fps,
                                              const Eigen::Matrix3d& out_from_world, double out_scale,
                                              const std::string& up, double meters_per_unit);

}  // namespace librecam
