// Rotomation: an articulated rig (a hierarchy of joints, each turning about its parent) fitted to the 2D tracks of a
// moving body, frame by frame, with the solved camera held.
//
// The rig. Each joint sits at a fixed offset in its parent's frame and turns by three angles, applied X first, then Y,
// then Z (R = Rz * Ry * Rx, the "xyz" rotate order of the common 3D packages). An axis can be locked, and each free
// axis has limits. The root joint also moves: its offset is replaced by a translation solved per frame.
//
// Tracks are bound to joints: a tracker on a forearm is a point fixed in the forearm joint's frame. The fit moves the
// root and turns the joints so that every bound point lands on its tracker, frame by frame, with the camera solved:
//
//   * keys set by the user (a joint's angles, or the root's position, on a frame) are held exactly;
//   * every other frame starts where the keys put it (angles interpolated between keys) and where a PnP of the rig's
//     current pose puts the root, then all frames are refined together;
//   * a smoothness term on the second difference of each joint's angles carries frames where little is seen;
//   * a joint none of whose points (its own or below it) is seen on a frame cannot be measured there: it stays where
//     the keys and its neighbours put it, and the report lists it.
//
// Points' places on their joints can be given (measured off a model) or solved with the rest; scale comes from the
// rig's offsets, which are taken as known.

#pragma once

#include <array>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/loss.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

struct RigJoint {
  std::string name;
  int parent = -1;               ///< Index of the parent joint; -1 for the root (exactly one).
  Vec3 offset = Vec3::Zero();    ///< Where the joint sits in its parent's frame. Ignored on the root.
  std::array<bool, 3> free = {true, true, true};  ///< Which of the X, Y, Z angles may move.
  Vec3 min_deg = Vec3::Constant(-180.0);
  Vec3 max_deg = Vec3::Constant(180.0);
  Vec3 rest_deg = Vec3::Zero();  ///< The angles a joint starts from when nothing else says.
};

struct Rig {
  std::string name;
  std::vector<RigJoint> joints;  ///< Parents before children.
};

/// A tracker bound to a joint: the point it follows, fixed in the joint's frame.
struct RigBinding {
  int track = 0;
  int joint = 0;
  Vec3 local = Vec3::Zero();
  bool solve_local = false;  ///< Let the fit move the point on its joint (true) or hold it (false).
};

/// One frame of the rig: the root's position in the world and every joint's angles (degrees, X Y Z).
struct RigPose {
  Vec3 root_translation = Vec3::Zero();
  std::vector<Vec3> angles_deg;
};

/// Keys: held exactly by the fit.
struct RigKeys {
  std::map<int, std::map<int, Vec3>> angles_deg;  ///< frame -> joint -> angles.
  std::map<int, Vec3> root_translation;           ///< frame -> root position.
};

/// Everything a rig needs to be fitted, as the project keeps it.
struct RotoSetup {
  Rig rig;
  std::vector<RigBinding> bindings;
  RigKeys keys;
};

struct RotoOptions {
  int first_frame = 0;
  int last_frame = -1;  ///< Below first_frame: every frame the camera is solved on.
  /// Weight of the second difference of the angles (pixels per radian) and of the root's position (pixels per world
  /// unit). 0 removes it.
  double smoothness = 20.0;
  LossConfig loss{LossKind::kCauchy, 2.0};
  int iterations = 200;
};

struct RotoSolution {
  std::map<int, RigPose> poses;                         ///< By frame.
  std::map<int, std::vector<Sophus::SE3d>> world_from_joint;  ///< By frame, one per joint.
  std::map<int, Vec3> locals;                           ///< Track -> its point on its joint, as fitted.
  double rms_px = 0.0;
  std::map<int, double> frame_rms_px;
  std::map<int, double> track_rms_px;
  /// Frames on which a joint could not be measured (none of its points seen): frame -> joints.
  std::map<int, std::vector<int>> unmeasured;
  std::vector<std::string> notes;
};

/// Checks a rig: one root, parents before children, limits that hold the rest angles, finite numbers.
[[nodiscard]] Status validate_rig(const Rig& rig);

/// Rotation of a joint's angles (degrees): Rz * Ry * Rx.
[[nodiscard]] Eigen::Matrix3d joint_rotation(const Vec3& angles_deg);
/// The angles (degrees) of a rotation, inverse of `joint_rotation` (Y in -90 to 90).
[[nodiscard]] Vec3 joint_angles(const Eigen::Matrix3d& rotation);

/// Every joint's pose in the world for one frame of the rig.
[[nodiscard]] std::vector<Sophus::SE3d> forward_kinematics(const Rig& rig, const RigPose& pose);

/// The rig in its rest pose (or `pose` when given) with the root at the origin.
[[nodiscard]] RigPose rest_pose(const Rig& rig);

/// Fits the rig to its bound tracks over the frame range, the camera (poses, intrinsics) taken from `project` and held.
[[nodiscard]] Result<RotoSolution> solve_rotomation(const Project& project, const RotoSetup& setup,
                                                    const RotoOptions& options);

[[nodiscard]] nlohmann::json roto_setup_to_json(const RotoSetup& setup);
[[nodiscard]] Result<RotoSetup> roto_setup_from_json(const nlohmann::json& json);
[[nodiscard]] nlohmann::json roto_solution_to_json(const RotoSolution& solution);

}  // namespace librecam
