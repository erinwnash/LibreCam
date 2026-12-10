// Putting an outside motion-capture clip (mocap.hpp) into the solved scene. Markerless capture from video comes
// without the camera that shot it: its skeleton is in its own units and axes, often placed relative to a camera the
// model imagined, and on its own clock. This finds the similarity (scale, rotation, translation) and the time offset
// that put the clip's joints onto LibreCam's tracks through the solved camera.
//
// Two kinds of clip:
//   * world: the skeleton moves through a fixed space of its own (a gravity-aligned world, a BVH whose root walks).
//     target = world: a joint lands at s R X + t in the solved world and is seen through the solved camera.
//   * camera: the skeleton is placed relative to the camera (most single-view models). target = the solved camera's
//     own frame on each plate frame: the clip rides with the solved camera, s R X + t in camera coordinates.
//     A picture cannot tell how far away something is, so the scale is not measured here: it is held at the clip's
//     units (`units_scale`), and the result says so.
//
// The evidence is trackers bound to joints (a tracker on the actor's head, wrist, ankle). Bind a few by hand, align,
// and let propose_mocap_bindings() find the rest; a camera clip can start with none, from its axis convention.
// Trackers sit on the skin or clothes, not at the joint centre: the fit is robust (Cauchy) and the per-tracker error
// is reported, so a tracker that does not belong to its joint shows.
//
// Learned capture drifts, mostly in depth. `correct_drift` adds a smooth per-frame offset of the whole skeleton,
// pulled towards zero and towards smooth motion, so the skeleton keeps to the tracks; the offsets are reported.

#pragma once

#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/loss.hpp"
#include "librecam/mocap.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

enum class MocapSpace : std::uint8_t { kWorld, kCamera };

/// A tracker that follows a joint of the clip.
struct MocapBinding {
  int track = 0;
  int joint = 0;
};

struct MocapAlignOptions {
  MocapSpace space = MocapSpace::kWorld;
  double rate = 1.0;     ///< Plate frames per clip frame (plate fps / clip fps).
  double offset = 0.0;   ///< Plate frame of the clip's first frame: the starting guess.
  int search_frames = 0;  ///< Also try whole-frame offsets up to this far either side of `offset`.
  bool refine_offset = true;  ///< Then refine the offset to a fraction of a frame.
  /// Clip units to scene units (0.01 when the clip is in centimetres and the scene in metres). A camera clip keeps
  /// it; a world clip starts from it and solves its own scale when the camera's motion can tell.
  double units_scale = 1.0;
  bool solve_scale = true;  ///< World clips only.
  bool correct_drift = false;
  /// Weights of the drift's smoothness (its acceleration per frame) and of its size, in pixels per scene unit at the
  /// actor's distance. The size term only keeps the drift from trading with the translation: keep it small. A depth
  /// drift moves the picture little (the actor only grows or shrinks), so strong weights would hold it back.
  double drift_smoothness = 2.0;
  double drift_prior = 0.02;
  LossConfig loss{LossKind::kCauchy, 4.0};
  int iterations = 100;
  int min_observations = 12;
};

struct MocapAlignment {
  MocapSpace space = MocapSpace::kWorld;
  double scale = 1.0;
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  Vec3 translation = Vec3::Zero();
  double rate = 1.0;
  double offset = 0.0;
  std::map<int, Vec3> drift;  ///< Plate frame -> offset added in the target space (empty: none).
  /// World clips: the camera's motion fixes the scale (true), or the scale stayed where the start put it.
  bool scale_measured = false;
  double rms_px = 0.0;
  int observations = 0;
  std::map<int, double> track_rms_px;
  std::map<int, double> frame_rms_px;
  std::vector<MocapBinding> bindings;
  std::vector<std::string> notes;
};

/// A joint's position at a clip time (in clip frames, fractional: linear between frames). Nothing outside the clip
/// or where the joint is missing.
[[nodiscard]] std::optional<Vec3> clip_position(const MocapClip& clip, int joint, double clip_time);
/// The clip time of a plate frame.
[[nodiscard]] inline double mocap_clip_time(const MocapAlignment& a, double plate_frame) {
  return (plate_frame - a.offset) / a.rate;
}
/// Where a joint is in the solved world on a plate frame. `camera_from_world` by frame (needed for camera clips).
[[nodiscard]] std::optional<Vec3> mocap_world_position(const MocapClip& clip, const MocapAlignment& alignment,
                                                       const std::map<int, Sophus::SE3d>& camera_from_world, int joint,
                                                       int plate_frame);

/// A starting alignment from a convention, before any fit: "opencv" (x right, y down, z forward: the identity),
/// "opengl" (x right, y up, z backward) for camera clips; for world clips "y_up" or "z_up" turned into the solved
/// world's axes as given by `world_up` (the world's up direction, unit).
[[nodiscard]] MocapAlignment mocap_initial_alignment(MocapSpace space, const std::string& convention,
                                                     double units_scale, double rate, double offset,
                                                     const Vec3& world_up = Vec3(0, -1, 0));

[[nodiscard]] Result<MocapAlignment> align_mocap(const Project& project, const MocapClip& clip,
                                                 const std::vector<MocapBinding>& bindings,
                                                 const MocapAlignOptions& options);

/// Trackers that follow a joint under `alignment`: for each tracker (not in `skip`) seen on at least `min_frames`
/// frames of the clip, the joint whose picture stays nearest it, when the median distance is within `max_px` and
/// clearly nearer than any other joint's.
[[nodiscard]] std::vector<MocapBinding> propose_mocap_bindings(const Project& project, const MocapClip& clip,
                                                               const MocapAlignment& alignment,
                                                               const std::set<int>& skip, double max_px = 15.0,
                                                               int min_frames = 8);

[[nodiscard]] nlohmann::json mocap_alignment_to_json(const MocapAlignment& alignment);
[[nodiscard]] Result<MocapAlignment> mocap_alignment_from_json(const nlohmann::json& json);

/// One plate frame of a clip placed in the solved world.
struct MocapPose {
  std::vector<Vec3> positions;             ///< By joint; NaN where the joint is missing.
  std::vector<Eigen::Matrix3d> rotations;  ///< By joint, world from joint. Empty for a position-only clip.
};
/// A clip in the solved world, frame by frame: what alignment gives and refinement (mocap_refine.hpp) corrects.
struct MocapMotion {
  double scale = 1.0;  ///< Clip units to scene units, for the skeleton's offsets.
  std::map<int, MocapPose> frames;
};
/// The aligned clip on each plate frame from `first` to `last` where it has frames (and, for a camera clip, a solved
/// camera). Rotations are interpolated as rotations between clip frames.
[[nodiscard]] MocapMotion aligned_motion(const MocapClip& clip, const MocapAlignment& alignment,
                                         const std::map<int, Sophus::SE3d>& camera_from_world, int first, int last);

/// A motion for the project file ({"scale", "frames": {"<frame>": {"p": [...], "q": [...]}}}), and one frame back.
[[nodiscard]] nlohmann::json mocap_motion_to_json(const MocapMotion& motion);
[[nodiscard]] std::optional<MocapPose> mocap_pose_from_json(const nlohmann::json& motion, int frame);
[[nodiscard]] MocapMotion mocap_motion_from_json(const nlohmann::json& motion);

/// A motion as BVH, one frame per plate frame, in the package's axes: a world position x becomes
/// out_scale * (out_from_world * x). The hierarchy is the clip's, scaled. Needs a BVH clip.
[[nodiscard]] Result<std::string> motion_bvh(const MocapClip& clip, const MocapMotion& motion, double plate_fps,
                                             const Eigen::Matrix3d& out_from_world, double out_scale);
/// A motion as a USD skeleton and its animation (.usda text; UsdSkel), one time sample per plate frame, up axis
/// `up` ("Y" or "Z") and `meters_per_unit` as the camera export states them. Any clip: a position-only one has joints
/// that move without turning.
[[nodiscard]] Result<std::string> motion_usda(const MocapClip& clip, const MocapMotion& motion, double plate_fps,
                                              const Eigen::Matrix3d& out_from_world, double out_scale,
                                              const std::string& up, double meters_per_unit);
/// A motion's joints as JSON (any clip): {"joints": [...], "frames": [{"frame", "positions": [[x,y,z] | null]}]},
/// in the same output axes.
[[nodiscard]] nlohmann::json motion_joints_json(const MocapClip& clip, const MocapMotion& motion,
                                                const Eigen::Matrix3d& out_from_world, double out_scale);

}  // namespace librecam
