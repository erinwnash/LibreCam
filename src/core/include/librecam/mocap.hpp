// Motion-capture clips from outside LibreCam, typically markerless capture derived by a learned model from video:
// a skeleton's joints per frame, with no camera. Read from BVH (the common interchange: a joint hierarchy with
// offsets and per-frame channels) or from LibreCam's mocap JSON (joint positions per frame, for tools that give
// positions only; tools/mocap/npz_to_librecam.py converts the usual NumPy archives).
//
// A clip lives in its own space: its units (often centimetres), its up axis, its own camera when the model placed
// the body relative to the camera it imagined. mocap_align.hpp puts it into the solved scene.

#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/result.hpp"

namespace librecam {

enum class BvhChannel : std::uint8_t { kXposition, kYposition, kZposition, kXrotation, kYrotation, kZrotation };

struct MocapJoint {
  std::string name;
  int parent = -1;            ///< Index of the parent; -1 for a root.
  Vec3 offset = Vec3::Zero();  ///< BVH: where the joint sits in its parent's frame, at rest.
  std::vector<BvhChannel> channels;  ///< BVH: the joint's channels, in the file's order.
  int first_channel = 0;             ///< BVH: index of its first channel in a frame's values.
  bool end_site = false;             ///< BVH "End Site": a tip with no channels.
};

struct MocapClip {
  std::string name;
  std::string format;  ///< "bvh" or "json".
  double fps = 0.0;    ///< 0 when the file does not say.
  /// What the file says about itself, when it does (JSON): units ("m", "cm", "mm") and space ("world", "camera").
  std::string units;
  std::string space;
  /// Camera clips from a single-view model (JSON, optional): the focal length in pixels the model assumed, and the
  /// width of the image it saw. fit_clip_to_focal() uses them.
  double focal_px = 0.0;
  int image_width = 0;
  std::vector<MocapJoint> joints;
  int channel_count = 0;
  /// BVH: every frame's channel values, as read.
  std::vector<std::vector<double>> motion;
  /// Every frame's joint positions in the clip's space (forward kinematics for BVH). NaN where a joint is missing.
  std::vector<std::vector<Vec3>> positions;

  [[nodiscard]] int frame_count() const { return static_cast<int>(positions.size()); }
  [[nodiscard]] bool has_motion() const { return !motion.empty(); }
  /// Index of a joint by name, or -1.
  [[nodiscard]] int joint_index(std::string_view name) const;
};

/// A camera clip made with another focal length than the solved one stands at the wrong distance: each frame's body
/// is moved along the view axis by the ratio (its own shape and its place across the view stay). Nothing is done
/// unless the clip is a camera clip that states its focal length.
void fit_clip_to_focal(MocapClip& clip, double plate_fx, int plate_width);

/// 2D joints seen by a capture model on the same video: {"format": "librecam-keypoints", "version": 1, "fps": 30,
/// "image_width": 1920, "image_height": 1080, "joints": ["head", ...],
/// "frames": [[[u, v, confidence] or null, ...], ...]}.
struct MocapKeypoints {
  double fps = 0.0;
  int image_width = 0;
  int image_height = 0;
  std::vector<std::string> joints;
  std::vector<std::vector<std::optional<std::array<double, 3>>>> frames;
};
[[nodiscard]] Result<MocapKeypoints> parse_mocap_keypoints(std::string_view text);
[[nodiscard]] Result<MocapKeypoints> read_mocap_keypoints(const std::filesystem::path& path);

/// What a clip appears to be, to show on load: a wrong unit or up axis is the likeliest reason an alignment fails.
struct MocapSummary {
  std::string up;               ///< "+y", "-y", "+z", ...: the clip axis its head points along.
  bool up_from_names = false;   ///< From head and foot joints (true), or guessed from the body's longest side.
  double units_scale = 1.0;     ///< Clip units to metres.
  bool units_stated = false;    ///< The file says (true), or guessed from the body's size.
  double height_m = 0.0;        ///< The body's largest extent along `up`, median over frames.
  double travel_m = 0.0;        ///< How far the first joint travels over the clip.
  double seconds = 0.0;         ///< 0 when the frame rate is unknown.
};
[[nodiscard]] MocapSummary describe_mocap_clip(const MocapClip& clip);

[[nodiscard]] Result<MocapClip> parse_bvh(std::string_view text);
/// LibreCam mocap JSON: {"format": "librecam-mocap", "version": 1, "fps": 30, "units": "m", "space": "camera",
/// "joints": [{"name": "pelvis", "parent": -1}, ...], "frames": [[[x, y, z] or null, ...], ...]}.
[[nodiscard]] Result<MocapClip> parse_mocap_json(std::string_view text);
/// Reads a .bvh or .json file (by its extension).
[[nodiscard]] Result<MocapClip> read_mocap_file(const std::filesystem::path& path);

/// Joint positions of one BVH frame (forward kinematics of `values`, which has clip.channel_count numbers).
[[nodiscard]] std::vector<Vec3> bvh_positions(const MocapClip& clip, const std::vector<double>& values);
/// Each joint's frame in the clip's space for one BVH frame (rotation and position).
[[nodiscard]] std::vector<Sophus::SE3d> bvh_joint_frames(const MocapClip& clip, const std::vector<double>& values);

/// The rotation of a joint's rotation channels (degrees), applied in the listed order: R = R1 * R2 * R3.
[[nodiscard]] Eigen::Matrix3d bvh_rotation(const std::vector<BvhChannel>& channels, const std::vector<double>& degrees);
/// Angles (degrees) for `channels`' rotation order that give `rotation`; `near` (same order) picks the turn closest to
/// it, so a sequence of frames does not jump by 360 degrees.
[[nodiscard]] std::vector<double> bvh_angles(const std::vector<BvhChannel>& channels, const Eigen::Matrix3d& rotation,
                                             const std::vector<double>& near = {});

/// A BVH file of the clip's hierarchy with the given frames (each clip.channel_count values).
[[nodiscard]] std::string write_bvh(const MocapClip& clip, const std::vector<std::vector<double>>& motion,
                                    double frame_time);

}  // namespace librecam
