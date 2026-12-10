// Markerless mocap in the solved scene: a walking skeleton (BVH, centimetres, Y up, on its own clock) put onto the
// tracks of a solved shot, as a world clip and as a camera clip, with drift, and written back out as BVH.

#include "librecam/mocap.hpp"
#include "librecam/mocap_align.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <nlohmann/json.hpp>
#include <random>
#include <sstream>

#include "support/synth_scene.hpp"

using namespace librecam;         // NOLINT(google-build-using-namespace)
using namespace librecam::synth;  // NOLINT(google-build-using-namespace)

namespace {

constexpr int kPlateFrames = 60;
constexpr int kClipFrames = 80;
constexpr int kTrueOffset = 7;  // clip frame i is plate frame i + 7

/// A small skeleton walking along X, in centimetres, Y up.
std::string walking_bvh() {
  std::ostringstream b;
  b << "HIERARCHY\nROOT Hips\n{\n OFFSET 0 0 0\n CHANNELS 6 Xposition Yposition Zposition Zrotation Xrotation "
       "Yrotation\n"
       " JOINT Spine\n {\n  OFFSET 0 20 0\n  CHANNELS 3 Zrotation Xrotation Yrotation\n"
       "  JOINT Head\n  {\n   OFFSET 0 32 0\n   CHANNELS 3 Zrotation Xrotation Yrotation\n"
       "   End Site\n   {\n    OFFSET 0 18 0\n   }\n  }\n"
       "  JOINT LeftArm\n  {\n   OFFSET 18 26 0\n   CHANNELS 3 Zrotation Xrotation Yrotation\n"
       "   End Site\n   {\n    OFFSET 0 -55 0\n   }\n  }\n"
       "  JOINT RightArm\n  {\n   OFFSET -18 26 0\n   CHANNELS 3 Zrotation Xrotation Yrotation\n"
       "   End Site\n   {\n    OFFSET 0 -55 0\n   }\n  }\n }\n"
       " JOINT LeftLeg\n {\n  OFFSET 10 -5 0\n  CHANNELS 3 Zrotation Xrotation Yrotation\n"
       "  End Site\n  {\n   OFFSET 0 -85 0\n  }\n }\n"
       " JOINT RightLeg\n {\n  OFFSET -10 -5 0\n  CHANNELS 3 Zrotation Xrotation Yrotation\n"
       "  End Site\n  {\n   OFFSET 0 -85 0\n  }\n }\n}\n";
  b << "MOTION\nFrames: " << kClipFrames << "\nFrame Time: 0.0416667\n";
  for (int i = 0; i < kClipFrames; ++i) {
    const double swing = 25.0 * std::sin(0.3 * i);
    b << (-120.0 + 3.0 * i) << " " << 92.0 + 2.0 * std::sin(0.6 * i) << " " << 10.0 * std::sin(0.05 * i)  // hips
      << " 0 0 " << 20.0 * std::sin(0.04 * i)                                                             //
      << " " << 3.0 * std::sin(0.3 * i) << " 5 0"                                                         // spine
      << " 0 " << -5.0 + 8.0 * std::sin(0.1 * i) << " 0"                                                  // head
      << " 0 " << swing << " 0"                                                                           // left arm
      << " 0 " << -swing << " 0"                                                                          // right arm
      << " 0 " << -swing << " 0"                                                                          // left leg
      << " 0 " << swing << " 0\n";                                                                        // right leg
  }
  return b.str();
}

/// Clip to world, the truth for world clips: centimetres to metres, Y up to the scene's Y down, turned a little.
struct ClipToWorld {
  double scale = 0.01;
  Eigen::Matrix3d rotation =
      (Eigen::AngleAxisd(0.4, Vec3::UnitY()) * Eigen::AngleAxisd(3.14159265358979, Vec3::UnitX())).toRotationMatrix();
  Vec3 translation = Vec3(0.2, 0.0, 3.5);
  [[nodiscard]] Vec3 world(const Vec3& x) const { return scale * (rotation * x) + translation; }
};

struct Shot {
  Scene scene;
  MocapClip clip;
  std::map<int, Sophus::SE3d> cams;
  std::vector<int> body_tracks;
  std::map<int, int> joint_of;  // track -> joint
};

/// Joints a tracker follows: the head top, the hands, the feet, the hips, the spine.
const std::vector<std::string> kTracked = {"Head_end",     "LeftArm_end", "RightArm_end", "LeftLeg_end",
                                           "RightLeg_end", "Hips",        "Spine"};

Shot make_shot(unsigned seed, double noise_px = 0.4) {
  SceneSpec spec;
  spec.path = PathKind::kDolly;
  spec.frames = kPlateFrames;
  spec.points = 30;
  spec.noise_px = 0.3;
  spec.baseline = 2.0;
  spec.seed = seed;
  Shot s;
  s.scene = make_scene(spec);
  for (const auto& [frame, pose] : s.scene.truth.poses) {
    s.scene.project.poses.push_back(FramePose{frame, pose});
    s.cams[frame] = pose;
  }
  auto clip = parse_bvh(walking_bvh());
  REQUIRE(clip.ok());
  s.clip = std::move(clip.value());
  const ClipToWorld truth;
  std::mt19937 rng = scene_rng(seed + 11);
  std::normal_distribution<double> noise(0.0, noise_px);
  int id = 7000;
  for (const std::string& name : kTracked) {
    const int joint = s.clip.joint_index(name);
    REQUIRE(joint >= 0);
    Track t;
    t.id = id;
    for (const auto& [frame, pose] : s.scene.truth.poses) {
      const int i = frame - kTrueOffset;
      if (i < 0 || i >= kClipFrames) {
        continue;
      }
      const Vec3 w = truth.world(s.clip.positions[static_cast<std::size_t>(i)][static_cast<std::size_t>(joint)]);
      if (const auto uv = project(Pose{pose}, s.scene.k, w)) {
        t.observations.push_back(Observation{frame, *uv + Vec2(noise(rng), noise(rng))});
      }
    }
    s.body_tracks.push_back(id);
    s.joint_of[id] = joint;
    s.scene.project.tracks.push_back(std::move(t));
    ++id;
  }
  return s;
}

std::vector<MocapBinding> all_bindings(const Shot& s) {
  std::vector<MocapBinding> b;
  for (const auto& [track, joint] : s.joint_of) {
    b.push_back(MocapBinding{track, joint});
  }
  return b;
}

/// The same clip as a camera clip: every frame's joints in the camera's frame of the plate frame it belongs to, in
/// the "opengl" axes (y up, z backward), in centimetres, positions only (mocap JSON), with an optional depth drift.
MocapClip camera_clip(const Shot& s, double drift_cm = 0.0) {
  const ClipToWorld truth;
  nlohmann::json j = {{"format", "librecam-mocap"}, {"version", 1}, {"fps", 24}, {"units", "cm"},
                      {"space", "camera"}};
  nlohmann::json joints = nlohmann::json::array();
  for (const MocapJoint& joint : s.clip.joints) {
    joints.push_back({{"name", joint.name}, {"parent", joint.parent}});
  }
  j["joints"] = joints;
  nlohmann::json frames = nlohmann::json::array();
  for (int i = 0; i < kClipFrames; ++i) {
    const auto cam = s.cams.find(i + kTrueOffset);
    nlohmann::json f = nlohmann::json::array();
    for (std::size_t n = 0; n < s.clip.joints.size(); ++n) {
      if (cam == s.cams.end()) {
        f.push_back(nullptr);
        continue;
      }
      Vec3 c = cam->second * truth.world(s.clip.positions[static_cast<std::size_t>(i)][n]);
      c.z() += 0.01 * drift_cm * std::sin(0.08 * i);
      const Vec3 gl = Vec3(c.x(), -c.y(), -c.z()) / 0.01;
      f.push_back({gl.x(), gl.y(), gl.z()});
    }
    frames.push_back(f);
  }
  j["frames"] = frames;
  auto clip = parse_mocap_json(j.dump());
  REQUIRE(clip.ok());
  return clip.value();
}

}  // namespace

TEST_CASE("mocap: BVH angles round-trip in every rotation order", "[mocap]") {
  const std::vector<std::vector<BvhChannel>> orders = {
      {BvhChannel::kXrotation, BvhChannel::kYrotation, BvhChannel::kZrotation},
      {BvhChannel::kXrotation, BvhChannel::kZrotation, BvhChannel::kYrotation},
      {BvhChannel::kYrotation, BvhChannel::kXrotation, BvhChannel::kZrotation},
      {BvhChannel::kYrotation, BvhChannel::kZrotation, BvhChannel::kXrotation},
      {BvhChannel::kZrotation, BvhChannel::kXrotation, BvhChannel::kYrotation},
      {BvhChannel::kZrotation, BvhChannel::kYrotation, BvhChannel::kXrotation}};
  for (const auto& order : orders) {
    for (const std::vector<double>& a : {std::vector<double>{10, 20, 30}, std::vector<double>{-170, 60, 95},
                                         std::vector<double>{0, -80, 0}}) {
      const Eigen::Matrix3d r = bvh_rotation(order, a);
      const std::vector<double> back = bvh_angles(order, r, a);
      CHECK((bvh_rotation(order, back) - r).norm() < 1e-9);
    }
  }
}

TEST_CASE("mocap: a BVH file is read, its joints placed, and written back the same", "[mocap]") {
  const auto clip = parse_bvh(walking_bvh());
  REQUIRE(clip.ok());
  const MocapClip& c = clip.value();
  CHECK(c.frame_count() == kClipFrames);
  CHECK(std::abs(c.fps - 24.0) < 0.01);
  CHECK(c.joints.size() == 12);  // 7 joints and 5 end sites
  CHECK(c.joint_index("Head_end") >= 0);
  CHECK((c.positions[0][0] - Vec3(-120.0, 92.0, 0.0)).norm() < 1e-9);
  const auto again = parse_bvh(write_bvh(c, c.motion, 1.0 / 24.0));
  REQUIRE(again.ok());
  for (int f : {0, 33, 79}) {
    for (std::size_t j = 0; j < c.joints.size(); ++j) {
      CHECK((again.value().positions[static_cast<std::size_t>(f)][j] - c.positions[static_cast<std::size_t>(f)][j])
                .norm() < 1e-4);
    }
  }
  CHECK_FALSE(parse_bvh("HIERARCHY\nROOT a\n{\n OFFSET 0 0\n}").ok());
  CHECK_FALSE(parse_bvh("nonsense").ok());
  CHECK_FALSE(parse_mocap_json("{\"format\": \"other\"}").ok());
}

TEST_CASE("mocap: a world clip is put on the tracks: scale, turn, place and time offset", "[mocap][slow]") {
  const Shot s = make_shot(31);
  MocapAlignOptions options;
  options.space = MocapSpace::kWorld;
  options.offset = 0.0;
  options.search_frames = 12;
  options.units_scale = 0.01;
  const auto aligned = align_mocap(s.scene.project, s.clip, all_bindings(s), options);
  if (!aligned.ok()) {
    FAIL(aligned.error().message);
  }
  const MocapAlignment& a = aligned.value();
  INFO("offset " << a.offset << " scale " << a.scale << " rms " << a.rms_px);
  CHECK(std::abs(a.offset - kTrueOffset) < 0.1);
  CHECK(std::abs(a.scale / 0.01 - 1.0) < 0.02);
  CHECK(a.scale_measured);
  CHECK(a.rms_px < 1.0);
  const ClipToWorld truth;
  double worst = 0.0;
  for (int f = kTrueOffset; f < kPlateFrames; f += 5) {
    for (std::size_t j = 0; j < s.clip.joints.size(); ++j) {
      const auto w = mocap_world_position(s.clip, a, s.cams, static_cast<int>(j), f);
      REQUIRE(w);
      worst = std::max(worst,
                       (*w - truth.world(s.clip.positions[static_cast<std::size_t>(f - kTrueOffset)][j])).norm());
    }
  }
  INFO("worst joint error " << worst);
  CHECK(worst < 0.03);  // 3 cm

  const auto back = mocap_alignment_from_json(mocap_alignment_to_json(a));
  REQUIRE(back.ok());
  CHECK(std::abs(back.value().offset - a.offset) < 1e-12);
  CHECK((back.value().rotation - a.rotation).norm() < 1e-12);
}

TEST_CASE("mocap: a camera clip finds its own trackers and rides the solved camera", "[mocap][slow]") {
  const Shot s = make_shot(32);
  const MocapClip clip = camera_clip(s);
  // No binding by hand: the clip's axis convention and units find the body's trackers among the scene's.
  const MocapAlignment start = mocap_initial_alignment(MocapSpace::kCamera, "opengl", 0.01, 1.0, kTrueOffset);
  const std::vector<MocapBinding> found = propose_mocap_bindings(s.scene.project, clip, start, {});
  REQUIRE(found.size() == s.body_tracks.size());
  for (const MocapBinding& b : found) {
    REQUIRE(s.joint_of.contains(b.track));
    CHECK(clip.joints[static_cast<std::size_t>(b.joint)].name ==
          s.clip.joints[static_cast<std::size_t>(s.joint_of.at(b.track))].name);
  }
  MocapAlignOptions options;
  options.space = MocapSpace::kCamera;
  options.units_scale = 0.01;
  options.offset = kTrueOffset - 3;
  options.search_frames = 5;
  const auto aligned = align_mocap(s.scene.project, clip, found, options);
  REQUIRE(aligned.ok());
  const MocapAlignment& a = aligned.value();
  CHECK(std::abs(a.offset - kTrueOffset) < 0.1);
  CHECK(a.rms_px < 1.0);
  CHECK((a.rotation - Eigen::Matrix3d(Vec3(1, -1, -1).asDiagonal())).norm() < 0.02);
  CHECK_FALSE(a.scale_measured);
  CHECK_FALSE(a.notes.empty());
  const ClipToWorld truth;
  const auto w = mocap_world_position(clip, a, s.cams, 0, 30);
  REQUIRE(w);
  CHECK((*w - truth.world(s.clip.positions[30 - kTrueOffset][0])).norm() < 0.03);
}

TEST_CASE("mocap: depth drift is taken out smoothly when asked", "[mocap][slow]") {
  const Shot s = make_shot(33);
  const MocapClip clip = camera_clip(s, 40.0);  // the model's depth wanders by 40 cm
  std::vector<MocapBinding> bindings;
  for (const auto& [track, joint] : s.joint_of) {
    bindings.push_back(MocapBinding{track, clip.joint_index(s.clip.joints[static_cast<std::size_t>(joint)].name)});
  }
  MocapAlignOptions options;
  options.space = MocapSpace::kCamera;
  options.units_scale = 0.01;
  options.offset = kTrueOffset;
  const auto plain = align_mocap(s.scene.project, clip, bindings, options);
  options.correct_drift = true;
  const auto corrected = align_mocap(s.scene.project, clip, bindings, options);
  REQUIRE(plain.ok());
  REQUIRE(corrected.ok());
  INFO("rms without " << plain.value().rms_px << ", with " << corrected.value().rms_px);
  CHECK(corrected.value().rms_px < 0.6 * plain.value().rms_px);
  CHECK_FALSE(corrected.value().drift.empty());
}

TEST_CASE("mocap: the aligned BVH puts the joints where the alignment does", "[mocap][slow]") {
  const Shot s = make_shot(34);
  MocapAlignOptions options;
  options.offset = kTrueOffset;
  options.units_scale = 0.01;
  const auto aligned = align_mocap(s.scene.project, s.clip, all_bindings(s), options);
  REQUIRE(aligned.ok());
  const auto text = motion_bvh(s.clip, aligned_motion(s.clip, aligned.value(), s.cams, 10, 40), 24.0, Eigen::Matrix3d::Identity(), 1.0);
  REQUIRE(text.ok());
  const auto back = parse_bvh(text.value());
  REQUIRE(back.ok());
  REQUIRE(back.value().frame_count() == 31);
  double worst = 0.0;
  for (int f = 10; f <= 40; ++f) {
    for (std::size_t j = 0; j < s.clip.joints.size(); ++j) {
      const auto w = mocap_world_position(s.clip, aligned.value(), s.cams, static_cast<int>(j), f);
      REQUIRE(w);
      worst = std::max(worst, (back.value().positions[static_cast<std::size_t>(f - 10)][j] - *w).norm());
    }
  }
  CHECK(worst < 1e-4);
  CHECK_FALSE(
      motion_bvh(camera_clip(s), aligned_motion(camera_clip(s), aligned.value(), s.cams, 10, 40), 24.0,
                 Eigen::Matrix3d::Identity(), 1.0)
          .ok());
}

TEST_CASE("mocap: a camera clip made with another focal length is moved to the right distance", "[mocap]") {
  const std::string text = R"({"format": "librecam-mocap", "version": 1, "units": "m", "space": "camera",
    "focal_px": 500, "image_width": 960, "joints": [{"name": "a", "parent": -1}, {"name": "b", "parent": 0}],
    "frames": [[[0.5, 0.2, 2.0], [0.5, -0.3, 2.2]]]})";
  auto clip = parse_mocap_json(text);
  REQUIRE(clip.ok());
  // The plate is 1920 wide with fx 1500: at the model's image width that is 750, one and a half times what it assumed.
  fit_clip_to_focal(clip.value(), 1500.0, 1920);
  const auto& p = clip.value().positions[0];
  CHECK((p[0] - Vec3(0.5, 0.2, 3.05)).norm() < 1e-9);
  CHECK((p[1] - Vec3(0.5, -0.3, 3.25)).norm() < 1e-9);
}

TEST_CASE("mocap: 2D keypoint files are read, and bad ones refused", "[mocap]") {
  const auto k = parse_mocap_keypoints(R"({"format": "librecam-keypoints", "version": 1, "fps": 30,
    "image_width": 640, "image_height": 480, "joints": ["head", "hand"], "frames": [[[10, 20, 0.5], null], [[1, 2], [3, 4, 1]]]})");
  REQUIRE(k.ok());
  CHECK(k.value().frames.size() == 2);
  CHECK_FALSE(k.value().frames[0][1].has_value());
  CHECK((*k.value().frames[1][0])[2] == 1.0);
  CHECK_FALSE(parse_mocap_keypoints("{}").ok());
  CHECK_FALSE(parse_mocap_keypoints(R"({"format": "librecam-keypoints", "version": 1, "image_width": 640,
    "image_height": 480, "joints": ["head"], "frames": [[]]})").ok());
}
