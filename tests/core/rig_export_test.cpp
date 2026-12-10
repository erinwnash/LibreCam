// A rig out as BVH and back, a BVH clip made into a rig, posing by dragging, and the point cache.

#include "librecam/rig_export.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <sstream>

using namespace librecam;  // NOLINT(google-build-using-namespace)

namespace {

Rig arm() {
  Rig r;
  r.name = "arm";
  r.joints.resize(3);
  r.joints[0].name = "shoulder";
  r.joints[1].name = "elbow";
  r.joints[1].parent = 0;
  r.joints[1].offset = Vec3(0.3, 0.0, 0.0);
  r.joints[2].name = "wrist";
  r.joints[2].parent = 1;
  r.joints[2].offset = Vec3(0.27, 0.0, 0.0);
  return r;
}

MocapClip swinging() {
  std::ostringstream b;
  b << "HIERARCHY\nROOT hips\n{\n OFFSET 0 0 0\n CHANNELS 6 Xposition Yposition Zposition Zrotation Xrotation "
       "Yrotation\n JOINT arm\n {\n  OFFSET 0 50 0\n  CHANNELS 3 Xrotation Zrotation Yrotation\n"
       "  End Site\n  {\n   OFFSET 30 0 0\n  }\n }\n}\nMOTION\nFrames: 40\nFrame Time: 0.04\n";
  for (int i = 0; i < 40; ++i) {
    b << i << " 90 0 0 0 0  " << 10.0 * i << " 20 5\n";  // the arm turns right round
  }
  auto clip = parse_bvh(b.str());
  REQUIRE(clip.ok());
  return clip.value();
}

}  // namespace

TEST_CASE("rig export: a fitted rig written as BVH reads back where it was", "[rig-export]") {
  const Rig rig = arm();
  std::map<int, RigPose> poses;
  for (int f = 10; f < 14; ++f) {
    RigPose p = rest_pose(rig);
    p.root_translation = Vec3(0.1 * f, 1.0, 3.0);
    p.angles_deg = {Vec3(10, 20, 30 + f), Vec3(0, -45, 2.0 * f), Vec3(5, 0, 0)};
    poses[f] = p;
  }
  const MocapMotion motion = rig_motion(rig, poses);
  const auto text = motion_bvh(rig_clip(rig), motion, 24.0, Eigen::Matrix3d::Identity(), 1.0);
  REQUIRE(text.ok());
  const auto again = parse_bvh(text.value());
  REQUIRE(again.ok());
  for (int i = 0; i < 4; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      CHECK((again.value().positions[static_cast<std::size_t>(i)][j] - motion.frames.at(10 + i).positions[j]).norm() <
            1e-4);
    }
  }
}

TEST_CASE("rig export: a BVH clip becomes a rig whose keys pose it where the clip was", "[rig-export]") {
  const MocapClip clip = swinging();
  MocapAlignment a;
  a.scale = 0.01;
  a.translation = Vec3(0.0, 0.0, 4.0);
  const MocapMotion motion = aligned_motion(clip, a, {}, 0, 39);
  const auto setup = rig_from_mocap(clip, motion, {MocapBinding{5, 1}, MocapBinding{6, 2}}, 10);
  REQUIRE(setup.ok());
  const Rig& rig = setup.value().rig;
  CHECK(rig.joints.size() == clip.joints.size());
  CHECK(setup.value().bindings.size() == 2);
  CHECK(setup.value().keys.angles_deg.size() == 5);  // 0, 10, 20, 30 and the last
  double largest_step = 0.0;
  Vec3 before = Vec3::Zero();
  bool have = false;
  for (const auto& [frame, by_joint] : setup.value().keys.angles_deg) {
    RigPose p = rest_pose(rig);
    for (const auto& [joint, angles] : by_joint) {
      p.angles_deg[static_cast<std::size_t>(joint)] = angles;
    }
    p.root_translation = setup.value().keys.root_translation.at(frame);
    const auto posed = forward_kinematics(rig, p);
    for (std::size_t j = 0; j < posed.size(); ++j) {
      CHECK((posed[j].translation() - motion.frames.at(frame).positions[j]).norm() < 1e-6);
    }
    if (have) {
      largest_step = std::max(largest_step, (by_joint.at(1) - before).cwiseAbs().maxCoeff());
    }
    before = by_joint.at(1);
    have = true;
  }
  CHECK(largest_step < 150.0);  // 100 degrees a key: no jump back round
  CHECK_FALSE(rig_from_mocap(MocapClip{}, motion, {}).ok());
}

TEST_CASE("rig export: dragging a joint turns the one above to reach for it", "[rig-export]") {
  const Rig rig = arm();
  RigPose p = rest_pose(rig);
  p.root_translation = Vec3(0.0, 0.0, 3.0);
  const Vec3 target(0.3, 0.25, 3.0);  // for the wrist, around the elbow at (0.3, 0, 3)
  const auto turned = pose_towards(rig, p, 2, target);
  REQUIRE(turned.ok());
  CHECK(turned.value().first == 1);
  p.angles_deg[1] = turned.value().second;
  const Vec3 wrist = forward_kinematics(rig, p)[2].translation();
  CHECK((wrist - Vec3(0.3, 0.27, 3.0)).norm() < 1e-9);
  CHECK_FALSE(pose_towards(rig, p, 0, target).ok());
}

TEST_CASE("rig export: a point cache holds each point over the frames", "[rig-export]") {
  std::map<int, std::map<int, Vec3>> frames;
  frames[1] = {{4, Vec3(1, 2, 3)}};
  frames[2] = {{4, Vec3(1, 2, 4)}, {9, Vec3(0, 0, 1)}};
  const auto usd = points_usda(frames, 24.0, Eigen::Matrix3d::Identity(), 1.0, "Y", 1.0);
  REQUIRE(usd.ok());
  CHECK(usd.value().find("int64[] ids = [4, 9]") != std::string::npos);
  CHECK(usd.value().find("1: [(1, 2, 3), (0, 0, 1)]") != std::string::npos);
  CHECK_FALSE(points_usda({}, 24.0, Eigen::Matrix3d::Identity(), 1.0, "Y", 1.0).ok());
}
