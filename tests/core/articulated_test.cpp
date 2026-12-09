// Rotomation: a three-joint body (hips, spine, a raised arm) that walks across, turns and bends, seen by a moving
// camera; the rig is fitted to the tracks bound to its joints.

#include "librecam/articulated.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

#include "support/synth_scene.hpp"

using namespace librecam;         // NOLINT(google-build-using-namespace)
using namespace librecam::synth;  // NOLINT(google-build-using-namespace)

namespace {

constexpr int kFrames = 30;

Rig body_rig() {
  Rig rig;
  rig.name = "body";
  RigJoint hips;
  hips.name = "hips";
  RigJoint spine;
  spine.name = "spine";
  spine.parent = 0;
  spine.offset = Vec3(0.0, 0.5, 0.0);
  spine.min_deg = Vec3(-60, -60, -60);
  spine.max_deg = Vec3(60, 60, 60);
  RigJoint arm;
  arm.name = "arm";
  arm.parent = 1;
  arm.offset = Vec3(0.25, 0.35, 0.0);
  arm.free = {false, false, true};  // a hinge about Z
  arm.min_deg = Vec3(0, 0, -10);
  arm.max_deg = Vec3(0, 0, 120);
  rig.joints = {hips, spine, arm};
  return rig;
}

RigPose truth_pose(int f) {
  const double s = static_cast<double>(f) / (kFrames - 1);
  RigPose p;
  p.root_translation = Vec3(-0.8 + 1.6 * s, -0.2, 6.0 + 0.3 * s);
  p.angles_deg = {Vec3(0.0, 20.0 * s - 10.0, 0.0), Vec3(10.0 * std::sin(3.0 * s), 15.0 * s, 5.0),
                  Vec3(0.0, 0.0, 20.0 + 70.0 * s)};
  return p;
}

struct Body {
  Scene scene;
  RotoSetup setup;
};

Body make_body(unsigned seed, double noise_px = 0.2) {
  SceneSpec spec;
  spec.path = PathKind::kDolly;
  spec.frames = kFrames;
  spec.points = 10;
  spec.baseline = 1.0;
  spec.seed = seed;
  Body b;
  b.scene = make_scene(spec);
  b.scene.project.tracks.clear();
  b.scene.project.trackers.clear();
  for (const auto& [frame, pose] : b.scene.truth.poses) {
    b.scene.project.poses.push_back(FramePose{frame, pose});
  }
  b.setup.rig = body_rig();
  // Points on each joint: a box of markers on the hips, a chest, an arm.
  const std::vector<std::pair<int, Vec3>> points = {
      {0, Vec3(-0.15, 0.0, -0.1)}, {0, Vec3(0.15, 0.0, -0.1)}, {0, Vec3(-0.15, 0.1, 0.1)},
      {0, Vec3(0.15, 0.1, 0.1)},   {0, Vec3(0.0, -0.1, -0.12)}, {1, Vec3(-0.15, 0.2, -0.1)},
      {1, Vec3(0.15, 0.2, -0.1)},  {1, Vec3(0.0, 0.35, -0.12)}, {1, Vec3(0.0, 0.1, 0.12)},
      {2, Vec3(0.0, 0.15, -0.05)}, {2, Vec3(0.0, 0.3, 0.05)},   {2, Vec3(0.0, 0.45, -0.03)}};
  std::mt19937 rng = scene_rng(seed + 3);
  std::normal_distribution<double> noise(0.0, noise_px);
  int id = 900;
  for (const auto& [joint, local] : points) {
    b.setup.bindings.push_back(RigBinding{id, joint, local, false});
    Track t;
    t.id = id;
    for (const auto& [frame, camera] : b.scene.truth.poses) {
      const Vec3 x = forward_kinematics(b.setup.rig, truth_pose(frame))[static_cast<std::size_t>(joint)] * local;
      if (const auto uv = project(Pose{camera}, b.scene.k, x)) {
        t.observations.push_back(Observation{frame, *uv + Vec2(noise(rng), noise(rng))});
      }
    }
    b.scene.project.tracks.push_back(std::move(t));
    ++id;
  }
  return b;
}

double worst_angle_error(const RotoSolution& s) {
  double worst = 0.0;
  for (const auto& [frame, p] : s.poses) {
    const RigPose truth = truth_pose(frame);
    for (std::size_t j = 0; j < p.angles_deg.size(); ++j) {
      worst = std::max(worst, (p.angles_deg[j] - truth.angles_deg[j]).cwiseAbs().maxCoeff());
    }
  }
  return worst;
}

}  // namespace

TEST_CASE("articulated: rotations round-trip through the angles", "[articulated]") {
  for (const Vec3& a : {Vec3(10, 20, 30), Vec3(-45, 80, 170), Vec3(0, 0, 0), Vec3(5, -30, -90)}) {
    const Vec3 back = joint_angles(joint_rotation(a));
    CHECK((joint_rotation(back) - joint_rotation(a)).norm() < 1e-9);
    CHECK((back - a).norm() < 1e-6);
  }
  // X turns first: a point on X is not moved by X, then Y and Z carry it.
  const Vec3 x = joint_rotation(Vec3(90, 0, 90)) * Vec3(1, 0, 0);
  CHECK((x - Vec3(0, 1, 0)).norm() < 1e-12);
}

TEST_CASE("articulated: forward kinematics chains the joints", "[articulated]") {
  const Rig rig = body_rig();
  RigPose p = rest_pose(rig);
  p.root_translation = Vec3(1, 2, 3);
  const auto fk = forward_kinematics(rig, p);
  REQUIRE(fk.size() == 3);
  CHECK((fk[2].translation() - Vec3(1.25, 2.85, 3.0)).norm() < 1e-12);
  p.angles_deg[1] = Vec3(0, 0, 90);  // the spine turns: the arm swings to -X
  const auto bent = forward_kinematics(rig, p);
  CHECK((bent[2].translation() - Vec3(1.0 - 0.35, 2.5 + 0.25, 3.0)).norm() < 1e-12);
}

TEST_CASE("articulated: a broken rig is refused with a reason", "[articulated]") {
  Rig rig = body_rig();
  rig.joints[2].parent = 2;
  CHECK_FALSE(validate_rig(rig).ok());
  rig = body_rig();
  rig.joints[1].parent = -1;
  CHECK_FALSE(validate_rig(rig).ok());
  rig = body_rig();
  rig.joints[2].rest_deg = Vec3(0, 0, 150);  // outside its limits
  CHECK_FALSE(validate_rig(rig).ok());
  CHECK_FALSE(validate_rig(Rig{}).ok());
}

TEST_CASE("articulated: the rig follows a walking, turning, bending body", "[articulated][slow]") {
  const Body b = make_body(21);
  RotoOptions options;
  const auto solved = solve_rotomation(b.scene.project, b.setup, options);
  if (!solved.ok()) {
    FAIL(solved.error().message);
  }
  const RotoSolution& s = solved.value();
  CHECK(s.poses.size() == static_cast<std::size_t>(kFrames));
  CHECK(s.rms_px < 0.5);
  const double worst = worst_angle_error(s);
  INFO("worst angle error " << worst);
  CHECK(worst < 2.0);
  for (const auto& [frame, p] : s.poses) {
    CHECK((p.root_translation - truth_pose(frame).root_translation).norm() < 0.03);
    CHECK(p.angles_deg[2].z() <= 120.0 + 1e-9);  // within its limits
    CHECK(p.angles_deg[2].x() == 0.0);            // a locked axis stays at rest
  }
  CHECK(s.unmeasured.empty());
}

TEST_CASE("articulated: keys are held and a hidden arm is reported, not invented", "[articulated][slow]") {
  Body b = make_body(22);
  // The arm's markers are hidden on frames 10 to 14.
  for (Track& t : b.scene.project.tracks) {
    if (t.id >= 909) {
      std::erase_if(t.observations, [](const Observation& o) { return o.frame >= 10 && o.frame <= 14; });
    }
  }
  b.setup.keys.angles_deg[12][2] = Vec3(0, 0, 50);  // the animator's key in the gap
  const auto solved = solve_rotomation(b.scene.project, b.setup, RotoOptions{});
  REQUIRE(solved.ok());
  const RotoSolution& s = solved.value();
  CHECK(std::abs(s.poses.at(12).angles_deg[2].z() - 50.0) < 1e-9);
  REQUIRE(s.unmeasured.contains(11));
  CHECK(std::ranges::find(s.unmeasured.at(11), 2) != s.unmeasured.at(11).end());
  CHECK_FALSE(s.unmeasured.contains(20));
  CHECK_FALSE(s.notes.empty());
}

TEST_CASE("articulated: the setup round-trips through JSON", "[articulated]") {
  RotoSetup s;
  s.rig = body_rig();
  s.bindings.push_back(RigBinding{5, 2, Vec3(0, 0.1, 0), true});
  s.keys.angles_deg[7][1] = Vec3(1, 2, 3);
  s.keys.root_translation[7] = Vec3(4, 5, 6);
  const auto back = roto_setup_from_json(roto_setup_to_json(s));
  REQUIRE(back.ok());
  CHECK(roto_setup_to_json(back.value()) == roto_setup_to_json(s));
  nlohmann::json bad = roto_setup_to_json(s);
  bad["bindings"][0]["joint"] = 7;
  CHECK_FALSE(roto_setup_from_json(bad).ok());
}
