// What was fitted in the world moves with it: each moved thing, put through the same move as the points it describes.

#include "librecam/world_move.hpp"

#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

using namespace librecam;  // NOLINT(google-build-using-namespace)

namespace {

Similarity some_move() {
  Similarity m;
  m.scale = 2.5;
  m.rotation = (Eigen::AngleAxisd(0.7, Vec3::UnitY()) * Eigen::AngleAxisd(0.3, Vec3::UnitX())).toRotationMatrix();
  m.translation = Vec3(1.0, -2.0, 3.0);
  return m;
}

Vec3 moved(const Similarity& m, const Vec3& x) {
  return m.scale * (m.rotation * x) + m.translation;
}

}  // namespace

TEST_CASE("world move: a rotomation rig and its fit move with the world", "[world-move]") {
  const Similarity m = some_move();
  RotoSetup s;
  s.rig.joints.resize(3);
  s.rig.joints[1].parent = 0;
  s.rig.joints[1].offset = Vec3(0.3, 0.1, 0.0);
  s.rig.joints[2].parent = 1;
  s.rig.joints[2].offset = Vec3(0.0, 0.25, 0.05);
  RigPose pose = rest_pose(s.rig);
  pose.root_translation = Vec3(0.2, 0.4, 3.0);
  pose.angles_deg = {Vec3(10, 20, 30), Vec3(0, 45, 0), Vec3(5, 0, -60)};
  s.keys.root_translation[4] = pose.root_translation;
  s.keys.angles_deg[4][0] = pose.angles_deg[0];
  s.bindings.push_back(RigBinding{1, 2, Vec3(0.01, 0.02, 0.0), true});
  const auto before = forward_kinematics(s.rig, pose);
  nlohmann::json solution = {{"frames", {{{"frame", 4}, {"root", {0.2, 0.4, 3.0}}, {"angles", {{10, 20, 30}}}}}},
                             {"tracks", {{{"track", 1}, {"local", {0.01, 0.02, 0.0}}}}}};
  move_roto_setup(s, m);
  move_roto_solution(solution, m);
  RigPose after_pose = pose;
  after_pose.root_translation = s.keys.root_translation.at(4);
  after_pose.angles_deg[0] = s.keys.angles_deg.at(4).at(0);
  const auto after = forward_kinematics(s.rig, after_pose);
  for (std::size_t j = 0; j < before.size(); ++j) {
    CHECK((after[j].translation() - moved(m, before[j].translation())).norm() < 1e-9);
  }
  CHECK((s.bindings[0].local - 2.5 * Vec3(0.01, 0.02, 0.0)).norm() < 1e-12);
  CHECK(std::abs(solution["frames"][0]["root"][0].get<double>() - after_pose.root_translation.x()) < 1e-9);
  CHECK(std::abs(solution["frames"][0]["angles"][0][1].get<double>() - after_pose.angles_deg[0].y()) < 1e-9);
}

TEST_CASE("world move: a deforming object and a mocap motion move with the world", "[world-move]") {
  const Similarity m = some_move();
  DeformSolution d;
  d.modes = 1;
  d.rest[7] = Vec3(0.1, 0.2, 0.3);
  d.mode_vectors[7] = {Vec3(0.0, 0.05, 0.0)};
  d.coefficients[2] = {1.5};
  d.world_from_object[2] = Sophus::SE3d(Sophus::SO3d::rotZ(0.4), Vec3(0.0, 1.0, 4.0));
  const Vec3 before = d.world_position(7, 2).value();
  move_deform_solution(d, m);
  CHECK((d.world_position(7, 2).value() - moved(m, before)).norm() < 1e-9);

  MocapMotion motion;
  motion.frames[0].positions = {Vec3(1, 2, 3)};
  motion.frames[0].rotations = {Eigen::Matrix3d::Identity()};
  move_mocap_motion(motion, m);
  CHECK((motion.frames[0].positions[0] - moved(m, Vec3(1, 2, 3))).norm() < 1e-9);
  CHECK((motion.frames[0].rotations[0] - m.rotation).norm() < 1e-9);

  MocapAlignment world;
  world.scale = 0.01;
  world.translation = Vec3(1, 0, 2);
  const Vec3 x(30, 90, -10);
  const Vec3 was = world.scale * (world.rotation * x) + world.translation;
  move_mocap_alignment(world, m);
  CHECK((world.scale * (world.rotation * x) + world.translation - moved(m, was)).norm() < 1e-9);
}
