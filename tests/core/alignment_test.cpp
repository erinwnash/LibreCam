// World alignment and dummies (chunk 07O).

#include "librecam/alignment.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

Project solved_planar_project() {
  SceneSpec spec;
  spec.frames = 8;
  spec.points = 30;
  spec.planar = true;  // Every point on one plane: the "ground".
  spec.noise_px = 0.0;
  const Scene scene = make_scene(spec);
  Project p = scene.project;
  for (const auto& [frame, pose] : scene.truth.poses) {
    p.poses.push_back(FramePose{frame, pose});
  }
  for (const auto& [id, x] : scene.truth.points) {
    p.points.push_back(PointEntry{id, x});
  }
  return p;
}

Vec3 point_of(const Project& p, int id) {
  for (const PointEntry& e : p.points) {
    if (e.track_id == id) {
      return e.position;
    }
  }
  return Vec3::Constant(std::nan(""));
}

AlignmentSpec full_spec() {
  AlignmentSpec spec;
  for (int id = 1; id <= 10; ++id) {
    spec.ground_tracks.push_back(id);
  }
  spec.origin_track = 3;
  spec.x_axis_tracks = std::make_pair(3, 7);
  spec.scale = AlignmentSpec::Scale{3, 7, 2.5};
  return spec;
}

}  // namespace

TEST_CASE("alignment: ground, origin, axis and scale are set from points", "[alignment]") {
  Project project = solved_planar_project();
  const auto alignment = compute_alignment(project, full_spec());
  REQUIRE(alignment.ok());
  apply_alignment(project, alignment.value());

  for (int id = 1; id <= 10; ++id) {
    CHECK(std::abs(point_of(project, id).z()) < 1e-9);  // On the ground (Z is up).
  }
  CHECK(point_of(project, 3).norm() < 1e-9);            // The origin.
  const Vec3 along = point_of(project, 7) - point_of(project, 3);
  CHECK(std::abs(along.norm() - 2.5) < 1e-9);           // Real-world scale.
  CHECK(std::abs(along.x() - 2.5) < 1e-9);              // Along +X.
  CHECK(std::abs(along.y()) < 1e-9);
  // Up is the side the cameras are on.
  double camera_height = 0.0;
  for (const FramePose& p : project.poses) {
    camera_height += p.camera_from_world.inverse().translation().z();
  }
  CHECK(camera_height > 0.0);
}

TEST_CASE("alignment: reprojection error is preserved and the transform is recorded", "[alignment]") {
  Project project = solved_planar_project();
  const auto before_rms = reprojection_rms(project);
  REQUIRE(before_rms.ok());
  const double before = before_rms.value();
  const auto alignment = compute_alignment(project, full_spec());
  REQUIRE(alignment.ok());
  const Project original = project;
  apply_alignment(project, alignment.value());
  const auto after_rms = reprojection_rms(project);
  REQUIRE(after_rms.ok());
  CHECK(std::abs(after_rms.value() - before) < 1e-9);

  // Recorded in the project and kept through a save and load.
  const auto loaded = parse_project(serialize_project(project));
  REQUIRE(loaded.ok());
  const std::vector<Similarity> history = alignment_history(loaded.value());
  REQUIRE(history.size() == 1);
  CHECK(std::abs(history[0].scale - alignment.value().scale) < 1e-12);
  CHECK((history[0].translation - alignment.value().translation).norm() < 1e-12);
  CHECK((history[0].rotation - alignment.value().rotation).norm() < 1e-12);
  CHECK(loaded.value().extra.contains("alignment"));

  // A second alignment accumulates: the recorded total maps the original world to the final one.
  Project twice = project;
  AlignmentSpec shift;
  shift.ground_tracks = {1, 2, 3, 4, 5};
  shift.origin_track = 5;
  const auto again = compute_alignment(twice, shift);
  REQUIRE(again.ok());
  apply_alignment(twice, again.value());
  CHECK(alignment_history(twice).size() == 2);
  const nlohmann::json total = twice.extra.at("alignment");
  const double scale = total.at("scale").get<double>();
  const auto& rot = total.at("rotation_xyzw");
  const auto& tr = total.at("translation");
  const Eigen::Matrix3d r = Eigen::Quaterniond(rot[3].get<double>(), rot[0].get<double>(),
                                               rot[1].get<double>(), rot[2].get<double>())
                                .toRotationMatrix();
  const Vec3 mapped = scale * (r * point_of(original, 9)) + Vec3(tr[0].get<double>(), tr[1].get<double>(), tr[2].get<double>());
  CHECK((mapped - point_of(twice, 9)).norm() < 1e-9);
}

TEST_CASE("alignment: bad specs are refused with a reason", "[alignment]") {
  const Project project = solved_planar_project();
  AlignmentSpec two;
  two.ground_tracks = {1, 2};
  CHECK_FALSE(compute_alignment(project, two).ok());
  AlignmentSpec missing = full_spec();
  missing.ground_tracks.push_back(9999);
  CHECK_FALSE(compute_alignment(project, missing).ok());
  AlignmentSpec bad_scale = full_spec();
  bad_scale.scale = AlignmentSpec::Scale{3, 3, 1.0};
  CHECK_FALSE(compute_alignment(project, bad_scale).ok());
  // Collinear ground points define no plane.
  Project line = project;
  for (std::size_t i = 0; i < 4; ++i) {
    line.points[i].position = Vec3(static_cast<double>(i), 0.0, 5.0);
  }
  AlignmentSpec collinear;
  for (std::size_t i = 0; i < 4; ++i) {
    collinear.ground_tracks.push_back(line.points[i].track_id);
  }
  CHECK_FALSE(compute_alignment(line, collinear).ok());
}

TEST_CASE("alignment: dummies are stored with the project and survive a save", "[alignment]") {
  Project project = solved_planar_project();
  Dummy marker;
  marker.name = "tennis ball";
  marker.kind = "locator";
  marker.world_from_dummy = Sophus::SE3d(Sophus::SO3d::exp(Vec3(0.0, 0.3, 0.0)), Vec3(1.0, 0.0, -2.0));
  Dummy ground;
  ground.name = "floor";
  ground.kind = "plane";
  ground.size = Vec3(10.0, 0.0, 10.0);
  set_dummies(project, {marker, ground});
  const auto loaded = parse_project(serialize_project(project));
  REQUIRE(loaded.ok());
  const std::vector<Dummy> back = dummies_of(loaded.value());
  REQUIRE(back.size() == 2);
  CHECK(back[0].name == "tennis ball");
  CHECK((back[0].world_from_dummy.translation() - Vec3(1.0, 0.0, -2.0)).norm() < 1e-12);
  CHECK((back[0].world_from_dummy.so3().inverse() * marker.world_from_dummy.so3()).log().norm() < 1e-9);
  CHECK(back[1].kind == "plane");
  CHECK((back[1].size - Vec3(10.0, 0.0, 10.0)).norm() < 1e-12);
}

TEST_CASE("alignment: many small turns in a row keep every camera a proper rotation", "[alignment]") {
  // The ground boxes turn the world a little at each wheel step. Each step multiplies every camera's rotation by
  // the turn; built back through Sophus's matrix constructor the rounding grew until, after a few hundred steps,
  // Sophus aborted the program ("R is not orthogonal" / "det(R) is not positive").
  Project p = solved_planar_project();
  const Vec3 before = point_of(p, 5);
  const double to_rad = 3.14159265358979323846 / 180.0;
  Eigen::Matrix3d total = Eigen::Matrix3d::Identity();
  for (int i = 0; i < 1500; ++i) {
    Similarity step;
    const double degrees = (i % 2 == 0 ? 0.25 : 2.5) * (i % 300 < 150 ? 1.0 : -1.0);
    step.rotation = (Eigen::AngleAxisd(degrees * to_rad, Vec3::UnitX()) *
                     Eigen::AngleAxisd(0.37 * degrees * to_rad, Vec3::UnitZ()))
                        .toRotationMatrix();
    apply_alignment(p, step);
    total = step.rotation * total;
  }
  for (const FramePose& pose : p.poses) {
    const Eigen::Matrix3d r = pose.camera_from_world.so3().matrix();
    CHECK((r * r.transpose() - Eigen::Matrix3d::Identity()).norm() < 1e-12);
    CHECK(std::abs(pose.camera_from_world.so3().unit_quaternion().norm() - 1.0) < 1e-14);
  }
  CHECK((point_of(p, 5) - total * before).norm() < 1e-9 * std::max(1.0, before.norm()));
}

TEST_CASE("alignment: a rotation is taken from a matrix that is only nearly one", "[alignment]") {
  // Rodrigues, SVD and products of rotations give matrices a little off orthonormal; Sophus aborts on them.
  Eigen::Matrix3d r = Eigen::AngleAxisd(0.7, Vec3(0.2, -0.5, 0.8).normalized()).toRotationMatrix();
  r(0, 1) += 3e-9;
  r(2, 2) -= 2e-9;
  const Sophus::SO3d so3 = rotation_from_matrix(r);
  CHECK((so3.matrix() - r).norm() < 1e-8);
  CHECK(std::abs(so3.unit_quaternion().norm() - 1.0) < 1e-15);
}

TEST_CASE("alignment: the ground is found in the solved points, below the cameras", "[alignment]") {
  // A ground (z = 0 after a tilt) under cameras, a wall standing on it (bigger than the ground, but the cameras
  // stand beside it, on both sides of its plane) and points scattered above.
  Project p;
  const Eigen::Matrix3d tilt = Eigen::AngleAxisd(0.4, Vec3(1, 2, 0).normalized()).toRotationMatrix();
  const Vec3 shift(3.0, -2.0, 5.0);
  int id = 1;
  const auto put = [&](const Vec3& x) { p.points.push_back(PointEntry{id++, Vec3(tilt * x + shift)}); };
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> u(-10.0, 10.0);
  std::vector<int> ground;
  for (int i = 0; i < 30; ++i) {
    ground.push_back(id);
    put(Vec3(u(rng), u(rng), 0.002 * u(rng)));
  }
  for (int i = 0; i < 40; ++i) {
    put(Vec3(0.002 * u(rng), u(rng), 10.0 + u(rng)));  // the wall x = 0
  }
  for (int i = 0; i < 20; ++i) {
    put(Vec3(u(rng), u(rng), 3.0 + std::abs(u(rng))));
  }
  for (int f = 0; f < 10; ++f) {
    const Vec3 eye(f % 2 == 0 ? -6.0 : 6.0, -15.0 + f, 8.0);  // on both sides of the wall, above the ground
    const Sophus::SE3d world_from_camera(Sophus::SO3d(), tilt * eye + shift);
    p.poses.push_back(FramePose{1001 + f, world_from_camera.inverse()});
  }
  const auto found = find_ground(p);
  REQUIRE(found.ok());
  CHECK(found.value().tracks == ground);
  CHECK(found.value().normal.dot(tilt * Vec3::UnitZ()) > 0.9999);  // up, towards the cameras
  CHECK(found.value().rms < 0.02);

  // A camera that dips through the floor: the ground is refused, unless the camera may pass through it; then it is
  // found again, up still towards (most of) the cameras.
  Project dips = p;
  dips.poses.push_back(FramePose{1100, Sophus::SE3d(Sophus::SO3d(), tilt * Vec3(0.0, 0.0, -1.0) + shift).inverse()});
  const auto refused = find_ground(dips);
  CHECK((!refused.ok() || refused.value().tracks != ground));
  const auto allowed = find_ground(dips, 1, /*cameras_one_side=*/false);
  REQUIRE(allowed.ok());
  CHECK(allowed.value().tracks == ground);
  CHECK(allowed.value().normal.dot(tilt * Vec3::UnitZ()) > 0.9999);

  // Too few points, or no flat set below the cameras: refused with a reason.
  Project few;
  few.points = {PointEntry{1, Vec3(0, 0, 0)}, PointEntry{2, Vec3(1, 0, 0)}, PointEntry{3, Vec3(0, 1, 0)}};
  CHECK_FALSE(find_ground(few).ok());
}
