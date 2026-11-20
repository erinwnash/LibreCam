// World alignment and dummies (chunk 07O).

#include "librecam/alignment.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>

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
