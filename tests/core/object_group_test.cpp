// Object groups (chunk 07I): a moving car seen by a moving camera, both motions recovered.

#include "librecam/object_group.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

constexpr int kFrames = 16;

// World from car at frame f: drives along x while turning a little.
Sophus::SE3d car_pose(int f) {
  const double s = static_cast<double>(f) / (kFrames - 1) - 0.5;
  return Sophus::SE3d(Sophus::SO3d::exp(Vec3(0.0, 0.5 * s, 0.0)), Vec3(-4.0 * s, 0.0, 9.0));
}

struct Shot {
  Scene scene;
  std::vector<int> car_tracks;
  std::vector<Vec3> car_points;  // In the car's own frame.
};

Shot make_shot(unsigned seed) {
  SceneSpec spec;
  spec.path = PathKind::kDolly;
  spec.frames = kFrames;
  spec.points = 40;
  spec.noise_px = 0.15;
  spec.baseline = 3.0;
  spec.seed = seed;
  Shot shot;
  shot.scene = make_scene(spec);
  std::mt19937 rng = scene_rng(seed + 100);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  std::normal_distribution<double> noise(0.0, spec.noise_px);
  int id = 1000;
  for (int i = 0; i < 30; ++i) {
    const Vec3 local((unit(rng) - 0.5) * 2.0, (unit(rng) - 0.5) * 1.4, (unit(rng) - 0.5) * 4.0);
    Track track;
    track.id = id;
    bool visible = true;
    for (const auto& [frame, camera] : shot.scene.truth.poses) {
      const auto uv = project(Pose{camera}, shot.scene.k, car_pose(frame) * local);
      if (!uv || uv->x() < 5 || uv->y() < 5 || uv->x() > spec.width - 5 ||
          uv->y() > spec.height - 5) {
        visible = false;
        break;
      }
      track.observations.push_back(Observation{frame, *uv + Vec2(noise(rng), noise(rng))});
    }
    if (!visible) {
      continue;
    }
    shot.car_tracks.push_back(id);
    shot.car_points.push_back(local);
    shot.scene.project.tracks.push_back(std::move(track));
    ++id;
  }
  for (const auto& [frame, pose] : shot.scene.truth.poses) {
    shot.scene.project.poses.push_back(FramePose{frame, pose});
  }
  return shot;
}

}  // namespace

TEST_CASE("object_group: at most one camera group and no shared tracks", "[object_group][slow]") {
  TrackGroup a{"world", GroupKind::kCamera, {1, 2, 3}};
  TrackGroup b{"car", GroupKind::kObject, {10, 11}};
  CHECK(validate_groups({a, b}).ok);
  TrackGroup second{"other world", GroupKind::kCamera, {4}};
  const GroupValidation two = validate_groups({a, second});
  CHECK_FALSE(two.ok);
  CHECK(two.message.find("only one camera group") != std::string::npos);
  TrackGroup overlap{"van", GroupKind::kObject, {11, 12}};
  const GroupValidation shared = validate_groups({a, b, overlap});
  CHECK_FALSE(shared.ok);
  CHECK(shared.message.find("track 11") != std::string::npos);
  CHECK_FALSE(validate_groups({TrackGroup{"empty", GroupKind::kObject, {}}}).ok);
}

TEST_CASE("object_group: a moving car and a moving camera both recover", "[object_group][slow]") {
  const Shot shot = make_shot(7);
  REQUIRE(shot.car_tracks.size() >= 20);
  const TrackGroup car{"car", GroupKind::kObject, shot.car_tracks};
  ObjectOptions options;
  options.scales.push_back(ObjectScale{shot.car_tracks[0], shot.car_tracks[1],
                                       (shot.car_points[0] - shot.car_points[1]).norm()});
  const auto solved = solve_objects(shot.scene.project, {car}, options);
  if (!solved.ok()) {
    FAIL(solved.error().message);
  }
  REQUIRE(solved.value().size() == 1);
  const ObjectSolution& s = solved.value().front();
  CHECK(s.scale_known);
  CHECK(s.motion.size() >= kFrames - 2);

  // The camera's own path is the truth poses given; the car's motion relative to the first frame.
  for (const ObjectMotionFrame& m : s.motion) {
    const Sophus::SE3d relative =
        s.relative_motion(s.motion.front().frame, m.frame).value_or(Sophus::SE3d());
    const Sophus::SE3d truth = car_pose(m.frame) * car_pose(s.motion.front().frame).inverse();
    CHECK((relative.translation() - truth.translation()).norm() < 0.1);
    CHECK((relative.so3().inverse() * truth.so3()).log().norm() * 180.0 / 3.14159265358979 < 0.5);
  }
  // Absolute: the solved points sit where the car's points are in the world at the first frame.
  const Sophus::SE3d world_from_object = s.motion.front().world_from_object;
  double worst = 0.0;
  for (const PointEntry& p : s.points) {
    const auto it = std::find(shot.car_tracks.begin(), shot.car_tracks.end(), p.track_id);
    const Vec3 local = shot.car_points[static_cast<std::size_t>(it - shot.car_tracks.begin())];
    worst = std::max(
        worst, (world_from_object * p.position - car_pose(s.motion.front().frame) * local).norm());
  }
  CHECK(worst < 0.15);
}

TEST_CASE("object_group: without a known size the scale is a flagged guess",
          "[object_group][slow]") {
  const Shot shot = make_shot(8);
  const TrackGroup car{"car", GroupKind::kObject, shot.car_tracks};
  const auto solved = solve_objects(shot.scene.project, {car}, ObjectOptions{});
  REQUIRE(solved.ok());
  CHECK_FALSE(solved.value().front().scale_known);
  CHECK(solved.value().front().scale == 1.0);
}

TEST_CASE("object_group: invalid groups and an unsolved camera are errors",
          "[object_group][slow]") {
  const Shot shot = make_shot(9);
  CHECK_FALSE(solve_objects(shot.scene.project,
                            {TrackGroup{"a", GroupKind::kCamera, {1}},
                             TrackGroup{"b", GroupKind::kCamera, {2}}},
                            ObjectOptions{})
                  .ok());
  Project no_camera = shot.scene.project;
  no_camera.poses.clear();
  CHECK_FALSE(solve_objects(no_camera, {TrackGroup{"car", GroupKind::kObject, shot.car_tracks}},
                            ObjectOptions{})
                  .ok());
}
