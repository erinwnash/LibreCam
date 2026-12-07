// Hard-surface (rigid) object tracking: a box-like part carried through the shot, seen by a moving camera.

#include "librecam/rigid_object.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

#include "librecam/object_group.hpp"
#include "support/synth_scene.hpp"

using namespace librecam;         // NOLINT(google-build-using-namespace)
using namespace librecam::synth;  // NOLINT(google-build-using-namespace)

namespace {

constexpr int kFrames = 20;
constexpr double kDeg = 180.0 / 3.14159265358979323846;

// World from part at frame f: moves across and turns.
Sophus::SE3d part_pose(int f) {
  const double s = static_cast<double>(f) / (kFrames - 1) - 0.5;
  return Sophus::SE3d(Sophus::SO3d::exp(Vec3(0.1 * s, 0.8 * s, 0.05 * s)), Vec3(-3.0 * s, 0.3 * s, 8.0));
}

struct Shot {
  Scene scene;
  std::vector<int> part_tracks;
  std::map<int, Vec3> part_points;  // In the part's own frame.
};

/// Points on the faces of a 1.6 x 1.0 x 1.2 box: a hard surface.
Shot make_shot(unsigned seed, double noise_px = 0.15) {
  SceneSpec spec;
  spec.path = PathKind::kDolly;
  spec.frames = kFrames;
  spec.points = 40;
  spec.noise_px = noise_px;
  spec.baseline = 2.0;
  spec.seed = seed;
  Shot shot;
  shot.scene = make_scene(spec);
  std::mt19937 rng = scene_rng(seed + 50);
  std::uniform_real_distribution<double> unit(-0.5, 0.5);
  std::normal_distribution<double> noise(0.0, noise_px);
  int id = 2000;
  for (int i = 0; i < 36; ++i) {
    Vec3 local(1.6 * unit(rng), 1.0 * unit(rng), 1.2 * unit(rng));
    local[i % 3] = (i % 2 == 0 ? 0.5 : -0.5) * Vec3(1.6, 1.0, 1.2)[i % 3];  // on a face
    Track track;
    track.id = id;
    for (const auto& [frame, camera] : shot.scene.truth.poses) {
      const auto uv = project(Pose{camera}, shot.scene.k, part_pose(frame) * local);
      if (uv && uv->x() > 5 && uv->y() > 5 && uv->x() < spec.width - 5 && uv->y() < spec.height - 5) {
        track.observations.push_back(Observation{frame, *uv + Vec2(noise(rng), noise(rng))});
      }
    }
    if (track.observations.size() < kFrames - 2) {
      continue;
    }
    shot.part_tracks.push_back(id);
    shot.part_points[id] = local;
    shot.scene.project.tracks.push_back(std::move(track));
    ++id;
  }
  for (const auto& [frame, pose] : shot.scene.truth.poses) {
    shot.scene.project.poses.push_back(FramePose{frame, pose});
  }
  return shot;
}

Track* track_of(Project& p, int id) {
  for (Track& t : p.tracks) {
    if (t.id == id) {
      return &t;
    }
  }
  return nullptr;
}

/// The worst error of a solved motion against the truth, relative to its first frame: (metres, degrees).
std::pair<double, double> motion_error(const ObjectSolution& s) {
  double worst_t = 0.0;
  double worst_r = 0.0;
  for (const ObjectMotionFrame& m : s.motion) {
    const Sophus::SE3d relative = s.relative_motion(s.motion.front().frame, m.frame).value_or(Sophus::SE3d());
    const Sophus::SE3d truth = part_pose(m.frame) * part_pose(s.motion.front().frame).inverse();
    worst_t = std::max(worst_t, (relative.translation() - truth.translation()).norm());
    worst_r = std::max(worst_r, (relative.so3().inverse() * truth.so3()).log().norm() * kDeg);
  }
  return {worst_t, worst_r};
}

}  // namespace

TEST_CASE("rigid_object: a hard surface is placed on every frame and its error is small", "[rigid_object][slow]") {
  const Shot shot = make_shot(3);
  REQUIRE(shot.part_tracks.size() >= 20);
  ObjectOptions options;
  const auto [a, b] = std::pair{shot.part_tracks[0], shot.part_tracks[1]};
  options.scales.push_back(ObjectScale{a, b, (shot.part_points.at(a) - shot.part_points.at(b)).norm()});
  const auto solved = solve_objects(shot.scene.project, {TrackGroup{"part", GroupKind::kObject, shot.part_tracks}},
                                    options);
  if (!solved.ok()) {
    FAIL(solved.error().message);
  }
  const ObjectSolution& s = solved.value().front();
  CHECK(s.refined);
  CHECK(s.motion.size() == static_cast<std::size_t>(kFrames));
  CHECK(s.rigid.rms_px < 0.4);
  CHECK(s.rigid.gate_proposals.empty());
  const auto [t, r] = motion_error(s);
  CHECK(t < 0.05);
  CHECK(r < 0.3);
}

TEST_CASE("rigid_object: a tracker sliding off the surface is set aside and proposed for a gate",
          "[rigid_object][slow]") {
  Shot shot = make_shot(4);
  const int bad = shot.part_tracks[3];
  Track* t = track_of(shot.scene.project, bad);
  REQUIRE(t != nullptr);
  // Frames 8 to 13: the tracker slides 6 to 16 pixels off.
  for (Observation& o : t->observations) {
    if (o.frame >= 8 && o.frame <= 13) {
      o.uv += Vec2(6.0 + 2.0 * (o.frame - 8), -3.0);
    }
  }
  const auto solved = solve_objects(shot.scene.project, {TrackGroup{"part", GroupKind::kObject, shot.part_tracks}},
                                    ObjectOptions{});
  REQUIRE(solved.ok());
  const ObjectSolution& s = solved.value().front();
  REQUIRE(s.refined);
  bool proposed = false;
  for (const RigidGateProposal& g : s.rigid.gate_proposals) {
    if (g.track == bad) {
      proposed = true;
      CHECK(g.first <= 9);
      CHECK(g.last >= 12);
    }
    CHECK(g.track == bad);  // no other track is accused
  }
  CHECK(proposed);
  CHECK(s.rigid.rms_px < 0.4);  // the slide does not drag the fit
  CHECK(motion_error(s).second < 0.4);
}

TEST_CASE("rigid_object: known points place the part and fix its scale and frame", "[rigid_object][slow]") {
  const Shot shot = make_shot(5);
  RigidObjectOptions options;
  for (std::size_t i = 0; i < 8; ++i) {
    const int id = shot.part_tracks[i];
    options.known_points[id] = shot.part_points.at(id);
  }
  const auto seeded = seed_from_known_points(shot.scene.project, shot.part_tracks, options);
  REQUIRE(seeded.ok());
  CHECK(seeded.value().camera_from_object.size() >= kFrames - 2);
  // The pose is absolute: the part's own frame, at true scale.
  for (const auto& [frame, camera_from_object] : seeded.value().camera_from_object) {
    const Sophus::SE3d truth = shot.scene.truth.poses.at(frame) * part_pose(frame);
    CHECK((camera_from_object.translation() - truth.translation()).norm() < 0.05);
  }

  ObjectOptions object_options;
  object_options.rigid.known_points = options.known_points;
  const auto solved = solve_objects(shot.scene.project,
                                    {TrackGroup{"part", GroupKind::kObject, shot.part_tracks}}, object_options);
  REQUIRE(solved.ok());
  const ObjectSolution& s = solved.value().front();
  CHECK(s.scale_known);
  CHECK(s.rigid.used_known_geometry);
  for (const ObjectMotionFrame& m : s.motion) {
    CHECK((m.world_from_object.translation() - part_pose(m.frame).translation()).norm() < 0.05);
  }
  // The other tracks' points come out in the part's frame too.
  double worst = 0.0;
  for (const PointEntry& p : s.points) {
    worst = std::max(worst, (p.position - shot.part_points.at(p.track_id)).norm());
  }
  CHECK(worst < 0.05);
}

TEST_CASE("rigid_object: alignment onto known points keeps every picture the same", "[rigid_object]") {
  RigidObjectState state;
  const Sophus::SE3d pose(Sophus::SO3d::exp(Vec3(0.1, -0.2, 0.05)), Vec3(0.3, -0.1, 4.0));
  state.camera_from_object[1] = pose;
  const std::vector<Vec3> local = {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(0, 0, 1)};
  // The estimate is the known shape moved and at half size.
  const Sophus::SE3d g(Sophus::SO3d::exp(Vec3(0.3, 0.1, -0.2)), Vec3(1, 2, 3));
  std::map<int, Vec3> known;
  for (int i = 0; i < 4; ++i) {
    known[i] = local[static_cast<std::size_t>(i)];
    state.points[i] = 0.5 * (g * local[static_cast<std::size_t>(i)]);
  }
  const auto before = [&](int i) {
    const Vec3 c = pose * state.points.at(i);
    return Vec2(c.x() / c.z(), c.y() / c.z());
  };
  std::map<int, Vec2> seen;
  for (int i = 0; i < 4; ++i) {
    seen[i] = before(i);
  }
  const auto scale = align_to_known_points(state, known);
  REQUIRE(scale);
  CHECK(std::abs(*scale - 2.0) < 1e-9);
  for (int i = 0; i < 4; ++i) {
    CHECK((state.points.at(i) - known.at(i)).norm() < 1e-9);
    const Vec3 c = state.camera_from_object.at(1) * state.points.at(i);
    CHECK((Vec2(c.x() / c.z(), c.y() / c.z()) - seen.at(i)).norm() < 1e-12);
  }
}

TEST_CASE("rigid_object: poses between and just past the placed frames", "[rigid_object]") {
  std::map<int, Sophus::SE3d> motion;
  for (int f = 10; f <= 12; ++f) {
    motion[f] = Sophus::SE3d(Sophus::SO3d::exp(Vec3(0, 0.1 * f, 0)), Vec3(f, 0, 0));
  }
  motion[20] = Sophus::SE3d(Sophus::SO3d::exp(Vec3(0, 2.0, 0)), Vec3(20, 0, 0));
  const auto mid = object_pose_at(motion, 16);
  REQUIRE(mid);
  CHECK(std::abs(mid->translation().x() - 16.0) < 1e-9);
  const auto past = object_pose_at(motion, 9, 3);  // one before: carried back at the motion of 10 -> 11
  REQUIRE(past);
  CHECK(std::abs(past->translation().x() - 9.0) < 1e-6);
  CHECK_FALSE(object_pose_at(motion, 5, 3));
  CHECK(object_pose_at(motion, 23, 3));  // after 20 nothing is next to it: held
  CHECK_FALSE(object_pose_at(motion, 24, 3));
}

TEST_CASE("rigid_object: predictions land where the part's points are", "[rigid_object][slow]") {
  const Shot shot = make_shot(6, 0.0);
  std::map<int, Sophus::SE3d> motion;
  std::map<int, Sophus::SE3d> camera;
  for (const auto& [frame, pose] : shot.scene.truth.poses) {
    camera[frame] = pose;
    if (frame % 2 == 0) {
      motion[frame] = part_pose(frame);  // every other frame placed: the rest are interpolated
    }
  }
  const int id = shot.part_tracks.front();
  for (const Observation& o : track_of(const_cast<Project&>(shot.scene.project), id)->observations) {
    const auto uv = predict_object_track(motion, shot.part_points.at(id), shot.scene.project.camera, camera, o.frame);
    if (o.frame % 2 == 0) {
      REQUIRE(uv);
      CHECK((*uv - o.uv).norm() < 1e-6);
    } else if (uv) {
      CHECK((*uv - o.uv).norm() < 3.0);  // the geodesic between two placed frames is close, not exact
    }
  }
}
