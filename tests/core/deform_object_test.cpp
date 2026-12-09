// Deforming objects: a head-like shape that turns and moves, its lower points deforming in two modes (a jaw opening,
// a mouth widening), seen by a moving camera.

#include "librecam/deform_object.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

#include "support/synth_scene.hpp"

using namespace librecam;         // NOLINT(google-build-using-namespace)
using namespace librecam::synth;  // NOLINT(google-build-using-namespace)

namespace {

constexpr int kFrames = 40;

Sophus::SE3d head_pose(int f) {
  const double s = static_cast<double>(f) / (kFrames - 1) - 0.5;
  return Sophus::SE3d(Sophus::SO3d::exp(Vec3(0.15 * s, 1.0 * s, 0.05 * s)), Vec3(-1.0 * s, 0.2 * s, 7.0));
}

std::array<double, 2> truth_coefficients(int f) {
  return {std::sin(0.25 * f), 0.7 * std::cos(0.17 * f)};
}

struct Head {
  Scene scene;
  std::vector<int> tracks;
  std::set<int> rigid;
  std::map<int, Vec3> rest;                     // truth
  std::map<int, std::array<Vec3, 2>> modes;     // truth
  std::map<int, Sophus::SE3d> world_from_head;  // truth
};

Vec3 truth_position(const Head& h, int track, int f) {
  const auto c = truth_coefficients(f);
  return h.rest.at(track) + c[0] * h.modes.at(track)[0] + c[1] * h.modes.at(track)[1];
}

Head make_head(unsigned seed, double noise_px = 0.2) {
  SceneSpec spec;
  spec.path = PathKind::kDolly;
  spec.frames = kFrames;
  spec.points = 10;
  spec.noise_px = 0.0;
  spec.baseline = 1.5;
  spec.seed = seed;
  Head h;
  h.scene = make_scene(spec);
  h.scene.project.tracks.clear();
  h.scene.project.trackers.clear();
  for (const auto& [frame, pose] : h.scene.truth.poses) {
    h.scene.project.poses.push_back(FramePose{frame, pose});
    h.world_from_head[frame] = head_pose(frame);
  }
  std::mt19937 rng = scene_rng(seed + 7);
  std::uniform_real_distribution<double> unit(-1.0, 1.0);
  std::normal_distribution<double> noise(0.0, noise_px);
  int id = 500;
  for (int i = 0; i < 36; ++i) {
    // On an ellipsoid 0.16 x 0.22 x 0.18 (a head, in metres), front half.
    const double theta = 0.5 * 3.14159265 * unit(rng);
    const double phi = 0.45 * 3.14159265 * unit(rng);
    const Vec3 p(0.16 * std::sin(theta) * std::cos(phi), 0.22 * std::sin(phi), -0.18 * std::cos(theta) * std::cos(phi));
    std::array<Vec3, 2> m = {Vec3::Zero(), Vec3::Zero()};
    if (p.y() < -0.03) {
      const double low = (-p.y() - 0.03) / 0.19;           // 0 at the cheeks, 1 at the chin
      m[0] = Vec3(0.0, -0.03 * low, 0.01 * low);           // the jaw opens
      m[1] = Vec3(0.02 * p.x() / 0.16, 0.004, 0.0) * low;  // the mouth widens
    } else {
      h.rigid.insert(id);
    }
    h.rest[id] = p;
    h.modes[id] = m;
    Track track;
    track.id = id;
    for (const auto& [frame, camera] : h.scene.truth.poses) {
      const auto c = truth_coefficients(frame);
      const Vec3 x = head_pose(frame) * (p + c[0] * m[0] + c[1] * m[1]);
      const auto uv = project(Pose{camera}, h.scene.k, x);
      if (uv) {
        track.observations.push_back(Observation{frame, *uv + Vec2(noise(rng), noise(rng))});
      }
    }
    h.tracks.push_back(id);
    h.scene.project.tracks.push_back(std::move(track));
    ++id;
  }
  return h;
}

/// Root-mean-square 3D error of the solved points against the truth, over every frame, in the head's frame.
double position_error(const Head& h, const DeformSolution& s) {
  double sum = 0.0;
  int n = 0;
  for (const int track : h.tracks) {
    for (const auto& [frame, c] : s.coefficients) {
      const auto x = s.object_position(track, frame);
      if (x) {
        sum += (*x - truth_position(h, track, frame)).squaredNorm();
        ++n;
      }
    }
  }
  return n > 0 ? std::sqrt(sum / n) : 1e9;
}

}  // namespace

TEST_CASE("deform_object: two modes explain a jaw and a mouth that a rigid fit cannot", "[deform_object][slow]") {
  const Head h = make_head(11);
  std::map<int, Vec3> rest;
  for (const int t : h.rigid) {
    rest[t] = h.rest.at(t);
  }
  DeformOptions options;
  options.modes = 2;
  options.rigid_tracks = h.rigid;
  const auto solved = solve_deformation(h.scene.project, h.tracks, h.world_from_head, rest, options);
  if (!solved.ok()) {
    FAIL(solved.error().message);
  }
  const DeformSolution& s = solved.value();
  CHECK(s.modes == 2);
  CHECK(s.coefficients.size() == static_cast<std::size_t>(kFrames));
  CHECK(s.rms_px < 0.5);
  CHECK(s.depth_estimated);
  const double error = position_error(h, s);
  INFO("3D error " << error);
  CHECK(error < 0.006);  // under 6 mm on a head 0.4 m across

  DeformOptions rigid_only = options;
  rigid_only.modes = 0;
  const auto stiff = solve_deformation(h.scene.project, h.tracks, h.world_from_head, rest, rigid_only);
  REQUIRE(stiff.ok());
  CHECK(stiff.value().rms_px > 3.0 * s.rms_px);  // the rigid fit cannot follow the jaw
  for (const int t : h.rigid) {
    CHECK(s.track_motion.at(t) < 1e-9);  // rigid tracks keep their rest positions
  }
}

TEST_CASE("deform_object: the same input gives the same answer", "[deform_object][slow]") {
  const Head h = make_head(12);
  DeformOptions options;
  options.rigid_tracks = h.rigid;
  const auto a = solve_deformation(h.scene.project, h.tracks, h.world_from_head, {}, options);
  const auto b = solve_deformation(h.scene.project, h.tracks, h.world_from_head, {}, options);
  REQUIRE(a.ok());
  REQUIRE(b.ok());
  CHECK(a.value().rms_px == b.value().rms_px);
  CHECK(deform_solution_to_json(a.value()) == deform_solution_to_json(b.value()));
}

TEST_CASE("deform_object: the JSON form round-trips and refuses broken input", "[deform_object]") {
  DeformSolution s;
  s.modes = 1;
  s.rest[3] = Vec3(1, 2, 3);
  s.mode_vectors[3] = {Vec3(0.1, 0, 0)};
  s.coefficients[10] = {0.5};
  s.world_from_object[10] = Sophus::SE3d(Sophus::SO3d::exp(Vec3(0.1, 0.2, 0.3)), Vec3(1, 0, 0));
  const auto back = deform_solution_from_json(deform_solution_to_json(s));
  REQUIRE(back.ok());
  const auto x = back.value().world_position(3, 10);
  REQUIRE(x);
  CHECK((*x - *s.world_position(3, 10)).norm() < 1e-12);

  nlohmann::json bad = deform_solution_to_json(s);
  bad["frames"][0]["coefficients"] = {0.5, 0.2};
  CHECK_FALSE(deform_solution_from_json(bad).ok());
  CHECK_FALSE(deform_solution_from_json(nlohmann::json::object()).ok());
}

TEST_CASE("deform_object: too little to work with is an error, not a guess", "[deform_object]") {
  Project p;
  p.camera.fx = p.camera.fy = 1000.0;
  p.camera.cx = 960.0;
  p.camera.cy = 540.0;
  CHECK_FALSE(solve_deformation(p, {1, 2, 3}, {}, {}, DeformOptions{}).ok());
  DeformOptions bad;
  bad.modes = 99;
  CHECK_FALSE(solve_deformation(p, {}, {}, {}, bad).ok());
}
