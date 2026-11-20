// Geometric surfaces as an add-in to point solves (chunk 07S).

#include "librecam/surface.hpp"

#include <Eigen/Dense>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

// A shot dominated by one plane (z = 8.5, the middle of the depth range) with some clutter off it.
// Dolly paths are deterministic, so the two scenes share their cameras and can be merged.
struct PlanarShot {
  Scene scene;
  std::vector<int> plane_tracks;
};

PlanarShot planar_dominant(unsigned seed) {
  SceneSpec planar;
  planar.frames = 8;
  planar.points = 40;
  planar.planar = true;
  planar.noise_px = 2.5;
  planar.seed = seed;
  PlanarShot shot;
  shot.scene = make_scene(planar);
  for (const Track& t : shot.scene.project.tracks) {
    shot.plane_tracks.push_back(t.id);
  }
  SceneSpec clutter = planar;
  clutter.planar = false;
  clutter.points = 10;
  clutter.seed = seed + 50;
  const Scene extra = make_scene(clutter);
  for (Track t : extra.project.tracks) {
    t.id += 1000;
    shot.scene.project.tracks.push_back(t);
    shot.scene.truth.points[t.id] = extra.truth.points.at(t.id - 1000);
  }
  return shot;
}

SolveProblem perturbed_start(const Scene& scene, double amount, unsigned seed) {
  Project p = scene.project;
  std::mt19937 rng = scene_rng(seed);
  std::normal_distribution<double> n(0.0, amount);
  for (const auto& [frame, pose] : scene.truth.poses) {
    p.poses.push_back(FramePose{
        frame, Sophus::SE3d(pose.so3() * Sophus::SO3d::exp(Vec3(n(rng), n(rng), n(rng)) * 0.2),
                            pose.translation() + Vec3(n(rng), n(rng), n(rng)))});
  }
  for (const auto& [id, x] : scene.truth.points) {
    p.points.push_back(PointEntry{id, x + Vec3(n(rng), n(rng), n(rng))});
  }
  auto problem = build_problem(p);
  REQUIRE(problem.ok());
  for (int i = 0; i < 4; ++i) {
    problem.value().intrinsics.fix(i);
  }
  return problem.value();
}

// RMS distance of the camera centres from the truth (the gauge keeps the scale and frame).
double pose_error(const Scene& scene, const SolveProblem& solved) {
  double sum = 0.0;
  for (std::size_t i = 0; i < solved.frames.size(); ++i) {
    sum += (solved.cameras[i].inverse().translation() -
            scene.truth.poses.at(solved.frames[i]).inverse().translation())
               .squaredNorm();
  }
  return std::sqrt(sum / static_cast<double>(solved.frames.size()));
}

Surface true_plane(const std::vector<int>& tracks, double offset = 8.5, double sigma = 0.005) {
  Surface s;
  s.name = "floor";
  s.kind = SurfaceKind::kPlane;
  s.origin = SurfaceOrigin::kTyped;
  s.normal = Vec3::UnitZ();
  s.offset = offset;
  s.sigma = sigma;
  s.tracks = tracks;
  return s;
}

}  // namespace

TEST_CASE("surface: a plane through picked points, and bad picks are refused", "[surface]") {
  const auto plane =
      plane_from_points("pick", {Vec3(0, 0, 3), Vec3(1, 0, 3), Vec3(0, 1, 3), Vec3(2, 2, 3)});
  REQUIRE(plane.ok());
  CHECK(std::abs(std::abs(plane.value().normal.z()) - 1.0) < 1e-9);
  CHECK(std::abs(plane.value().distance(Vec3(5, 5, 3))) < 1e-9);
  CHECK(plane.value().origin == SurfaceOrigin::kPickedPoints);
  CHECK_FALSE(plane.value().estimated);
  CHECK_FALSE(plane_from_points("two", {Vec3(0, 0, 0), Vec3(1, 0, 0)}).ok());
  CHECK_FALSE(plane_from_points("line", {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(2, 0, 0)}).ok());
}

TEST_CASE("surface: sphere, cylinder and mesh distances", "[surface]") {
  Surface sphere;
  sphere.kind = SurfaceKind::kSphere;
  sphere.centre = Vec3(1, 2, 3);
  sphere.radius = 2.0;
  CHECK(std::abs(sphere.distance(Vec3(1, 2, 5))) < 1e-12);
  CHECK(std::abs(sphere.distance(Vec3(1, 2, 7)) - 2.0) < 1e-12);
  Surface cylinder;
  cylinder.kind = SurfaceKind::kCylinder;
  cylinder.axis = Vec3::UnitY();
  cylinder.radius = 1.0;
  CHECK(std::abs(cylinder.distance(Vec3(1, 40, 0))) < 1e-12);  // Along the axis does not matter.
  Surface mesh;
  mesh.kind = SurfaceKind::kMesh;
  mesh.vertices = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(0, 4, 0)};
  mesh.triangles = {{0, 1, 2}};
  CHECK(std::abs(std::abs(mesh.distance(Vec3(1, 1, 0.5))) - 0.5) < 1e-12);
}

TEST_CASE("surface: with no surface the solve is bit-for-bit the point-only solve",
          "[surface][slow]") {
  const PlanarShot shot = planar_dominant(3);
  SolveProblem a = perturbed_start(shot.scene, 0.03, 5);
  SolveProblem b = a;
  add_surfaces(b, {});
  SolverOptions options;
  options.max_iterations = 40;
  const auto plain = solve(a, options);
  const auto with_empty = solve(b, options);
  REQUIRE(plain.ok());
  REQUIRE(with_empty.ok());
  CHECK(plain.value().summary.final_cost == with_empty.value().summary.final_cost);
  CHECK(plain.value().problem.points == with_empty.value().problem.points);
  CHECK(b.terms.empty());
}

TEST_CASE("surface: on a planar-dominant shot the surface lowers pose error", "[surface][slow]") {
  const PlanarShot shot = planar_dominant(4);
  SolverOptions options;
  options.loss = LossConfig{LossKind::kCauchy, 3.0};
  options.max_iterations = 80;
  double without = 0.0;
  double with = 0.0;
  for (unsigned seed = 1; seed <= 6; ++seed) {
    SolveProblem start = perturbed_start(shot.scene, 0.04, seed);
    const auto plain = solve(start, options);
    SolveProblem aided = start;
    add_surfaces(aided, {true_plane(shot.plane_tracks)});
    const auto surface = solve(aided, options);
    REQUIRE(plain.ok());
    REQUIRE(surface.ok());
    without += pose_error(shot.scene, plain.value().problem);
    with += pose_error(shot.scene, surface.value().problem);
  }
  INFO("point-only " << without / 6 << ", with the surface " << with / 6);
  CHECK(with < without);
}

TEST_CASE("surface: suggestions are offered for planar structure and not for none", "[surface]") {
  const PlanarShot shot = planar_dominant(6);
  const SolveProblem solved = perturbed_start(shot.scene, 0.0 + 1e-9, 7);
  const std::vector<SurfaceSuggestion> offered = suggest_surfaces(solved);
  REQUIRE_FALSE(offered.empty());
  const SurfaceSuggestion& plane = offered.front();
  CHECK(plane.surface.kind == SurfaceKind::kPlane);
  CHECK(plane.surface.origin == SurfaceOrigin::kAuto);
  CHECK(plane.surface.estimated);
  CHECK(plane.inlier_fraction > 0.6);
  CHECK(solved.terms.empty());  // Offering never applies.
  CHECK(plane.surface.provenance.find("RANSAC") != std::string::npos);

  SceneSpec scattered;
  scattered.frames = 8;
  scattered.points = 80;
  scattered.depth_min = 4.0;
  scattered.depth_max = 14.0;
  const SolveProblem none = perturbed_start(make_scene(scattered), 0.0 + 1e-9, 8);
  CHECK(suggest_surfaces(none).empty());
}

TEST_CASE("surface: a wrong surface is named in a warning before it can bend the solve",
          "[surface][slow]") {
  const PlanarShot shot = planar_dominant(9);
  SolverOptions options;
  options.loss = LossConfig{LossKind::kCauchy, 3.0};
  options.max_iterations = 80;
  const auto baseline = solve(perturbed_start(shot.scene, 0.04, 2), options);
  REQUIRE(baseline.ok());

  Surface wrong = true_plane(shot.plane_tracks, 11.5, 0.05);  // Three units behind the real plane.
  wrong.name = "wall";
  const std::vector<IdentifiabilityWarning> conflicts =
      surface_conflicts(baseline.value().problem, {wrong});
  REQUIRE(conflicts.size() == 1);
  CHECK(conflicts[0].code == "surface_mismatch");
  CHECK(conflicts[0].message.find("'wall'") != std::string::npos);
  CHECK_FALSE(conflicts[0].capture_improvement.empty());
  // The right surface (given a sigma that matches the tracking noise) raises no warning. The point-only
  // solution scatters about 0.15 units off the plane at this range (3.07 sigmas at a sigma of 0.05, which
  // is tighter than the noise and sat on the limit), so the sigma here is the one the noise supports;
  // the wrong plane above is still 37 sigmas out.
  const std::vector<IdentifiabilityWarning> right =
      surface_conflicts(baseline.value().problem, {true_plane(shot.plane_tracks, 8.5, 0.08)});
  INFO((right.empty() ? std::string("no warning") : right[0].message));
  CHECK(right.empty());
}

TEST_CASE("surface: warnings after a solve read the term residuals", "[surface]") {
  Surface plane = true_plane({1, 2});
  plane.name = "floor";
  SolveSummary summary;
  summary.terms.push_back(TermSummary{"surface 'floor' (plane, typed)", 2, 0.0, 6.0});
  const auto warnings = surface_warnings(summary, {plane});
  REQUIRE(warnings.size() == 1);
  CHECK(warnings[0].message.find("'floor'") != std::string::npos);
  summary.terms[0].rms = 0.9;
  CHECK(surface_warnings(summary, {plane}).empty());
}

TEST_CASE("surface: a tracked planar patch contributes its homography", "[surface]") {
  SceneSpec spec;
  spec.frames = 6;
  spec.points = 30;
  spec.planar = true;
  spec.noise_px = 0.0;
  const Scene scene = make_scene(spec);
  // Homography of the plane z = 8.5 between the first and last frame, from four corner points.
  const Sophus::SE3d pose_a = scene.truth.poses.begin()->second;
  const Sophus::SE3d pose_b = scene.truth.poses.rbegin()->second;
  Eigen::MatrixXd a(8, 9);
  int row = 0;
  for (const Vec2& corner : {Vec2(-1.5, -0.8), Vec2(1.5, -0.8), Vec2(1.5, 0.8), Vec2(-1.5, 0.8)}) {
    const Vec3 world(corner.x(), corner.y(), 8.5);
    const Vec2 pa = project(Pose{pose_a}, scene.k, world).value_or(Vec2::Zero());
    const Vec2 pb = project(Pose{pose_b}, scene.k, world).value_or(Vec2::Zero());
    a.row(row++) << pa.x(), pa.y(), 1, 0, 0, 0, -pb.x() * pa.x(), -pb.x() * pa.y(), -pb.x();
    a.row(row++) << 0, 0, 0, pa.x(), pa.y(), 1, -pb.y() * pa.x(), -pb.y() * pa.y(), -pb.y();
  }
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(a, Eigen::ComputeFullV);
  Eigen::VectorXd h = svd.matrixV().col(8);
  h /= h(8);
  PlanarPatch patch;
  patch.surface = 0;
  patch.frame_a = scene.truth.poses.begin()->first;
  patch.frame_b = scene.truth.poses.rbegin()->first;
  for (int i = 0; i < 9; ++i) {
    patch.homography[static_cast<std::size_t>(i)] = h(i);
  }

  Project p = scene.project;
  for (const auto& [frame, pose] : scene.truth.poses) {
    p.poses.push_back(FramePose{frame, pose});
  }
  for (const auto& [id, x] : scene.truth.points) {
    p.points.push_back(PointEntry{id, x});
  }
  auto problem = build_problem(p);
  REQUIRE(problem.ok());
  for (int i = 0; i < 4; ++i) {
    problem.value().intrinsics.fix(i);
  }
  Surface plane = true_plane({});
  plane.name = "table";
  add_surfaces(problem.value(), {plane}, {patch});
  const auto solved = solve(problem.value(), SolverOptions{});
  REQUIRE(solved.ok());
  bool found = false;
  for (const TermSummary& t : solved.value().summary.terms) {
    if (t.name.rfind("planar patch on 'table'", 0) == 0) {
      found = true;
      CHECK(t.residual_blocks == 1);
      CHECK(t.rms < 0.5);  // At the truth the induced homography is the observed one.
    }
  }
  CHECK(found);
  // A patch pointing at a missing or non-plane surface adds nothing.
  SolveProblem none = problem.value();
  none.terms.clear();
  PlanarPatch orphan = patch;
  orphan.surface = 5;
  add_surfaces(none, {plane}, {orphan});
  CHECK(none.terms.size() == 1);
}
