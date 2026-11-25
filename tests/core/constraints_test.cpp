// Survey points and constraints (chunk 07G): weighted, named residual blocks on the solve.

#include "librecam/constraints.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>

#include "librecam/solver.hpp"
#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

struct Frame {
  Scene scene;
  Sophus::SE3d world_change;  // The similarity the start is expressed in: x' = s R x + t.
  double scale = 1.0;
};

// A solve problem at the truth, expressed in a different world frame (scale, rotation, shift).
SolveProblem problem_in_other_world(const Scene& scene, double scale, const Sophus::SO3d& rotation,
                                    const Vec3& shift) {
  Project p = scene.project;
  for (const auto& [frame, pose] : scene.truth.poses) {
    const Sophus::SO3d r = pose.so3() * rotation.inverse();
    p.poses.push_back(
        FramePose{frame, Sophus::SE3d(r, scale * pose.translation() - r.matrix() * shift)});
  }
  for (const auto& [id, x] : scene.truth.points) {
    p.points.push_back(PointEntry{id, scale * (rotation * x) + shift});
  }
  auto problem = build_problem(p);
  REQUIRE(problem.ok());
  for (int i = 0; i < 4; ++i) {
    problem.value().intrinsics.fix(i);
  }
  return problem.value();
}

SceneSpec small_spec() {
  SceneSpec spec;
  spec.frames = 8;
  spec.points = 40;
  spec.noise_px = 0.1;
  return spec;
}

}  // namespace

TEST_CASE("constraints: survey points fix scale and orientation", "[constraints]") {
  const Scene scene = make_scene(small_spec());
  const Sophus::SO3d rotation = Sophus::SO3d::exp(Vec3(0.1, -0.2, 0.15));
  SolveProblem problem = problem_in_other_world(scene, 1.3, rotation, Vec3(1.0, 0.5, -0.7));

  ConstraintSet set;
  for (const int id : {1, 5, 9, 14}) {
    set.survey_points.push_back(SurveyPoint{id, scene.truth.points.at(id), 0.001});
  }
  REQUIRE(set.pins_world());
  add_constraints(problem, set);
  SolverOptions options;
  options.gauge.kind = GaugeKind::kNone;
  options.max_iterations = 200;
  const auto solved = solve(problem, options);
  REQUIRE(solved.ok());
  const SolveProblem& out = solved.value().problem;
  double worst = 0.0;
  for (std::size_t i = 0; i < out.track_ids.size(); ++i) {
    worst = std::max(worst, (out.points[i] - scene.truth.points.at(out.track_ids[i])).norm());
  }
  CHECK(worst < 0.02);  // Absolute world coordinates again: scale and orientation recovered.
  for (std::size_t i = 0; i < out.frames.size(); ++i) {
    const Vec3 centre = out.cameras[i].inverse().translation();
    const Vec3 truth = scene.truth.poses.at(out.frames[i]).inverse().translation();
    CHECK((centre - truth).norm() < 0.03);
  }
}

TEST_CASE("constraints: every residual block is named in the summary", "[constraints]") {
  const Scene scene = make_scene(small_spec());
  SolveProblem problem = problem_in_other_world(scene, 1.0, Sophus::SO3d(), Vec3::Zero());
  ConstraintSet set;
  set.survey_points.push_back(SurveyPoint{3, scene.truth.points.at(3), 0.01});
  set.distances.push_back(
      KnownDistance{1, 2, (scene.truth.points.at(1) - scene.truth.points.at(2)).norm(), 0.01});
  set.survey_points.push_back(SurveyPoint{9999, Vec3::Zero(), 0.01});  // No such track.
  add_constraints(problem, set);
  const auto solved = solve(problem, SolverOptions{});
  REQUIRE(solved.ok());
  const auto& terms = solved.value().summary.terms;
  REQUIRE(terms.size() == 3);
  const auto find = [&](const std::string& name) -> const TermSummary& {
    for (const TermSummary& t : terms) {
      if (t.name == name) {
        return t;
      }
    }
    FAIL("no term named " << name);
    return terms.front();
  };
  CHECK(find("survey point 3").residual_blocks == 1);
  CHECK(find("distance 1-2").residual_blocks == 1);
  CHECK(find("survey point 9999").residual_blocks == 0);  // Skipped, and said so.
  CHECK(find("survey point 3").rms < 3.0);
}

TEST_CASE("constraints: a known distance sets the scale", "[constraints]") {
  const Scene scene = make_scene(small_spec());
  SolveProblem problem = problem_in_other_world(scene, 2.0, Sophus::SO3d(), Vec3::Zero());
  const double truth = (scene.truth.points.at(1) - scene.truth.points.at(2)).norm();
  ConstraintSet set;
  set.distances.push_back(KnownDistance{1, 2, truth, 0.001});
  add_constraints(problem, set);
  SolverOptions options;
  options.gauge.kind = GaugeKind::kFixFirstCamera;  // Orientation held; the distance pins scale.
  options.max_iterations = 100;
  const auto solved = solve(problem, options);
  REQUIRE(solved.ok());
  const SolveProblem& out = solved.value().problem;
  const auto index = [&](int id) {
    return static_cast<std::size_t>(std::find(out.track_ids.begin(), out.track_ids.end(), id) -
                                    out.track_ids.begin());
  };
  CHECK(std::abs((out.points[index(1)] - out.points[index(2)]).norm() - truth) < 0.01);
}

TEST_CASE("constraints: planes and axes pull points onto them", "[constraints]") {
  const Scene scene = make_scene(small_spec());
  SolveProblem problem = problem_in_other_world(scene, 1.0, Sophus::SO3d(), Vec3::Zero());
  ConstraintSet set;
  PlaneConstraint plane;
  plane.normal = Vec3::UnitZ();
  plane.offset = 7.0;
  plane.sigma = 0.001;
  for (const int id : {2, 4, 6, 8, 10}) {
    plane.tracks.push_back(id);
  }
  set.planes.push_back(plane);
  AxisConstraint axis;
  axis.track_a = 11;
  axis.track_b = 12;
  axis.direction = Vec3::UnitX();
  axis.sigma_degrees = 0.01;
  set.axes.push_back(axis);
  add_constraints(problem, set);
  SolverOptions options;
  options.max_iterations = 200;
  const auto solved = solve(problem, options);
  REQUIRE(solved.ok());
  const SolveProblem& out = solved.value().problem;
  for (std::size_t i = 0; i < out.track_ids.size(); ++i) {
    if (std::find(plane.tracks.begin(), plane.tracks.end(), out.track_ids[i]) !=
        plane.tracks.end()) {
      CHECK(std::abs(out.points[i].z() - 7.0) < 0.05);
    }
  }
  const auto find = [&](int id) {
    return out.points[static_cast<std::size_t>(
        std::find(out.track_ids.begin(), out.track_ids.end(), id) - out.track_ids.begin())];
  };
  const Vec3 line = (find(12) - find(11)).normalized();
  CHECK(std::abs(std::abs(line.x()) - 1.0) < 1e-3);
}

TEST_CASE("constraints: camera position, orientation and lock-off", "[constraints]") {
  const Scene scene = make_scene(small_spec());
  SolveProblem problem = problem_in_other_world(scene, 1.0, Sophus::SO3d(), Vec3::Zero());
  // Knock camera 3 off its true pose; constraints bring it back.
  problem.cameras[3] =
      Sophus::SE3d(Sophus::SO3d::exp(Vec3(0.0, 0.02, 0.0)) * problem.cameras[3].so3(),
                   problem.cameras[3].translation() + Vec3(0.05, 0.0, 0.0));
  ConstraintSet set;
  const Sophus::SE3d truth = scene.truth.poses.at(problem.frames[3]);
  set.camera_positions.push_back({problem.frames[3], truth.inverse().translation(), 0.001});
  set.camera_orientations.push_back({problem.frames[3], truth.so3(), 0.001});
  add_constraints(problem, set);
  const auto solved = solve(problem, SolverOptions{});
  REQUIRE(solved.ok());
  const Sophus::SE3d got = solved.value().problem.cameras[3];
  CHECK((got.inverse().translation() - truth.inverse().translation()).norm() < 0.01);
  CHECK((got.so3().inverse() * truth.so3()).log().norm() < 0.002);

  // Two cameras tied as one locked-off camera end up with the same rotation and centre.
  SolveProblem tied = problem_in_other_world(scene, 1.0, Sophus::SO3d(), Vec3::Zero());
  // A locked-off camera sees the same picture twice: give frame 2 the observations of frame 1.
  for (ProblemObservation& o : tied.observations) {
    if (o.camera_index == 2) {
      for (const ProblemObservation& other : tied.observations) {
        if (other.camera_index == 1 && other.point_index == o.point_index) {
          o.uv = other.uv;
        }
      }
    }
  }
  ConstraintSet lock;
  lock.lock_offs.push_back(
      LockOffConstraint{{tied.frames[1], tied.frames[2]}, false, 0.001, 0.001});
  add_constraints(tied, lock);
  const auto locked = solve(tied, SolverOptions{});
  REQUIRE(locked.ok());
  const auto& c = locked.value().problem.cameras;
  CHECK((c[1].so3().inverse() * c[2].so3()).log().norm() < 0.005);
  CHECK((c[1].inverse().translation() - c[2].inverse().translation()).norm() < 0.01);
}

TEST_CASE("constraints: pins_world is conservative", "[constraints]") {
  ConstraintSet set;
  CHECK_FALSE(set.pins_world());
  set.survey_points = {
      {1, Vec3(0, 0, 0), 0.01}, {2, Vec3(1, 0, 0), 0.01}, {3, Vec3(2, 0, 0), 0.01}};
  CHECK_FALSE(set.pins_world());  // Collinear.
  set.survey_points.push_back({4, Vec3(0, 1, 0), 0.01});
  CHECK(set.pins_world());
}

namespace {
// RMS distance of the points from their own best-fit plane.
double off_plane_rms(const SolveProblem& p, const std::vector<int>& tracks) {
  std::vector<Vec3> xs;
  for (const int id : tracks) {
    for (std::size_t i = 0; i < p.track_ids.size(); ++i) {
      if (p.track_ids[i] == id) {
        xs.push_back(p.points[i]);
      }
    }
  }
  Vec3 centre = Vec3::Zero();
  for (const Vec3& x : xs) {
    centre += x;
  }
  centre /= static_cast<double>(xs.size());
  Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
  for (const Vec3& x : xs) {
    scatter += (x - centre) * (x - centre).transpose();
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(scatter);
  return std::sqrt(std::max(0.0, eig.eigenvalues()(0)) / static_cast<double>(xs.size()));
}
}  // namespace

TEST_CASE("constraints: a coplanar group pulls its points onto one plane the solve finds", "[constraints][coplanar]") {
  const Scene scene = make_scene(small_spec());
  SolveProblem problem = problem_in_other_world(scene, 1.0, Sophus::SO3d(), Vec3::Zero());
  const std::vector<int> group = {3, 5, 7, 9, 13, 17};  // scattered in depth: not on one plane to begin with
  const double before = off_plane_rms(problem, group);
  REQUIRE(before > 1e-3);
  ConstraintSet set;
  set.coplanar.push_back(CoplanarConstraint{.tracks = group, .sigma_relative = 1e-4});
  CHECK(set.only_coplanar());
  CHECK_FALSE(set.pins_world());
  add_constraints(problem, set);
  REQUIRE(problem.terms.size() == 1);
  SolverOptions options;
  options.max_iterations = 200;
  const auto solved = solve(problem, options);
  REQUIRE(solved.ok());
  const double after = off_plane_rms(solved.value().problem, group);
  INFO("off-plane RMS before " << before << ", after " << after);
  CHECK(after < 0.1 * before);
}

TEST_CASE("constraints: a coplanar group of three or fewer points adds nothing", "[constraints][coplanar]") {
  const Scene scene = make_scene(small_spec());
  SolveProblem problem = problem_in_other_world(scene, 1.0, Sophus::SO3d(), Vec3::Zero());
  ConstraintSet set;
  set.coplanar.push_back(CoplanarConstraint{.tracks = {3, 5, 7}, .sigma_relative = 0.01});
  add_constraints(problem, set);
  SolverOptions options;
  const auto solved = solve(problem, options);
  REQUIRE(solved.ok());  // three points always lie on a plane: the term adds no blocks and the solve is the plain one
}
