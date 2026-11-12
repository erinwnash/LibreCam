// Path post-filter and stabilising points (chunk 07L).

#include "librecam/path_filter.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

struct Path {
  std::vector<int> frames;
  std::vector<Sophus::SE3d> truth;
  std::vector<Sophus::SE3d> noisy;
};

Path make_path(int n, double noise) {
  Path p;
  std::mt19937 rng = scene_rng(2);
  std::normal_distribution<double> g(0.0, std::max(noise, 1e-12));
  for (int i = 0; i < n; ++i) {
    const double s = static_cast<double>(i) / (n - 1);
    const Vec3 centre(3.0 * s, 0.2 * std::sin(3.0 * s), 0.0);
    const Sophus::SO3d rotation = Sophus::SO3d::exp(Vec3(0.0, 0.3 * s, 0.0));
    p.frames.push_back(i);
    p.truth.push_back(Sophus::SE3d(rotation, -(rotation * centre)));
    const Vec3 jitter(g(rng), g(rng), g(rng));
    const Sophus::SO3d rotation_noisy = rotation * Sophus::SO3d::exp(0.3 * jitter);
    p.noisy.push_back(Sophus::SE3d(rotation_noisy, -(rotation_noisy * (centre + jitter))));
  }
  return p;
}

double centre_rms(const std::vector<Sophus::SE3d>& a, const std::vector<Sophus::SE3d>& b) {
  double sum = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    sum += (a[i].inverse().translation() - b[i].inverse().translation()).squaredNorm();
  }
  return std::sqrt(sum / static_cast<double>(a.size()));
}

}  // namespace

TEST_CASE("path_filter: zero strength is idempotent", "[path_filter]") {
  const Path p = make_path(40, 0.02);
  ZoomCurve zoom;
  zoom.frames = p.frames;
  zoom.focal.assign(p.frames.size(), 1500.0);
  const FilteredPath out = filter_path(p.frames, p.noisy, zoom, PathFilterStrengths{});
  for (std::size_t i = 0; i < p.noisy.size(); ++i) {
    CHECK(out.cameras[i].matrix() == p.noisy[i].matrix());
  }
  CHECK(out.zoom.focal == zoom.focal);
  CHECK(out.deviation.position_max == 0.0);
  CHECK_FALSE(out.oversmoothed);
}

TEST_CASE("path_filter: position and orientation strengths act separately and reduce noise",
          "[path_filter]") {
  const Path p = make_path(60, 0.02);
  PathFilterStrengths position_only;
  position_only.position = 0.6;
  const FilteredPath a = filter_path(p.frames, p.noisy, {}, position_only);
  CHECK(centre_rms(a.cameras, p.truth) < 0.6 * centre_rms(p.noisy, p.truth));
  for (std::size_t i = 0; i < p.noisy.size(); ++i) {  // Orientation untouched.
    CHECK((a.cameras[i].so3().inverse() * p.noisy[i].so3()).log().norm() < 1e-12);
  }
  PathFilterStrengths orientation_only;
  orientation_only.orientation = 0.6;
  const FilteredPath b = filter_path(p.frames, p.noisy, {}, orientation_only);
  for (std::size_t i = 0; i < p.noisy.size(); ++i) {  // Centres untouched.
    CHECK((b.cameras[i].inverse().translation() - p.noisy[i].inverse().translation()).norm() <
          1e-9);
  }
  double before = 0.0;
  double after = 0.0;
  for (std::size_t i = 0; i < p.noisy.size(); ++i) {
    before += (p.noisy[i].so3().inverse() * p.truth[i].so3()).log().squaredNorm();
    after += (b.cameras[i].so3().inverse() * p.truth[i].so3()).log().squaredNorm();
  }
  CHECK(after < 0.6 * before);
}

TEST_CASE("path_filter: the distance from the unfiltered path flags over-smoothing",
          "[path_filter]") {
  const Path p = make_path(60, 0.02);
  PathFilterStrengths gentle;
  gentle.position = 0.3;
  PathFilterStrengths heavy;
  heavy.position = 1.0;
  const FilteredPath light = filter_path(p.frames, p.noisy, {}, gentle);
  const FilteredPath hard = filter_path(p.frames, p.noisy, {}, heavy);
  CHECK(hard.deviation.position_max > light.deviation.position_max);
  CHECK(light.deviation.position_rms.maxCoeff() > 0.0);
  CHECK_FALSE(light.oversmoothed);
  CHECK(hard.oversmoothed);  // A cut-off at one cycle over the shot flattens the real curve.
}

TEST_CASE("path_filter: a zoom curve is filtered with its own strength", "[path_filter]") {
  const Path p = make_path(40, 0.0);
  ZoomCurve zoom;
  zoom.frames = p.frames;
  std::mt19937 rng = scene_rng(3);
  std::normal_distribution<double> g(0.0, 6.0);
  for (std::size_t i = 0; i < p.frames.size(); ++i) {
    zoom.focal.push_back(1500.0 + 10.0 * static_cast<double>(i) + g(rng));
  }
  PathFilterStrengths s;
  s.zoom = 0.5;
  const FilteredPath out = filter_path(p.frames, p.truth, zoom, s);
  double rough_before = 0.0;
  double rough_after = 0.0;
  for (std::size_t i = 1; i + 1 < zoom.focal.size(); ++i) {
    rough_before += std::pow(zoom.focal[i - 1] - 2 * zoom.focal[i] + zoom.focal[i + 1], 2);
    rough_after +=
        std::pow(out.zoom.focal[i - 1] - 2 * out.zoom.focal[i] + out.zoom.focal[i + 1], 2);
  }
  CHECK(rough_after < 0.2 * rough_before);
}

TEST_CASE("path_filter: stabilising points are long, well fitted and spread out", "[path_filter]") {
  SceneSpec spec;
  spec.frames = 10;
  spec.points = 40;
  spec.noise_px = 0.1;
  Scene scene = make_scene(spec);
  Project project = scene.project;
  for (const auto& [frame, pose] : scene.truth.poses) {
    project.poses.push_back(FramePose{frame, pose});
  }
  for (const auto& [id, x] : scene.truth.points) {
    project.points.push_back(PointEntry{id, x});
  }
  // Ruin one track: its observations are far from where the solve says it should be.
  for (Observation& o : project.tracks.front().observations) {
    o.uv += Vec2(40.0, -30.0);
  }
  const int ruined = project.tracks.front().id;
  const std::vector<int> picks = select_stabilising_points(project, 5);
  REQUIRE(picks.size() == 5);
  CHECK(std::find(picks.begin(), picks.end(), ruined) == picks.end());
  CHECK(select_stabilising_points(project, 1000).size() <= project.tracks.size());
  CHECK(select_stabilising_points(Project{}, 5).empty());
}
