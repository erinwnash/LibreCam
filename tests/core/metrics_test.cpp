#include "librecam/metrics.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <vector>

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using namespace librecam;

namespace {

Truth make_truth() {
  Truth t;
  t.intrinsics = Intrinsics{1000.0, 1000.0, 960.0, 540.0};
  const Vec3 pts[] = {
      {0.0, 0.0, 6.0}, {1.0, 0.5, 7.0}, {-1.0, 0.3, 5.0}, {0.5, -0.8, 8.0}, {-0.7, -0.4, 6.5}};
  for (int i = 0; i < 5; ++i) {
    t.points[i] = pts[i];
  }
  for (int f = 0; f < 6; ++f) {
    Sophus::SE3d::Tangent xi;
    xi << -0.2 * f, 0.05 * f, 0.1 * f, 0.01 * f, 0.02 * f, -0.005 * f;
    t.poses[f] = Sophus::SE3d::exp(xi);
  }
  return t;
}

// Build a noiseless estimate (project with tracks) that is exactly the truth.
Project estimate_from_truth(const Truth& t) {
  Project p;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  p.camera.fx = t.intrinsics.fx;
  p.camera.fy = t.intrinsics.fy;
  p.camera.cx = t.intrinsics.cx;
  p.camera.cy = t.intrinsics.cy;
  p.camera.source = ParamSource::kSolved;
  for (const auto& [f, pose] : t.poses) {
    p.poses.push_back(FramePose{f, pose});
  }
  for (const auto& [id, x] : t.points) {
    p.points.push_back(PointEntry{id, x});
    Track tr;
    tr.id = id;
    for (const auto& [f, pose] : t.poses) {
      const auto uv = project(Pose{pose}, t.intrinsics, x);
      REQUIRE(uv.has_value());
      tr.observations.push_back(Observation{f, uv.value_or(Vec2::Zero())});
    }
    p.tracks.push_back(tr);
  }
  return p;
}

// Re-express a project in a world frame transformed by X' = s*R*X + t (cameras adjusted).
Project transform_world(const Project& in, double s, const Eigen::Matrix3d& r, const Vec3& t) {
  Project out = in;
  for (auto& fp : out.poses) {
    const Eigen::Matrix3d rcw = fp.camera_from_world.rotationMatrix();
    const Vec3 tcw = fp.camera_from_world.translation();
    const Eigen::Matrix3d rn = rcw * r.transpose();
    const Vec3 tn = s * tcw - rn * t;
    fp.camera_from_world = Sophus::SE3d(Sophus::SO3d(rn), tn);
  }
  for (auto& pt : out.points) {
    pt.position = s * (r * pt.position) + t;
  }
  return out;
}

}  // namespace

TEST_CASE("similarity alignment recovers a known transform", "[core][metrics]") {
  const std::vector<Vec3> src = {{0, 0, 0}, {1, 0, 0}, {0, 2, 0}, {0, 0, 3}, {1, 1, 1}};
  const Eigen::Matrix3d r = Sophus::SO3d::exp(Vec3(0.3, -0.2, 0.5)).matrix();
  const Vec3 t(1.0, -2.0, 0.5);
  const double s = 2.5;
  std::vector<Vec3> dst;
  for (const Vec3& x : src) {
    dst.push_back(s * (r * x) + t);
  }
  const auto sim = align_similarity(src, dst);
  REQUIRE(sim.ok());
  CHECK(sim.value().scale == Approx(s));
  CHECK((sim.value().rotation - r).norm() < 1e-9);
  CHECK((sim.value().translation - t).norm() < 1e-9);
}

TEST_CASE("pure scale alignment gives scale 2 and identity rotation", "[core][metrics]") {
  const std::vector<Vec3> src = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {1, 1, 1}};
  std::vector<Vec3> dst;
  for (const Vec3& x : src) {
    dst.push_back(2.0 * x);
  }
  const auto sim = align_similarity(src, dst);
  REQUIRE(sim.ok());
  CHECK(sim.value().scale == Approx(2.0));
  CHECK((sim.value().rotation - Eigen::Matrix3d::Identity()).norm() < 1e-9);
  CHECK(sim.value().translation.norm() < 1e-9);
}

TEST_CASE("alignment rejects degenerate input", "[core][metrics]") {
  CHECK_FALSE(align_similarity({{0, 0, 0}, {1, 0, 0}}, {{0, 0, 0}, {1, 0, 0}}).ok());
  CHECK_FALSE(
      align_similarity({{1, 1, 1}, {1, 1, 1}, {1, 1, 1}}, {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}).ok());
  CHECK_FALSE(align_similarity({{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}, {{0, 0, 0}, {1, 0, 0}}).ok());
}

TEST_CASE("reprojection rms is zero at truth", "[core][metrics]") {
  const Truth t = make_truth();
  const auto rms = reprojection_rms(estimate_from_truth(t));
  REQUIRE(rms.ok());
  CHECK(rms.value() < 1e-9);
}

TEST_CASE("reprojection rms of a 3-4 pixel shift is exactly 5", "[core][metrics]") {
  const Truth t = make_truth();
  Project p = estimate_from_truth(t);
  for (auto& tr : p.tracks) {
    for (auto& o : tr.observations) {
      o.uv += Vec2(3.0, 4.0);
    }
  }
  const auto rms = reprojection_rms(p);
  REQUIRE(rms.ok());
  CHECK(rms.value() == Approx(5.0));
}

TEST_CASE("evaluating truth against itself gives zero error", "[core][metrics]") {
  const Truth t = make_truth();
  const auto m = evaluate(estimate_from_truth(t), t);
  REQUIRE(m.ok());
  CHECK(m.value().reprojection_rms_px < 1e-9);
  CHECK(m.value().abs_translation_rmse < 1e-9);
  CHECK(m.value().abs_rotation_mean_deg < 1e-6);
  CHECK(m.value().rel_translation_rmse < 1e-9);
  CHECK(m.value().rel_rotation_mean_deg < 1e-6);
  CHECK(m.value().point_rmse < 1e-9);
  CHECK(m.value().point_median_error < 1e-9);
  CHECK(m.value().frames == 6);
  CHECK(m.value().points == 5);
  CHECK(m.value().observations == 30);
}

TEST_CASE("errors are measured after similarity alignment", "[core][metrics]") {
  const Truth t = make_truth();
  const Eigen::Matrix3d r = Sophus::SO3d::exp(Vec3(0.2, 0.4, -0.3)).matrix();
  const Project moved = transform_world(estimate_from_truth(t), 3.0, r, Vec3(5, -1, 2));
  const auto m = evaluate(moved, t);
  REQUIRE(m.ok());
  CHECK(m.value().reprojection_rms_px < 1e-8);  // projections are gauge invariant
  CHECK(m.value().abs_translation_rmse < 1e-8);
  CHECK(m.value().abs_rotation_mean_deg < 1e-6);
  CHECK(m.value().point_rmse < 1e-8);
}

TEST_CASE("larger perturbations give larger errors", "[core][metrics]") {
  const Truth t = make_truth();
  auto perturbed = [&](double amount) {
    Project p = estimate_from_truth(t);
    for (std::size_t i = 0; i < p.points.size(); ++i) {
      p.points[i].position += amount * Vec3(std::sin(1.0 + static_cast<double>(i)),
                                            std::cos(2.0 * static_cast<double>(i)),
                                            std::sin(3.0 * static_cast<double>(i)));
    }
    return evaluate(p, t);
  };
  const auto small = perturbed(0.01);
  const auto large = perturbed(0.1);
  REQUIRE(small.ok());
  REQUIRE(large.ok());
  CHECK(small.value().point_rmse > 0.0);
  CHECK(large.value().point_rmse > 5.0 * small.value().point_rmse);
}

TEST_CASE("mismatched frames produce a clear error", "[core][metrics]") {
  const Truth t = make_truth();
  Project p = estimate_from_truth(t);
  p.poses.pop_back();
  const auto m = evaluate(p, t);
  REQUIRE_FALSE(m.ok());
  CHECK_THAT(m.error().message, ContainsSubstring("frame"));
}

TEST_CASE("truth parses from the generator format", "[core][metrics]") {
  const char* text = R"({
    "schema_version": "0.1",
    "camera": {"image_width": 100, "image_height": 50, "fx": 80, "fy": 80, "cx": 50, "cy": 25},
    "poses": [{"frame": 0, "q": [1, 0, 0, 0], "t": [0, 0, 0]}],
    "points": [{"track": 3, "xyz": [1, 2, 3]}]
  })";
  const auto t = parse_truth(text);
  REQUIRE(t.ok());
  CHECK(t.value().intrinsics.fx == Approx(80.0));
  CHECK(t.value().poses.size() == 1);
  CHECK(t.value().points.at(3).z() == Approx(3.0));
  CHECK_FALSE(parse_truth("{}").ok());
  CHECK_FALSE(t.value().lens.has_value());
}

TEST_CASE("truth parses its lens entry", "[core][metrics]") {
  const char* text = R"({
    "camera": {"fx": 80, "fy": 80, "cx": 50, "cy": 25},
    "poses": [{"frame": 0, "q": [1, 0, 0, 0], "t": [0, 0, 0]}],
    "points": [{"track": 3, "xyz": [1, 2, 3]}],
    "lens": {"id": "brown_conrady", "model_version": 1, "parameters": [-0.1, 0.02, 0, 0],
             "fixed": ["p1", "p2"]}
  })";
  const auto t = parse_truth(text);
  REQUIRE(t.ok());
  REQUIRE(t.value().lens.has_value());
  const LensTruth lens = t.value().lens.value_or(LensTruth{});
  CHECK(lens.id == "brown_conrady");
  CHECK(lens.parameters.size() == 4U);
  CHECK(lens.fixed == std::vector<std::string>{"p1", "p2"});
}

TEST_CASE("median point error ignores a single bad point", "[core][metrics]") {
  Truth t = make_truth();
  for (int i = 5; i < 40; ++i) {  // enough points that one outlier cannot drag the alignment
    t.points[i] = Vec3(std::sin(1.0 * i), 0.5 * std::cos(2.0 * i), 5.0 + 0.5 * (i % 7));
  }
  Project p = estimate_from_truth(t);
  p.points[0].position += Vec3(0.0, 0.0, 2.0);  // one point is badly wrong
  const auto m = evaluate(p, t);
  REQUIRE(m.ok());
  CHECK(m.value().point_rmse > 0.1);
  CHECK(m.value().point_median_error < 0.5 * m.value().point_rmse);
}
