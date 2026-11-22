// The sources of the world's scale, side by side: measured distances, a focus distance, the depth pass's own scale.
// The solved world here is a made-up one in arbitrary units whose true size (metres per unit) is known.

#include "librecam/scale_sources.hpp"

#include <cmath>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

using namespace librecam;

namespace {

// Points on a wall about 6 units from an identity camera, tracked on a grid of pixels.
Project wall(int frames) {
  Project p;
  int id = 1;
  for (int y = 0; y < 5; ++y) {
    for (int x = 0; x < 5; ++x) {
      const double z = 6.0 + 0.1 * x;
      Track t;
      t.id = id;
      for (int f = 1; f <= frames; ++f) {
        t.observations.push_back({f, Vec2(100.0 + 50.0 * x, 100.0 + 40.0 * y), 0.0});
      }
      p.tracks.push_back(t);
      p.points.push_back({id, Vec3(x - 2.0, y - 2.0, z)});
      ++id;
    }
  }
  for (int f = 1; f <= frames; ++f) {
    p.poses.push_back({f, Sophus::SE3d()});
  }
  return p;
}

double solved_distance(const Project& p, int a, int b) {
  return (p.points[static_cast<std::size_t>(a - 1)].position - p.points[static_cast<std::size_t>(b - 1)].position).norm();
}

DepthAlignment alignment(DepthMeaning m, int ok, double scale, double spread) {
  DepthAlignment a;
  a.meaning = m;
  a.frames_ok = ok;
  a.median_scale = scale;
  a.scale_spread = spread;
  for (int i = 0; i < ok; ++i) {
    DepthFrameReport r;
    r.frame = i + 1;
    r.fit.ok = true;
    r.fit.scale = scale;
    r.fit.relative_residual = 0.02;
    a.frames.push_back(r);
  }
  return a;
}

ScaleEstimate fake(ScaleSourceKind kind, double metres_per_unit, double uncertainty, bool measured) {
  ScaleEstimate e;
  e.kind = kind;
  e.available = true;
  e.metres_per_unit = metres_per_unit;
  e.relative_uncertainty = uncertainty;
  e.measured = measured;
  return e;
}

}  // namespace

TEST_CASE("scale: a measured distance gives metres per unit, measured", "[core][scale]") {
  const Project p = wall(3);
  // 1 unit is 0.5 m: tracks 1 and 5 are 4 units apart, so 2 m.
  const KnownDistance d{1, 5, 0.5 * solved_distance(p, 1, 5), 0.01};
  const ScaleEstimate e = scale_from_distances(p, {d}, {});
  REQUIRE(e.available);
  CHECK(e.kind == ScaleSourceKind::kSurvey);
  CHECK(e.measured);
  CHECK_THAT(e.metres_per_unit, Catch::Matchers::WithinRel(0.5, 1e-9));
  CHECK(e.relative_uncertainty < 0.02);
}

TEST_CASE("scale: survey points give pairs, and disagreeing measures widen the uncertainty", "[core][scale]") {
  const Project p = wall(3);
  std::vector<SurveyPoint> survey;
  for (int id : {1, 5, 21, 25}) {
    SurveyPoint s;
    s.track_id = id;
    s.position = 0.5 * p.points[static_cast<std::size_t>(id - 1)].position;  // exact
    s.sigma = 0.001;
    survey.push_back(s);
  }
  const ScaleEstimate exact = scale_from_distances(p, {}, survey);
  REQUIRE(exact.available);
  CHECK_THAT(exact.metres_per_unit, Catch::Matchers::WithinRel(0.5, 1e-9));
  survey[3].position *= 1.3;  // one badly measured point
  const ScaleEstimate off = scale_from_distances(p, {}, survey);
  REQUIRE(off.available);
  CHECK(off.relative_uncertainty > exact.relative_uncertainty);
}

TEST_CASE("scale: no distances, or unsolved tracks, is unavailable with a reason", "[core][scale]") {
  const Project p = wall(3);
  const ScaleEstimate none = scale_from_distances(p, {}, {});
  CHECK_FALSE(none.available);
  CHECK_FALSE(none.unavailable_reason.empty());
  const ScaleEstimate missing = scale_from_distances(p, {KnownDistance{1, 999, 2.0, 0.01}}, {});
  CHECK_FALSE(missing.available);
}

TEST_CASE("scale: a focus distance and an in-focus region give an estimate", "[core][scale]") {
  const Project p = wall(3);
  FocalPlaneInput in;
  in.frame = 2;
  in.x0 = 90.0;
  in.y0 = 90.0;
  in.x1 = 260.0;
  in.y1 = 270.0;  // columns 0 to 3, all rows: z from 6.0 to 6.3
  in.focus_distance_m = 3.1;
  in.tolerance = 0.05;
  const ScaleEstimate e = scale_from_focal_plane(p, in);
  REQUIRE(e.available);
  CHECK(e.kind == ScaleSourceKind::kFocalPlane);
  CHECK_FALSE(e.measured);
  CHECK_THAT(e.metres_per_unit, Catch::Matchers::WithinRel(3.1 / 6.15, 0.02));
  CHECK(e.relative_uncertainty >= 0.05);
}

TEST_CASE("scale: a focal region with too few points, or a bad distance, is unavailable", "[core][scale]") {
  const Project p = wall(3);
  FocalPlaneInput in;
  in.frame = 1;
  in.x0 = 0.0;
  in.y0 = 0.0;
  in.x1 = 10.0;
  in.y1 = 10.0;  // nothing there
  in.focus_distance_m = 3.0;
  CHECK_FALSE(scale_from_focal_plane(p, in).available);
  in.x1 = 400.0;
  in.y1 = 400.0;
  in.focus_distance_m = -1.0;
  CHECK_FALSE(scale_from_focal_plane(p, in).available);
  in.focus_distance_m = 3.0;
  in.frame = 99;  // a frame with no pose
  CHECK_FALSE(scale_from_focal_plane(p, in).available);
}

TEST_CASE("scale: a depth pass in metres gives its scale, only when the alignment can be trusted", "[core][scale]") {
  const ScaleEstimate ok = scale_from_depth_pass(alignment(DepthMeaning::kZ, 6, 0.5, 0.03));
  REQUIRE(ok.available);
  CHECK(ok.kind == ScaleSourceKind::kDepthPass);
  CHECK_FALSE(ok.measured);
  CHECK_THAT(ok.metres_per_unit, Catch::Matchers::WithinRel(0.5, 1e-9));
  CHECK(ok.relative_uncertainty >= 0.03);

  CHECK_FALSE(scale_from_depth_pass(alignment(DepthMeaning::kRelative, 6, 0.5, 0.03)).available);
  CHECK_FALSE(scale_from_depth_pass(alignment(DepthMeaning::kInverse, 6, 0.5, 0.03)).available);
  CHECK_FALSE(scale_from_depth_pass(alignment(DepthMeaning::kZ, 2, 0.5, 0.0)).available);
  DepthAlignment mislabelled = alignment(DepthMeaning::kZ, 6, 0.5, 0.03);
  mislabelled.likely_meaning = DepthMeaning::kInverse;
  CHECK_FALSE(scale_from_depth_pass(mislabelled).available);
}

TEST_CASE("scale: the report prefers a measured source and shows disagreement", "[core][scale]") {
  std::vector<ScaleEstimate> s = {fake(ScaleSourceKind::kSurvey, 0.5, 0.01, true),
                                  fake(ScaleSourceKind::kFocalPlane, 0.8, 0.05, false),
                                  fake(ScaleSourceKind::kDepthPass, 0.51, 0.05, false), scale_inferred_unavailable()};
  const ScaleReport r = compare_scale_sources(s);
  CHECK(r.provenance == "estimated");
  REQUIRE(r.best == 0);
  REQUIRE(r.sources.size() == 4);
  CHECK_FALSE(r.sources[3].available);
  // The focus distance disagrees with the survey; the pass agrees.
  int mentions = 0;
  for (const auto& f : r.findings) {
    if (f.find("focus") != std::string::npos) {
      ++mentions;
    }
  }
  CHECK(mentions >= 1);
}

TEST_CASE("scale: with only an estimate the best is that estimate, and nothing available says what to do", "[core][scale]") {
  const ScaleReport only_pass = compare_scale_sources(
      {ScaleEstimate{ScaleSourceKind::kSurvey}, ScaleEstimate{ScaleSourceKind::kFocalPlane},
       fake(ScaleSourceKind::kDepthPass, 0.4, 0.1, false), scale_inferred_unavailable()});
  CHECK(only_pass.best == 2);

  const ScaleReport none = compare_scale_sources({ScaleEstimate{ScaleSourceKind::kSurvey}, scale_inferred_unavailable()});
  CHECK(none.best == -1);
  REQUIRE_FALSE(none.findings.empty());
}

TEST_CASE("scale: a world that is already in metres is said to be", "[core][scale]") {
  const ScaleReport r = compare_scale_sources({fake(ScaleSourceKind::kSurvey, 1.002, 0.01, true)});
  REQUIRE(r.best == 0);
  bool said = false;
  for (const auto& f : r.findings) {
    said = said || f.find("already") != std::string::npos;
  }
  CHECK(said);
}
