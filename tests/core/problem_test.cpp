#include "librecam/problem.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using namespace librecam;

namespace {

Project make_project() {
  Project p;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  p.camera.fx = 1500.0;
  p.camera.fy = 1500.0;
  p.camera.cx = 960.0;
  p.camera.cy = 540.0;
  // Deliberately out of order to test deterministic sorting.
  for (int f : {2, 0, 1}) {
    p.poses.push_back(FramePose{f, Sophus::SE3d()});
  }
  for (int id : {30, 10, 20}) {
    p.points.push_back(PointEntry{id, Vec3(id * 0.01, 0.0, 5.0)});
    Track t;
    t.id = id;
    const int len = id == 10 ? 3 : (id == 20 ? 2 : 1);
    for (int f = 0; f < len; ++f) {
      t.observations.push_back(Observation{f, Vec2(100.0 + f, 200.0 + id)});
    }
    p.tracks.push_back(t);
  }
  return p;
}

}  // namespace

TEST_CASE("problem indices are sorted and deterministic", "[core][problem]") {
  const auto r = build_problem(make_project());
  REQUIRE(r.ok());
  const SolveProblem& sp = r.value();
  REQUIRE(sp.frames == std::vector<int>{0, 1, 2});
  REQUIRE(sp.track_ids == std::vector<int>{10, 20, 30});
  REQUIRE(sp.cameras.size() == 3);
  REQUIRE(sp.points.size() == 3);
  // Point for track 10 comes first after sorting.
  CHECK(sp.points[0].x() == Approx(0.10));
  CHECK(sp.points[2].x() == Approx(0.30));
}

TEST_CASE("observations reference camera and point indices", "[core][problem]") {
  const auto r = build_problem(make_project());
  REQUIRE(r.ok());
  const SolveProblem& sp = r.value();
  REQUIRE(sp.observations.size() == 6);
  for (const ProblemObservation& o : sp.observations) {
    CHECK(o.camera_index >= 0);
    CHECK(o.camera_index < 3);
    CHECK(o.point_index >= 0);
    CHECK(o.point_index < 3);
    CHECK(o.weight == Approx(1.0));
  }
}

TEST_CASE("intrinsics block comes from the project camera", "[core][problem]") {
  const auto r = build_problem(make_project());
  REQUIRE(r.ok());
  const ParamBlock& k = r.value().intrinsics;
  REQUIRE(k.values.size() == 4);
  CHECK(k.values[0] == Approx(1500.0));
  CHECK(k.values[3] == Approx(540.0));
  CHECK(k.free_count() == 4);
}

TEST_CASE("track length statistics are reported", "[core][problem]") {
  const auto r = build_problem(make_project());
  REQUIRE(r.ok());
  const ObservationStats& s = r.value().stats;
  CHECK(s.observation_count == 6);
  CHECK(s.track_count == 3);
  CHECK(s.min_track_length == 1);
  CHECK(s.max_track_length == 3);
  CHECK(s.mean_track_length == Approx(2.0));
}

TEST_CASE("observation on a frame without a pose is rejected", "[core][problem]") {
  Project p = make_project();
  p.tracks[0].observations.push_back(Observation{99, Vec2(1, 1)});
  const auto r = build_problem(p);
  REQUIRE_FALSE(r.ok());
  CHECK_THAT(r.error().message, ContainsSubstring("frame 99"));
}

TEST_CASE("an observation on an unplaced frame can be left out by choice", "[core][problem]") {
  const Project clean = make_project();
  const auto reference = build_problem(clean);
  REQUIRE(reference.ok());

  Project p = make_project();
  p.tracks[0].observations.push_back(Observation{99, Vec2(1, 1)});  // a frame the solve left unplaced
  // Strict is the default: a malformed project is reported ...
  CHECK_FALSE(build_problem(p).ok());
  // ... and code working on a solved project can leave such observations out, getting exactly the
  // problem the clean project gives.
  ProblemOptions lenient;
  lenient.ignore_unplaced_frames = true;
  const auto tolerant = build_problem(p, lenient);
  REQUIRE(tolerant.ok());
  CHECK(tolerant.value().observations.size() == reference.value().observations.size());
  CHECK(tolerant.value().frames == reference.value().frames);
}

TEST_CASE("track without a point is rejected", "[core][problem]") {
  Project p = make_project();
  p.points.pop_back();
  const auto r = build_problem(p);
  REQUIRE_FALSE(r.ok());
  CHECK_THAT(r.error().message, ContainsSubstring("track"));
}

TEST_CASE("point for an unknown track is rejected", "[core][problem]") {
  Project p = make_project();
  p.points.push_back(PointEntry{777, Vec3(0, 0, 5)});
  const auto r = build_problem(p);
  REQUIRE_FALSE(r.ok());
  CHECK_THAT(r.error().message, ContainsSubstring("777"));
}

TEST_CASE("duplicate frames and tracks are rejected", "[core][problem]") {
  Project dup_frame = make_project();
  dup_frame.poses.push_back(FramePose{1, Sophus::SE3d()});
  CHECK_FALSE(build_problem(dup_frame).ok());

  Project dup_track = make_project();
  dup_track.tracks.push_back(dup_track.tracks[0]);
  CHECK_FALSE(build_problem(dup_track).ok());
}

TEST_CASE("weight blending: fades near the frame edge and at the ends of a track's life", "[problem][blend]") {
  WeightBlend blend;
  blend.edge_px = 100.0;
  blend.lifetime_frames = 4;
  blend.floor = 0.1;
  // Well inside and mid-life: full weight.
  CHECK(blend_factor(blend, Vec2(960, 540), 50, 1920, 1080) == Approx(1.0));
  // Half-way into the edge band halves it (lifetime full).
  CHECK(blend_factor(blend, Vec2(50, 540), 50, 1920, 1080) == Approx(0.5));
  // The first frame of a track ramps up from 1/(lifetime+1).
  CHECK(blend_factor(blend, Vec2(960, 540), 0, 1920, 1080) == Approx(0.2));
  // Never below the floor, even on the edge itself.
  CHECK(blend_factor(blend, Vec2(0, 540), 50, 1920, 1080) == Approx(0.1));
  // Both off: nothing changes.
  CHECK(blend_factor(WeightBlend{}, Vec2(0, 0), 0, 1920, 1080) == Approx(1.0));
}

TEST_CASE("weight blending: build_problem applies it per observation", "[problem][blend]") {
  Project p = make_project();
  const auto plain = build_problem(p);
  REQUIRE(plain.ok());
  ProblemOptions options;
  options.blend.lifetime_frames = 2;
  const auto blended = build_problem(p, options);
  REQUIRE(blended.ok());
  REQUIRE(plain.value().observations.size() == blended.value().observations.size());
  double lowest = 1.0;
  for (std::size_t i = 0; i < plain.value().observations.size(); ++i) {
    CHECK(blended.value().observations[i].weight <= plain.value().observations[i].weight + 1e-12);
    lowest = std::min(lowest, blended.value().observations[i].weight);
  }
  CHECK(lowest < 1.0);  // The ends of the longer tracks were faded.
}
