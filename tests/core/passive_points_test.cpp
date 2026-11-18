// Passive points: weight-0 tracks are triangulated from the solved cameras afterwards.

#include "librecam/passive_points.hpp"

#include <catch2/catch_test_macros.hpp>

#include "librecam/pipeline.hpp"
#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

TEST_CASE("passive points: a track left out of the solve is placed where the scene says",
          "[passive][slow]") {
  SceneSpec spec;
  spec.frames = 12;
  spec.points = 80;
  spec.noise_px = 0.1;
  const Scene scene = make_scene(spec);

  // Hold a few tracks out of the solve entirely.
  Project input = scene.project;
  std::vector<Track> passive;
  for (auto it = input.tracks.begin(); it != input.tracks.end();) {
    if (it->id % 10 == 3) {
      passive.push_back(*it);
      it = input.tracks.erase(it);
    } else {
      ++it;
    }
  }
  REQUIRE(passive.size() >= 5);
  // Solve in the truth's own frame: constrain with survey points so no alignment is needed.
  PipelineOptions options;
  for (const Track& t : input.tracks) {
    if (options.constraints.survey_points.size() < 6 && t.id % 7 == 0) {
      options.constraints.survey_points.push_back(SurveyPoint{t.id, scene.truth.points.at(t.id), 0.005});
    }
  }
  const auto solved = solve_pipeline(input, options);
  REQUIRE(solved.ok());

  const PassiveResult placed = triangulate_passive(solved.value().project, passive);
  CHECK(placed.points.size() + placed.skipped.size() == passive.size());
  REQUIRE_FALSE(placed.points.empty());
  for (const PassivePoint& p : placed.points) {
    CHECK((p.position - scene.truth.points.at(p.track_id)).norm() < 0.15);
    CHECK(p.rms_px < 1.0);
  }
}

TEST_CASE("passive points: too few views and parallel rays are skipped with a reason",
          "[passive]") {
  Project solved;
  solved.camera.fx = solved.camera.fy = 1000.0;
  solved.camera.cx = 960.0;
  solved.camera.cy = 540.0;
  solved.poses.push_back(FramePose{0, Sophus::SE3d()});
  solved.poses.push_back(FramePose{1, Sophus::SE3d()});  // same place: no baseline
  Track once;
  once.id = 1;
  once.observations.push_back(Observation{0, Vec2(960, 540), 0.0});
  Track same_place;
  same_place.id = 2;
  same_place.observations.push_back(Observation{0, Vec2(960, 540), 0.0});
  same_place.observations.push_back(Observation{1, Vec2(960, 540), 0.0});
  const PassiveResult r = triangulate_passive(solved, {once, same_place});
  CHECK(r.points.empty());
  REQUIRE(r.skipped.size() == 2);
  CHECK(r.skipped[0].track_id == 1);
  CHECK(r.skipped[1].track_id == 2);
}
