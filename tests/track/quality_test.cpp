#include "librecam/track/quality.hpp"

#include <Eigen/Geometry>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <random>
#include <set>
#include <vector>

using Catch::Approx;
using librecam::Vec2;
using librecam::Vec3;
using librecam::track::FrameMeasure;
using librecam::track::FrameQuality;
using librecam::track::QualityOptions;
using librecam::track::score_track;

namespace {

std::mt19937 make_rng(unsigned seed) {
  return std::mt19937(seed);
}

// A smooth, accelerating path with tracking noise.
std::vector<FrameMeasure> smooth_track(int count, unsigned seed) {
  std::mt19937 rng = make_rng(seed);
  std::normal_distribution<double> noise(0.0, 0.05);
  std::vector<FrameMeasure> track;
  for (int f = 0; f < count; ++f) {
    FrameMeasure m;
    m.frame = f + 10;
    m.position = Vec2(100.0 + 3.0 * f + 0.02 * f * f + noise(rng),
                      80.0 + 25.0 * std::sin(0.05 * f) + noise(rng));
    m.correlation = 0.97;
    m.forward_backward_px = 0.03;
    track.push_back(m);
  }
  return track;
}

std::set<int> flagged_frames(const std::vector<FrameQuality>& quality) {
  std::set<int> frames;
  for (const FrameQuality& q : quality) {
    if (q.flagged) {
      frames.insert(q.frame);
    }
  }
  return frames;
}

}  // namespace

TEST_CASE("quality: a clean track scores high everywhere", "[track][quality]") {
  const auto quality = score_track(smooth_track(120, 1));
  REQUIRE(quality.size() == 120);
  for (const FrameQuality& q : quality) {
    CHECK_FALSE(q.flagged);
    CHECK(q.score > 0.75);
    CHECK(q.score <= 1.0);
  }
  CHECK(quality.front().motion == 1.0);  // No neighbour on one side: not judged.
  CHECK(score_track({}).empty());
}

TEST_CASE("quality: injected jumps are flagged", "[track][quality]") {
  std::vector<FrameMeasure> track = smooth_track(120, 2);
  // A slip that stays (frame 50 onwards), and a one-frame spike at frame 90.
  for (std::size_t i = 40; i < track.size(); ++i) {
    track[i].position += Vec2(2.5, -1.5);
  }
  track[80].position += Vec2(-1.0, 3.0);
  const std::set<int> flagged = flagged_frames(score_track(track));
  CAPTURE(flagged.size());
  CHECK(flagged.contains(49));  // The slip lies between 49 and 50: both sides are marked.
  CHECK(flagged.contains(50));
  CHECK(flagged.contains(90));
  CHECK(flagged.size() <= 5);  // At most the spike's two neighbours besides.
  for (const int frame : flagged) {
    CHECK(((frame >= 49 && frame <= 50) || (frame >= 89 && frame <= 91)));
  }
}

TEST_CASE("quality: each measure lowers the score on its own", "[track][quality]") {
  std::vector<FrameMeasure> track = smooth_track(30, 3);
  track[5].correlation = 0.6;
  track[10].forward_backward_px = 3.0;
  track[15].residual_px = 4.0;
  track[20].residual_px = 0.1;
  const auto quality = score_track(track);
  CHECK(quality[5].correlation == Approx(0.2));
  CHECK(quality[5].flagged);
  CHECK(quality[10].forward_backward == Approx(0.1));
  CHECK(quality[10].flagged);
  CHECK(quality[15].residual == Approx(1.0 / 17.0));
  CHECK(quality[15].flagged);
  CHECK(quality[20].residual > 0.98);
  CHECK_FALSE(quality[20].flagged);
  CHECK(quality[3].residual == 1.0);  // Not measured.
  for (const FrameQuality& q : quality) {
    CHECK(q.score == Approx(q.correlation * q.forward_backward * q.residual * q.motion));
  }
  QualityOptions strict;
  strict.flag_below = 0.99;
  CHECK(flagged_frames(score_track(track, strict)).size() > 3);
}

TEST_CASE("quality: a gap in the frames is not read as a jump", "[track][quality]") {
  std::vector<FrameMeasure> track = smooth_track(60, 4);
  track.erase(track.begin() + 20, track.begin() + 35);
  const auto quality = score_track(track);
  CHECK(flagged_frames(quality).empty());
  CHECK(quality[19].motion == 1.0);
  CHECK(quality[20].motion == 1.0);
}

TEST_CASE("quality: residuals against the solve expose a track that defies parallax",
          "[track][quality]") {
  librecam::Project project;
  project.camera.fx = 800.0;
  project.camera.fy = 800.0;
  project.camera.cx = 320.0;
  project.camera.cy = 240.0;
  const Vec3 point(0.3, -0.2, 6.0);
  project.points.push_back(librecam::PointEntry{.track_id = 3, .position = point});
  librecam::Track track;
  track.id = 3;
  for (int f = 0; f < 20; ++f) {
    const Sophus::SE3d pose(Eigen::Quaterniond(Eigen::AngleAxisd(0.01 * f, Vec3::UnitY())),
                            Vec3(-0.1 * f, 0.0, 0.0));
    project.poses.push_back(librecam::FramePose{.frame = f, .camera_from_world = pose});
    const Vec3 p = pose * point;
    Vec2 uv(800.0 * p.x() / p.z() + 320.0, 800.0 * p.y() / p.z() + 240.0);
    if (f >= 12) {
      uv += Vec2(0.0, 0.35 * (f - 11));  // Slides off its point: smooth, so motion looks fine.
    }
    track.observations.push_back(librecam::Observation{.frame = f, .uv = uv});
  }
  project.tracks.push_back(track);

  const auto residuals = librecam::track::solved_residuals(project, 3);
  REQUIRE(residuals.size() == 20);
  CHECK(residuals.at(5) < 1e-9);
  CHECK(residuals.at(19) == Approx(0.35 * 8));
  CHECK(librecam::track::solved_residuals(project, 99).empty());

  std::vector<FrameMeasure> measures;
  for (const librecam::Observation& o : track.observations) {
    FrameMeasure m;
    m.frame = o.frame;
    m.position = o.uv;
    m.residual_px = residuals.at(o.frame);
    measures.push_back(m);
  }
  const auto quality = score_track(measures);
  CHECK_FALSE(quality[11].flagged);
  CHECK(quality[16].flagged);
  CHECK(quality[19].flagged);
  CHECK(quality[19].motion > 0.8);

  // Scores are kept with the tracker and saved with the project.
  librecam::Tracker tracker;
  tracker.id = 3;
  librecam::track::store_quality(tracker, quality);
  REQUIRE(tracker.quality.size() == 20);
  project.trackers.push_back(tracker);
  const auto reread = librecam::parse_project(librecam::serialize_project(project));
  REQUIRE(reread.ok());
  REQUIRE(reread.value().trackers.size() == 1);
  CHECK(reread.value().trackers.front().quality.at(19) == Approx(quality[19].score));
  CHECK(reread.value().trackers.front().quality.at(2) == Approx(quality[2].score));
  CHECK(quality[2].score > 0.99);
}
