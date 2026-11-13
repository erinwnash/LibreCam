// Stress tests (chunk 13I): a long shot and a huge track count must load, save and turn into a
// solver problem without runaway memory or time. The solve itself is measured by the performance
// work (13F); this guards the paths every project goes through. Run under ASan and UBSan to catch
// memory errors at scale: `ctest -R long_shot` in a sanitizer build.

#include "librecam/problem.hpp"
#include "librecam/project.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <string>

using namespace librecam;  // NOLINT(google-build-using-namespace)

namespace {

constexpr int kFrames = 2000;
constexpr int kTracks = 3000;
constexpr int kTrackLength = 60;
constexpr std::uint64_t kMemoryCeilingBytes = 3ULL * 1024 * 1024 * 1024;  // peak resident set
constexpr double kTimeBudgetSeconds = 120.0;                              // debug build

/// Peak resident memory of this process in bytes, or 0 where it cannot be read.
std::uint64_t peak_resident_bytes() {
  std::ifstream status("/proc/self/status");
  for (std::string line; std::getline(status, line);) {
    if (line.rfind("VmHWM:", 0) == 0) {
      return std::stoull(line.substr(6)) * 1024;  // reported in kB
    }
  }
  return 0;
}

/// Tracks of `kTrackLength` frames starting at staggered frames, over `kFrames` frames.
Project long_shot() {
  Project p;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  p.camera.fx = p.camera.fy = 1500.0;
  p.camera.cx = 960.0;
  p.camera.cy = 540.0;
  p.poses.reserve(kFrames);
  for (int f = 0; f < kFrames; ++f) {
    p.poses.push_back(FramePose{
        .frame = f, .camera_from_world = Sophus::SE3d(Sophus::SO3d(), Vec3(-0.01 * f, 0.0, 0.0))});
  }
  p.tracks.reserve(kTracks);
  p.points.reserve(kTracks);
  for (int id = 0; id < kTracks; ++id) {
    Track t;
    t.id = id;
    const int first = (id * 7) % (kFrames - kTrackLength);
    for (int k = 0; k < kTrackLength; ++k) {
      t.observations.push_back(
          Observation{.frame = first + k, .uv = Vec2(960.0 + (id % 100) - k, 540.0 + (id % 37))});
    }
    p.tracks.push_back(std::move(t));
    p.points.push_back(PointEntry{.track_id = id, .position = Vec3(0.01 * (id % 200), 0.5, 8.0)});
  }
  return p;
}

}  // namespace

TEST_CASE("long_shot: a 2000 frame shot with 3000 tracks loads, saves and builds a problem",
          "[stress]") {
  const auto started = std::chrono::steady_clock::now();
  const Project original = long_shot();

  const std::string text = serialize_project(original);
  CHECK(text.size() > 1'000'000);
  const auto loaded = parse_project(text);
  REQUIRE(loaded.ok());
  CHECK(loaded.value().poses.size() == static_cast<std::size_t>(kFrames));
  CHECK(loaded.value().tracks.size() == static_cast<std::size_t>(kTracks));

  // Saving what was loaded gives the same text: nothing is lost or reordered at scale.
  CHECK(serialize_project(loaded.value()) == text);

  const auto problem = build_problem(loaded.value());
  REQUIRE(problem.ok());
  CHECK(problem.value().frames.size() == static_cast<std::size_t>(kFrames));
  CHECK(problem.value().points.size() == static_cast<std::size_t>(kTracks));
  CHECK(problem.value().observations.size() ==
        static_cast<std::size_t>(kTracks) * static_cast<std::size_t>(kTrackLength));
  CHECK(problem.value().stats.max_track_length == kTrackLength);

  const double seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  CHECK(seconds < kTimeBudgetSeconds);

  const std::uint64_t peak = peak_resident_bytes();
  if (peak == 0) {
    WARN("memory ceiling not checked: /proc/self/status is not available on this platform");
  } else {
    INFO("peak resident bytes: " << peak);
    CHECK(peak < kMemoryCeilingBytes);
  }
}

TEST_CASE("long_shot: a huge track count does not blow up the observation indices", "[stress]") {
  Project p;
  p.camera.image_width = 640;
  p.camera.image_height = 480;
  p.camera.fx = p.camera.fy = 500.0;
  p.camera.cx = 320.0;
  p.camera.cy = 240.0;
  for (int f = 0; f < 5; ++f) {
    p.poses.push_back(FramePose{.frame = f, .camera_from_world = Sophus::SE3d()});
  }
  constexpr int kMany = 40000;
  p.tracks.reserve(kMany);
  p.points.reserve(kMany);
  for (int id = 0; id < kMany; ++id) {
    Track t;
    t.id = id * 3 + 1;  // sparse ids
    for (int f = 0; f < 5; ++f) {
      t.observations.push_back(Observation{.frame = f, .uv = Vec2(100.0 + f, 100.0 + id % 300)});
    }
    p.tracks.push_back(std::move(t));
    p.points.push_back(PointEntry{.track_id = id * 3 + 1, .position = Vec3(0.0, 0.0, 5.0)});
  }
  const auto problem = build_problem(p);
  REQUIRE(problem.ok());
  CHECK(problem.value().points.size() == static_cast<std::size_t>(kMany));
  CHECK(problem.value().track_ids.front() == 1);
  CHECK(problem.value().track_ids.back() == (kMany - 1) * 3 + 1);
  for (const ProblemObservation& o : problem.value().observations) {
    REQUIRE(o.point_index >= 0);
    REQUIRE(static_cast<std::size_t>(o.point_index) < problem.value().points.size());
    REQUIRE(o.camera_index >= 0);
    REQUIRE(static_cast<std::size_t>(o.camera_index) < problem.value().cameras.size());
  }
}
