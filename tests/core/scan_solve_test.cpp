// The set scan after alignment: LAS reading, the distance check, and a re-solve that lets the scan settle a focal length
// the tracks cannot (a camera sliding without turning). The synthetic scene is its own scan.

#include "librecam/scan_solve.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstring>
#include <iostream>

#include "support/synth_scene.hpp"

using namespace librecam;         // NOLINT(google-build-using-namespace)
using namespace librecam::synth;  // NOLINT(google-build-using-namespace)

namespace {

/// A LAS 1.2 file, point format 0, of the given points, in millimetres about an offset.
std::string las_of(const std::vector<Vec3>& points) {
  std::string h(227, '\0');
  const auto put = [&](std::size_t at, const auto& v) { std::memcpy(h.data() + at, &v, sizeof(v)); };
  std::memcpy(h.data(), "LASF", 4);
  h[24] = 1;
  h[25] = 2;
  put(94, std::uint16_t{227});
  put(96, std::uint32_t{227});
  h[104] = 0;
  put(105, std::uint16_t{20});
  put(107, static_cast<std::uint32_t>(points.size()));
  for (int i = 0; i < 3; ++i) {
    put(131 + 8 * static_cast<std::size_t>(i), 0.001);
  }
  put(155, 500000.0);  // a georeferenced offset
  put(163, 0.0);
  put(171, 0.0);
  for (const Vec3& p : points) {
    std::string record(20, '\0');
    for (int i = 0; i < 3; ++i) {
      const auto v = static_cast<std::int32_t>(std::llround(p[i] / 0.001));
      std::memcpy(record.data() + 4 * i, &v, 4);
    }
    h += record;
  }
  return h;
}

}  // namespace

TEST_CASE("scan: a LAS file is read with its scale and offset, and a damaged one is refused", "[scan-solve]") {
  const std::string bytes = las_of({Vec3(1.0, 2.0, 3.0), Vec3(-4.0, 5.5, 0.25)});
  const auto cloud = parse_scan(bytes, ".las");
  REQUIRE(cloud.ok());
  REQUIRE(cloud.value().size() == 2);
  CHECK((cloud.value().point(0) - Vec3(500001.0, 2.0, 3.0)).norm() < 1e-3);
  CHECK((cloud.value().point(1) - Vec3(499996.0, 5.5, 0.25)).norm() < 1e-3);
  CHECK_FALSE(parse_scan(bytes.substr(0, bytes.size() - 7), ".las").ok());
  CHECK_FALSE(parse_scan("not a las file", ".las").ok());
}

TEST_CASE("scan: re-solving with the scan finds the focal length the tracks leave open", "[scan-solve]") {
  SceneSpec spec;
  spec.path = PathKind::kDolly;  // slides, never turns: the tracks alone do not measure the focal length
  spec.baseline = 1.5;
  spec.points = 80;
  spec.frames = 12;
  spec.noise_px = 0.3;
  spec.seed = 4;
  Scene s = make_scene(spec);
  ScanCloud scan;
  for (const auto& [id, x] : s.truth.points) {
    scan.offsets.push_back(x.cast<float>());
  }
  // A solve that fits the tracks with the focal length 4 % long: the depth stretched to match.
  const double k = 1.04;
  for (const auto& [f, pose] : s.truth.poses) {
    Vec3 centre = pose.inverse().translation();
    centre.z() *= k;
    s.project.poses.push_back(FramePose{f, Sophus::SE3d(pose.so3(), -(pose.so3() * centre))});
  }
  for (const auto& [id, x] : s.truth.points) {
    s.project.points.push_back(PointEntry{id, Vec3(x.x(), x.y(), x.z() * k)});
  }
  s.project.camera.fx = s.project.camera.fy = 1500.0 * k;
  const auto r = solve_with_scan(s.project, scan);
  REQUIRE(r.ok());
  std::cout << "scan solve: focal " << r.value().focal_px << " (truth 1500), median distance " << r.value().before.median
            << " -> " << r.value().after.median << ", rms " << r.value().rms_px_before << " -> " << r.value().rms_px
            << " px, " << r.value().matches << " matches" << std::endl;
  CHECK(std::abs(r.value().focal_px - 1500.0) < 5.0);
  CHECK(r.value().after.median < 0.2 * r.value().before.median);
  CHECK(r.value().rms_px < 0.5);

  ScanCloud far = scan;
  far.origin = Vec3(100.0, 0.0, 0.0);
  CHECK_FALSE(solve_with_scan(s.project, far).ok());
}
