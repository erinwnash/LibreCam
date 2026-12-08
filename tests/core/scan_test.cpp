#include "librecam/scan.hpp"

#include <Eigen/Geometry>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cstring>
#include <random>

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;

namespace {

/// A room: floor and three walls, a point every 5 cm, far from zero as a georeferenced scan is.
ScanCloud room() {
  ScanCloud c;
  c.origin = Vec3(500000.0, 4200000.0, 30.0);
  for (double a = 0.0; a <= 4.0; a += 0.05) {
    for (double b = 0.0; b <= 3.0; b += 0.05) {
      c.offsets.emplace_back(static_cast<float>(a), static_cast<float>(b), 0.0F);          // floor
      c.offsets.emplace_back(static_cast<float>(a), 0.0F, static_cast<float>(b));          // back wall
      c.offsets.emplace_back(0.0F, static_cast<float>(a * 0.75), static_cast<float>(b));   // left wall
      c.offsets.emplace_back(4.0F, static_cast<float>(a * 0.75), static_cast<float>(b));   // right wall
    }
  }
  return c;
}

/// The solved world: the scan as the solve sees it, turned, moved and at half the size.
Similarity truth() {
  Similarity s;
  s.scale = 2.0;  // scan metres per solve unit
  s.rotation = (Eigen::AngleAxisd(0.4, Vec3::UnitZ()) * Eigen::AngleAxisd(0.1, Vec3::UnitX())).toRotationMatrix();
  s.translation = Vec3(500001.0, 4200000.5, 30.2);
  return s;
}

Vec3 to_world(const Vec3& scan) {
  const Similarity s = truth();
  return s.rotation.transpose() * (scan - s.translation) / s.scale;
}

}  // namespace

TEST_CASE("scan: marked pairs give the similarity, and a bad pair stands out", "[scan]") {
  const std::vector<Vec3> scan = {Vec3(500000, 4200000, 30), Vec3(500004, 4200000, 30), Vec3(500004, 4200003, 30),
                                  Vec3(500000, 4200000, 33), Vec3(500002, 4200001, 31)};
  std::vector<Vec3> world;
  for (const Vec3& p : scan) {
    world.push_back(to_world(p));
  }
  const auto a = align_scan_pairs(world, scan);
  REQUIRE(a.ok());
  CHECK(a.value().scan_from_world.scale == Approx(2.0).epsilon(1e-9));
  CHECK(a.value().rms_m < 1e-6);
  world[4] += Vec3(0.2, 0, 0);
  const auto bad = align_scan_pairs(world, scan);
  REQUIRE(bad.ok());
  const auto worst = std::ranges::max_element(bad.value().pair_residuals);
  CHECK(worst - bad.value().pair_residuals.begin() == 4);
  CHECK_FALSE(align_scan_pairs({Vec3(0, 0, 0), Vec3(1, 1, 1), Vec3(2, 2, 2)},
                               {Vec3(0, 0, 0), Vec3(1, 1, 1), Vec3(2, 2, 2)})
                  .ok());
}

TEST_CASE("scan: registration pulls a rough alignment onto the scan, ignoring points off it", "[scan]") {
  const ScanCloud cloud = room();
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> u(0.2, 3.0);
  std::normal_distribution<double> noise(0.0, 0.005);
  std::vector<Vec3> world;
  for (int i = 0; i < 200; ++i) {
    // Solved points on the floor and the walls, with a little noise.
    Vec3 local;
    // Floor, back, left and right walls: the floor and the two side walls alone all meet in one corner, and a
    // scale about that corner would move none of them, so the right wall is what measures the scale.
    switch (i % 4) {
      case 0:
        local = Vec3(u(rng), u(rng) * 0.9, 0.0);
        break;
      case 1:
        local = Vec3(u(rng), 0.0, u(rng) * 0.9);
        break;
      case 2:
        local = Vec3(0.0, u(rng) * 0.9, u(rng) * 0.9);
        break;
      default:
        local = Vec3(4.0, u(rng) * 0.9, u(rng) * 0.9);
        break;
    }
    world.push_back(to_world(cloud.origin + local + Vec3(noise(rng), noise(rng), noise(rng))));
  }
  for (int i = 0; i < 15; ++i) {
    world.push_back(to_world(cloud.origin + Vec3(2.0, 1.5, 1.5 + 0.05 * i)));  // a person in the middle of the room
  }
  Similarity start = truth();
  start.scale *= 1.03;
  start.translation += Vec3(0.08, -0.05, 0.06);
  start.rotation = Eigen::AngleAxisd(0.03, Vec3::UnitZ()).toRotationMatrix() * start.rotation;
  const auto r = register_to_scan(world, cloud, start);
  REQUIRE(r.ok());
  CHECK(r.value().scan_from_world.scale == Approx(2.0).epsilon(0.01));
  CHECK((r.value().scan_from_world.translation - truth().translation).norm() < 0.05);
  CHECK(r.value().rms_m < 0.03);
}

TEST_CASE("scan: PLY and text readers, units and up", "[scan]") {
  const std::string ascii = "ply\nformat ascii 1.0\nelement vertex 2\nproperty float x\nproperty float y\n"
                            "property float z\nproperty uchar red\nend_header\n1 2 3 255\n4 5 6 0\n";
  const auto a = parse_scan(ascii, ".ply", ScanReadOptions{.units = "cm", .up = 'y'});
  REQUIRE(a.ok());
  REQUIRE(a.value().size() == 2);
  // cm to m, and Y up to Z up: (x, y, z) -> (x, -z, y).
  CHECK((a.value().point(0) - Vec3(0.01, -0.03, 0.02)).norm() < 1e-9);
  CHECK((a.value().point(1) - Vec3(0.04, -0.06, 0.05)).norm() < 1e-6);

  std::string binary = "ply\nformat binary_little_endian 1.0\nelement vertex 1\nproperty double x\n"
                       "property double y\nproperty double z\nend_header\n";
  for (const double v : {500000.25, 4200000.5, 12.0}) {
    char buf[8];
    std::memcpy(buf, &v, 8);
    binary.append(buf, 8);
  }
  const auto b = parse_scan(binary, ".ply");
  REQUIRE(b.ok());
  CHECK((b.value().point(0) - Vec3(500000.25, 4200000.5, 12.0)).norm() < 1e-9);  // kept in double

  const auto t = parse_scan("3\n1 2 3 10 0 0 0\n4,5,6\nbad line\n7 8 9\n", ".pts");
  REQUIRE(t.ok());
  CHECK(t.value().size() == 3);
  CHECK_FALSE(parse_scan("x", ".e57").ok());
  CHECK_FALSE(parse_scan(ascii, ".ply", ScanReadOptions{.units = "furlong"}).ok());
}

TEST_CASE("scan: thinning keeps one point per voxel and the index finds the nearest", "[scan]") {
  const ScanCloud cloud = room();
  const ScanCloud thin = thin_scan(cloud, 0.2);
  CHECK(thin.size() < cloud.size() / 10);
  CHECK(thin.origin == cloud.origin);
  const ScanIndex index(cloud, 0.1);
  const auto n = index.nearest(cloud.origin + Vec3(1.02, 1.01, 0.03), 0.1);
  REQUIRE(n);
  CHECK((*n - (cloud.origin + Vec3(1.0, 1.0, 0.0))).norm() < 1e-4);
  CHECK_FALSE(index.nearest(cloud.origin + Vec3(2, 1.5, 1.5), 0.1));  // the middle of the room is empty
}
