// A rough scene from a depth pass: unprojection through the solved cameras, fusion over frames, depth edges left out,
// the ground and which way is up, and the export. The synthetic wall gives the exact answer.

#include "librecam/depth_fusion.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "librecam/image_source.hpp"
#include "librecam/output_guard.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

using namespace librecam;
namespace fs = std::filesystem;

namespace {

struct ScratchDir {
  fs::path path;
  explicit ScratchDir(const std::string& name) : path(fs::temp_directory_path() / ("librecam_depth_fusion_" + name)) {
    fs::remove_all(path);
    fs::create_directories(path);
  }
  ScratchDir(const ScratchDir&) = delete;
  ScratchDir& operator=(const ScratchDir&) = delete;
  ~ScratchDir() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
};

constexpr int kW = 64;
constexpr int kH = 48;
constexpr double kF = 60.0;
constexpr double kCx = 31.5;
constexpr double kCy = 23.5;

double wall_z(int x) {
  return 4.0 + 0.05 * x;
}
double step_z(int x) {
  return x < 32 ? 4.0 : 8.0;
}

void write_depth(const fs::path& file, const std::vector<float>& values) {
  ImageFrame f;
  f.width = kW;
  f.height = kH;
  f.rgba.assign(static_cast<std::size_t>(kW) * static_cast<std::size_t>(kH) * 4U, 1.0F);
  for (std::size_t i = 0; i < values.size(); ++i) {
    f.rgba[i * 4] = values[i];
    f.rgba[i * 4 + 1] = values[i];
    f.rgba[i * 4 + 2] = values[i];
  }
  REQUIRE(write_image(file, f).ok());
}

// One file per frame. value = scale * z, or 1 / (scale * z) when `inverse`.
void write_pass(const fs::path& dir, int frames, double (*z_of)(int x), double scale, bool inverse) {
  for (int f = 1; f <= frames; ++f) {
    std::vector<float> v(static_cast<std::size_t>(kW) * static_cast<std::size_t>(kH));
    for (int y = 0; y < kH; ++y) {
      for (int x = 0; x < kW; ++x) {
        const double z = z_of(x);
        v[static_cast<std::size_t>(y) * kW + static_cast<std::size_t>(x)] =
            static_cast<float>(inverse ? 1.0 / (scale * z) : scale * z);
      }
    }
    char name[32];
    std::snprintf(name, sizeof(name), "d.%04d.exr", f);
    write_depth(dir / name, v);
  }
}

// An identity camera over the same wall: a track on a grid of pixels, tracked in every frame.
Project scene(int frames, double (*z_of)(int x)) {
  Project p;
  p.camera.image_width = kW;
  p.camera.image_height = kH;
  p.camera.fx = kF;
  p.camera.fy = kF;
  p.camera.cx = kCx;
  p.camera.cy = kCy;
  int id = 1;
  for (int y = 3; y < kH; y += 5) {
    for (int x = 3; x < kW; x += 4) {
      const double z = z_of(x);
      Track t;
      t.id = id;
      for (int f = 1; f <= frames; ++f) {
        t.observations.push_back({f, Vec2(x, y), 0.0});
      }
      p.tracks.push_back(t);
      p.points.push_back({id, Vec3((x - kCx) * z / kF, (y - kCy) * z / kF, z)});
      ++id;
    }
  }
  for (int f = 1; f <= frames; ++f) {
    p.poses.push_back({f, Sophus::SE3d()});
  }
  return p;
}

struct Opened {
  std::unique_ptr<DepthPass> pass;
  DepthAlignment alignment;
};

Opened open_and_align(const Project& project, const fs::path& dir, DepthMeaning meaning) {
  DepthPassSpec spec;
  spec.path = (dir / "d.####.exr").string();
  spec.meaning = meaning;
  auto pass = DepthPass::open(spec);
  REQUIRE(pass.ok());
  Opened o;
  o.pass = std::move(pass.value());
  o.alignment = align_depth_pass(project, *o.pass, kW, kH);
  return o;
}

FusionOptions fine() {
  FusionOptions o;
  o.pixel_stride = 2;
  return o;
}

}  // namespace

TEST_CASE("depth_fusion: a pass in other units lands on the wall in solve units", "[core][depth][fusion]") {
  ScratchDir dir("wall");
  write_pass(dir.path, 8, wall_z, 0.5, false);
  const Project project = scene(8, wall_z);
  const Opened o = open_and_align(project, dir.path, DepthMeaning::kZ);
  REQUIRE(o.alignment.frames_ok == 8);
  const auto fused = fuse_depth_pass(project, *o.pass, o.alignment, kW, kH, fine());
  REQUIRE(fused.ok());
  const FusedCloud& c = fused.value();
  CHECK(c.provenance == "estimated");
  CHECK(c.frames_used == 8);
  REQUIRE(c.points.size() > 100);
  for (const auto& p : c.points) {
    const double px = p.position.x() * kF / p.position.z() + kCx;
    CHECK_THAT(p.position.z(), Catch::Matchers::WithinAbs(wall_z(static_cast<int>(std::lround(px))), 0.12));
    CHECK(p.support >= 3);
  }
}

TEST_CASE("depth_fusion: inverse depth gives the same wall", "[core][depth][fusion]") {
  ScratchDir dir("inverse");
  write_pass(dir.path, 8, wall_z, 0.5, true);
  const Project project = scene(8, wall_z);
  const Opened o = open_and_align(project, dir.path, DepthMeaning::kInverse);
  REQUIRE(o.alignment.frames_ok == 8);
  const auto fused = fuse_depth_pass(project, *o.pass, o.alignment, kW, kH, fine());
  REQUIRE(fused.ok());
  REQUIRE(fused.value().points.size() > 100);
  for (const auto& p : fused.value().points) {
    const double px = p.position.x() * kF / p.position.z() + kCx;
    CHECK_THAT(p.position.z(), Catch::Matchers::WithinAbs(wall_z(static_cast<int>(std::lround(px))), 0.12));
  }
}

TEST_CASE("depth_fusion: a surface seen in too few frames is dropped", "[core][depth][fusion]") {
  ScratchDir dir("few");
  write_pass(dir.path, 2, wall_z, 0.5, false);
  const Project project = scene(2, wall_z);
  const Opened o = open_and_align(project, dir.path, DepthMeaning::kZ);
  FusionOptions strict = fine();
  strict.min_frames = 3;
  const auto none = fuse_depth_pass(project, *o.pass, o.alignment, kW, kH, strict);
  REQUIRE(none.ok());
  CHECK(none.value().points.empty());
  CHECK(none.value().voxels_dropped > 0);
  FusionOptions lenient = fine();
  lenient.min_frames = 2;
  const auto some = fuse_depth_pass(project, *o.pass, o.alignment, kW, kH, lenient);
  REQUIRE(some.ok());
  CHECK_FALSE(some.value().points.empty());
}

TEST_CASE("depth_fusion: pixels on a depth edge are left out", "[core][depth][fusion]") {
  ScratchDir dir("edge");
  write_pass(dir.path, 6, step_z, 0.5, false);
  const Project project = scene(6, step_z);
  const Opened o = open_and_align(project, dir.path, DepthMeaning::kZ);
  FusionOptions with = fine();
  with.pixel_stride = 1;
  with.voxel = 0.02;
  FusionOptions without = with;
  without.edge_jump = 100.0;
  const auto a = fuse_depth_pass(project, *o.pass, o.alignment, kW, kH, with);
  const auto b = fuse_depth_pass(project, *o.pass, o.alignment, kW, kH, without);
  REQUIRE(a.ok());
  REQUIRE(b.ok());
  CHECK(a.value().edge_pixels_skipped > 0);
  CHECK(b.value().edge_pixels_skipped == 0);
  CHECK(a.value().points.size() < b.value().points.size());
}

TEST_CASE("depth_fusion: too many voxels is refused with a way out", "[core][depth][fusion]") {
  ScratchDir dir("cap");
  write_pass(dir.path, 4, wall_z, 0.5, false);
  const Project project = scene(4, wall_z);
  const Opened o = open_and_align(project, dir.path, DepthMeaning::kZ);
  FusionOptions tiny = fine();
  tiny.max_voxels = 10;
  const auto r = fuse_depth_pass(project, *o.pass, o.alignment, kW, kH, tiny);
  REQUIRE_FALSE(r.ok());
  CHECK(r.error().message.find("stride") != std::string::npos);
}

TEST_CASE("depth_fusion: the ground is the largest flat surface and up follows the cameras", "[core][depth][fusion]") {
  Project project;
  project.poses.push_back({1, Sophus::SE3d()});  // an upright camera: camera up is world -Y
  FusedCloud cloud;
  cloud.voxel = 0.05;
  std::uint32_t s = 12345;
  const auto rnd = [&s] {
    s = s * 1664525U + 1013904223U;
    return static_cast<double>(s >> 8) / 16777216.0;
  };
  for (int i = 0; i < 400; ++i) {  // the floor, 2 units below the camera
    cloud.points.push_back({Vec3(rnd() * 10.0 - 5.0, 2.0, 3.0 + rnd() * 6.0), 5});
  }
  for (int i = 0; i < 80; ++i) {  // clutter
    cloud.points.push_back({Vec3(rnd() * 10.0 - 5.0, rnd() * 4.0 - 2.0, 3.0 + rnd() * 6.0), 5});
  }
  const GroundEstimate g = estimate_ground(cloud, project);
  REQUIRE(g.found);
  CHECK(g.inlier_fraction > 0.7);
  CHECK(g.normal.y() < -0.99);  // up is -Y here
  CHECK_THAT(g.offset, Catch::Matchers::WithinAbs(-2.0, 0.05));
  CHECK(g.tilt_from_camera_up_degrees < 2.0);

  FusedCloud scatter;
  scatter.voxel = 0.05;
  for (int i = 0; i < 400; ++i) {
    scatter.points.push_back({Vec3(rnd() * 10.0, rnd() * 10.0, rnd() * 10.0), 5});
  }
  CHECK_FALSE(estimate_ground(scatter, project).found);
  CHECK_FALSE(estimate_ground(FusedCloud{}, project).found);
}

TEST_CASE("depth_fusion: the PLY holds the points, the support, the scale and says it is an estimate", "[core][depth][fusion]") {
  FusedCloud cloud;
  cloud.points.push_back({Vec3(1.0, 2.0, 3.0), 4});
  cloud.points.push_back({Vec3(-1.0, 0.0, 5.0), 7});
  const ExportedFile plain = fused_cloud_ply(cloud, 0.0, "scene.ply");
  CHECK(plain.name == "scene.ply");
  CHECK(plain.text.rfind("ply", 0) == 0);
  CHECK(plain.text.find("element vertex 2") != std::string::npos);
  CHECK(plain.text.find("estimate") != std::string::npos);
  CHECK(plain.text.find("solve units") != std::string::npos);
  const ExportedFile metres = fused_cloud_ply(cloud, 0.5, "scene.ply");
  CHECK(metres.text.find("metres") != std::string::npos);
  CHECK(metres.text.find("0.5 1 1.5") != std::string::npos);
}
