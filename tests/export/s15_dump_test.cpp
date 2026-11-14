// Not a test of anything by itself: with LIBRECAM_S15_OUT=<folder> this writes every exporter's
// files for one fixed scene, plus truth.json, so tools/gate/run_s15_gate.py can read them back with
// readers that do not use our code. Without the variable it does nothing. Hidden tag.
#include "librecam/export/alembic.hpp"
#include "librecam/export/basic.hpp"
#include "librecam/export/dcc.hpp"
#include "librecam/export/nuke.hpp"
#include "librecam/export/usd.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <Eigen/Geometry>
#include <catch2/catch_test_macros.hpp>
#include <cstdlib>
#include <filesystem>
#include <fstream>

using namespace librecam;  // NOLINT(google-build-using-namespace)
using nlohmann::json;
namespace fs = std::filesystem;

namespace {

constexpr int kW = 1920;
constexpr int kH = 1080;

Sophus::SE3d pose(double yaw, double pitch, double roll, const Vec3& position) {
  const Eigen::Quaterniond q = Eigen::AngleAxisd(yaw, Vec3::UnitY()) *
                               Eigen::AngleAxisd(pitch, Vec3::UnitX()) *
                               Eigen::AngleAxisd(roll, Vec3::UnitZ());
  return Sophus::SE3d(q, position).inverse();
}

}  // namespace

TEST_CASE("s15 dump: every exporter's files for one scene, and the truth", "[.s15_dump]") {
  const char* out_dir = std::getenv("LIBRECAM_S15_OUT");  // NOLINT(concurrency-mt-unsafe)
  if (out_dir == nullptr) {
    SUCCEED("LIBRECAM_S15_OUT is not set");
    return;
  }
  Project p;
  p.camera.image_width = kW;
  p.camera.image_height = kH;
  p.camera.fx = 1500.0;
  p.camera.fy = 1500.0;
  p.camera.cx = kW / 2.0 + 30.0;
  p.camera.cy = kH / 2.0 - 20.0;
  // A sweep of more than a half turn of yaw, so unwrapping matters, with a gap at frame 15.
  for (int i = 0; i < 12; ++i) {
    p.poses.push_back(FramePose{.frame = i < 5 ? 10 + i : 11 + i,
                                .camera_from_world = pose(0.5 + 0.35 * i, -0.1 + 0.03 * i, 0.04 * i,
                                                          Vec3(1 + 0.2 * i, 0.5, -2 + 0.1 * i))});
  }
  p.points.push_back(PointEntry{.track_id = 7, .position = Vec3(0.5, 0.2, 6.0)});
  p.points.push_back(PointEntry{.track_id = 8, .position = Vec3(-1.0, -0.4, 9.0)});
  ExportInput input;
  input.project = &p;
  input.filmback = Filmback::user(36.0, 20.25);

  ExporterRegistry registry;
  REQUIRE(register_basic_exporters(registry).ok());
  REQUIRE(register_dcc_exporters(registry).ok());
  REQUIRE(register_usd_exporter(registry).ok());
  REQUIRE(register_alembic_exporter(registry).ok());
  REQUIRE(register_nuke_exporter(registry).ok());
  const fs::path root(out_dir);
  fs::create_directories(root);
  for (const std::string& id : registry.ids()) {
    const auto outcome = run_export(registry, id, input, json::object(), root / id);
    REQUIRE(outcome.ok());
  }

  json truth;
  truth["image"] = {{"width", kW}, {"height", kH}};
  truth["intrinsics"] = {
      {"fx", p.camera.fx}, {"fy", p.camera.fy}, {"cx", p.camera.cx}, {"cy", p.camera.cy}};
  truth["sensor_width_mm"] = 36.0;
  json frames = json::array();
  for (const FramePose& fp : p.poses) {
    const Sophus::SE3d world_from_camera = fp.camera_from_world.inverse();
    const Eigen::Quaterniond q(world_from_camera.rotationMatrix());
    frames.push_back({{"frame", fp.frame},
                      {"position",
                       {world_from_camera.translation().x(), world_from_camera.translation().y(),
                        world_from_camera.translation().z()}},
                      {"quaternion_wxyz", {q.w(), q.x(), q.y(), q.z()}}});
  }
  truth["frames"] = frames;
  json points = json::array();
  for (const PointEntry& pt : p.points) {
    points.push_back(
        {{"id", pt.track_id}, {"position", {pt.position.x(), pt.position.y(), pt.position.z()}}});
  }
  truth["points"] = points;
  std::ofstream(root / "truth.json") << truth.dump(2) << "\n";
}
