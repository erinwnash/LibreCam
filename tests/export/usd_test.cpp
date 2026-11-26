#include "librecam/export/usd.hpp"

#include "librecam/export/dcc.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <Eigen/Geometry>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <string>

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;
using nlohmann::json;

namespace {

constexpr int kW = 1920;
constexpr int kH = 1080;

Sophus::SE3d pose(double yaw, double pitch, double roll, const Vec3& position) {
  const Eigen::Quaterniond q = Eigen::AngleAxisd(yaw, Vec3::UnitY()) *
                               Eigen::AngleAxisd(pitch, Vec3::UnitX()) *
                               Eigen::AngleAxisd(roll, Vec3::UnitZ());
  return Sophus::SE3d(q, position).inverse();
}

Project make_project(double cx = kW / 2.0, double cy = kH / 2.0) {
  Project p;
  p.camera.image_width = kW;
  p.camera.image_height = kH;
  p.camera.fx = 1500.0;
  p.camera.fy = 1500.0;
  p.camera.cx = cx;
  p.camera.cy = cy;
  for (int i = 0; i < 4; ++i) {
    p.poses.push_back(FramePose{.frame = 10 + i,
                                .camera_from_world = pose(0.2 + 0.07 * i, -0.1 - 0.02 * i, 0.03,
                                                          Vec3(1 + 0.2 * i, 0.5, -2))});
  }
  p.points.push_back(PointEntry{.track_id = 7, .position = Vec3(0.5, 0.2, 6.0)});
  p.points.push_back(PointEntry{.track_id = 8, .position = Vec3(-1.0, -0.4, 9.0)});
  return p;
}

ExportInput input_for(const Project& p, Filmback fb = Filmback::user(36.0, 20.25)) {
  ExportInput in;
  in.project = &p;
  in.filmback = std::move(fb);
  return in;
}

Result<ExportResult> run_usd(const ExportInput& in, const json& settings = json::object()) {
  ExporterRegistry reg;
  REQUIRE(register_usd_exporter(reg).ok());
  return reg.find("usd")->run(in, settings);
}

/// Pixel a point lands on, seen through the scene's camera as USD defines it (-z forward, +y up,
/// row-vector matrices already turned back into column form by the reader).
Eigen::Vector2d reproject(const UsdScene& s, std::size_t frame, const Vec3& native_point) {
  // The writer's world is the Maya/Houdini one: Y up, as the world it is given.
  const Eigen::Vector3d world = dcc_world_from_native(DccApp::kMaya) * native_point;
  const Eigen::Matrix4d& m = s.frames.at(frame).world_from_camera;
  const Eigen::Vector3d c =
      m.topLeftCorner<3, 3>().transpose() * (world - m.topRightCorner<3, 1>());
  const double fx = s.focal_length_mm / s.horizontal_aperture_mm * kW;
  const double fy = s.focal_length_mm / s.vertical_aperture_mm * kH;
  const double off_x = -s.horizontal_offset_mm / s.horizontal_aperture_mm * kW;
  const double off_y = s.vertical_offset_mm / s.vertical_aperture_mm * kH;
  // The package measures from the image's edge; LibreCam's pixel i is centred on i: half a pixel less.
  return {kW / 2.0 + off_x + fx * c.x() / -c.z() - 0.5, kH / 2.0 + off_y - fy * c.y() / -c.z() - 0.5};
}

}  // namespace

TEST_CASE("usd: the exporter is registered once and writes one usda file", "[usd]") {
  ExporterRegistry reg;
  REQUIRE(register_usd_exporter(reg).ok());
  CHECK_FALSE(register_usd_exporter(reg).ok());
  CHECK(reg.ids() == std::vector<std::string>{"usd"});
  const Project p = make_project();
  const auto made = run_usd(input_for(p));
  REQUIRE(made.ok());
  REQUIRE(made.value().files.size() == 1);
  CHECK(made.value().files[0].name == "camera.usda");
  CHECK(made.value().files[0].bytes.starts_with("#usda 1.0\n"));
}

TEST_CASE("usd: our own reader (not the USD library) finds the structure", "[usd]") {
  const Project p = make_project();
  const auto made = run_usd(input_for(p));
  REQUIRE(made.ok());
  const auto scene = read_usda(made.value().files[0].bytes);
  REQUIRE(scene.ok());
  CHECK(scene.value().up_axis == "Y");
  CHECK(scene.value().meters_per_unit == Approx(1.0));
  REQUIRE(scene.value().frames.size() == 4);
  CHECK(scene.value().frames[0].time == Approx(10.0));
  REQUIRE(scene.value().points.size() == 2);
  CHECK(scene.value().track_ids == std::vector<int>{7, 8});
  CHECK(scene.value().focal_length_mm == Approx(1500.0 * 36.0 / kW));
  CHECK(scene.value().scale_state == "estimated");
}

TEST_CASE("usd: a point seen through the written camera lands where the solve says", "[usd]") {
  for (const auto& [cx, cy] :
       {std::pair{kW / 2.0, kH / 2.0}, std::pair{kW / 2.0 + 40.0, kH / 2.0 - 25.0}}) {
    const Project p = make_project(cx, cy);
    const auto made = run_usd(input_for(p));
    REQUIRE(made.ok());
    const auto scene = read_usda(made.value().files[0].bytes);
    REQUIRE(scene.ok());
    const Intrinsics k{.fx = p.camera.fx, .fy = p.camera.fy, .cx = p.camera.cx, .cy = p.camera.cy};
    for (std::size_t i = 0; i < p.poses.size(); ++i) {
      for (const PointEntry& pt : p.points) {
        const Eigen::Vector2d want =
            project(Pose{p.poses[i].camera_from_world}, k, pt.position).value_or(Vec2(-1e9, -1e9));
        const Eigen::Vector2d got = reproject(scene.value(), i, pt.position);
        CHECK(got.x() == Approx(want.x()).margin(1e-6));
        CHECK(got.y() == Approx(want.y()).margin(1e-6));
      }
    }
  }
}

TEST_CASE("usd: the report says it was not library-validated and the scale is estimated", "[usd]") {
  const Project p = make_project();
  const auto made = run_usd(input_for(p, Filmback::estimated(36.0, 20.25, "guess")));
  REQUIRE(made.ok());
  CHECK_FALSE(made.value().report.target_verified);
  bool scale = false;
  bool library = false;
  for (const std::string& w : made.value().report.warnings) {
    scale = scale || w.find("scale") != std::string::npos;
    library = library || w.find("not validated") != std::string::npos;
  }
  CHECK(scale);
  CHECK(library);
  CHECK(made.value().files[0].bytes.find("estimated") != std::string::npos);
}

TEST_CASE("usd: settings are checked and the frame range applies", "[usd]") {
  const Project p = make_project();
  const auto made = run_usd(input_for(p), json{{"frames", {11, 12}}, {"fps", 25.0}});
  REQUIRE(made.ok());
  const auto scene = read_usda(made.value().files[0].bytes);
  REQUIRE(scene.ok());
  CHECK(scene.value().frames.size() == 2);
  CHECK(made.value().files[0].bytes.find("timeCodesPerSecond = 25") != std::string::npos);
  CHECK_FALSE(run_usd(input_for(p), json{{"fps", 0.0}}).ok());
  CHECK_FALSE(run_usd(input_for(p), json{{"scale", -1.0}}).ok());
  CHECK_FALSE(run_usd(input_for(p), json{{"frames", {5, 1}}}).ok());
}

TEST_CASE("usd: the reader refuses what it cannot trust", "[usd]") {
  CHECK_FALSE(read_usda("not usd").ok());
  CHECK_FALSE(read_usda("#usda 1.0\n(\n)\n").ok());
  CHECK_FALSE(
      read_usda(
          "#usda 1.0\n upAxis = \"Y\"\n matrix4d xformOp:transform.timeSamples = {\n 1: (1)\n")
          .ok());
}

TEST_CASE("usd: metersPerUnit follows the project's scene units", "[usd][units]") {
  Project p = make_project();
  p.extra["units"] = "cm";
  const auto made = run_usd(input_for(p));
  REQUIRE(made.ok());
  const auto scene = read_usda(made.value().files[0].bytes);
  REQUIRE(scene.ok());
  CHECK(scene.value().meters_per_unit == Approx(0.01));
}
