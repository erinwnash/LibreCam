#include "librecam/export/alembic.hpp"

#include "librecam/export/basic.hpp"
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
constexpr double kMmPerCm = 10.0;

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
    // Frame 13 is missing on purpose: the time sampling keeps the gap.
    p.poses.push_back(FramePose{.frame = i < 3 ? 10 + i : 14,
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

Result<ExportResult> run_abc(const ExportInput& in, const json& settings = json::object()) {
  ExporterRegistry reg;
  REQUIRE(register_alembic_exporter(reg).ok());
  return reg.find("alembic")->run(in, settings);
}

/// Pixel a point lands on seen through the camera read back from the archive (-z forward, +y up).
Eigen::Vector2d reproject(const AlembicScene& s, std::size_t frame, const Vec3& native_point) {
  const Eigen::Vector3d world = dcc_world_from_native(DccApp::kMaya) * native_point;
  const Eigen::Matrix4d& m = s.frames.at(frame).world_from_camera;
  const Eigen::Vector3d c =
      m.topLeftCorner<3, 3>().transpose() * (world - m.topRightCorner<3, 1>());
  const double fx = s.focal_length_mm / (s.horizontal_aperture_cm * kMmPerCm) * kW;
  const double fy = s.focal_length_mm / (s.vertical_aperture_cm * kMmPerCm) * kH;
  const double off_x = -s.horizontal_offset_cm / s.horizontal_aperture_cm * kW;
  const double off_y = s.vertical_offset_cm / s.vertical_aperture_cm * kH;
  // The package measures from the image's edge; LibreCam's pixel i is centred on i: half a pixel less.
  return {kW / 2.0 + off_x + fx * c.x() / -c.z() - 0.5, kH / 2.0 + off_y - fy * c.y() / -c.z() - 0.5};
}

}  // namespace

TEST_CASE("alembic: the exporter is registered once and writes one abc file", "[alembic]") {
  ExporterRegistry reg;
  REQUIRE(register_alembic_exporter(reg).ok());
  CHECK_FALSE(register_alembic_exporter(reg).ok());
  CHECK(reg.ids() == std::vector<std::string>{"alembic"});
  const Project p = make_project();
  const auto made = run_abc(input_for(p));
  REQUIRE(made.ok());
  REQUIRE(made.value().files.size() == 1);
  CHECK(made.value().files[0].name == "camera.abc");
  CHECK(made.value().files[0].bytes.starts_with("Ogawa"));
}

TEST_CASE("alembic: the library's reader gets the camera path back to 1e-9", "[alembic]") {
  const Project p = make_project();
  const auto made = run_abc(input_for(p));
  REQUIRE(made.ok());
  const auto scene = read_alembic(made.value().files[0].bytes);
  REQUIRE(scene.ok());
  REQUIRE(scene.value().frames.size() == 4);
  // The frame gap survives: times are frame / fps, not a count.
  CHECK(scene.value().frames[0].seconds == Approx(10.0 / 24.0).margin(1e-12));
  CHECK(scene.value().frames[3].seconds == Approx(14.0 / 24.0).margin(1e-12));
  const auto baked = bake_dcc_camera(input_for(p), DccApp::kMaya, json::object());
  REQUIRE(baked.ok());
  for (std::size_t i = 0; i < 4; ++i) {
    const auto rot = rotation_from_euler(baked.value().frames[i].rotation_deg,
                                         dcc_rotation_order(DccApp::kMaya));
    REQUIRE(rot.ok());
    const Eigen::Matrix4d& m = scene.value().frames[i].world_from_camera;
    CHECK((m.topLeftCorner<3, 3>() - rot.value()).cwiseAbs().maxCoeff() < 1e-9);
    CHECK((m.topRightCorner<3, 1>() - baked.value().frames[i].position).cwiseAbs().maxCoeff() <
          1e-9);
  }
  CHECK(scene.value().scale_state == "estimated");
  CHECK(scene.value().focal_length_mm == Approx(1500.0 * 36.0 / kW));
}

TEST_CASE("alembic: a point seen through the written camera lands where the solve says",
          "[alembic]") {
  for (const auto& [cx, cy] :
       {std::pair{kW / 2.0, kH / 2.0}, std::pair{kW / 2.0 + 40.0, kH / 2.0 - 25.0}}) {
    const Project p = make_project(cx, cy);
    const auto made = run_abc(input_for(p));
    REQUIRE(made.ok());
    const auto scene = read_alembic(made.value().files[0].bytes);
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

TEST_CASE("alembic: points and ids come back; Alembic stores positions as single precision",
          "[alembic]") {
  const Project p = make_project();
  const auto made = run_abc(input_for(p));
  REQUIRE(made.ok());
  const auto scene = read_alembic(made.value().files[0].bytes);
  REQUIRE(scene.ok());
  REQUIRE(scene.value().points.size() == 2);
  CHECK(scene.value().point_ids == std::vector<unsigned long long>{7, 8});
  const Eigen::Matrix3d world = dcc_world_from_native(DccApp::kMaya);
  for (std::size_t i = 0; i < 2; ++i) {
    const Eigen::Vector3d want = world * p.points[i].position;
    CHECK((scene.value().points[i] - want).cwiseAbs().maxCoeff() < 1e-5);
  }
}

TEST_CASE("alembic: the lens and the estimated flags travel with the file", "[alembic]") {
  const Project p = make_project();
  auto in = input_for(p, Filmback::estimated(36.0, 20.25, "guess"));
  auto lens = make_lens_model("brown_conrady", 1);
  REQUIRE(lens.ok());
  in.lens = std::shared_ptr<const LensModel>(std::move(lens.value()));
  in.lens_params = {-0.1, 0.02, 0.0, 0.0};
  const auto made = run_abc(in);
  REQUIRE(made.ok());
  CHECK_FALSE(made.value().report.target_verified);
  bool scale = false;
  for (const std::string& w : made.value().report.warnings) {
    scale = scale || w.find("scale") != std::string::npos;
  }
  CHECK(scale);
  const auto scene = read_alembic(made.value().files[0].bytes);
  REQUIRE(scene.ok());
  CHECK(scene.value().lens_model == "brown_conrady");
  REQUIRE(scene.value().lens_params.size() == 4);
  CHECK(scene.value().lens_params[0] == Approx(-0.1));
  CHECK(scene.value().lens_params[1] == Approx(0.02));
}

TEST_CASE("alembic: settings are checked and the frame range applies", "[alembic]") {
  const Project p = make_project();
  const auto made = run_abc(input_for(p), json{{"frames", {11, 12}}, {"fps", 25.0}});
  REQUIRE(made.ok());
  const auto scene = read_alembic(made.value().files[0].bytes);
  REQUIRE(scene.ok());
  REQUIRE(scene.value().frames.size() == 2);
  CHECK(scene.value().frames[0].seconds == Approx(11.0 / 25.0).margin(1e-12));
  CHECK_FALSE(run_abc(input_for(p), json{{"fps", -1.0}}).ok());
  CHECK_FALSE(run_abc(input_for(p), json{{"scale", 0.0}}).ok());
  CHECK_FALSE(run_abc(input_for(p), json{{"frames", {5, 1}}}).ok());
}

TEST_CASE("alembic: the reader refuses what is not an archive", "[alembic]") {
  CHECK_FALSE(read_alembic("").ok());
  CHECK_FALSE(read_alembic("this is not an alembic file at all").ok());
  const Project p = make_project();
  const auto made = run_abc(input_for(p));
  REQUIRE(made.ok());
  const std::string cut =
      made.value().files[0].bytes.substr(0, made.value().files[0].bytes.size() / 2);
  CHECK_FALSE(read_alembic(cut).ok());
}
