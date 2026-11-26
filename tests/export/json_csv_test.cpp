#include "librecam/export/basic.hpp"
#include "librecam/output_guard.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <Eigen/Geometry>
#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;
using nlohmann::json;
namespace fs = std::filesystem;

namespace {

Sophus::SE3d pose(double yaw, double pitch, double roll, const Vec3& position) {
  const Eigen::Quaterniond q = Eigen::AngleAxisd(yaw, Vec3::UnitY()) *
                               Eigen::AngleAxisd(pitch, Vec3::UnitX()) *
                               Eigen::AngleAxisd(roll, Vec3::UnitZ());
  // camera_from_world for a camera standing at `position` turned by q.
  return Sophus::SE3d(q, position).inverse();
}

Project make_project() {
  Project p;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  p.camera.fx = 1500.0;
  p.camera.fy = 1500.0;
  p.camera.cx = 960.0;
  p.camera.cy = 540.0;
  // Deliberately out of order and with a gap.
  p.poses.push_back(
      FramePose{.frame = 5, .camera_from_world = pose(0.30, -0.10, 0.02, Vec3(1.0, 0.5, -2.0))});
  p.poses.push_back(
      FramePose{.frame = 1, .camera_from_world = pose(-0.20, 0.15, -0.05, Vec3(0.0, 0.0, 0.0))});
  p.poses.push_back(
      FramePose{.frame = 2, .camera_from_world = pose(0.00, 0.00, 0.00, Vec3(0.1, 0.2, 0.3))});
  p.poses.push_back(
      FramePose{.frame = 9, .camera_from_world = pose(2.50, 0.60, -1.20, Vec3(-3.0, 1.0, 4.0))});
  p.points.push_back(PointEntry{.track_id = 10, .position = Vec3(1.0, 2.0, 3.0)});
  p.points.push_back(PointEntry{.track_id = 20, .position = Vec3(-1.0, 0.5, 8.0)});
  p.points.push_back(PointEntry{.track_id = 30, .position = Vec3(0.0, 0.0, 5.0)});
  return p;
}

ExportInput input_for(const Project& p) {
  ExportInput in;
  in.project = &p;
  in.filmback = Filmback::user(36.0, 24.0);
  return in;
}

ExporterRegistry registry() {
  ExporterRegistry reg;
  REQUIRE(register_basic_exporters(reg).ok());
  return reg;
}

std::string text_of(const std::string& id, const Project& p, const json& settings,
                    const std::string& file) {
  const ExporterRegistry reg = registry();
  const auto made = reg.find(id)->run(input_for(p), settings);
  REQUIRE(made.ok());
  for (const ExportFile& f : made.value().files) {
    if (f.name == file) {
      return f.bytes;
    }
  }
  FAIL("file not produced: " << file);
  return {};
}

std::vector<FramePose> sorted_poses(const Project& p) {
  std::vector<FramePose> out = p.poses;
  std::ranges::sort(out, {}, &FramePose::frame);
  return out;
}

void check_same(const std::vector<CameraSample>& got, const Project& p, double tol) {
  const std::vector<FramePose> want = sorted_poses(p);
  REQUIRE(got.size() == want.size());
  for (std::size_t i = 0; i < want.size(); ++i) {
    CHECK(got[i].frame == want[i].frame);
    const Sophus::SE3d a = got[i].camera_from_world;
    const Sophus::SE3d b = want[i].camera_from_world;
    CHECK((a.translation() - b.translation()).norm() < tol);
    CHECK((a.rotationMatrix() - b.rotationMatrix()).norm() < tol);
  }
}

}  // namespace

TEST_CASE("json_csv: the basic exporters are registered", "[json_csv]") {
  const ExporterRegistry reg = registry();
  CHECK(reg.ids() == std::vector<std::string>{"chan", "csv", "json"});
  ExporterRegistry again;
  REQUIRE(register_basic_exporters(again).ok());
  CHECK_FALSE(register_basic_exporters(again).ok());  // already there
}

TEST_CASE("json_csv: csv round trips in both conventions", "[json_csv]") {
  const Project p = make_project();
  for (const char* convention : {"native", "cg"}) {
    INFO(convention);
    const std::string text = text_of("csv", p, json{{"convention", convention}}, "camera.csv");
    CHECK(text.find(std::string("convention=") + convention) != std::string::npos);
    const auto back = read_camera_csv(text);
    REQUIRE(back.ok());
    check_same(back.value(), p, 1e-9);
  }
}

TEST_CASE("json_csv: csv rows are in frame order with a header", "[json_csv]") {
  const Project p = make_project();
  const std::string text = text_of("csv", p, json::object(), "camera.csv");
  std::istringstream in(text);
  std::string line;
  std::vector<std::string> rows;
  std::string header;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    (header.empty() ? header : rows.emplace_back()) = line;
  }
  CHECK(header == "frame,tx,ty,tz,qw,qx,qy,qz");
  REQUIRE(rows.size() == 4);
  CHECK(rows[0].starts_with("1,"));
  CHECK(rows[3].starts_with("9,"));
}

TEST_CASE("json_csv: the frame range limits the rows", "[json_csv]") {
  const Project p = make_project();
  const auto back = read_camera_csv(text_of("csv", p, json{{"frames", {2, 5}}}, "camera.csv"));
  REQUIRE(back.ok());
  REQUIRE(back.value().size() == 2);
  CHECK(back.value()[0].frame == 2);
  CHECK(back.value()[1].frame == 5);
}

TEST_CASE("json_csv: chan round trips for every rotation order", "[json_csv]") {
  const Project p = make_project();
  for (const char* order : {"XYZ", "XZY", "YXZ", "YZX", "ZXY", "ZYX"}) {
    INFO(order);
    const std::string text = text_of("chan", p, json{{"rotation_order", order}}, "camera.chan");
    const auto back = read_camera_chan(text, /*cg_convention=*/true, order);
    REQUIRE(back.ok());
    check_same(back.value(), p, 1e-7);
  }
}

TEST_CASE("json_csv: chan lines carry frame, position, degrees and vertical fov", "[json_csv]") {
  Project p = make_project();
  p.poses = {FramePose{.frame = 3, .camera_from_world = pose(0.0, 0.0, 0.0, Vec3(1.0, 2.0, 3.0))}};
  const std::string text = text_of("chan", p, json::object(), "camera.chan");
  std::istringstream in(text);
  int frame = 0;
  std::array<double, 7> v{};
  in >> frame >> v[0] >> v[1] >> v[2] >> v[3] >> v[4] >> v[5] >> v[6];
  CHECK(frame == 3);
  CHECK(v[0] == Approx(1.0));
  CHECK(v[1] == Approx(2.0));
  CHECK(v[2] == Approx(3.0));
  const double vfov = 2.0 * std::atan(1080.0 / (2.0 * 1500.0)) * 180.0 / std::numbers::pi;
  CHECK(v[6] == Approx(vfov));
  // Looking down +z natively is half a turn about x from the cg camera, so some angle is 180.
  CHECK((std::abs(std::abs(v[3]) - 180.0) < 1e-6 || std::abs(std::abs(v[4]) - 180.0) < 1e-6 ||
         std::abs(std::abs(v[5]) - 180.0) < 1e-6));

  const auto back = read_camera_chan(text, true, "ZXY");
  REQUIRE(back.ok());
  CHECK(back.value()[0].vfov_deg == Approx(vfov));
}

TEST_CASE("json_csv: euler conversion round trips and keeps the middle angle small", "[json_csv]") {
  for (const char* order : {"XYZ", "XZY", "YXZ", "YZX", "ZXY", "ZYX"}) {
    INFO(order);
    for (const double a : {-170.0, -45.0, 0.0, 33.0, 120.0}) {
      const Eigen::Vector3d deg(a, 0.6 * a, -0.4 * a);
      const auto rot = rotation_from_euler(deg, order);
      REQUIRE(rot.ok());
      const auto angles = euler_degrees(rot.value(), order);
      REQUIRE(angles.ok());
      CHECK(std::abs(angles.value()[1]) <= 90.0 + 1e-9);
      const auto again = rotation_from_euler(angles.value(), order);
      REQUIRE(again.ok());
      CHECK((again.value() - rot.value()).norm() < 1e-9);
    }
  }
  CHECK_FALSE(euler_degrees(Eigen::Matrix3d::Identity(), "XXY").ok());
  CHECK_FALSE(euler_degrees(Eigen::Matrix3d::Identity(), "zxy").ok());
  CHECK_FALSE(rotation_from_euler(Eigen::Vector3d::Zero(), "AB").ok());
}

TEST_CASE("json_csv: json round trips and carries conventions, camera, points and the report",
          "[json_csv]") {
  const Project p = make_project();
  const std::string text = text_of("json", p, json::object(), "scene.json");
  const json j = json::parse(text);
  CHECK(j["conventions"]["camera"] == "native");
  CHECK(j["camera"]["image_width"] == 1920);
  CHECK(j["camera"]["fx"] == 1500.0);
  CHECK(j["report"]["sensor"]["state"] == "user");
  CHECK(j["frames"].size() == 4);
  CHECK(j["points"].size() == 3);
  const auto back = read_camera_json(text);
  REQUIRE(back.ok());
  check_same(back.value(), p, 1e-9);

  const json cg = json::parse(text_of("json", p, json{{"convention", "cg"}}, "scene.json"));
  CHECK(cg["conventions"]["camera"] == "cg");
  const auto cg_back = read_camera_json(cg.dump());
  REQUIRE(cg_back.ok());
  check_same(cg_back.value(), p, 1e-9);  // the reader undoes the convention it finds in the file
}

TEST_CASE("json_csv: the tracker selection limits the points", "[json_csv]") {
  const Project p = make_project();
  ExportInput in = input_for(p);
  in.tracker_ids = {20};
  const ExporterRegistry reg = registry();
  const auto made = reg.find("json")->run(in, json::object());
  REQUIRE(made.ok());
  const json j = json::parse(made.value().files[0].bytes);
  REQUIRE(j["points"].size() == 1);
  CHECK(j["points"][0]["id"] == 20);
  in.tracker_ids = {99};  // not in the project
  CHECK_FALSE(reg.find("json")->run(in, json::object()).ok());
}

TEST_CASE("json_csv: bad settings and empty projects are errors", "[json_csv]") {
  const Project p = make_project();
  const ExporterRegistry reg = registry();
  CHECK_FALSE(reg.find("csv")->run(input_for(p), json{{"convention", "weird"}}).ok());
  CHECK_FALSE(reg.find("chan")->run(input_for(p), json{{"rotation_order", "ABC"}}).ok());
  CHECK_FALSE(reg.find("csv")->run(input_for(p), json{{"frames", {5, 2}}}).ok());
  CHECK_FALSE(reg.find("csv")->run(input_for(p), json{{"frames", "all"}}).ok());
  CHECK_FALSE(reg.find("csv")->run(input_for(p), json{{"frames", {100, 200}}}).ok());  // none left
  Project none = p;
  none.poses.clear();
  const auto empty = reg.find("csv")->run(input_for(none), json::object());
  REQUIRE_FALSE(empty.ok());
  CHECK(empty.error().message.find("solved") != std::string::npos);
}

TEST_CASE("json_csv: readers reject malformed text with the line", "[json_csv]") {
  const auto bad_csv =
      read_camera_csv("frame,tx,ty,tz,qw,qx,qy,qz\n1,0,0,0,1,0,0,0\n2,x,0,0,1,0,0,0\n");
  REQUIRE_FALSE(bad_csv.ok());
  CHECK(bad_csv.error().message.find("Line 3") != std::string::npos);
  CHECK_FALSE(read_camera_csv("frame,tx\n1,2\n").ok());  // wrong header
  CHECK_FALSE(read_camera_csv("").ok());
  CHECK_FALSE(read_camera_csv("frame,tx,ty,tz,qw,qx,qy,qz\n1,0,0,0,0,0,0,0\n").ok());  // zero quat
  CHECK_FALSE(read_camera_chan("1 2 3\n", true, "ZXY").ok());
  CHECK_FALSE(read_camera_chan("1 0 0 0 0 0 0 40\n", true, "QQQ").ok());
  CHECK_FALSE(read_camera_json("{not json").ok());
  CHECK_FALSE(read_camera_json("{\"frames\": 3}").ok());

  // Comments and blank lines are fine.
  const auto fine = read_camera_chan("# comment\n\n1 0 0 0 0 0 0 40\n", true, "ZXY");
  CHECK(fine.ok());
}

TEST_CASE("json_csv: files are written beside a report through run_export", "[json_csv]") {
  const fs::path dir = fs::temp_directory_path() / "librecam_json_csv_run";
  std::error_code ec;
  fs::remove_all(dir, ec);
  const ExporterRegistry reg = registry();
  const Project p = make_project();
  const auto out = run_export(reg, "chan", input_for(p), json::object(), dir);
  REQUIRE(out.ok());
  CHECK(fs::exists(dir / "camera.chan"));
  CHECK(fs::exists(dir / kDataFolder / kReportFileName));
  CHECK(out.value().report.files == std::vector<std::string>{"camera.chan"});
  fs::remove_all(dir, ec);
}

TEST_CASE("export: Euler angles stay continuous from frame to frame", "[export][euler]") {
  using librecam::unwrap_euler_toward;
  const Eigen::Vector3d one(1.0, 2.0, 3.0);
  // 1 degree then a reading of 361 is the same rotation, and the camera did not swing a turn.
  const Eigen::Vector3d next = unwrap_euler_toward(one, Eigen::Vector3d(361.0, 2.0, -357.0));
  CHECK(next[0] == Catch::Approx(1.0));
  CHECK(next[1] == Catch::Approx(2.0));
  CHECK(next[2] == Catch::Approx(3.0));
  // A real move is left alone, also across the half-turn line the other way.
  const Eigen::Vector3d moved = unwrap_euler_toward(Eigen::Vector3d(179.0, 0.0, 0.0), Eigen::Vector3d(-179.0, 0.0, 0.0));
  CHECK(moved[0] == Catch::Approx(181.0));
  CHECK(unwrap_euler_toward(one, Eigen::Vector3d(10.0, 20.0, 30.0)).isApprox(Eigen::Vector3d(10.0, 20.0, 30.0)));
}
