#include "librecam/export/dcc.hpp"

#include "librecam/export/basic.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <Eigen/Geometry>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdlib>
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
  p.poses.push_back(
      FramePose{.frame = 10, .camera_from_world = pose(0.20, -0.10, 0.03, Vec3(1, 0.5, -2))});
  p.poses.push_back(
      FramePose{.frame = 11, .camera_from_world = pose(0.25, -0.12, 0.04, Vec3(1.2, 0.5, -2))});
  p.poses.push_back(
      FramePose{.frame = 12, .camera_from_world = pose(0.30, -0.15, 0.05, Vec3(1.4, 0.6, -2))});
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

/// Where the package's camera puts a point of the solve, in LibreCam's pixels (pixel i centred on i; the package
/// measures from the image's edge, half a pixel more).
Eigen::Vector2d reproject(const DccCamera& cam, std::size_t frame_index, const Vec3& native_point) {
  const DccFrame& f = cam.frames[frame_index];
  const std::string order = dcc_rotation_order(cam.app);
  const Eigen::Matrix3d r = rotation_from_euler(f.rotation_deg, order).value();
  const Eigen::Vector3d world = dcc_world_from_native(cam.app) * native_point;
  const Eigen::Vector3d c = r.transpose() * (world - f.position);  // camera looks down -z, +y up
  const double fx = cam.focal_mm / cam.sensor_width_mm * cam.width;
  const double fy = cam.focal_mm / cam.sensor_height_mm * cam.height;
  return {cam.width / 2.0 + cam.principal_offset_x_px + fx * c.x() / -c.z() - 0.5,
          cam.height / 2.0 + cam.principal_offset_y_px - fy * c.y() / -c.z() - 0.5};
}

std::string run_text(const char* id, const Project& p, const json& settings = json::object()) {
  ExporterRegistry reg;
  REQUIRE(register_dcc_exporters(reg).ok());
  const auto made = reg.find(id)->run(input_for(p), settings);
  REQUIRE(made.ok());
  return made.value().files.at(0).bytes;
}

}  // namespace

TEST_CASE("dcc: the three exporters are registered", "[dcc]") {
  ExporterRegistry reg;
  REQUIRE(register_dcc_exporters(reg).ok());
  CHECK(reg.ids() == std::vector<std::string>{"blender", "houdini", "maya"});
  CHECK_FALSE(register_dcc_exporters(reg).ok());
  CHECK(std::string(to_string(DccApp::kMaya)) == "maya");
}

TEST_CASE("dcc: a point seen through the exported camera lands where the solve says", "[dcc]") {
  const Project p = make_project();
  for (const DccApp app : {DccApp::kBlender, DccApp::kMaya, DccApp::kHoudini}) {
    INFO(to_string(app));
    const auto cam = bake_dcc_camera(input_for(p), app, json::object());
    REQUIRE(cam.ok());
    REQUIRE(cam.value().frames.size() == 3);
    const Intrinsics k{.fx = p.camera.fx, .fy = p.camera.fy, .cx = p.camera.cx, .cy = p.camera.cy};
    for (std::size_t i = 0; i < 3; ++i) {
      const Pose pose_i{p.poses[i].camera_from_world};
      for (const PointEntry& pt : p.points) {
        const Eigen::Vector2d want = project(pose_i, k, pt.position).value_or(Vec2(-1e9, -1e9));
        const Eigen::Vector2d got = reproject(cam.value(), i, pt.position);
        CHECK(got.x() == Approx(want.x()).margin(1e-6));
        CHECK(got.y() == Approx(want.y()).margin(1e-6));
      }
    }
  }
}

TEST_CASE("dcc: an off-centre principal point is carried for Blender and flagged for the others",
          "[dcc]") {
  const Project p = make_project(kW / 2.0 + 40.0, kH / 2.0 - 25.0);
  const auto blender = bake_dcc_camera(input_for(p), DccApp::kBlender, json::object());
  REQUIRE(blender.ok());
  // The packages measure from the image's edge; LibreCam's pixel i is centred on i: half a pixel more.
  CHECK(blender.value().principal_offset_x_px == Approx(40.5));
  CHECK(blender.value().principal_offset_y_px == Approx(-24.5));
  const Intrinsics k{.fx = p.camera.fx, .fy = p.camera.fy, .cx = p.camera.cx, .cy = p.camera.cy};
  const Eigen::Vector2d want = project(Pose{p.poses[0].camera_from_world}, k, p.points[0].position)
                                   .value_or(Vec2(-1e9, -1e9));
  const Eigen::Vector2d got = reproject(blender.value(), 0, p.points[0].position);
  CHECK(got.x() == Approx(want.x()).margin(1e-6));
  CHECK(got.y() == Approx(want.y()).margin(1e-6));

  const std::string blender_text = run_text("blender", p);
  CHECK(blender_text.find("shift_x") != std::string::npos);
  // The script's shift is what Blender's convention needs: positive moves the frame right, so the
  // axis meets the image left of centre, i.e. shift_x = (width/2 - cx) / width.
  CHECK(blender_text.find(std::to_string(-40.5 / kW).substr(0, 7)) != std::string::npos);

  ExporterRegistry reg;
  REQUIRE(register_dcc_exporters(reg).ok());
  for (const char* id : {"maya", "houdini"}) {
    const auto made = reg.find(id)->run(input_for(p), json::object());
    REQUIRE(made.ok());
    bool warned = false;
    for (const std::string& w : made.value().report.warnings) {
      warned = warned || w.find("principal point") != std::string::npos;
    }
    CHECK(warned);
  }
}

TEST_CASE("dcc: the focal length follows the sensor width", "[dcc]") {
  const Project p = make_project();
  const auto cam = bake_dcc_camera(input_for(p), DccApp::kBlender, json::object());
  REQUIRE(cam.ok());
  CHECK(cam.value().focal_mm == Approx(1500.0 * 36.0 / 1920.0));  // 28.125
  CHECK(cam.value().sensor_width_mm == Approx(36.0));
  CHECK(cam.value().sensor_height_mm == Approx(36.0 * 1080.0 / 1920.0));  // square pixels
  const std::string text = run_text("blender", p);
  CHECK(text.find("28.125") != std::string::npos);
}

TEST_CASE("dcc: a non-square pixel keeps both focal lengths exact", "[dcc]") {
  Project p = make_project();
  p.camera.fy = 1560.0;
  const auto cam = bake_dcc_camera(input_for(p), DccApp::kMaya, json::object());
  REQUIRE(cam.ok());
  const Intrinsics k{.fx = p.camera.fx, .fy = p.camera.fy, .cx = p.camera.cx, .cy = p.camera.cy};
  const Eigen::Vector2d want = project(Pose{p.poses[1].camera_from_world}, k, p.points[1].position)
                                   .value_or(Vec2(-1e9, -1e9));
  const Eigen::Vector2d got = reproject(cam.value(), 1, p.points[1].position);
  CHECK(got.x() == Approx(want.x()).margin(1e-6));
  CHECK(got.y() == Approx(want.y()).margin(1e-6));
}

TEST_CASE("dcc: Euler angles are unwrapped between frames", "[dcc]") {
  Project p = make_project();
  p.poses.clear();
  // Yaw sweeps through 180 degrees; a naive decomposition would jump by 360 between frames.
  for (int i = 0; i < 9; ++i) {
    p.poses.push_back(
        FramePose{.frame = i, .camera_from_world = pose(0.5 + i * 0.4, 0.0, 0.0, Vec3(0, 0, 0))});
  }
  for (const DccApp app : {DccApp::kBlender, DccApp::kMaya, DccApp::kHoudini}) {
    const auto cam = bake_dcc_camera(input_for(p), app, json::object());
    REQUIRE(cam.ok());
    for (std::size_t i = 1; i < cam.value().frames.size(); ++i) {
      const Eigen::Vector3d step =
          cam.value().frames[i].rotation_deg - cam.value().frames[i - 1].rotation_deg;
      CHECK(step.cwiseAbs().maxCoeff() < 180.0);
    }
  }
}

TEST_CASE("dcc: settings select frames and scale the scene", "[dcc]") {
  const Project p = make_project();
  const auto cam =
      bake_dcc_camera(input_for(p), DccApp::kHoudini, json{{"frames", {11, 12}}, {"scale", 2.0}});
  REQUIRE(cam.ok());
  REQUIRE(cam.value().frames.size() == 2);
  CHECK(cam.value().frames[0].frame == 11);
  const auto unscaled = bake_dcc_camera(input_for(p), DccApp::kHoudini, json{{"frames", {11, 12}}});
  CHECK(cam.value().frames[0].position.norm() ==
        Approx(2.0 * unscaled.value().frames[0].position.norm()));

  CHECK_FALSE(bake_dcc_camera(input_for(p), DccApp::kMaya, json{{"scale", 0.0}}).ok());
  CHECK_FALSE(bake_dcc_camera(input_for(p), DccApp::kMaya, json{{"frames", {5, 1}}}).ok());
  CHECK_FALSE(bake_dcc_camera(input_for(p), DccApp::kMaya, json{{"frames", {100, 200}}}).ok());
  Project none = p;
  none.poses.clear();
  CHECK_FALSE(bake_dcc_camera(input_for(none), DccApp::kMaya, json::object()).ok());
  ExportInput no_sensor = input_for(p, Filmback::user(36.0, 20.25));
  no_sensor.filmback = Filmback{};  // 0 x 0 mm
  CHECK_FALSE(bake_dcc_camera(no_sensor, DccApp::kMaya, json::object()).ok());
}

TEST_CASE("dcc: the tracker selection picks the points", "[dcc]") {
  const Project p = make_project();
  ExportInput in = input_for(p);
  in.tracker_ids = {8};
  const auto cam = bake_dcc_camera(in, DccApp::kBlender, json::object());
  REQUIRE(cam.ok());
  REQUIRE(cam.value().points.size() == 1);
  CHECK(cam.value().points[0].first == 8);
  in.tracker_ids = {99};
  CHECK_FALSE(bake_dcc_camera(in, DccApp::kBlender, json::object()).ok());
}

TEST_CASE("dcc: the scripts say they are unverified and carry the sensor state", "[dcc]") {
  const Project p = make_project();
  ExporterRegistry reg;
  REQUIRE(register_dcc_exporters(reg).ok());
  for (const char* id : {"blender", "maya", "houdini"}) {
    INFO(id);
    const auto made =
        reg.find(id)->run(input_for(p, Filmback::estimated(36.0, 20.25, "guess")), json::object());
    REQUIRE(made.ok());
    CHECK_FALSE(made.value().report.target_verified);
    CHECK_FALSE(made.value().report.target.empty());
    const std::string& text = made.value().files.at(0).bytes;
    CHECK(text.find("not been run") != std::string::npos);
    CHECK(text.find("estimated") != std::string::npos);  // the embedded report names the guess
  }
}

TEST_CASE("dcc: file names and a lens model note", "[dcc]") {
  Project p = make_project();
  ExporterRegistry reg;
  REQUIRE(register_dcc_exporters(reg).ok());
  CHECK(reg.find("blender")->run(input_for(p), json::object()).value().files[0].name ==
        "import_camera_blender.py");
  CHECK(reg.find("maya")->run(input_for(p), json::object()).value().files[0].name ==
        "import_camera_maya.mel");
  CHECK(reg.find("houdini")->run(input_for(p), json::object()).value().files[0].name ==
        "import_camera_houdini.py");

  ExportInput in = input_for(p);
  auto lens = make_lens_model("brown_conrady");
  REQUIRE(lens.ok());
  in.lens = std::shared_ptr<const LensModel>(std::move(lens.value()));
  in.lens_params = {-0.1, 0.0, 0.0, 0.0};
  const std::string text = reg.find("blender")->run(in, json::object()).value().files[0].bytes;
  CHECK(text.find("brown_conrady") != std::string::npos);
  CHECK(text.find("STMap") != std::string::npos);  // pointed at the lens exporter
}

namespace {

/// Brackets and quotes balance outside comments and strings; the only check that does not need
/// an interpreter (a real compile is left to the gate, which runs where Python is installed).
bool balanced(const std::string& text, const std::string& line_comment) {
  std::vector<char> stack;
  bool in_string = false;
  for (std::size_t i = 0; i < text.size(); ++i) {
    const char c = text[i];
    if (in_string) {
      in_string = c != '"' || text[i - 1] == '\\';
      continue;
    }
    if (text.compare(i, line_comment.size(), line_comment) == 0) {
      i = text.find('\n', i);
      if (i == std::string::npos) {
        break;
      }
    } else if (c == '"') {
      in_string = true;
    } else if (c == '(' || c == '[' || c == '{') {
      stack.push_back(c);
    } else if (c == ')' || c == ']' || c == '}') {
      const char open = c == ')' ? '(' : (c == ']' ? '[' : '{');
      if (stack.empty() || stack.back() != open) {
        return false;
      }
      stack.pop_back();
    }
  }
  return stack.empty() && !in_string;
}

}  // namespace

TEST_CASE("dcc: the Python scripts are well formed", "[dcc]") {
  const Project p = make_project();
  for (const char* id : {"blender", "houdini"}) {
    INFO(id);
    const std::string text = run_text(id, p);
    CHECK(balanced(text, "#"));
    CHECK(text.find('\t') == std::string::npos);
    CHECK(text.find("import ") != std::string::npos);
    // Data rows are single lines of the shape the loops unpack.
    std::istringstream lines(text);
    int rows = 0;
    for (std::string line; std::getline(lines, line);) {
      if (line.starts_with("    (")) {
        CHECK(line.back() == ',');
        ++rows;
      }
    }
    CHECK(rows == 3 + 2);  // frames + points
  }
}

TEST_CASE("dcc: the MEL script is structurally sound", "[dcc]") {
  const std::string text = run_text("maya", make_project());
  int braces = 0;
  int parens = 0;
  bool in_string = false;
  bool in_comment = false;
  for (std::size_t i = 0; i < text.size(); ++i) {
    const char c = text[i];
    if (in_comment) {
      in_comment = c != '\n';
      continue;
    }
    if (in_string) {
      in_string = c != '"' || text[i - 1] == '\\';
      continue;
    }
    if (c == '/' && i + 1 < text.size() && text[i + 1] == '/') {
      in_comment = true;
    } else if (c == '"') {
      in_string = true;
    } else if (c == '{') {
      ++braces;
    } else if (c == '}') {
      --braces;
    } else if (c == '(') {
      ++parens;
    } else if (c == ')') {
      --parens;
    }
    REQUIRE(braces >= 0);
    REQUIRE(parens >= 0);
  }
  CHECK(braces == 0);
  CHECK(parens == 0);
  CHECK_FALSE(in_string);
  CHECK(text.find("setKeyframe") != std::string::npos);
  CHECK(text.find("spaceLocator") != std::string::npos);
  // Every statement line ends with a semicolon or opens/closes a block.
  std::istringstream lines(text);
  for (std::string line; std::getline(lines, line);) {
    const auto last = line.find_last_not_of(" \t\r");
    if (last == std::string::npos || line.starts_with("//")) {
      continue;
    }
    const char end = line[last];
    CHECK((end == ';' || end == '{' || end == '}'));
  }
}

TEST_CASE("dcc: a zoom keys the focal length in every package; a fixed lens does not", "[dcc]") {
  const Project p = make_project();
  ExportInput in = input_for(p);
  in.zoom.frames = {10, 12};
  in.zoom.focal = {1500.0, 1800.0};
  const auto baked = bake_dcc_camera(in, DccApp::kMaya, json::object());
  REQUIRE(baked.ok());
  REQUIRE(baked.value().frames.size() == 3);
  CHECK(dcc_focal_animated(baked.value()));
  CHECK(baked.value().frames[1].focal_mm == Approx(1650.0 * 36.0 / kW));
  ExporterRegistry reg;
  REQUIRE(register_dcc_exporters(reg).ok());
  const auto maya = reg.find("maya")->run(in, json::object());
  REQUIRE(maya.ok());
  CHECK(maya.value().files.at(0).bytes.find("-attribute \"focalLength\"") != std::string::npos);
  const auto blender = reg.find("blender")->run(in, json::object());
  REQUIRE(blender.ok());
  CHECK(blender.value().files.at(0).bytes.find("keyframe_insert(\"lens\"") != std::string::npos);
  const auto houdini = reg.find("houdini")->run(in, json::object());
  REQUIRE(houdini.ok());
  CHECK(houdini.value().files.at(0).bytes.find("cam.parm(\"focal\").setKeyframe") != std::string::npos);

  CHECK_FALSE(dcc_focal_animated(bake_dcc_camera(input_for(p), DccApp::kMaya, json::object()).value()));
  CHECK(run_text("maya", p).find("focalLength\" -value") == std::string::npos);
}

TEST_CASE("dcc: camera keys are linear by default and the package's spline on request", "[dcc]") {
  const Project p = make_project();
  CHECK(run_text("maya", p).find("-inTangentType linear -outTangentType linear") != std::string::npos);
  CHECK(run_text("blender", p).find("keyframe_new_interpolation_type = 'LINEAR'") != std::string::npos);
  CHECK(run_text("houdini", p).find("key.setExpression(\"linear()\"") != std::string::npos);

  const json spline = {{"keys", "spline"}};
  CHECK(run_text("maya", p, spline).find("TangentType") == std::string::npos);
  CHECK(run_text("blender", p, spline).find("'LINEAR'") == std::string::npos);
  CHECK(run_text("houdini", p, spline).find("linear()") == std::string::npos);

  ExporterRegistry reg;
  REQUIRE(register_dcc_exporters(reg).ok());
  CHECK_FALSE(reg.find("maya")->run(input_for(p), json{{"keys", "bezier"}}).ok());
  CHECK_FALSE(reg.find("maya")->run(input_for(p), json{{"keys", 1}}).ok());
}

TEST_CASE("dcc: a moving object is keyed so its points land where the solve puts them", "[dcc]") {
  const Project p = make_project();
  ExportInput in = input_for(p);
  ExportMovingObject m;
  m.name = "door";
  for (int f = 10; f <= 12; ++f) {
    const Eigen::Matrix3d r =
        (Eigen::AngleAxisd(0.3 * (f - 10), Vec3::UnitY()) * Eigen::AngleAxisd(0.1, Vec3::UnitX())).toRotationMatrix();
    Eigen::Matrix4d w = Eigen::Matrix4d::Identity();
    w.topLeftCorner<3, 3>() = r;
    w.topRightCorner<3, 1>() = Vec3(0.5 * (f - 10), 0.2, 7.0);
    m.world_from_object[f] = w;
  }
  m.world_from_object[40] = Eigen::Matrix4d::Identity();  // outside the frames exported: left out
  m.points.emplace_back(3, Vec3(0.4, -0.3, 0.1));
  in.moving_objects.push_back(m);
  for (const DccApp app : {DccApp::kMaya, DccApp::kBlender, DccApp::kHoudini}) {
    INFO(to_string(app));
    const auto cam = bake_dcc_camera(in, app, json{{"scale", 2.0}});
    REQUIRE(cam.ok());
    REQUIRE(cam.value().objects.size() == 1);
    const DccMovingObject& obj = cam.value().objects[0];
    REQUIRE(obj.frames.size() == 3);
    for (const DccFrame& f : obj.frames) {
      const Eigen::Matrix3d r = rotation_from_euler(f.rotation_deg, dcc_rotation_order(app)).value();
      const Vec3 in_package = r * obj.points[0].second + f.position;
      const Eigen::Matrix4d& w = m.world_from_object.at(f.frame);
      const Vec3 native = w.topLeftCorner<3, 3>() * Vec3(0.4, -0.3, 0.1) + w.topRightCorner<3, 1>();
      CHECK((in_package - 2.0 * (dcc_world_from_native(app) * native)).norm() < 1e-9);
    }
  }
  // The scripts carry it.
  ExporterRegistry reg;
  REQUIRE(register_dcc_exporters(reg).ok());
  for (const char* id : {"blender", "maya", "houdini"}) {
    INFO(id);
    const auto made = reg.find(id)->run(in, json::object());
    REQUIRE(made.ok());
    const std::string& text = made.value().files.at(0).bytes;
    CHECK(text.find("door") != std::string::npos);
    CHECK(text.find("_track_") != std::string::npos);
  }
  CHECK(reg.find("maya")->run(in, json::object()).value().files.at(0).bytes.find("parent -relative") !=
        std::string::npos);
}
