// Independent readers: each exported file is read the way its package documents it (not with the exporter's own
// convention helpers), the camera is rebuilt from the file's numbers alone, every solved point is projected through
// it, and the result must land where LibreCam's solved camera puts the point. A test that decodes with the
// exporter's own functions passes even when both are wrong; these readers do not share code with the exporters.
//
// Package conventions used here, from each package's documentation:
//   Nuke     Camera rotate knob is (x, y, z) degrees; rot_order names the axes in the order they are applied (ZXY:
//            Z first, then X, then Y, so R = Ry * Rx * Rz); local to world = translate * rotate. The camera looks down
//            -Z with +Y up. Horizontal film back haperture, the image's aspect for the vertical; win_translate in
//            units of half the image width and height, the window moving against the picture.
//   Blender  Object rotation_euler in 'XYZ' mode applies X first (R = Rz * Ry * Rx); the camera looks down -Z with +Y
//            up; sensor_fit HORIZONTAL; shift_x / shift_y in units of the image's larger side, moving the frame.
// Pixels are measured from the top-left corner of the image (the packages' edges); LibreCam's pixel i is centred on i.

#include <Eigen/Geometry>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <map>
#include <numbers>
#include <optional>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

#include "librecam/export/dcc.hpp"
#include "librecam/export/nuke.hpp"

using namespace librecam;  // NOLINT(google-build-using-namespace)
using nlohmann::json;

namespace {

constexpr int kW = 2048;
constexpr int kH = 1080;
constexpr double kTolerancePx = 0.01;

Eigen::Matrix3d about(char axis, double degrees) {
  const double r = degrees * std::numbers::pi / 180.0;
  const Eigen::Vector3d a = axis == 'X' ? Eigen::Vector3d::UnitX() : axis == 'Y' ? Eigen::Vector3d::UnitY() : Eigen::Vector3d::UnitZ();
  return Eigen::AngleAxisd(r, a).toRotationMatrix();
}

/// A shot like the astro test plate: a 24 mm lens on a 30.72 mm back, the lens centre off the middle, the camera
/// panned, tilted and rolled by amounts that make any mix-up of axes obvious.
Project make_shot() {
  Project p;
  p.camera.image_width = kW;
  p.camera.image_height = kH;
  p.camera.fx = 1600.0;
  p.camera.fy = 1600.0;
  p.camera.cx = 1101.57;
  p.camera.cy = 530.31;
  std::vector<Sophus::SE3d> world_from_camera;
  for (int i = 0; i < 6; ++i) {
    // LibreCam cameras: x right, y down, z forward.
    const Eigen::Matrix3d r = about('Y', 25.0 + 4.0 * i) * about('X', -15.0 + 2.0 * i) * about('Z', 6.0 - 1.5 * i);
    const Sophus::SE3d wc(Eigen::Quaterniond(r).normalized(), Vec3(0.3 * i, -1.6, -0.2 * i));
    world_from_camera.push_back(wc);
    p.poses.push_back(FramePose{.frame = 1001 + i, .camera_from_world = wc.inverse()});
  }
  // Points spread over the first frame's picture at several depths, in the world.
  int id = 1;
  for (int gy = 0; gy < 5; ++gy) {
    for (int gx = 0; gx < 8; ++gx) {
      const double depth = 4.0 + gx + 0.5 * gy;
      const double u = 100.0 + gx * 250.0;
      const double v = 80.0 + gy * 220.0;
      const Vec3 c((u - p.camera.cx) / p.camera.fx * depth, (v - p.camera.cy) / p.camera.fy * depth, depth);
      p.points.push_back(PointEntry{.track_id = id++, .position = world_from_camera[0] * c});
    }
  }
  return p;
}

ExportInput input_for(const Project& p) {
  ExportInput in;
  in.project = &p;
  in.filmback = Filmback::user(30.72, 16.2);
  return in;
}

/// Where LibreCam's solved camera puts a world point, in pixels from the image's top-left corner.
std::optional<Eigen::Vector2d> truth(const Project& p, int frame, int track_id) {
  const FramePose* pose = nullptr;
  for (const FramePose& fp : p.poses) {
    if (fp.frame == frame) {
      pose = &fp;
    }
  }
  const PointEntry* point = nullptr;
  for (const PointEntry& e : p.points) {
    if (e.track_id == track_id) {
      point = &e;
    }
  }
  if (pose == nullptr || point == nullptr) {
    return std::nullopt;
  }
  const Vec3 c = pose->camera_from_world * point->position;
  if (!(c.z() > 1e-6)) {
    return std::nullopt;
  }
  return Eigen::Vector2d(p.camera.fx * c.x() / c.z() + p.camera.cx + 0.5, p.camera.fy * c.y() / c.z() + p.camera.cy + 0.5);
}

double number_after(const std::string& text, const std::string& key) {
  const std::size_t at = text.find(key);
  REQUIRE(at != std::string::npos);
  return std::stod(text.substr(at + key.size()));
}

// ---------------------------------------------------------------- Nuke ----------------------------------------------

/// "{curve x1001 a b c x1005 d}" -> frame -> value.
std::map<int, double> nuke_curve(const std::string& body) {
  std::map<int, double> out;
  std::istringstream in(body);
  std::string word;
  int frame = 0;
  while (in >> word) {
    if (word == "{curve" || word == "curve" || word == "L") {  // L: the keys after it are linear
      continue;
    }
    if (!word.empty() && word.back() == '}') {
      word.pop_back();
    }
    if (word.empty()) {
      continue;
    }
    if (word[0] == 'x') {
      frame = std::stoi(word.substr(1));
      continue;
    }
    out[frame++] = std::stod(word);
  }
  return out;
}

/// A three-curve knob: " translate {{curve ...} {curve ...} {curve ...}}".
std::array<std::map<int, double>, 3> nuke_triple(const std::string& node, const std::string& knob) {
  const std::size_t at = node.find("\n " + knob + " {{curve");
  REQUIRE(at != std::string::npos);
  std::array<std::map<int, double>, 3> out;
  std::size_t pos = at;
  for (auto& axis : out) {
    pos = node.find("{curve", pos);
    const std::size_t end = node.find('}', pos);
    axis = nuke_curve(node.substr(pos, end - pos + 1));
    pos = end;
  }
  return out;
}

struct NukeScene {
  int width = 0;
  int height = 0;
  std::string rot_order;
  std::array<std::map<int, double>, 3> translate;
  std::array<std::map<int, double>, 3> rotate;
  double focal = 0.0;
  double haperture = 0.0;
  double win_x = 0.0;
  double win_y = 0.0;
  std::map<int, Eigen::Vector3d> points;  ///< track id -> position, from the locator TransformGeos
};

NukeScene read_nuke(const std::string& text, const std::string& camera_class) {
  NukeScene s;
  const std::size_t root = text.find("Root {");
  REQUIRE(root != std::string::npos);
  const std::size_t fmt = text.find(" format \"", root);
  REQUIRE(fmt != std::string::npos);
  std::istringstream f(text.substr(fmt + 9));
  f >> s.width >> s.height;
  const std::size_t cam = text.find(camera_class + " {");
  REQUIRE(cam != std::string::npos);
  const std::string node = text.substr(cam, text.find("\n}\n", cam) - cam + 3);
  REQUIRE(node.find("name LibreCam_camera") != std::string::npos);
  {
    const std::size_t at = node.find(" rot_order ");
    REQUIRE(at != std::string::npos);
    s.rot_order = node.substr(at + 11, 3);
  }
  s.translate = nuke_triple(node, "translate");
  s.rotate = nuke_triple(node, "rotate");
  s.focal = number_after(node, "\n focal ");
  s.haperture = number_after(node, "\n haperture ");
  {
    const std::size_t at = node.find(" win_translate {");
    REQUIRE(at != std::string::npos);
    std::istringstream w(node.substr(at + 16));
    w >> s.win_x >> s.win_y;
  }
  const std::regex locator(R"(TransformGeo \{\n  translate \{([-0-9.e+]+) ([-0-9.e+]+) ([-0-9.e+]+)\}\n  name track_(\d+))");
  for (auto it = std::sregex_iterator(text.begin(), text.end(), locator); it != std::sregex_iterator(); ++it) {
    s.points[std::stoi((*it)[4])] = Eigen::Vector3d(std::stod((*it)[1]), std::stod((*it)[2]), std::stod((*it)[3]));
  }
  return s;
}

/// Nuke's camera, as documented, at `frame`: where it puts a world point, in pixels from the top-left corner.
Eigen::Vector2d nuke_project(const NukeScene& s, int frame, const Eigen::Vector3d& world) {
  const Eigen::Vector3d rotate(s.rotate[0].at(frame), s.rotate[1].at(frame), s.rotate[2].at(frame));
  const Eigen::Vector3d translate(s.translate[0].at(frame), s.translate[1].at(frame), s.translate[2].at(frame));
  // The axes in the order they are applied: the first letter turns first, so it is the rightmost factor.
  Eigen::Matrix3d r = Eigen::Matrix3d::Identity();
  for (const char axis : s.rot_order) {
    r = about(axis, rotate[axis - 'X']) * r;
  }
  const Eigen::Vector3d c = r.transpose() * (world - translate);  // camera space: looking down -Z, +Y up
  const double depth = -c.z();
  REQUIRE(depth > 0.0);
  // Normalised screen: -1..1 across the width; the height by the image's aspect.
  const double half_film = s.haperture / 2.0;
  const double u = s.focal * c.x() / depth / half_film - s.win_x;
  const double v = s.focal * c.y() / depth / half_film * (static_cast<double>(s.width) / s.height) - s.win_y;
  return {s.width / 2.0 * (1.0 + u), s.height / 2.0 * (1.0 - v)};
}

void check_nuke(const Project& p, const std::string& text, const std::string& camera_class) {
  const NukeScene s = read_nuke(text, camera_class);
  REQUIRE(s.width == kW);
  REQUIRE(s.height == kH);
  REQUIRE(s.points.size() == p.points.size());
  double worst = 0.0;
  int checked = 0;
  for (const FramePose& fp : p.poses) {
    for (const auto& [id, at] : s.points) {
      const auto want = truth(p, fp.frame, id);
      if (!want) {
        continue;
      }
      const Eigen::Vector2d got = nuke_project(s, fp.frame, at);
      worst = std::max(worst, (got - *want).norm());
      ++checked;
    }
  }
  INFO("worst error " << worst << " px over " << checked << " projections");
  CHECK(checked > 100);
  CHECK(worst < kTolerancePx);
}

// --------------------------------------------------------------- Blender --------------------------------------------

struct BlenderScene {
  int width = 0;
  int height = 0;
  double sensor_width = 0.0;
  double lens = 0.0;
  double shift_x = 0.0;
  double shift_y = 0.0;
  std::map<int, std::pair<Eigen::Vector3d, Eigen::Vector3d>> frames;  ///< frame -> (location, rotation degrees)
  std::map<int, Eigen::Vector3d> points;
};

BlenderScene read_blender(const std::string& text) {
  BlenderScene s;
  REQUIRE(text.find("cam_data.sensor_fit = 'HORIZONTAL'") != std::string::npos);
  REQUIRE(text.find("cam.rotation_mode = 'XYZ'") != std::string::npos);
  s.width = static_cast<int>(number_after(text, "WIDTH = "));
  s.height = static_cast<int>(number_after(text, "HEIGHT = "));
  s.sensor_width = number_after(text, "cam_data.sensor_width = ");
  s.lens = number_after(text, "cam_data.lens = ");
  s.shift_x = number_after(text, "cam_data.shift_x = ");
  s.shift_y = number_after(text, "cam_data.shift_y = ");
  const std::string num = R"(([-0-9.e+]+))";
  const std::regex frame(R"(\n    \()" + num + R"(, \()" + num + ", " + num + ", " + num + R"(\), \()" + num + ", " +
                         num + ", " + num + R"(\)\),)");
  for (auto it = std::sregex_iterator(text.begin(), text.end(), frame); it != std::sregex_iterator(); ++it) {
    const auto& m = *it;
    s.frames[std::stoi(m[1])] = {Eigen::Vector3d(std::stod(m[2]), std::stod(m[3]), std::stod(m[4])),
                                 Eigen::Vector3d(std::stod(m[5]), std::stod(m[6]), std::stod(m[7]))};
  }
  const std::regex point(R"(\n    \()" + num + R"(, \()" + num + ", " + num + ", " + num + R"(\)\),)");
  for (auto it = std::sregex_iterator(text.begin(), text.end(), point); it != std::sregex_iterator(); ++it) {
    const auto& m = *it;
    s.points[std::stoi(m[1])] = Eigen::Vector3d(std::stod(m[2]), std::stod(m[3]), std::stod(m[4]));
  }
  return s;
}

Eigen::Vector2d blender_project(const BlenderScene& s, int frame, const Eigen::Vector3d& world) {
  const auto& [location, rotation] = s.frames.at(frame);
  const Eigen::Matrix3d r = about('Z', rotation.z()) * about('Y', rotation.y()) * about('X', rotation.x());  // XYZ mode
  const Eigen::Vector3d c = r.transpose() * (world - location);
  const double depth = -c.z();
  REQUIRE(depth > 0.0);
  const double f_px = s.lens / s.sensor_width * s.width;  // sensor fit horizontal
  const double larger = std::max(s.width, s.height);
  const double x = s.width / 2.0 + f_px * c.x() / depth - s.shift_x * larger;
  const double y_up = s.height / 2.0 + f_px * c.y() / depth - s.shift_y * larger;
  return {x, s.height - y_up};
}

}  // namespace

TEST_CASE("package readers: the classic Nuke script puts every solved point where the solve does", "[export][readers]") {
  const Project p = make_shot();
  ExporterRegistry reg;
  REQUIRE(register_nuke_exporter(reg).ok());
  const auto made = reg.find("nuke")->run(input_for(p), json::object());
  REQUIRE(made.ok());
  check_nuke(p, made.value().files.at(0).bytes, "Camera2");
}

TEST_CASE("package readers: the Nuke 15+ script's camera puts every solved point where the solve does",
          "[export][readers]") {
  const Project p = make_shot();
  ExporterRegistry reg;
  REQUIRE(register_nuke_exporter(reg).ok());
  // The Nuke 15+ script has no locator group (they are in the USD stage); borrow the classic script's locators, which
  // come from the same baked points.
  const auto classic = reg.find("nuke")->run(input_for(p), json::object());
  const auto modern = reg.find("nuke15")->run(input_for(p), json::object());
  REQUIRE(classic.ok());
  REQUIRE(modern.ok());
  const NukeScene locators = read_nuke(classic.value().files.at(0).bytes, "Camera2");
  NukeScene s = read_nuke(modern.value().files.at(0).bytes, "Camera4");
  s.points = locators.points;
  double worst = 0.0;
  for (const FramePose& fp : p.poses) {
    for (const auto& [id, at] : s.points) {
      if (const auto want = truth(p, fp.frame, id)) {
        worst = std::max(worst, (nuke_project(s, fp.frame, at) - *want).norm());
      }
    }
  }
  INFO("worst error " << worst << " px");
  CHECK(worst < kTolerancePx);
}

TEST_CASE("package readers: the Blender script puts every solved point where the solve does", "[export][readers]") {
  const Project p = make_shot();
  ExporterRegistry reg;
  REQUIRE(register_dcc_exporters(reg).ok());
  const auto made = reg.find("blender")->run(input_for(p), json::object());
  REQUIRE(made.ok());
  const BlenderScene s = read_blender(made.value().files.at(0).bytes);
  REQUIRE(s.width == kW);
  REQUIRE(s.points.size() == p.points.size());
  REQUIRE(s.frames.size() == p.poses.size());
  double worst = 0.0;
  int checked = 0;
  for (const FramePose& fp : p.poses) {
    for (const auto& [id, at] : s.points) {
      if (const auto want = truth(p, fp.frame, id)) {
        worst = std::max(worst, (blender_project(s, fp.frame, at) - *want).norm());
        ++checked;
      }
    }
  }
  INFO("worst error " << worst << " px over " << checked << " projections");
  CHECK(checked > 100);
  CHECK(worst < kTolerancePx);
}

TEST_CASE("package readers: the check file carries the points as written and where the solve puts them",
          "[export][readers]") {
  const Project p = make_shot();
  ExporterRegistry reg;
  REQUIRE(register_nuke_exporter(reg).ok());
  const auto made = reg.find("nuke")->run(input_for(p), json::object());
  REQUIRE(made.ok());
  const ExportFile* check = nullptr;
  for (const ExportFile& f : made.value().files) {
    if (f.name == "check_nuke.json") {
      check = &f;
    }
  }
  REQUIRE(check != nullptr);
  const json doc = json::parse(check->bytes);
  CHECK(doc["format"] == "librecam.export_check");
  CHECK(doc["camera"] == "LibreCam_camera");
  REQUIRE_FALSE(doc["frames"].empty());
  for (const json& f : doc["frames"]) {
    for (const json& row : f["points"]) {
      const auto want = truth(p, f["frame"].get<int>(), row[0].get<int>());
      REQUIRE(want.has_value());
      CHECK(std::abs(row[4].get<double>() - want->x()) < 1e-9);
      CHECK(std::abs(row[5].get<double>() - want->y()) < 1e-9);
    }
  }
}

#include "librecam/export/setup_sheet.hpp"

TEST_CASE("setup sheets: templates fill values and keep or drop their blocks", "[export][setup]") {
  const std::string t = "A {{x}}{{#on}} on{{/on}}{{^on}} off{{/on}}{{#off}} hidden{{/off}}{{^off}} shown{{/off}} {{x}}";
  CHECK(librecam::fill_template(t, {{"x", "1"}}, {{"on", true}, {"off", false}}) == "A 1 on shown 1");
  CHECK(librecam::fill_template(t, {{"x", "2"}}, {{"on", false}, {"off", true}}) == "A 2 off hidden 2");
  CHECK(librecam::has_setup_sheet("usd"));
  CHECK(librecam::has_setup_sheet("nuke15"));
  CHECK_FALSE(librecam::has_setup_sheet("json"));
}
