#include "librecam/export/nuke.hpp"

#include "librecam/export/basic.hpp"
#include "librecam/export/dcc.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <Eigen/Geometry>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cstdlib>
#include <map>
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
  for (int i = 0; i < 5; ++i) {
    // Frame 13 is missing: the curve must say where the second run starts.
    p.poses.push_back(FramePose{.frame = i < 3 ? 10 + i : 11 + i,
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

Result<ExportResult> run_nuke(const ExportInput& in, const json& settings = json::object()) {
  ExporterRegistry reg;
  REQUIRE(register_nuke_exporter(reg).ok());
  return reg.find("nuke")->run(in, settings);
}

std::string text_of(const Result<ExportResult>& r) {
  REQUIRE(r.ok());
  return r.value().files.at(0).bytes;
}

/// The numbers of one knob's three curves: knob name -> per axis, frame -> value.
using Axis = std::map<int, double>;
std::array<Axis, 3> read_triple(const std::string& text, const std::string& knob) {
  std::array<Axis, 3> out;
  const std::size_t at = text.find("\n " + knob + " {{");
  REQUIRE(at != std::string::npos);
  std::size_t pos = at;
  for (Axis& axis : out) {
    pos = text.find("{curve", pos);
    const std::size_t end = text.find('}', pos);
    std::string body = text.substr(pos + 6, end - pos - 6);
    int frame = 0;
    std::size_t i = 0;
    while (i < body.size()) {
      while (i < body.size() && body[i] == ' ') {
        ++i;
      }
      if (i >= body.size()) {
        break;
      }
      if (body[i] == 'L') {  // the interpolation flag: the keys after it are linear
        ++i;
        continue;
      }
      if (body[i] == 'x') {
        frame = static_cast<int>(std::strtol(body.c_str() + i + 1, nullptr, 10));
        while (i < body.size() && body[i] != ' ') {
          ++i;
        }
        continue;
      }
      char* stop = nullptr;
      axis[frame++] = std::strtod(body.c_str() + i, &stop);
      i = static_cast<std::size_t>(stop - body.c_str());
    }
    pos = end;
  }
  return out;
}

}  // namespace

TEST_CASE("nuke: the exporters (classic 3D and Nuke 15+) are registered once; classic writes one script", "[nuke]") {
  ExporterRegistry reg;
  REQUIRE(register_nuke_exporter(reg).ok());
  CHECK_FALSE(register_nuke_exporter(reg).ok());
  CHECK(reg.ids() == std::vector<std::string>{"nuke", "nuke15"});
  const Project p = make_project();
  const auto made = run_nuke(input_for(p));
  REQUIRE(made.ok());
  REQUIRE(made.value().files.size() == 2);  // the script and its check file (tools/verify)
  CHECK(made.value().files[0].name == "scene.nk");
  CHECK(made.value().files[1].name == "check_nuke.json");
}

TEST_CASE("nuke: every listed version is unverified until a golden file exists", "[nuke]") {
  REQUIRE_FALSE(nuke_versions().empty());
  for (const NukeVersion& v : nuke_versions()) {
    CHECK_FALSE(v.verified);
    const Project p = make_project();
    const auto made = run_nuke(input_for(p), json{{"nuke_version", v.id}});
    REQUIRE(made.ok());
    CHECK_FALSE(made.value().report.target_verified);
    CHECK(made.value().report.target.find("unverified") != std::string::npos);
    const std::string text = made.value().files[0].bytes;
    CHECK(text.find("version " + std::to_string(v.major) + "." + std::to_string(v.minor) + " v") !=
          std::string::npos);
  }
}

TEST_CASE("nuke: a version that is not in the table is refused, naming the table", "[nuke]") {
  const Project p = make_project();
  const auto made = run_nuke(input_for(p), json{{"nuke_version", "9.9"}});
  REQUIRE_FALSE(made.ok());
  CHECK(made.error().message.find(nuke_versions().front().id) != std::string::npos);
  CHECK_FALSE(run_nuke(input_for(p), json{{"nuke_version", 14}}).ok());
}

TEST_CASE("nuke: the camera curves carry the solved path, with a run per stretch of frames",
          "[nuke]") {
  const Project p = make_project();
  const std::string text = text_of(run_nuke(input_for(p)));
  // Frames 10-12 then 14-15: a new run starts where the gap is.
  CHECK(text.find("x10 ") != std::string::npos);
  CHECK(text.find("x14 ") != std::string::npos);
  CHECK(text.find("x13 ") == std::string::npos);

  const auto baked = bake_dcc_camera(input_for(p), DccApp::kMaya, json::object());
  REQUIRE(baked.ok());
  const auto t = read_triple(text, "translate");
  const auto r = read_triple(text, "rotate");
  REQUIRE(baked.value().frames.size() == 5);
  for (const DccFrame& f : baked.value().frames) {
    for (int axis = 0; axis < 3; ++axis) {
      CHECK(t[static_cast<std::size_t>(axis)].at(f.frame) == Approx(f.position[axis]).margin(1e-9));
    }
    // The rotation read back is the baked rotation: rotate is (x, y, z) and rot_order ZXY turns about Z first, then
    // X, then Y, so R = Ry * Rx * Rz.
    const Eigen::Vector3d angles(r[1].at(f.frame), r[0].at(f.frame), r[2].at(f.frame));
    const auto from_file = rotation_from_euler(angles, "YXZ");
    const auto want = rotation_from_euler(f.rotation_deg, dcc_rotation_order(DccApp::kMaya));
    REQUIRE(from_file.ok());
    REQUIRE(want.ok());
    CHECK((from_file.value() - want.value()).cwiseAbs().maxCoeff() < 1e-9);
  }
}

TEST_CASE("nuke: camera curves are linear by default, Nuke's smooth keys on request", "[nuke]") {
  const Project p = make_project();
  const std::string linear = text_of(run_nuke(input_for(p)));
  CHECK(linear.find(" translate {{curve L x10 ") != std::string::npos);
  CHECK(linear.find(" rotate {{curve L x10 ") != std::string::npos);
  const std::string smooth = text_of(run_nuke(input_for(p), json{{"keys", "spline"}}));
  CHECK(smooth.find("{curve L") == std::string::npos);
  // The values are the same either way.
  CHECK(read_triple(linear, "translate")[0] == read_triple(smooth, "translate")[0]);
}

TEST_CASE("nuke: the lens in millimetres and the window follow the principal point", "[nuke]") {
  const Project p = make_project(kW / 2.0 + 40.0, kH / 2.0 - 25.0);
  const std::string text = text_of(run_nuke(input_for(p)));
  CHECK(text.find(" focal 28.125\n") != std::string::npos);
  CHECK(text.find(" haperture 36\n") != std::string::npos);
  // win_translate: -40.5/(1920/2) and -24.5/(1080/2), in units of the half image (edge-based centre).
  const std::size_t at = text.find(" win_translate {");
  REQUIRE(at != std::string::npos);
  const double wx = std::strtod(text.c_str() + at + 16, nullptr);
  CHECK(wx == Approx(-40.5 / 960.0));
  CHECK(text.find(std::to_string(-24.5 / 540.0).substr(0, 7)) != std::string::npos);
}

TEST_CASE("nuke: points become Axis nodes named for their track", "[nuke]") {
  const Project p = make_project();
  const std::string text = text_of(run_nuke(input_for(p)));
  CHECK(text.find("name track_7") != std::string::npos);
  CHECK(text.find("name track_8") != std::string::npos);
  const auto only7 = text_of([&] {
    ExportInput in = input_for(p);
    in.tracker_ids = {7};
    return run_nuke(in);
  }());
  CHECK(only7.find("name track_7") != std::string::npos);
  CHECK(only7.find("name track_8") == std::string::npos);
}

TEST_CASE("nuke: a lens adds the STMap nodes; no lens adds none", "[nuke]") {
  const Project p = make_project();
  CHECK(text_of(run_nuke(input_for(p))).find("STMap {") == std::string::npos);
  ExportInput in = input_for(p);
  auto lens = make_lens_model("brown_conrady");
  REQUIRE(lens.ok());
  in.lens = std::shared_ptr<const LensModel>(std::move(lens.value()));
  in.lens_params = {-0.1, 0.0, 0.0, 0.0};
  const std::string text = text_of(run_nuke(in));
  CHECK(text.find("STMap {") != std::string::npos);
  CHECK(text.find("stmap_undistort.exr") != std::string::npos);
}

TEST_CASE("nuke: no lens says so in the report, a lens does not", "[nuke]") {
  const Project p = make_project();
  const auto none = run_nuke(input_for(p));
  REQUIRE(none.ok());
  bool said = false;
  for (const std::string& w : none.value().report.warnings) {
    said = said || w.find("no lens distortion") != std::string::npos;
  }
  CHECK(said);
  CHECK(text_of(none).find("no lens distortion") != std::string::npos);  // and in the script's own header

  ExportInput in = input_for(p);
  auto lens = make_lens_model("brown_conrady");
  REQUIRE(lens.ok());
  in.lens = std::shared_ptr<const LensModel>(std::move(lens.value()));
  in.lens_params = {-0.1, 0.0, 0.0, 0.0};
  const auto with = run_nuke(in);
  REQUIRE(with.ok());
  for (const std::string& w : with.value().report.warnings) {
    CHECK(w.find("no lens distortion") == std::string::npos);
  }
}

TEST_CASE("nuke: guesses and gaps are said out loud", "[nuke]") {
  const Project p = make_project();
  const auto made = run_nuke(input_for(p, Filmback::estimated(36.0, 20.25, "guess")));
  REQUIRE(made.ok());
  bool tracker = false;
  bool scale = false;
  bool window = false;
  bool verify = false;
  for (const std::string& w : made.value().report.warnings) {
    tracker = tracker || w.find("Tracker nodes") != std::string::npos;
    scale = scale || w.find("scale") != std::string::npos;
    window = window || w.find("win_translate") != std::string::npos;
    verify = verify || w.find("has been compared") != std::string::npos;
  }
  CHECK(tracker);
  CHECK(scale);
  CHECK(window);
  CHECK(verify);
  CHECK(made.value().files[0].bytes.find("estimated") != std::string::npos);  // the embedded report
}

TEST_CASE("nuke: settings are checked and the frame range applies", "[nuke]") {
  const Project p = make_project();
  const std::string text =
      text_of(run_nuke(input_for(p), json{{"frames", {11, 12}}, {"fps", 25.0}}));
  CHECK(text.find(" first_frame 11\n") != std::string::npos);
  CHECK(text.find(" last_frame 12\n") != std::string::npos);
  CHECK(text.find(" fps 25\n") != std::string::npos);
  CHECK_FALSE(run_nuke(input_for(p), json{{"fps", 0.0}}).ok());
  CHECK_FALSE(run_nuke(input_for(p), json{{"frames", {5, 1}}}).ok());
  CHECK_FALSE(run_nuke(input_for(p), json{{"scale", -1.0}}).ok());
}

TEST_CASE("nuke: a named export names the script and the maps, OBJ and stage it reads", "[nuke]") {
  const Project p = make_project();
  ExportInput in = input_for(p);
  in.file_stem = "astro_v004";
  auto lens = make_lens_model("brown_conrady");
  REQUIRE(lens.ok());
  in.lens = std::shared_ptr<const LensModel>(std::move(lens.value()));
  in.lens_params = {-0.1, 0.0, 0.0, 0.0};
  const auto made = run_nuke(in);
  REQUIRE(made.ok());
  CHECK(made.value().files.at(0).name == "astro_v004.nk");
  const std::string& text = made.value().files.at(0).bytes;
  CHECK(text.find("astro_v004_undistort.exr\"") != std::string::npos);
  CHECK(text.find("astro_v004_redistort.exr\"") != std::string::npos);
  CHECK(text.find("stmap_undistort.exr") == std::string::npos);

  ExporterRegistry reg;
  REQUIRE(register_nuke_exporter(reg).ok());
  const auto fifteen = reg.find("nuke15")->run(in, json::object());
  REQUIRE(fifteen.ok());
  CHECK(fifteen.value().files.at(0).name == "astro_v004_nuke15.nk");
  CHECK(fifteen.value().files.at(0).bytes.find("astro_v004.usda\"") != std::string::npos);
  CHECK(std::ranges::any_of(fifteen.value().files, [](const ExportFile& f) { return f.name == "astro_v004.usda"; }));
}

TEST_CASE("nuke: STMaps are read raw, files are quoted, Nuke 15 imports the stage through its file knob, and node "
          "names are ones Nuke accepts", "[nuke]") {
  const Project p = make_project();
  ExportInput in = input_for(p);
  auto lens = make_lens_model("brown_conrady");
  REQUIRE(lens.ok());
  in.lens = std::shared_ptr<const LensModel>(std::move(lens.value()));
  in.lens_params = {-0.1, 0.0, 0.0, 0.0};
  ExportGeometry proxy;
  proxy.name = "astro-acesCG_001";  // not what the session hands over, but the exporter must not pass it on
  proxy.kind = "box";
  proxy.vertices = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
  proxy.triangles = {{0, 1, 2}};
  in.geometry.push_back(proxy);
  const std::string classic = text_of(run_nuke(in));
  CHECK(classic.find("colorspace linear") == std::string::npos);  // a config may have no such space
  CHECK(classic.find("raw true") != std::string::npos);           // STMaps are data, never colour-converted
  CHECK(classic.find("name astro_acesCG_001") != std::string::npos);
  CHECK(classic.find("name astro-acesCG_001") == std::string::npos);
  CHECK(classic.find(" file \"") != std::string::npos);

  ExporterRegistry reg;
  REQUIRE(register_nuke_exporter(reg).ok());
  const auto modern = reg.find("nuke15")->run(in, json::object());
  REQUIRE(modern.ok());
  std::string script;
  for (const ExportFile& f : modern.value().files) {
    if (f.name.size() > 3 && f.name.substr(f.name.size() - 3) == ".nk") {
      script = f.bytes;
    }
  }
  REQUIRE_FALSE(script.empty());
  CHECK(script.find("file_path") == std::string::npos);  // GeoImport has no such knob
  CHECK(script.find("GeoImport {\n inputs 0\n file \"") != std::string::npos);
  CHECK(script.find("raw true") != std::string::npos);
}

TEST_CASE("nuke: files are read by their full path in the export folder; locators are one shape in a group; the render "
          "and the lens are set up", "[nuke]") {
  const Project p = make_project();
  ExportInput in = input_for(p);
  in.directory = "D:/shots/astro/export";
  auto lens = make_lens_model("brown_conrady");
  REQUIRE(lens.ok());
  in.lens = std::shared_ptr<const LensModel>(std::move(lens.value()));
  in.lens_params = {-0.1, 0.0, 0.0, 0.0};
  ExportGeometry proxy;
  proxy.name = "box_1";
  proxy.kind = "box";
  proxy.vertices = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
  proxy.triangles = {{0, 1, 2}};
  in.geometry.push_back(proxy);
  const auto made = run_nuke(in, json{{"overscan", json{{"mode", "pixels"}, {"amount", 64}}}});
  REQUIRE(made.ok());
  const std::string& text = made.value().files.at(0).bytes;
  CHECK(text.find("file \"D:/shots/astro/export/stmap_undistort.exr\"") != std::string::npos);
  CHECK(text.find("file \"D:/shots/astro/export/stmap_redistort.exr\"") != std::string::npos);
  CHECK(text.find("file \"D:/shots/astro/export/geo_box_1.obj\"") != std::string::npos);
  CHECK(text.find("Axis2") == std::string::npos);  // no axes in the viewer
  CHECK(text.find("name LibreCam_locators") != std::string::npos);
  CHECK(text.find("which {{parent.shape}}") != std::string::npos);
  CHECK(text.find("uniform_scale {{parent.size}}") != std::string::npos);
  CHECK(text.find("name LibreCam_geometry") != std::string::npos);
  CHECK(text.find("name LibreCam_camera\n selected true") != std::string::npos);
  CHECK(text.find("name LibreCam_render_camera") != std::string::npos);
  CHECK(text.find(std::to_string(kW + 128) + " " + std::to_string(kH + 128) + " 0 0") != std::string::npos);
  CHECK(text.find("ScanlineRender {\n inputs 3") != std::string::npos);
  CHECK(text.find("name redistort_render") != std::string::npos);

  ExporterRegistry reg;
  REQUIRE(register_nuke_exporter(reg).ok());
  const auto modern = reg.find("nuke15")->run(in, json{{"overscan", 64}});
  REQUIRE(modern.ok());
  const std::string& script = modern.value().files.at(0).bytes;
  CHECK(script.find("file \"D:/shots/astro/export/camera.usda\"") != std::string::npos);
  CHECK(script.find("Camera4 {") != std::string::npos);
  CHECK(script.find("legacy_rasterization_mode true") != std::string::npos);
  CHECK(script.find("ScanlineRender2 {\n inputs 3") != std::string::npos);
  CHECK(script.find("name redistort_render") != std::string::npos);
}
