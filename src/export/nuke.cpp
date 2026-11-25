#include "librecam/export/nuke.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <numbers>

#include "camera_io.hpp"
#include "librecam/export/basic.hpp"
#include "librecam/export/dcc.hpp"
#include "librecam/export/usd.hpp"

namespace librecam {

namespace {

// A Nuke node name: letters, digits and underscores only, not starting with a digit (Nuke warns about and renames
// anything else, which breaks expressions that name the node).
std::string nuke_node_name(const std::string& name) {
  std::string out;
  for (const char c : name) {
    const auto u = static_cast<unsigned char>(c);
    out += (std::isalnum(u) != 0 || c == '_') ? c : '_';
  }
  if (out.empty() || std::isdigit(static_cast<unsigned char>(out.front())) != 0) {
    out.insert(out.begin(), '_');
  }
  return out;
}

// A file knob value, quoted so a path with spaces reads as one value.
std::string nuke_file(const std::string& path) {
  std::string out = "\"";
  for (const char c : path) {
    if (c == '"' || c == '\\') {
      out += '\\';
    }
    out += c;
  }
  return out + "\"";
}

constexpr double kDefaultFps = 24.0;
constexpr double kFullTurn = 360.0;
constexpr double kHalfTurn = 180.0;
constexpr const char* kRotationOrder = "ZXY";

using camera_io::num;

/// One animated value over the frames: "{curve x10 a b c x14 d}". A run is a stretch of consecutive
/// frames; a gap starts a new run with its own start.
std::string curve(const std::vector<int>& frames, const std::vector<double>& values) {
  std::string out = "{curve";
  for (std::size_t i = 0; i < frames.size(); ++i) {
    if (i == 0 || frames[i] != frames[i - 1] + 1) {
      out += " x" + std::to_string(frames[i]);
    }
    out += " " + num(values[i]);
  }
  return out + "}";
}

std::string triple(const std::vector<int>& frames, const std::vector<std::array<double, 3>>& v) {
  std::string out = "{";
  for (std::size_t axis = 0; axis < 3; ++axis) {
    std::vector<double> one;
    one.reserve(v.size());
    for (const auto& row : v) {
      one.push_back(row[axis]);
    }
    out += (axis == 0 ? "" : " ") + curve(frames, one);
  }
  return out + "}";
}

class NukeExporter final : public Exporter {
 public:
  [[nodiscard]] std::string id() const override {
    return "nuke";
  }
  [[nodiscard]] std::string title() const override {
    return "Nuke, classic 3D system (.nk, unverified)";
  }
  [[nodiscard]] std::vector<std::string> extensions() const override {
    return {"nk"};
  }

  [[nodiscard]] Result<ExportResult> run(const ExportInput& input,
                                         const nlohmann::json& settings) const override {
    const NukeVersion* version = &nuke_versions().front();
    if (settings.is_object() && settings.contains("nuke_version")) {
      const nlohmann::json& v = settings["nuke_version"];
      const auto it =
          v.is_string() ? std::ranges::find(nuke_versions(), v.get<std::string>(), &NukeVersion::id)
                        : nuke_versions().end();
      if (it == nuke_versions().end()) {
        std::string known;
        for (const NukeVersion& nv : nuke_versions()) {
          known += (known.empty() ? "" : ", ") + nv.id;
        }
        return Error{"This Nuke version is not supported. Supported: " + known + "."};
      }
      version = &*it;
    }
    double fps = kDefaultFps;
    if (settings.is_object() && settings.contains("fps")) {
      if (!settings["fps"].is_number() || !(settings["fps"].get<double>() > 0.0) ||
          !std::isfinite(settings["fps"].get<double>())) {
        return Error{"The frame rate must be a positive number."};
      }
      fps = settings["fps"].get<double>();
    }
    auto baked = bake_dcc_camera(input, DccApp::kMaya, settings);
    if (!baked.ok()) {
      return Error{baked.error().message};
    }
    const DccCamera& c = baked.value();

    std::vector<int> frames;
    std::vector<std::array<double, 3>> position;
    std::vector<std::array<double, 3>> rotation;
    for (const DccFrame& f : c.frames) {
      auto r = rotation_from_euler(f.rotation_deg, dcc_rotation_order(c.app));
      if (!r.ok()) {
        return Error{r.error().message};
      }
      auto angles = euler_degrees(r.value(), kRotationOrder);
      if (!angles.ok()) {
        return Error{angles.error().message};
      }
      Eigen::Vector3d a = angles.value();
      if (!rotation.empty()) {  // keep each angle within half a turn of the last frame
        for (int axis = 0; axis < 3; ++axis) {
          const double prev = rotation.back()[static_cast<std::size_t>(axis)];
          while (a[axis] - prev > kHalfTurn) {
            a[axis] -= kFullTurn;
          }
          while (a[axis] - prev < -kHalfTurn) {
            a[axis] += kFullTurn;
          }
        }
      }
      frames.push_back(f.frame);
      position.push_back({f.position[0], f.position[1], f.position[2]});
      rotation.push_back({a[0], a[1], a[2]});
    }

    ExportReport report = make_report(input, id());
    report.target = "Nuke " + version->id + (version->verified ? "" : " (unverified)");
    report.target_verified = version->verified;
    if (!version->verified) {
      report.warnings.emplace_back(
          "No scene saved by Nuke " + version->id +
          " has been compared with this script: open it and check the camera against the plate "
          "before relying on it.");
    }
    report.warnings.emplace_back(
        "win_translate is written in units of the half image size; that convention is assumed "
        "(estimated) until a real scene confirms it.");
    report.warnings.emplace_back(
        "The scale of a solve is arbitrary unless a survey constraint fixed it (estimated).");
    report.warnings.emplace_back(
        "Tracker nodes are not written; use the CSV or CHAN exports for tracker data.");

    if (input.lens) {
      report.warnings.emplace_back(
          "The STMap nodes read " + export_file_name(input, "stmap_undistort", "_undistort") + ".exr and " +
          export_file_name(input, "stmap_redistort", "_redistort") +
          ".exr from the script's folder; the app writes them next to the script, but a script saved elsewhere "
          "needs them copied.");
    } else {
      report.warnings.emplace_back(
          "This script has no lens distortion: the solve kept no lens (none was set, and the fit found "
          "none that earned its place), so there are no STMap nodes and no distortion maps. If the "
          "plate is distorted, set or load a lens and solve again.");
    }

    std::string t = "#! LibreCam export for Nuke " + version->id + " (unverified syntax)\n";
    t += "version " + std::to_string(version->major) + " " + std::to_string(version->minor) + " v" +
         std::to_string(version->release) + "\n";
    t += report.as_comment_block("# ");
    t += "Root {\n inputs 0\n";
    t += " frame " + std::to_string(frames.front()) + "\n";
    t += " first_frame " + std::to_string(frames.front()) + "\n";
    t += " last_frame " + std::to_string(frames.back()) + "\n";
    t += " fps " + num(fps) + "\n";
    t += " format \"" + std::to_string(c.width) + " " + std::to_string(c.height) + " 0 0 " +
         std::to_string(c.width) + " " + std::to_string(c.height) + " 1 LibreCam\"\n}\n";

    t += "Camera2 {\n inputs 0\n";
    t += " rot_order " + std::string(kRotationOrder) + "\n";
    t += " translate " + triple(frames, position) + "\n";
    t += " rotate " + triple(frames, rotation) + "\n";
    t += " focal " + num(c.focal_mm) + "\n";
    t += " haperture " + num(c.sensor_width_mm) + "\n";
    t += " vaperture " + num(c.sensor_height_mm) + "\n";
    // The window moves the frame, so the optical axis meets the image on the other side.
    t += " win_translate {" + num(-c.principal_offset_x_px / (c.width / 2.0)) + " " +
         num(c.principal_offset_y_px / (c.height / 2.0)) + "}\n";
    t += " name LibreCam\n}\n";

    // A locator (Axis2) for each point, gathered on a layer of their own: a Scene node takes the Axis2 nodes just
    // written off the stack ("locators": false leaves them out).
    std::vector<ExportFile> objects;
    if (!(settings.is_object() && settings.value("locators", true) == false) && !c.points.empty()) {
      for (const auto& [track_id, p] : c.points) {
        t += "Axis2 {\n inputs 0\n translate {" + num(p[0]) + " " + num(p[1]) + " " + num(p[2]) +
             "}\n name track_" + std::to_string(track_id) + "\n}\n";
      }
      t += "Scene {\n inputs " + std::to_string(c.points.size()) + "\n name locators\n}\n";
    }
    // The ground and the proxies on another layer: the classic system reads geometry from files, so each object is
    // an OBJ beside the script (its vertices in Nuke's axes) read by a ReadGeo2, all into one Scene.
    std::size_t meshes = 0;
    for (const ExportGeometry& g : input.geometry) {
      if (g.vertices.empty() || g.triangles.empty()) {
        continue;  // a locator proxy: an Axis2 of its own
      }
      const Eigen::Matrix4d m = dcc_object_matrix(c, g.world_from_local);
      std::string obj = "# LibreCam " + g.kind + " " + g.name + ", in Nuke's axes (Y up)\no " + g.name + "\n";
      for (const Eigen::Vector3d& v : g.vertices) {
        const Eigen::Vector3d w = m.topLeftCorner<3, 3>() * v + m.topRightCorner<3, 1>();
        obj += "v " + num(w[0]) + " " + num(w[1]) + " " + num(w[2]) + "\n";
      }
      for (const auto& tri : g.triangles) {  // OBJ: anticlockwise faces are the front, counted from 1
        obj += "f " + std::to_string(tri[0] + 1) + " " + std::to_string(tri[1] + 1) + " " + std::to_string(tri[2] + 1) + "\n";
      }
      const std::string file = export_file_name(input, "geo_" + g.name + ".obj", "_geo_" + g.name + ".obj");
      objects.push_back(ExportFile{.name = file, .bytes = std::move(obj)});
      t += "ReadGeo2 {\n inputs 0\n file " + nuke_file(file) + "\n name " + nuke_node_name(g.name) + "\n}\n";
      ++meshes;
    }
    for (const ExportGeometry& g : input.geometry) {
      if (g.vertices.empty() || g.triangles.empty()) {
        const Eigen::Matrix4d m = dcc_object_matrix(c, g.world_from_local);
        t += "Axis2 {\n inputs 0\n translate {" + num(m(0, 3)) + " " + num(m(1, 3)) + " " + num(m(2, 3)) +
             "}\n name " + nuke_node_name(g.name) + "\n}\n";
        ++meshes;
      }
    }
    if (meshes > 0) {
      t += "Scene {\n inputs " + std::to_string(meshes) + "\n name proxy_geometry\n}\n";
      report.warnings.emplace_back("The ground and the proxies are OBJ files beside the script (" +
                                   export_file_name(input, "geo_<name>.obj", "_geo_<name>.obj") + "), read by "
                                   "ReadGeo2 nodes: keep them with the script.");
    }

    if (input.lens) {
      for (const char* kind : {"undistort", "redistort"}) {
        const std::string map = export_file_name(input, "stmap_" + std::string(kind), "_" + std::string(kind)) + ".exr";
        t += "Read {\n inputs 0\n file " + nuke_file(map) + "\n raw true\n name stmap_" + kind + "\n}\n";
      }
      t += "STMap {\n inputs 2\n uv rgb\n name undistort\n}\n";
    }

    ExportResult result;
    result.report = std::move(report);
    result.files.push_back(ExportFile{.name = export_file_name(input, "scene.nk", ".nk"), .bytes = std::move(t)});
    for (ExportFile& f : objects) {
      result.files.push_back(std::move(f));
    }
    return result;
  }
};

// Nuke 15 and later have a 3D system built on USD. Its scene is the USD export (camera, a locator for each point,
// the ground and the proxies on a layer of their own), and the script imports that stage and adds the STMaps.
class Nuke15Exporter final : public Exporter {
 public:
  [[nodiscard]] std::string id() const override {
    return "nuke15";
  }
  [[nodiscard]] std::string title() const override {
    return "Nuke 15+, new 3D system (USD + .nk, unverified)";
  }
  [[nodiscard]] std::vector<std::string> extensions() const override {
    return {"nk", "usda"};
  }

  [[nodiscard]] Result<ExportResult> run(const ExportInput& input,
                                         const nlohmann::json& settings) const override {
    ExporterRegistry usd;
    if (const Status added = register_usd_exporter(usd); !added.ok()) {
      return added.error();
    }
    auto stage = usd.find("usd")->run(input, settings);
    if (!stage.ok()) {
      return stage.error();
    }
    double fps = kDefaultFps;
    if (settings.is_object() && settings.contains("fps") && settings["fps"].is_number()) {
      fps = settings["fps"].get<double>();
    }
    auto baked = bake_dcc_camera(input, DccApp::kMaya, settings);
    if (!baked.ok()) {
      return Error{baked.error().message};
    }
    const DccCamera& c = baked.value();

    ExportReport report = make_report(input, id());
    report.target = "Nuke 15 and later, the USD-based 3D system (unverified)";
    report.target_verified = false;
    report.warnings.emplace_back(
        "No scene saved by Nuke's new 3D system has been compared with this script: the GeoImport node and its "
        "knob are written from the documentation. Open " + export_file_name(input, "scene.nk", "_nuke15.nk") +
        ", check the camera against the plate, and if the node does not load, import " +
        export_file_name(input, "camera.usda", ".usda") + " with a GeoImport node by hand.");
    report.warnings.emplace_back(
        "In the imported stage the camera is /LibreCam/camera, a locator for each point is under /LibreCam/locators "
        "and the ground and the proxies are under /LibreCam/geometry.");
    report.warnings.emplace_back(
        "The scale of a solve is arbitrary unless a survey constraint fixed it (estimated).");
    if (input.lens) {
      report.warnings.emplace_back(
          "The STMap nodes read " + export_file_name(input, "stmap_undistort", "_undistort") + ".exr and " +
          export_file_name(input, "stmap_redistort", "_redistort") +
          ".exr from the script's folder; the app writes them next to the script.");
    }

    std::string t = "#! LibreCam export for Nuke 15+, new 3D system (unverified syntax)\n";
    t += report.as_comment_block("# ");
    t += "Root {\n inputs 0\n";
    t += " frame " + std::to_string(c.frames.front().frame) + "\n";
    t += " first_frame " + std::to_string(c.frames.front().frame) + "\n";
    t += " last_frame " + std::to_string(c.frames.back().frame) + "\n";
    t += " fps " + num(fps) + "\n";
    t += " format \"" + std::to_string(c.width) + " " + std::to_string(c.height) + " 0 0 " +
         std::to_string(c.width) + " " + std::to_string(c.height) + " 1 LibreCam\"\n}\n";
    t += "GeoImport {\n inputs 0\n file " + nuke_file(export_file_name(input, "camera.usda", ".usda")) +
         "\n name LibreCam_stage\n}\n";
    if (input.lens) {
      for (const char* kind : {"undistort", "redistort"}) {
        const std::string map = export_file_name(input, "stmap_" + std::string(kind), "_" + std::string(kind)) + ".exr";
        t += "Read {\n inputs 0\n file " + nuke_file(map) + "\n raw true\n name stmap_" + kind + "\n}\n";
      }
      t += "STMap {\n inputs 2\n uv rgb\n name undistort\n}\n";
    }

    ExportResult result;
    result.report = std::move(report);
    result.files.push_back(ExportFile{.name = export_file_name(input, "scene.nk", "_nuke15.nk"), .bytes = std::move(t)});
    for (ExportFile& f : stage.value().files) {
      result.files.push_back(std::move(f));
    }
    return result;
  }
};

}  // namespace

const std::vector<NukeVersion>& nuke_versions() {
  static const std::vector<NukeVersion> kVersions = {
      {.id = "15.0", .major = 15, .minor = 0, .release = 1, .verified = false},
      {.id = "14.0", .major = 14, .minor = 0, .release = 1, .verified = false},
      {.id = "13.2", .major = 13, .minor = 2, .release = 1, .verified = false},
  };
  return kVersions;
}

Status register_nuke_exporter(ExporterRegistry& registry) {
  if (Status s = registry.add(std::make_unique<NukeExporter>()); !s.ok()) {
    return s;
  }
  return registry.add(std::make_unique<Nuke15Exporter>());
}

}  // namespace librecam
