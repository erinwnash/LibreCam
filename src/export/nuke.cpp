#include "librecam/export/nuke.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <numbers>

#include "camera_io.hpp"
#include "librecam/export/basic.hpp"
#include "librecam/export/dcc.hpp"
#include "librecam/export/usd.hpp"
#include "librecam/stmap.hpp"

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

// A file of the export by its full path in the export's folder (forward slashes, as Nuke wants on every system), so
// the script reads it wherever the script is opened from. Without a folder (an export not written to disk) the
// plain name.
std::string full_path(const ExportInput& input, const std::string& name) {
  return input.directory.empty() ? name : input.directory + "/" + name;
}

constexpr double kDefaultFps = 24.0;
constexpr double kFullTurn = 360.0;
constexpr double kHalfTurn = 180.0;
// Nuke's rot_order ZXY turns about Z first, then X, then Y: R = Ry * Rx * Rz, which euler_degrees calls "YXZ" and
// answers (y, x, z). The rotate knob takes (x, y, z).
constexpr const char* kRotationOrder = "ZXY";
constexpr const char* kRotationProduct = "YXZ";

using camera_io::num;

/// One animated value over the frames: "{curve x10 a b c x14 d}". A run is a stretch of consecutive
/// frames; a gap starts a new run with its own start. `linear` puts the L flag first, so every key after it is
/// linear and the curve follows the solved path exactly between frames (smooth keys can overshoot).
std::string curve(const std::vector<int>& frames, const std::vector<double>& values, bool linear) {
  std::string out = linear ? "{curve L" : "{curve";
  for (std::size_t i = 0; i < frames.size(); ++i) {
    if (i == 0 || frames[i] != frames[i - 1] + 1) {
      out += " x" + std::to_string(frames[i]);
    }
    out += " " + num(values[i]);
  }
  return out + "}";
}

std::string triple(const std::vector<int>& frames, const std::vector<std::array<double, 3>>& v, bool linear) {
  std::string out = "{";
  for (std::size_t axis = 0; axis < 3; ++axis) {
    std::vector<double> one;
    one.reserve(v.size());
    for (const auto& row : v) {
      one.push_back(row[axis]);
    }
    out += (axis == 0 ? "" : " ") + curve(frames, one, linear);
  }
  return out + "}";
}

std::string format_value(int w, int h, const std::string& name) {
  return "\"" + std::to_string(w) + " " + std::to_string(h) + " 0 0 " + std::to_string(w) + " " + std::to_string(h) +
         " 1 " + name + "\"";
}

std::string at(int x, int y) {
  return " xpos " + std::to_string(x) + "\n ypos " + std::to_string(y) + "\n";
}


/// The camera's curves in Nuke's rotation order, each angle kept within half a turn of the frame before.
struct NukeCurves {
  std::vector<int> frames;
  std::vector<std::array<double, 3>> position;
  std::vector<std::array<double, 3>> rotation;
};

Result<NukeCurves> nuke_curves(const DccCamera& c) {
  NukeCurves out;
  for (const DccFrame& f : c.frames) {
    auto r = rotation_from_euler(f.rotation_deg, dcc_rotation_order(c.app));
    if (!r.ok()) {
      return Error{r.error().message};
    }
    auto angles = euler_degrees(r.value(), kRotationProduct);
    if (!angles.ok()) {
      return Error{angles.error().message};
    }
    Eigen::Vector3d a(angles.value()[1], angles.value()[0], angles.value()[2]);  // (x, y, z) for the rotate knob
    if (!out.rotation.empty()) {
      for (int axis = 0; axis < 3; ++axis) {
        const double prev = out.rotation.back()[static_cast<std::size_t>(axis)];
        while (a[axis] - prev > kHalfTurn) {
          a[axis] -= kFullTurn;
        }
        while (a[axis] - prev < -kHalfTurn) {
          a[axis] += kFullTurn;
        }
      }
    }
    out.frames.push_back(f.frame);
    out.position.push_back({f.position[0], f.position[1], f.position[2]});
    out.rotation.push_back({a[0], a[1], a[2]});
  }
  if (out.frames.empty()) {
    return Error{"There are no solved frames to export."};
  }
  return out;
}

/// The window offset of the lens centre: in units of half the image width and height, the optical axis on the other
/// side of the frame from the window (x) and y up. `extra_x`/`extra_y` move the centre (pixels) for an overscanned
/// format, whose own centre is not the plate's when the margins differ.
std::string win_translate(const DccCamera& c, double width, double height, double extra_x, double extra_y) {
  return "{" + num(-(c.principal_offset_x_px + extra_x) / (width / 2.0)) + " " +
         num((c.principal_offset_y_px + extra_y) / (height / 2.0)) + "}";
}

/// The solved camera, animated, at the plate's format: the one to hand on (selected, so it is the node in front).
std::string camera_node(const std::string& node_class, const DccCamera& c, const NukeCurves& k, int x, int y) {
  std::string t = node_class + " {\n inputs 0\n";
  t += " rot_order " + std::string(kRotationOrder) + "\n";
  t += " translate " + triple(k.frames, k.position, c.linear_keys) + "\n";
  t += " rotate " + triple(k.frames, k.rotation, c.linear_keys) + "\n";
  if (dcc_focal_animated(c)) {  // a zoom: the focal length is a curve too
    std::vector<double> focal;
    focal.reserve(c.frames.size());
    for (const DccFrame& f : c.frames) {
      focal.push_back(f.focal_mm);
    }
    t += " focal {" + curve(k.frames, focal, c.linear_keys) + "}\n";
  } else {
    t += " focal " + num(c.focal_mm) + "\n";
  }
  t += " haperture " + num(c.sensor_width_mm) + "\n";
  t += " vaperture " + num(c.sensor_height_mm) + "\n";
  t += " win_translate " + win_translate(c, c.width, c.height, 0.0, 0.0) + "\n";
  t += " name LibreCam_camera\n selected true\n" + at(x, y) + "}\n";
  return t;
}

/// The render camera: the solved camera's every knob by expression, with the film back grown by the overscan so it
/// sees the whole overscanned format (and the window moved when the margins are not even).
std::string render_camera_node(const std::string& node_class, const DccCamera& c, const Overscan& o, int x, int y) {
  const double full_w = static_cast<double>(c.width + o.left + o.right);
  const double full_h = static_cast<double>(c.height + o.top + o.bottom);
  const std::string src = "LibreCam_camera";
  std::string t = node_class + " {\n inputs 0\n";
  t += " rot_order {{" + src + ".rot_order}}\n";
  t += " translate {{" + src + ".translate.x} {" + src + ".translate.y} {" + src + ".translate.z}}\n";
  t += " rotate {{" + src + ".rotate.x} {" + src + ".rotate.y} {" + src + ".rotate.z}}\n";
  t += " focal {{" + src + ".focal}}\n";
  t += " haperture {{" + src + ".haperture*" + num(full_w / c.width) + "}}\n";
  t += " vaperture {{" + src + ".vaperture*" + num(full_h / c.height) + "}}\n";
  t += " win_translate " + win_translate(c, full_w, full_h, 0.5 * (o.left - o.right), 0.5 * (o.top - o.bottom)) + "\n";
  t += " label \"overscan " + std::to_string(static_cast<int>(full_w)) + " x " + std::to_string(static_cast<int>(full_h)) +
       ", linked to LibreCam_camera\"\n";
  t += " name LibreCam_render_camera\n" + at(x, y) + "}\n";
  return t;
}

/// A Read of an STMap beside the script, as data (raw: no colour conversion, in any OCIO config). A lens that changes
/// over the shot has a map per frame.
std::string stmap_read(const ExportInput& input, const std::string& kind, bool animated, int first, int last, int x,
                       int y) {
  const std::string stem = export_file_name(input, "stmap_" + kind, "_" + kind);
  std::string t = "Read {\n inputs 0\n file " + nuke_file(full_path(input, stem + (animated ? ".####.exr" : ".exr"))) + "\n";
  if (animated) {
    t += " first " + std::to_string(first) + "\n last " + std::to_string(last) + "\n";
    t += " origfirst " + std::to_string(first) + "\n origlast " + std::to_string(last) + "\n origset true\n";
  }
  t += " raw true\n";
  t += " label \"STMap (data, read raw)\"\n";
  t += " name stmap_" + kind + "\n" + at(x, y) + "}\n";
  return t;
}

/// The render and the lens around it, below the camera and the scene (pushed as $N_cam, $N_render_cam and $N_scene):
///   plate_in -> STMap (undistort map)           the plate made straight, at the overscanned format
///   Constant (overscanned format) -> ScanlineRender (scene, render camera)
///   ScanlineRender -> STMap (redistort map)     the render with the lens put back, at the plate's format
/// Without a lens: a Constant at the plate's format and the solved camera.
std::string render_setup(const ExportInput& input, const DccCamera& c, const Overscan& o, const std::string& render_class,
                         int first, int last) {
  const bool lens = static_cast<bool>(input.lens);
  const bool animated = lens && (!input.lens_params_by_frame.empty() || !input.zoom.frames.empty());
  const int full_w = c.width + o.left + o.right;
  const int full_h = c.height + o.top + o.bottom;
  std::string t;
  if (lens) {
    t += stmap_read(input, "undistort", animated, first, last, 400, -200);
    t += "set N_undistort_map [stack 0]\n";
    t += stmap_read(input, "redistort", animated, first, last, 400, 200);
    t += "set N_redistort_map [stack 0]\n";
    // Where the plate goes in: the undistort is ready for it.
    t += "NoOp {\n inputs 0\n label \"connect the plate here\"\n name plate_in\n" + at(250, -200) + "}\n";
    t += "set N_plate [stack 0]\n";
    t += "push $N_undistort_map\npush $N_plate\n";
    t += "STMap {\n inputs 2\n channels rgba\n uv rgb\n label \"plate, lens taken out (overscanned)\"\n"
         " name undistort_plate\n" + at(250, -100) + "}\n";
  }
  t += "Constant {\n inputs 0\n channels rgba\n format " +
       format_value(lens ? full_w : c.width, lens ? full_h : c.height, lens ? "LibreCam_overscan" : "LibreCam_plate") +
       "\n label \"render format\"\n name render_format\n" + at(100, 0) + "}\n";
  t += "set N_render_bg [stack 0]\n";
  // ScanlineRender's inputs: 0 the background (its format is the render's), 1 the scene, 2 the camera.
  t += std::string("push ") + (lens ? "$N_render_cam" : "$N_cam") + "\npush $N_scene\npush $N_render_bg\n";
  t += render_class + " {\n inputs 3\n";
  if (render_class == "ScanlineRender2") {
    t += " \"@b;Material\" 1\n \"@b;Lighting\" 1\n legacy_rasterization_mode true\n";  // as Nuke 15 saves it
  } else {
    t += " antialiasing low\n";
  }
  t += " label \"" + std::string(lens ? "rendered at the overscanned format" : "rendered at the plate's format") + "\"\n";
  t += " name LibreCam_render\n" + at(100, 100) + "}\n";
  if (lens) {
    t += "set N_render [stack 0]\npush $N_redistort_map\npush $N_render\n";
    t += "STMap {\n inputs 2\n channels rgba\n uv rgb\n label \"render, lens put back (plate format)\"\n"
         " name redistort_render\n" + at(100, 200) + "}\n";
  }
  return t;
}

/// A size for the locator shapes that suits the scene: half a percent of the size of the cloud of points.
double locator_size(const DccCamera& c) {
  if (c.points.size() < 2) {
    return 0.1;
  }
  Eigen::Vector3d lo = c.points.front().second;
  Eigen::Vector3d hi = lo;
  for (const auto& [id, p] : c.points) {
    lo = lo.cwiseMin(p);
    hi = hi.cwiseMax(p);
  }
  const double size = 0.005 * (hi - lo).norm();
  return size > 0.0 && std::isfinite(size) ? size : 0.1;
}

/// Shared checks of the version, the frame rate and the camera.
Result<double> fps_of(const nlohmann::json& settings) {
  double fps = kDefaultFps;
  if (settings.is_object() && settings.contains("fps")) {
    if (!settings["fps"].is_number() || !(settings["fps"].get<double>() > 0.0) ||
        !std::isfinite(settings["fps"].get<double>())) {
      return Error{"The frame rate must be a positive number."};
    }
    fps = settings["fps"].get<double>();
  }
  return fps;
}

std::string root_node(const DccCamera& c, const NukeCurves& k, double fps) {
  std::string t = "Root {\n inputs 0\n";
  t += " frame " + std::to_string(k.frames.front()) + "\n";
  t += " first_frame " + std::to_string(k.frames.front()) + "\n";
  t += " last_frame " + std::to_string(k.frames.back()) + "\n";
  t += " fps " + num(fps) + "\n";
  t += " format " + format_value(c.width, c.height, "LibreCam") + "\n}\n";
  return t;
}

void lens_warnings(const ExportInput& input, const Overscan& o, ExportReport& report) {
  if (input.lens) {
    report.warnings.emplace_back(
        "The STMap Reads name the maps by their full path in the export folder (" +
        full_path(input, export_file_name(input, "stmap_undistort", "_undistort")) + ".exr and the redistort map); "
        "they are read raw, as data. The render is made at the overscanned format (" +
        std::to_string(o.left) + ", " + std::to_string(o.top) + ", " + std::to_string(o.right) + ", " +
        std::to_string(o.bottom) + " px of overscan) through LibreCam_render_camera, whose film back is the solved "
        "camera's grown by the overscan, and the redistort STMap puts the lens back at the plate's format.");
  } else {
    report.warnings.emplace_back(
        "This script has no lens distortion: the solve kept no lens (none was set, and the fit found "
        "none that earned its place), so there are no STMap nodes and no distortion maps. If the "
        "plate is distorted, set or load a lens and solve again.");
  }
}

class NukeExporter final : public Exporter {
 public:
  [[nodiscard]] std::string id() const override {
    return "nuke";
  }
  [[nodiscard]] std::string title() const override {
    return "Nuke (legacy): the classic 3D system (.nk, unverified)";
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
    const auto fps = fps_of(settings);
    if (!fps.ok()) {
      return fps.error();
    }
    auto baked = bake_dcc_camera(input, DccApp::kMaya, settings);
    if (!baked.ok()) {
      return Error{baked.error().message};
    }
    const DccCamera& c = baked.value();
    const auto curves = nuke_curves(c);
    if (!curves.ok()) {
      return curves.error();
    }
    const NukeCurves& k = curves.value();
    const auto margins = overscan_setting(settings, c.width, c.height, input.overscan);
    if (!margins.ok()) {
      return margins.error();
    }
    const Overscan& o = margins.value();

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
    lens_warnings(input, o, report);

    std::string t = "#! LibreCam export for Nuke " + version->id + " (unverified syntax)\n";
    t += "version " + std::to_string(version->major) + "." + std::to_string(version->minor) + " v" +
         std::to_string(version->release) + "\n";
    t += report.as_comment_block("# ");
    t += root_node(c, k, fps.value());
    t += camera_node("Camera2", c, k, -200, -200);
    t += "set N_cam [stack 0]\n";
    if (input.lens) {
      t += render_camera_node("Camera2", c, o, -200, -100);
      t += "set N_render_cam [stack 0]\n";
    }
    // Moving objects: an Axis per object, keyed as the camera is, for cards and geometry to be parented to.
    for (std::size_t i = 0; i < c.objects.size(); ++i) {
      DccCamera path = c;
      path.frames = c.objects[i].frames;
      auto keys = nuke_curves(path);
      if (!keys.ok()) {
        return keys.error();
      }
      t += "Axis2 {\n inputs 0\n rot_order " + std::string(kRotationOrder) + "\n";
      t += " translate " + triple(keys.value().frames, keys.value().position, c.linear_keys) + "\n";
      t += " rotate " + triple(keys.value().frames, keys.value().rotation, c.linear_keys) + "\n";
      t += " name " + nuke_node_name("object_" + c.objects[i].name) + "\n";
      t += " label \"LibreCam moving object: " + std::to_string(c.objects[i].points.size()) + " points\"\n";
      t += at(-400 - 120 * static_cast<int>(i), -200) + "}\n";
      t += "set N_object_" + std::to_string(i) + " [stack 0]\n";
    }

    // The locators: one shape (a sphere, a cube, a cylinder or a card, picked on the group) moved to every point by a
    // TransformGeo, all in one group, so there are no axes in the viewer and one knob sizes them all.
    std::vector<std::pair<std::string, Eigen::Vector3d>> spots;
    if (!(settings.is_object() && settings.value("locators", true) == false)) {
      for (const auto& [track_id, p] : c.points) {
        spots.emplace_back("track_" + std::to_string(track_id), p);
      }
    }
    for (const ExportGeometry& g : input.geometry) {
      if (g.vertices.empty() || g.triangles.empty()) {  // a locator proxy: a spot of its own
        const Eigen::Matrix4d m = dcc_object_matrix(c, g.world_from_local);
        spots.emplace_back(nuke_node_name(g.name), Eigen::Vector3d(m(0, 3), m(1, 3), m(2, 3)));
      }
    }
    int layers = 0;
    if (!spots.empty()) {
      t += "Group {\n inputs 0\n name LibreCam_locators\n label \"[value shape] x [value size]\"\n";
      t += " addUserKnob {20 LibreCam l LibreCam}\n";
      t += " addUserKnob {7 size l \"locator size\" R 0 1}\n size " + num(locator_size(c)) + "\n";
      t += " addUserKnob {4 shape l shape M {Sphere Cube Cylinder Card}}\n";
      t += at(0, -200) + "}\n";
      // Switch: input 0 is the sphere, so it is pushed last.
      t += " Card2 {\n  inputs 0\n  name shape_card\n }\n";
      t += " Cylinder {\n  inputs 0\n  radius 0.5\n  height 1\n  name shape_cylinder\n }\n";
      t += " Cube {\n  inputs 0\n  name shape_cube\n }\n";
      t += " Sphere {\n  inputs 0\n  radius 0.5\n  name shape_sphere\n }\n";
      t += " Switch {\n  inputs 4\n  which {{parent.shape}}\n  name shape_switch\n }\n";
      t += " TransformGeo {\n  uniform_scale {{parent.size}}\n  name shape_size\n }\n";
      t += " set N_shape [stack 0]\n";
      for (std::size_t i = 0; i < spots.size(); ++i) {
        if (i > 0) {
          t += " push $N_shape\n";
        }
        const Eigen::Vector3d& p = spots[i].second;
        t += " TransformGeo {\n  translate {" + num(p[0]) + " " + num(p[1]) + " " + num(p[2]) + "}\n  name " +
             spots[i].first + "\n }\n";
      }
      t += " Scene {\n  inputs " + std::to_string(spots.size()) + "\n  name locators\n }\n";
      t += " Output {\n  name Output1\n }\nend_group\n";
      t += "set N_locators [stack 0]\n";
      ++layers;
    }

    // The ground and the proxies: the classic system reads geometry from files, so each object is an OBJ in the
    // export folder (its vertices in Nuke's axes) read by a ReadGeo2 by its full path, all in one group.
    std::vector<ExportFile> objects;
    std::string reads;
    std::size_t meshes = 0;
    for (const ExportGeometry& g : input.geometry) {
      if (g.vertices.empty() || g.triangles.empty()) {
        continue;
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
      reads += " ReadGeo2 {\n  inputs 0\n  file " + nuke_file(full_path(input, file)) + "\n  name " + nuke_node_name(g.name) +
               "\n }\n";
      ++meshes;
    }
    if (meshes > 0) {
      t += "Group {\n inputs 0\n name LibreCam_geometry\n label \"ground and proxies\"\n" + at(150, -200) + "}\n";
      t += reads;
      t += " Scene {\n  inputs " + std::to_string(meshes) + "\n  name geometry\n }\n";
      t += " Output {\n  name Output1\n }\nend_group\n";
      t += "set N_geometry [stack 0]\n";
      ++layers;
      report.warnings.emplace_back("The ground and the proxies are OBJ files in the export folder (" +
                                   full_path(input, export_file_name(input, "geo_<name>.obj", "_geo_<name>.obj")) +
                                   "), read by full path in the LibreCam_geometry group.");
    }
    // Everything the render sees, in one Scene.
    if (layers > 0) {
      t += spots.empty() ? "" : "push $N_locators\n";
      t += meshes > 0 ? "push $N_geometry\n" : "";
    }
    t += "Scene {\n inputs " + std::to_string(layers) + "\n name LibreCam_scene\n" + at(0, -50) + "}\n";
    t += "set N_scene [stack 0]\n";
    t += render_setup(input, c, o, "ScanlineRender", k.frames.front(), k.frames.back());

    ExportResult result;
    result.report = std::move(report);
    result.files.push_back(ExportFile{.name = export_file_name(input, "scene.nk", ".nk"), .bytes = std::move(t)});
    result.files.push_back(dcc_check_file(input, c, id(), "LibreCam_camera"));
    for (ExportFile& f : objects) {
      result.files.push_back(std::move(f));
    }
    return result;
  }
};

// Nuke 15 and later have a 3D system built on USD. Its scene is the USD export (camera, a locator for each point, the
// ground and the proxies on a layer of their own), imported by a GeoImport node by its full path; the solved camera
// is a node of its own, and the render and the lens are set up as for the classic system with ScanlineRender2.
class Nuke15Exporter final : public Exporter {
 public:
  [[nodiscard]] std::string id() const override {
    return "nuke15";
  }
  [[nodiscard]] std::string title() const override {
    return "Nuke: the new USD-based 3D system, Nuke 15 and later (USD + .nk, unverified)";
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
    nlohmann::json usd_settings = settings.is_object() ? settings : nlohmann::json::object();
    usd_settings.erase("overscan");
    auto stage = usd.find("usd")->run(input, usd_settings);
    if (!stage.ok()) {
      return stage.error();
    }
    const auto fps = fps_of(settings);
    if (!fps.ok()) {
      return fps.error();
    }
    auto baked = bake_dcc_camera(input, DccApp::kMaya, settings);
    if (!baked.ok()) {
      return Error{baked.error().message};
    }
    const DccCamera& c = baked.value();
    const auto curves = nuke_curves(c);
    if (!curves.ok()) {
      return curves.error();
    }
    const NukeCurves& k = curves.value();
    const auto margins = overscan_setting(settings, c.width, c.height, input.overscan);
    if (!margins.ok()) {
      return margins.error();
    }
    const Overscan& o = margins.value();
    const std::string stage_file = full_path(input, export_file_name(input, "camera.usda", ".usda"));

    ExportReport report = make_report(input, id());
    report.target = "Nuke 15 and later, the USD-based 3D system (unverified)";
    report.target_verified = false;
    report.warnings.emplace_back(
        "No scene saved by Nuke's new 3D system has been compared with this script: GeoImport, Camera4 (the new 3D "
        "system's camera) and ScanlineRender2 are written from the documentation. If a node does not load, import " + stage_file +
        " with a GeoImport node by hand.");
    report.warnings.emplace_back(
        "In the imported stage the camera is /LibreCam/camera, a locator for each point is under /LibreCam/locators "
        "and the ground and the proxies are under /LibreCam/geometry; the solved camera is also the node "
        "LibreCam_camera, which the render uses.");
    report.warnings.emplace_back(
        "The scale of a solve is arbitrary unless a survey constraint fixed it (estimated).");
    lens_warnings(input, o, report);

    std::string t = "#! LibreCam export for Nuke 15+, new 3D system (unverified syntax)\n";
    t += "version 15.0 v1\n";
    t += report.as_comment_block("# ");
    t += root_node(c, k, fps.value());
    t += camera_node("Camera4", c, k, -200, -200);
    t += "set N_cam [stack 0]\n";
    if (input.lens) {
      t += render_camera_node("Camera4", c, o, -200, -100);
      t += "set N_render_cam [stack 0]\n";
    }
    t += "GeoImport {\n inputs 0\n file " + nuke_file(stage_file) + "\n name LibreCam_stage\n" + at(0, -200) + "}\n";
    t += "set N_scene [stack 0]\n";
    t += render_setup(input, c, o, "ScanlineRender2", k.frames.front(), k.frames.back());

    ExportResult result;
    result.report = std::move(report);
    result.files.push_back(ExportFile{.name = export_file_name(input, "scene.nk", "_nuke15.nk"), .bytes = std::move(t)});
    result.files.push_back(dcc_check_file(input, c, id(), "LibreCam_camera"));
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
