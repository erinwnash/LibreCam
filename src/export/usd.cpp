#include "librecam/export/usd.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <sstream>

#include "camera_io.hpp"
#include "librecam/export/dcc.hpp"

namespace librecam {

namespace {

constexpr double kMmPerPixelUnit = 1.0;
constexpr double kDefaultFps = 24.0;
constexpr double kNearClip = 0.01;
constexpr double kFarClip = 100000.0;

using camera_io::num;

std::string vec3(const Eigen::Vector3d& v) {
  return "(" + num(v[0]) + ", " + num(v[1]) + ", " + num(v[2]) + ")";
}

/// USD multiplies row vectors, so the matrix is the transpose of the usual column-vector one.
std::string matrix_row_major(const Eigen::Matrix4d& m) {
  std::string t = "(";
  for (int row = 0; row < 4; ++row) {
    t += row == 0 ? "(" : ", (";
    for (int col = 0; col < 4; ++col) {
      t += (col == 0 ? "" : ", ") + num(m(col, row));
    }
    t += ")";
  }
  return t + ")";
}

std::string quoted(const std::string& s) {
  std::string out = "\"";
  for (const char c : s) {
    if (c == '"' || c == '\\') {
      out += '\\';
    }
    out += c == '\n' ? ' ' : c;
  }
  return out + "\"";
}

// The ground and the proxies: an Xform each (its own pivot, in the package's axes), with a Mesh under it unless it
// is a locator. USD's default orientation is right-handed: anticlockwise faces are the front.
std::string geometry_text(const ExportInput& input, const DccCamera& c) {
  if (input.geometry.empty()) {
    return {};
  }
  std::string t = "\n    def Xform \"geometry\"\n    {\n";
  for (const ExportGeometry& g : input.geometry) {
    t += "        def Xform " + quoted(g.name) + "\n        {\n";
    t += "            matrix4d xformOp:transform = " + matrix_row_major(dcc_object_matrix(c, g.world_from_local)) + "\n";
    t += "            uniform token[] xformOpOrder = [\"xformOp:transform\"]\n";
    t += "            custom string librecam:kind = " + quoted(g.kind) + "\n";
    if (!g.vertices.empty() && !g.triangles.empty()) {
      t += "            def Mesh \"mesh\"\n            {\n";
      t += "                uniform token subdivisionScheme = \"none\"\n";
      t += "                point3f[] points = [";
      for (std::size_t i = 0; i < g.vertices.size(); ++i) {
        t += (i == 0 ? "" : ", ") + vec3(g.vertices[i]);
      }
      t += "]\n                int[] faceVertexCounts = [";
      for (std::size_t i = 0; i < g.triangles.size(); ++i) {
        t += i == 0 ? "3" : ", 3";
      }
      t += "]\n                int[] faceVertexIndices = [";
      for (std::size_t i = 0; i < g.triangles.size(); ++i) {
        const auto& tri = g.triangles[i];
        t += (i == 0 ? "" : ", ") + std::to_string(tri[0]) + ", " + std::to_string(tri[1]) + ", " + std::to_string(tri[2]);
      }
      t += "]\n            }\n";
    }
    t += "        }\n";
  }
  return t + "    }\n";
}

class UsdExporter final : public Exporter {
 public:
  [[nodiscard]] std::string id() const override {
    return "usd";
  }
  [[nodiscard]] std::string title() const override {
    return "USD (.usda text)";
  }
  [[nodiscard]] std::vector<std::string> extensions() const override {
    return {"usda"};
  }

  [[nodiscard]] Result<ExportResult> run(const ExportInput& input,
                                         const nlohmann::json& settings) const override {
    // The Y-up, camera-looks-down--z baking is the one the Maya script uses.
    auto cam = bake_dcc_camera(input, DccApp::kMaya, settings);
    if (!cam.ok()) {
      return Error{cam.error().message};
    }
    double fps = kDefaultFps;
    if (settings.is_object() && settings.contains("fps")) {
      if (!settings["fps"].is_number() || !(settings["fps"].get<double>() > 0.0) ||
          !std::isfinite(settings["fps"].get<double>())) {
        return Error{"The frame rate must be a positive number."};
      }
      fps = settings["fps"].get<double>();
    }
    const DccCamera& c = cam.value();

    ExportReport report = make_report(input, id());
    report.target = "USD 1.0 text (usda), checked by the project's own reader only";
    report.target_verified = false;
    report.warnings.emplace_back(
        "The scale of a solve is arbitrary unless a survey constraint fixed it: the units are "
        "metres in name only (librecam:scale_state = estimated).");
    report.warnings.emplace_back(
        "The file was written, not validated by a USD library. Run tools/gate/usd_reader_check.py "
        "where the usd-core Python package is installed.");

    std::string t = "#usda 1.0\n(\n";
    t += "    defaultPrim = \"LibreCam\"\n";
    t += "    upAxis = \"Y\"\n    metersPerUnit = " + num(meters_per_unit(project_units(*input.project))) + "\n";
    t += "    startTimeCode = " + std::to_string(c.frames.front().frame) + "\n";
    t += "    endTimeCode = " + std::to_string(c.frames.back().frame) + "\n";
    t += "    timeCodesPerSecond = " + num(fps) + "\n";
    t += "    doc = \"Camera and tracked points from LibreCam.";
    for (const std::string& line : report.to_lines()) {
      std::string safe = line;
      std::ranges::replace(safe, '"', '\'');
      t += " " + safe;
    }
    t += "\"\n)\n\n";
    t += "def Xform \"LibreCam\"\n{\n";
    t += "    def Camera \"camera\"\n    {\n";
    t += "        token projection = \"perspective\"\n";
    t += "        float focalLength = " + num(c.focal_mm) + "\n";
    if (dcc_focal_animated(c)) {  // a zoom: the frame's own focal length, the default above for readers that want one
      t += "        float focalLength.timeSamples = {\n";
      for (const DccFrame& f : c.frames) {
        t += "            " + std::to_string(f.frame) + ": " + num(f.focal_mm) + ",\n";
      }
      t += "        }\n";
    }
    t += "        float horizontalAperture = " + num(c.sensor_width_mm) + "\n";
    t += "        float verticalAperture = " + num(c.sensor_height_mm) + "\n";
    // The aperture offsets move the frame, so the optical axis meets the image on the other side.
    t += "        float horizontalApertureOffset = " +
         num(-c.principal_offset_x_px * c.sensor_width_mm / c.width * kMmPerPixelUnit) + "\n";
    t += "        float verticalApertureOffset = " +
         num(c.principal_offset_y_px * c.sensor_height_mm / c.height * kMmPerPixelUnit) + "\n";
    t += "        float2 clippingRange = (" + num(kNearClip) + ", " + num(kFarClip) + ")\n";
    t += "        matrix4d xformOp:transform.timeSamples = {\n";
    for (const DccFrame& f : c.frames) {
      auto r = rotation_from_euler(f.rotation_deg, dcc_rotation_order(c.app));
      if (!r.ok()) {
        return Error{r.error().message};
      }
      Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
      m.topLeftCorner<3, 3>() = r.value();
      m.topRightCorner<3, 1>() = f.position;
      t += "            " + std::to_string(f.frame) + ": " + matrix_row_major(m) + ",\n";
    }
    t += "        }\n";
    t += "        uniform token[] xformOpOrder = [\"xformOp:transform\"]\n";
    t += "        custom string librecam:scale_state = \"estimated\"\n";
    t += "        custom string librecam:filmback_state = " +
         quoted(to_string(input.filmback.state())) + "\n";
    if (input.lens) {
      t += "        custom string librecam:lens_model = " + quoted(std::string(input.lens->id())) +
           "\n";
      t += "        custom int librecam:lens_model_version = " +
           std::to_string(input.lens->version()) + "\n";
      t += "        custom string librecam:lens_provenance = " +
           quoted(to_string(input.lens_provenance)) + "\n";
      std::string names;
      std::string values;
      std::string flags;
      for (int i = 0; i < input.lens->parameter_count(); ++i) {
        const auto idx = static_cast<std::size_t>(i);
        const bool estimated = idx >= input.lens_estimated.size() || input.lens_estimated[idx];
        names += (i == 0 ? "" : ", ") + quoted(std::string(input.lens->parameter_name(i)));
        values += (i == 0 ? "" : ", ") +
                  num(idx < input.lens_params.size() ? input.lens_params[idx] : 0.0);
        flags += (i == 0 ? "" : ", ") + std::string(estimated ? "1" : "0");
      }
      t += "        custom string[] librecam:lens_param_names = [" + names + "]\n";
      t += "        custom double[] librecam:lens_params = [" + values + "]\n";
      t += "        custom int[] librecam:lens_param_estimated = [" + flags + "]\n";
    }
    t += "    }\n\n";

    t += "    def Points \"points\"\n    {\n";
    t += "        point3f[] points = [";
    std::string ids;
    for (std::size_t i = 0; i < c.points.size(); ++i) {
      t += (i == 0 ? "" : ", ") + vec3(c.points[i].second);
      ids += (i == 0 ? "" : ", ") + std::to_string(c.points[i].first);
    }
    t += "]\n";
    t += "        float[] widths = [";
    for (std::size_t i = 0; i < c.points.size(); ++i) {
      t += i == 0 ? "0.05" : ", 0.05";
    }
    t += "]\n";
    t += "        custom int[] librecam:trackIds = [" + ids + "]\n";
    t += "    }\n";
    // A locator for each point ("locators": false leaves them out), on a layer of its own; the proxy geometry is on
    // another (geometry_text).
    if (!(settings.is_object() && settings.value("locators", true) == false) && !c.points.empty()) {
      t += "\n    def Xform \"locators\"\n    {\n";
      for (const auto& [track_id, p] : c.points) {
        t += "        def Xform \"track_" + std::to_string(track_id) + "\"\n        {\n";
        t += "            double3 xformOp:translate = " + vec3(p) + "\n";
        t += "            uniform token[] xformOpOrder = [\"xformOp:translate\"]\n";
        t += "            custom int librecam:trackId = " + std::to_string(track_id) + "\n";
        t += "        }\n";
      }
      t += "    }\n";
    }
    t += geometry_text(input, c);
    t += "}\n";

    ExportResult result;
    result.report = std::move(report);
    result.files.push_back(ExportFile{.name = export_file_name(input, "camera.usda", ".usda"), .bytes = std::move(t)});
    return result;
  }
};

// ---- reader -------------------------------------------------------------------------------

std::string_view trim(std::string_view s) {
  while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r')) {
    s.remove_prefix(1);
  }
  while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r')) {
    s.remove_suffix(1);
  }
  return s;
}

/// Every number in `text`, in order.
std::vector<double> numbers_in(std::string_view text) {
  std::vector<double> out;
  const std::string owned(text);
  const char* p = owned.c_str();
  while (*p != '\0') {
    char* end = nullptr;
    const double v = std::strtod(p, &end);
    if (end == p) {
      ++p;
    } else {
      out.push_back(v);
      p = end;
    }
  }
  return out;
}

std::string string_value(std::string_view line) {
  const std::size_t a = line.find('"');
  const std::size_t b = line.rfind('"');
  return a == std::string_view::npos || b <= a ? std::string()
                                               : std::string(line.substr(a + 1, b - a - 1));
}

}  // namespace

Status register_usd_exporter(ExporterRegistry& registry) {
  return registry.add(std::make_unique<UsdExporter>());
}

Result<UsdScene> read_usda(std::string_view text) {
  if (text.substr(0, 10) != "#usda 1.0\n") {
    return Error{"Not a usda file: the first line must be \"#usda 1.0\"."};
  }
  UsdScene scene;
  std::istringstream in{std::string(text)};
  std::string raw;
  bool in_samples = false;
  bool seen_points = false;
  bool in_geometry = false;  // past the camera and points: what follows is the ground and the proxies
  bool in_locators = false;  // the locator for each point
  while (std::getline(in, raw)) {
    const std::string_view line = trim(raw);
    const auto value_after_eq = [&]() { return trim(line.substr(line.find('=') + 1)); };
    if (in_samples) {
      if (line == "}") {
        in_samples = false;
        continue;
      }
      const std::vector<double> n = numbers_in(line);
      if (n.size() != 17) {
        return Error{"A camera transform sample needs a time and 16 numbers."};
      }
      UsdCameraFrame f;
      f.time = n[0];
      for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
          f.world_from_camera(col, row) = n[1 + static_cast<std::size_t>(row * 4 + col)];
        }
      }
      scene.frames.push_back(f);
    } else if (line == "def Xform \"locators\"") {
      in_locators = true;
    } else if (line == "def Xform \"geometry\"") {
      in_locators = false;
      in_geometry = true;
    } else if (in_locators) {
      if (line.starts_with("def Xform ")) {
        scene.locators.push_back(UsdLocator{.name = string_value(line)});
      } else if (!scene.locators.empty() && line.starts_with("double3 xformOp:translate")) {
        const std::vector<double> n = numbers_in(value_after_eq());
        if (n.size() == 3) {
          scene.locators.back().position = Eigen::Vector3d(n[0], n[1], n[2]);
        }
      } else if (!scene.locators.empty() && line.starts_with("custom int librecam:trackId")) {
        scene.locators.back().track_id = static_cast<int>(numbers_in(value_after_eq()).at(0));
      }
    } else if (in_geometry) {
      if (line.starts_with("def Xform ")) {
        scene.geometry.push_back(UsdGeometry{.name = string_value(line)});
      } else if (scene.geometry.empty()) {
        continue;
      } else if (line.starts_with("matrix4d xformOp:transform =")) {
        const std::vector<double> n = numbers_in(value_after_eq());
        if (n.size() != 16) {
          return Error{"An object transform needs 16 numbers."};
        }
        for (int row = 0; row < 4; ++row) {
          for (int col = 0; col < 4; ++col) {
            scene.geometry.back().world_from_local(col, row) = n[static_cast<std::size_t>(row * 4 + col)];
          }
        }
      } else if (line.starts_with("custom string librecam:kind")) {
        scene.geometry.back().kind = string_value(line);
      } else if (line.starts_with("point3f[] points")) {
        const std::vector<double> n = numbers_in(value_after_eq());
        for (std::size_t i = 0; i + 2 < n.size(); i += 3) {
          scene.geometry.back().points.emplace_back(n[i], n[i + 1], n[i + 2]);
        }
      } else if (line.starts_with("int[] faceVertexIndices")) {
        for (const double v : numbers_in(value_after_eq())) {
          scene.geometry.back().face_vertex_indices.push_back(static_cast<int>(v));
        }
      }
    } else if (line.starts_with("upAxis")) {
      scene.up_axis = string_value(line);
    } else if (line.starts_with("metersPerUnit")) {
      scene.meters_per_unit = numbers_in(value_after_eq()).at(0);
    } else if (line.starts_with("float focalLength =")) {  // the default; a zoom's time samples are not read back
      scene.focal_length_mm = numbers_in(value_after_eq()).at(0);
    } else if (line.starts_with("float horizontalAperture =")) {
      scene.horizontal_aperture_mm = numbers_in(value_after_eq()).at(0);
    } else if (line.starts_with("float verticalAperture =")) {
      scene.vertical_aperture_mm = numbers_in(value_after_eq()).at(0);
    } else if (line.starts_with("float horizontalApertureOffset")) {
      scene.horizontal_offset_mm = numbers_in(value_after_eq()).at(0);
    } else if (line.starts_with("float verticalApertureOffset")) {
      scene.vertical_offset_mm = numbers_in(value_after_eq()).at(0);
    } else if (line.starts_with("matrix4d xformOp:transform.timeSamples")) {
      in_samples = true;
    } else if (line.starts_with("custom string librecam:lens_model =")) {
      scene.lens_model = string_value(line);
    } else if (line.starts_with("custom string librecam:scale_state")) {
      scene.scale_state = string_value(line);
    } else if (line.starts_with("point3f[] points")) {
      seen_points = true;
      const std::vector<double> n = numbers_in(value_after_eq());
      if (n.size() % 3 != 0) {
        return Error{"The points list is not a multiple of three numbers."};
      }
      for (std::size_t i = 0; i < n.size(); i += 3) {
        scene.points.emplace_back(n[i], n[i + 1], n[i + 2]);
      }
    } else if (line.starts_with("custom int[] librecam:trackIds")) {
      for (const double v : numbers_in(value_after_eq())) {
        scene.track_ids.push_back(static_cast<int>(v));
      }
    }
  }
  if (in_samples) {
    return Error{"The camera transform samples are not closed."};
  }
  if (scene.frames.empty() || !seen_points || scene.up_axis.empty()) {
    return Error{"The file lacks a camera path, a points list or an up axis."};
  }
  if (scene.track_ids.size() != scene.points.size()) {
    return Error{"The track id list and the points list differ in length."};
  }
  return scene;
}

}  // namespace librecam
