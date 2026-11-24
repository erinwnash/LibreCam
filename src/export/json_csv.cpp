#include <array>
#include <cmath>
#include <set>
#include <sstream>

#include "camera_io.hpp"

namespace librecam {

std::unique_ptr<Exporter> make_chan_exporter();

namespace {

Eigen::Quaterniond quat_of(const Eigen::Matrix3d& r) {
  Eigen::Quaterniond q(r);
  q.normalize();
  if (q.w() < 0.0) {
    q.coeffs() = -q.coeffs();
  }
  return q;
}

class CsvExporter final : public Exporter {
 public:
  [[nodiscard]] std::string id() const override {
    return "csv";
  }
  [[nodiscard]] std::string title() const override {
    return "Camera path (CSV)";
  }
  [[nodiscard]] std::vector<std::string> extensions() const override {
    return {"csv"};
  }
  [[nodiscard]] Result<ExportResult> run(const ExportInput& input,
                                         const nlohmann::json& settings) const override {
    auto s = camera_io::parse_settings(settings, /*default_cg=*/false);
    if (!s.ok()) {
      return Error{s.error().message};
    }
    auto poses = camera_io::selected_poses(*input.project, s.value());
    if (!poses.ok()) {
      return Error{poses.error().message};
    }
    std::string text =
        std::string("# librecam camera path; convention=") + (s.value().cg ? "cg" : "native") +
        "; position and orientation of the camera in the world, quaternion w x y z\n";
    text += "frame,tx,ty,tz,qw,qx,qy,qz\n";
    for (const FramePose& fp : poses.value()) {
      const Eigen::Vector3d pos = camera_io::position(fp.camera_from_world);
      const Eigen::Quaterniond q =
          quat_of(camera_io::orientation(fp.camera_from_world, s.value().cg));
      text += std::to_string(fp.frame);
      for (const double v : {pos[0], pos[1], pos[2], q.w(), q.x(), q.y(), q.z()}) {
        text += "," + camera_io::num(v);
      }
      text += '\n';
    }
    ExportResult r;
    r.files.push_back(ExportFile{.name = export_file_name(input, "camera.csv", ".csv"), .bytes = std::move(text)});
    return r;
  }
};

class JsonExporter final : public Exporter {
 public:
  [[nodiscard]] std::string id() const override {
    return "json";
  }
  [[nodiscard]] std::string title() const override {
    return "Scene (JSON)";
  }
  [[nodiscard]] std::vector<std::string> extensions() const override {
    return {"json"};
  }
  [[nodiscard]] Result<ExportResult> run(const ExportInput& input,
                                         const nlohmann::json& settings) const override {
    auto s = camera_io::parse_settings(settings, /*default_cg=*/false);
    if (!s.ok()) {
      return Error{s.error().message};
    }
    const Project& p = *input.project;
    auto poses = camera_io::selected_poses(p, s.value());
    if (!poses.ok()) {
      return Error{poses.error().message};
    }
    nlohmann::json frames = nlohmann::json::array();
    for (const FramePose& fp : poses.value()) {
      const Eigen::Vector3d pos = camera_io::position(fp.camera_from_world);
      const Eigen::Quaterniond q =
          quat_of(camera_io::orientation(fp.camera_from_world, s.value().cg));
      frames.push_back({{"frame", fp.frame},
                        {"position", {pos[0], pos[1], pos[2]}},
                        {"rotation", {q.w(), q.x(), q.y(), q.z()}}});
    }
    std::set<int> wanted(input.tracker_ids.begin(), input.tracker_ids.end());
    for (const int id : wanted) {
      if (std::ranges::none_of(p.points, [&](const PointEntry& e) { return e.track_id == id; })) {
        return Error{"Tracker " + std::to_string(id) + " has no solved 3D point to export."};
      }
    }
    nlohmann::json points = nlohmann::json::array();
    for (const PointEntry& e : p.points) {
      if (wanted.empty() || wanted.contains(e.track_id)) {
        points.push_back(
            {{"id", e.track_id}, {"position", {e.position.x(), e.position.y(), e.position.z()}}});
      }
    }
    nlohmann::json report = make_report(input, "json").to_json();
    report.erase("files");
    const nlohmann::json doc = {
        {"format", "librecam.scene"},
        {"version", 1},
        {"conventions",
         {{"camera", s.value().cg ? "cg" : "native"},
          {"rotation", "quaternion [w, x, y, z] of the camera orientation in the world"},
          {"native", "camera looks down +z, +x right, +y down"},
          {"cg", "camera looks down -z, +x right, +y up"}}},
        {"camera",
         {{"image_width", p.camera.image_width},
          {"image_height", p.camera.image_height},
          {"fx", p.camera.fx},
          {"fy", p.camera.fy},
          {"cx", p.camera.cx},
          {"cy", p.camera.cy}}},
        {"frames", frames},
        {"points", points},
        {"report", report}};
    ExportResult r;
    r.files.push_back(ExportFile{.name = export_file_name(input, "scene.json", "_scene.json"), .bytes = doc.dump(2) + "\n"});
    return r;
  }
};

Result<double> parse_double(const std::string& s) {
  char* end = nullptr;
  const double v = std::strtod(s.c_str(), &end);
  if (s.empty() || end != s.c_str() + s.size() || !std::isfinite(v)) {
    return Error{"not a number: '" + s + "'"};
  }
  return v;
}

}  // namespace

Status register_basic_exporters(ExporterRegistry& registry) {
  if (registry.find("csv") != nullptr || registry.find("json") != nullptr ||
      registry.find("chan") != nullptr) {
    return Error{"The basic exporters are already registered."};
  }
  std::vector<std::unique_ptr<Exporter>> all;
  all.push_back(std::make_unique<JsonExporter>());
  all.push_back(std::make_unique<CsvExporter>());
  all.push_back(make_chan_exporter());
  for (std::unique_ptr<Exporter>& e : all) {
    if (const Status s = registry.add(std::move(e)); !s.ok()) {
      return s;
    }
  }
  return ok_status();
}

Result<std::vector<CameraSample>> read_camera_csv(std::string_view text) {
  std::vector<CameraSample> out;
  bool cg = false;
  bool seen_header = false;
  std::istringstream in{std::string(text)};
  std::string line;
  for (int number = 1; std::getline(in, line); ++number) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (line.empty()) {
      continue;
    }
    if (line[0] == '#') {
      cg = cg || line.find("convention=cg") != std::string::npos;
      continue;
    }
    if (!seen_header) {
      if (line != "frame,tx,ty,tz,qw,qx,qy,qz") {
        return Error{"Line " + std::to_string(number) + " is not the camera path header."};
      }
      seen_header = true;
      continue;
    }
    std::vector<std::string> cells;
    std::istringstream row(line);
    for (std::string c; std::getline(row, c, ',');) {
      cells.push_back(c);
    }
    if (cells.size() != 8) {
      return Error{"Line " + std::to_string(number) + " needs 8 values."};
    }
    std::array<double, 7> v{};
    for (int i = 0; i < 7; ++i) {
      auto d = parse_double(cells[static_cast<std::size_t>(i) + 1]);
      if (!d.ok()) {
        return Error{"Line " + std::to_string(number) + ": " + d.error().message};
      }
      v[i] = d.value();
    }
    Eigen::Quaterniond q(v[3], v[4], v[5], v[6]);
    if (q.norm() < 1e-9) {
      return Error{"Line " + std::to_string(number) + " has a zero orientation."};
    }
    q.normalize();
    int frame = 0;
    try {
      frame = std::stoi(cells[0]);
    } catch (const std::exception&) {
      return Error{"Line " + std::to_string(number) + " has no frame number."};
    }
    out.push_back(CameraSample{.frame = frame,
                               .camera_from_world = camera_io::from_orientation(
                                   q.toRotationMatrix(), {v[0], v[1], v[2]}, cg),
                               .vfov_deg = 0.0});
  }
  if (!seen_header || out.empty()) {
    return Error{"The CSV holds no camera path."};
  }
  return out;
}

Result<std::vector<CameraSample>> read_camera_json(std::string_view text) {
  const nlohmann::json j = nlohmann::json::parse(text, nullptr, false);
  if (!j.is_object() || !j.contains("frames") || !j["frames"].is_array()) {
    return Error{"The JSON is not a LibreCam scene: it has no frames."};
  }
  const bool cg =
      j.value("conventions", nlohmann::json::object()).value("camera", "native") == "cg";
  std::vector<CameraSample> out;
  for (const nlohmann::json& f : j["frames"]) {
    if (!f.is_object() || !f.contains("frame") || !f.contains("position") ||
        !f.contains("rotation") || !f["position"].is_array() || f["position"].size() != 3 ||
        !f["rotation"].is_array() || f["rotation"].size() != 4) {
      return Error{"A frame needs frame, position [3] and rotation [4]."};
    }
    const auto pos = f["position"].get<std::vector<double>>();
    const auto rot = f["rotation"].get<std::vector<double>>();
    Eigen::Quaterniond q(rot[0], rot[1], rot[2], rot[3]);
    if (q.norm() < 1e-9) {
      return Error{"A frame has a zero orientation."};
    }
    q.normalize();
    out.push_back(CameraSample{.frame = f["frame"].get<int>(),
                               .camera_from_world = camera_io::from_orientation(
                                   q.toRotationMatrix(), {pos[0], pos[1], pos[2]}, cg),
                               .vfov_deg = 0.0});
  }
  if (out.empty()) {
    return Error{"The scene holds no frames."};
  }
  return out;
}

}  // namespace librecam
