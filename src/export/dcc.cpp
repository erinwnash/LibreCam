#include "librecam/export/dcc.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>
#include <set>

#include "camera_io.hpp"
#include "dcc_emit.hpp"

namespace librecam {

namespace {

constexpr double kFullTurn = 360.0;
constexpr double kHalfTurn = 180.0;

/// Two sets of angles give the same rotation; the one nearest the previous frame's, with each angle unwrapped so
/// interpolation takes the short way.
Eigen::Vector3d nearest_angles(const Eigen::Vector3d& first, const Eigen::Vector3d& prev) {
  const Eigen::Vector3d second(first[0] + kHalfTurn, (first[1] >= 0.0 ? kHalfTurn : -kHalfTurn) - first[1],
                               first[2] + kHalfTurn);
  const auto unwrapped = [&](Eigen::Vector3d v) {
    for (int a = 0; a < 3; ++a) {
      while (v[a] - prev[a] > kHalfTurn) {
        v[a] -= kFullTurn;
      }
      while (v[a] - prev[a] < -kHalfTurn) {
        v[a] += kFullTurn;
      }
    }
    return v;
  };
  const Eigen::Vector3d u1 = unwrapped(first);
  const Eigen::Vector3d u2 = unwrapped(second);
  return (u1 - prev).norm() <= (u2 - prev).norm() ? u1 : u2;
}
constexpr double kCentreTolerancePx = 1e-6;

const char* target_of(DccApp app) {
  switch (app) {
    case DccApp::kBlender:
      return "Blender Python API";
    case DccApp::kMaya:
      return "Maya MEL";
    case DccApp::kHoudini:
      return "Houdini Python API";
  }
  return "";
}

const char* file_of(DccApp app) {
  switch (app) {
    case DccApp::kBlender:
      return "import_camera_blender.py";
    case DccApp::kMaya:
      return "import_camera_maya.mel";
    case DccApp::kHoudini:
      return "import_camera_houdini.py";
  }
  return "";
}

std::string lens_note_of(const ExportInput& input) {
  if (!input.lens) {
    return "No lens model: the camera is an ideal pinhole.";
  }
  std::string note = "Lens model " + std::string(input.lens->id()) + " version " +
                     std::to_string(input.lens->version()) + " (";
  for (int i = 0; i < input.lens->parameter_count(); ++i) {
    const auto idx = static_cast<std::size_t>(i);
    note += (i == 0 ? "" : ", ") + std::string(input.lens->parameter_meta(i).name) + "=" +
            camera_io::num(idx < input.lens_params.size() ? input.lens_params[idx] : 0.0);
  }
  note +=
      "). The package does not render this distortion; undistort the plate with the STMaps "
      "from the lens exporter.";
  return note;
}

class DccExporter final : public Exporter {
 public:
  explicit DccExporter(DccApp app) : app_(app) {}

  [[nodiscard]] std::string id() const override {
    return to_string(app_);
  }
  [[nodiscard]] std::string title() const override {
    return std::string("Import script for ") + to_string(app_);
  }
  [[nodiscard]] std::vector<std::string> extensions() const override {
    return {app_ == DccApp::kMaya ? "mel" : "py"};
  }
  [[nodiscard]] Result<ExportResult> run(const ExportInput& input,
                                         const nlohmann::json& settings) const override {
    auto cam = bake_dcc_camera(input, app_, settings);
    if (!cam.ok()) {
      return Error{cam.error().message};
    }
    ExportResult result;
    result.report.target = target_of(app_);
    result.report.target_verified = false;
    result.report.warnings.emplace_back(
        "This script has not been run inside the application; check the camera against the plate "
        "before relying on it.");
    const bool centred = std::abs(cam.value().principal_offset_x_px) < kCentreTolerancePx &&
                         std::abs(cam.value().principal_offset_y_px) < kCentreTolerancePx;
    if (!centred && app_ != DccApp::kBlender) {
      result.report.warnings.emplace_back(
          "The principal point is off centre, and this script does not apply it: the camera is "
          "centred, so tracked points drift towards the edges.");
    }

    ExportReport report = make_report(input, id());
    report.target = result.report.target;
    report.target_verified = false;
    report.warnings.insert(report.warnings.end(), result.report.warnings.begin(),
                           result.report.warnings.end());
    const std::string prefix = app_ == DccApp::kMaya ? "// " : "# ";
    const std::string header = report.as_comment_block(prefix);
    const std::string note = lens_note_of(input);
    std::string text;
    switch (app_) {
      case DccApp::kBlender:
        text = emit_blender(cam.value(), header, note);
        break;
      case DccApp::kMaya:
        text = emit_maya(cam.value(), header, note);
        break;
      case DccApp::kHoudini:
        text = emit_houdini(cam.value(), header, note);
        break;
    }
    result.files.push_back(ExportFile{.name = export_file_name(input, file_of(app_), std::string("_") + to_string(app_) +
                                                                        (app_ == DccApp::kMaya ? ".mel" : ".py")),
                                      .bytes = std::move(text)});
    if (app_ == DccApp::kBlender) {
      result.files.push_back(dcc_check_file(input, cam.value(), id(), "LibreCam"));
    }
    return result;
  }

 private:
  DccApp app_;
};

}  // namespace

const char* to_string(DccApp app) {
  switch (app) {
    case DccApp::kBlender:
      return "blender";
    case DccApp::kMaya:
      return "maya";
    case DccApp::kHoudini:
      return "houdini";
  }
  return "unknown";
}

const char* dcc_rotation_order(DccApp app) {
  // Blender's "XYZ" Euler and the "xyz" rotate order of the other two all apply X first, which as
  // a product of rotations is Rz * Ry * Rx.
  (void)app;
  return "ZYX";
}

Eigen::Matrix3d dcc_world_from_native(DccApp app, char up_axis) {
  // The world comes levelled (Session::export_to): +Y up, or +Z up when asked for. Only a package whose up is the
  // other axis needs a turn, the quarter circle about X that keeps the ground at the bottom.
  const bool package_z_up = app == DccApp::kBlender;
  const bool world_z_up = up_axis == 'z';
  Eigen::Matrix3d m = Eigen::Matrix3d::Identity();
  if (package_z_up && !world_z_up) {  // Y up to Z up: (x, y, z) -> (x, -z, y)
    m << 1, 0, 0, 0, 0, -1, 0, 1, 0;
  } else if (!package_z_up && world_z_up) {  // Z up to Y up: (x, y, z) -> (x, z, -y)
    m << 1, 0, 0, 0, 0, 1, 0, -1, 0;
  }
  return m;
}

Eigen::Matrix4d dcc_object_matrix(const DccCamera& camera, const Eigen::Matrix4d& world_from_local) {
  Eigen::Matrix4d out = Eigen::Matrix4d::Identity();
  out.topLeftCorner<3, 3>() = camera.scale * (camera.world * world_from_local.topLeftCorner<3, 3>());
  out.topRightCorner<3, 1>() = camera.scale * (camera.world * world_from_local.topRightCorner<3, 1>());
  return out;
}

Result<DccCamera> bake_dcc_camera(const ExportInput& input, DccApp app,
                                  const nlohmann::json& settings) {
  const Project& p = *input.project;
  auto s = camera_io::parse_settings(settings, /*default_cg=*/true);
  if (!s.ok()) {
    return Error{s.error().message};
  }
  double scale = 1.0;
  if (settings.is_object() && settings.contains("scale")) {
    if (!settings["scale"].is_number() || !(settings["scale"].get<double>() > 0.0) ||
        !std::isfinite(settings["scale"].get<double>())) {
      return Error{"The scale must be a positive number."};
    }
    scale = settings["scale"].get<double>();
  }
  bool linear_keys = true;
  if (settings.is_object() && settings.contains("keys")) {
    const nlohmann::json& k = settings["keys"];
    if (!k.is_string() || (k.get<std::string>() != "linear" && k.get<std::string>() != "spline")) {
      return Error{"The keys setting must be \"linear\" or \"spline\"."};
    }
    linear_keys = k.get<std::string>() == "linear";
  }
  if (p.camera.image_width <= 0 || p.camera.image_height <= 0 || !(p.camera.fx > 0.0) ||
      !(p.camera.fy > 0.0)) {
    return Error{"The camera has no usable image size and focal length."};
  }
  if (!(input.filmback.width_mm() > 0.0)) {
    return Error{"The sensor width is needed to give the focal length in millimetres."};
  }
  auto poses = camera_io::selected_poses(p, s.value());
  if (!poses.ok()) {
    return Error{poses.error().message};
  }

  DccCamera cam;
  cam.app = app;
  cam.width = p.camera.image_width;
  cam.height = p.camera.image_height;
  cam.sensor_width_mm = input.filmback.width_mm();
  cam.focal_mm = p.camera.fx * cam.sensor_width_mm / cam.width;
  // Both focal lengths stay exact for non-square pixels: the sensor height absorbs the ratio.
  cam.sensor_height_mm = cam.focal_mm * cam.height / p.camera.fy;
  // The lens centre is in pixel-index units (pixel i is centred on i), so the middle of the image is (width - 1) / 2
  // there; the packages measure from the image's edge, where the middle is width / 2.
  cam.principal_offset_x_px = p.camera.cx + 0.5 - cam.width / 2.0;
  cam.principal_offset_y_px = p.camera.cy + 0.5 - cam.height / 2.0;

  const Eigen::Matrix3d world = dcc_world_from_native(app, input.up_axis);
  cam.world = world;
  cam.scale = scale;
  cam.linear_keys = linear_keys;
  const std::string order = dcc_rotation_order(app);
  for (const FramePose& fp : poses.value()) {
    const Eigen::Vector3d pos = camera_io::position(fp.camera_from_world);
    const Eigen::Matrix3d r = world * camera_io::orientation(fp.camera_from_world, /*cg=*/true);
    auto angles = euler_degrees(r, order);
    if (!angles.ok()) {
      return Error{angles.error().message};
    }
    DccFrame f{.frame = fp.frame,
               .position = scale * (world * pos),
               .rotation_deg = angles.value(),
               .focal_mm = input.zoom.frames.empty() ? cam.focal_mm
                                                     : input.zoom.at(fp.frame) * cam.sensor_width_mm / cam.width};
    if (!cam.frames.empty()) {
      f.rotation_deg = nearest_angles(angles.value(), cam.frames.back().rotation_deg);
    }
    cam.frames.push_back(f);
  }

  const std::set<int> wanted(input.tracker_ids.begin(), input.tracker_ids.end());
  for (const int id : wanted) {
    if (std::ranges::none_of(p.points, [&](const PointEntry& e) { return e.track_id == id; })) {
      return Error{"Tracker " + std::to_string(id) + " has no solved 3D point to export."};
    }
  }
  for (const PointEntry& e : p.points) {
    if (wanted.empty() || wanted.contains(e.track_id)) {
      cam.points.emplace_back(e.track_id, scale * (world * e.position));
    }
  }
  // Moving objects: a package point is scale * world * (R x + t), so the node turns by world * R and moves to
  // scale * world * t, and the points under it are scale * x (the scale is in the points, the node is unscaled).
  std::set<int> frames_kept;
  for (const DccFrame& f : cam.frames) {
    frames_kept.insert(f.frame);
  }
  for (const ExportMovingObject& m : input.moving_objects) {
    DccMovingObject obj;
    obj.name = m.name;
    for (const auto& [frame, wfo] : m.world_from_object) {
      if (!frames_kept.contains(frame)) {
        continue;  // outside the frames exported
      }
      const Eigen::Matrix3d r = world * wfo.topLeftCorner<3, 3>();
      auto angles = euler_degrees(r, order);
      if (!angles.ok()) {
        return Error{angles.error().message};
      }
      DccFrame f{.frame = frame,
                 .position = scale * (world * Eigen::Vector3d(wfo.topRightCorner<3, 1>())),
                 .rotation_deg = angles.value()};
      if (!obj.frames.empty()) {
        f.rotation_deg = nearest_angles(angles.value(), obj.frames.back().rotation_deg);
      }
      obj.frames.push_back(f);
    }
    for (const auto& [id, x] : m.points) {
      obj.points.emplace_back(id, scale * x);
    }
    if (!obj.frames.empty()) {
      cam.objects.push_back(std::move(obj));
    }
  }
  return cam;
}

ExportFile dcc_check_file(const ExportInput& input, const DccCamera& camera, const std::string& exporter_id,
                          const std::string& camera_name) {
  constexpr std::size_t kMaxFrames = 12;
  constexpr std::size_t kMaxPoints = 60;
  const Project& p = *input.project;
  std::map<int, Vec3> world;
  for (const PointEntry& e : p.points) {
    world[e.track_id] = e.position;
  }
  std::map<int, const Sophus::SE3d*> pose_of;
  for (const FramePose& fp : p.poses) {
    pose_of[fp.frame] = &fp.camera_from_world;
  }
  nlohmann::json frames = nlohmann::json::array();
  const std::size_t n = camera.frames.size();
  const std::size_t step = std::max<std::size_t>(1, (n + kMaxFrames - 1) / kMaxFrames);
  for (std::size_t i = 0; i < n; i += step) {
    const int frame = camera.frames[i].frame;
    const auto pose = pose_of.find(frame);
    if (pose == pose_of.end()) {
      continue;
    }
    nlohmann::json rows = nlohmann::json::array();
    for (const auto& [id, at] : camera.points) {
      const auto w = world.find(id);
      if (w == world.end()) {
        continue;
      }
      const Vec3 c = *pose->second * w->second;
      if (!(c.z() > 1e-6)) {
        continue;
      }
      // Pixels from the image's top-left corner: LibreCam's pixel i is centred on i, so add half a pixel.
      const double x = p.camera.fx * c.x() / c.z() + p.camera.cx + 0.5;
      const double y = p.camera.fy * c.y() / c.z() + p.camera.cy + 0.5;
      if (x < 0.0 || y < 0.0 || x > p.camera.image_width || y > p.camera.image_height) {
        continue;
      }
      rows.push_back({id, at[0], at[1], at[2], x, y});
      if (rows.size() >= kMaxPoints) {
        break;
      }
    }
    frames.push_back({{"frame", frame}, {"points", std::move(rows)}});
  }
  const nlohmann::json doc = {{"format", "librecam.export_check"},
                              {"version", 1},
                              {"exporter", exporter_id},
                              {"camera", camera_name},
                              {"width", camera.width},
                              {"height", camera.height},
                              {"note", "points: [track id, x, y, z in the package's axes, expected x, y in pixels from "
                                       "the top-left corner of the plate]"},
                              {"frames", std::move(frames)}};
  return ExportFile{.name = export_file_name(input, "check_" + exporter_id + ".json", "_" + exporter_id + "_check.json"),
                    .bytes = doc.dump(1) + "\n",
                    .sidecar = true};
}

Status register_dcc_exporters(ExporterRegistry& registry) {
  for (const DccApp app : {DccApp::kBlender, DccApp::kMaya, DccApp::kHoudini}) {
    if (registry.find(to_string(app)) != nullptr) {
      return Error{"The script exporters are already registered."};
    }
  }
  for (const DccApp app : {DccApp::kBlender, DccApp::kMaya, DccApp::kHoudini}) {
    if (const Status s = registry.add(std::make_unique<DccExporter>(app)); !s.ok()) {
      return s;
    }
  }
  return ok_status();
}

}  // namespace librecam
