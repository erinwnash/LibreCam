#include <array>
#include <cmath>
#include <numbers>
#include <sstream>

#include "camera_io.hpp"

namespace librecam {

namespace {

constexpr double kDeg = 180.0 / std::numbers::pi;

bool valid_order(std::string_view order) {
  std::string sorted(order);
  std::ranges::sort(sorted);
  return sorted == "XYZ";
}

Eigen::Vector3d axis_of(char c) {
  return c == 'X' ? Eigen::Vector3d::UnitX()
                  : (c == 'Y' ? Eigen::Vector3d::UnitY() : Eigen::Vector3d::UnitZ());
}

double wrap(double a) {
  while (a > std::numbers::pi) {
    a -= 2.0 * std::numbers::pi;
  }
  while (a <= -std::numbers::pi) {
    a += 2.0 * std::numbers::pi;
  }
  return a;
}

constexpr int axis_index(char c) {
  return c == 'X' ? 0 : (c == 'Y' ? 1 : 2);
}

}  // namespace

Eigen::Vector3d unwrap_euler_toward(const Eigen::Vector3d& previous, const Eigen::Vector3d& angles) {
  Eigen::Vector3d out = angles;
  for (int axis = 0; axis < 3; ++axis) {
    while (out[axis] - previous[axis] > 180.0) {
      out[axis] -= 360.0;
    }
    while (out[axis] - previous[axis] < -180.0) {
      out[axis] += 360.0;
    }
  }
  return out;
}

Result<Eigen::Vector3d> euler_degrees(const Eigen::Matrix3d& rotation, std::string_view order) {
  if (!valid_order(order)) {
    return Error{"The rotation order must be a permutation of XYZ, such as ZXY."};
  }
  Eigen::Vector3d a =
      rotation.eulerAngles(axis_index(order[0]), axis_index(order[1]), axis_index(order[2]));
  if (std::abs(a[1]) >
      std::numbers::pi / 2.0) {  // the equivalent solution with a small middle angle
    a = Eigen::Vector3d(a[0] + std::numbers::pi,
                        (a[1] > 0.0 ? std::numbers::pi : -std::numbers::pi) - a[1],
                        a[2] + std::numbers::pi);
  }
  return Eigen::Vector3d(wrap(a[0]) * kDeg, wrap(a[1]) * kDeg, wrap(a[2]) * kDeg);
}

Result<Eigen::Matrix3d> rotation_from_euler(const Eigen::Vector3d& degrees,
                                            std::string_view order) {
  if (!valid_order(order)) {
    return Error{"The rotation order must be a permutation of XYZ, such as ZXY."};
  }
  Eigen::Matrix3d r = Eigen::Matrix3d::Identity();
  for (int i = 0; i < 3; ++i) {
    r = r * Eigen::AngleAxisd(degrees[i] / kDeg, axis_of(order[static_cast<std::size_t>(i)]))
                .toRotationMatrix();
  }
  return r;
}

namespace {

class ChanExporter final : public Exporter {
 public:
  [[nodiscard]] std::string id() const override {
    return "chan";
  }
  [[nodiscard]] std::string title() const override {
    return "CHAN camera file";
  }
  [[nodiscard]] std::vector<std::string> extensions() const override {
    return {"chan"};
  }
  [[nodiscard]] Result<ExportResult> run(const ExportInput& input,
                                         const nlohmann::json& settings) const override {
    auto s = camera_io::parse_settings(settings, /*default_cg=*/true);
    if (!s.ok()) {
      return Error{s.error().message};
    }
    std::string order = "ZXY";
    if (settings.is_object() && settings.contains("rotation_order")) {
      if (!settings["rotation_order"].is_string()) {
        return Error{"The rotation order must be text such as ZXY."};
      }
      order = settings["rotation_order"].get<std::string>();
    }
    if (!valid_order(order)) {
      return Error{"The rotation order must be a permutation of XYZ, such as ZXY."};
    }
    const Project& p = *input.project;
    if (p.camera.image_height <= 0 || !(p.camera.fy > 0.0)) {
      return Error{"The camera has no usable image height and focal length."};
    }
    auto poses = camera_io::selected_poses(p, s.value());
    if (!poses.ok()) {
      return Error{poses.error().message};
    }
    const double vfov = 2.0 * std::atan(p.camera.image_height / (2.0 * p.camera.fy)) * kDeg;
    std::string text;
    Eigen::Vector3d previous_angles = Eigen::Vector3d::Zero();
    bool have_previous = false;
    for (const FramePose& fp : poses.value()) {
      const Eigen::Vector3d pos = camera_io::position(fp.camera_from_world);
      auto angles =
          euler_degrees(camera_io::orientation(fp.camera_from_world, s.value().cg), order);
      if (!angles.ok()) {
        return Error{angles.error().message};
      }
      // Continuous from frame to frame: a camera never swings a whole turn between two frames.
      Eigen::Vector3d turned = angles.value();
      if (have_previous) {
        turned = unwrap_euler_toward(previous_angles, turned);
      }
      previous_angles = turned;
      have_previous = true;
      text += std::to_string(fp.frame);
      for (const double v : {pos[0], pos[1], pos[2], turned[0], turned[1], turned[2], vfov}) {
        text += " " + camera_io::num(v);
      }
      text += '\n';
    }
    ExportResult r;
    r.files.push_back(ExportFile{.name = export_file_name(input, "camera.chan", ".chan"), .bytes = std::move(text)});
    return r;
  }
};

}  // namespace

std::unique_ptr<Exporter> make_chan_exporter() {
  return std::make_unique<ChanExporter>();
}

Result<std::vector<CameraSample>> read_camera_chan(std::string_view text, bool cg_convention,
                                                   std::string_view rotation_order) {
  if (!valid_order(rotation_order)) {
    return Error{"The rotation order must be a permutation of XYZ, such as ZXY."};
  }
  std::vector<CameraSample> out;
  std::istringstream in{std::string(text)};
  std::string line;
  for (int number = 1; std::getline(in, line); ++number) {
    if (line.find_first_not_of(" \t\r") == std::string::npos ||
        line.find('#') != std::string::npos) {
      continue;
    }
    std::istringstream row(line);
    int frame = 0;
    std::array<double, 7> v{};
    row >> frame;
    for (double& x : v) {
      row >> x;
    }
    std::string extra;
    if (!row || (row >> extra)) {
      return Error{
          "Line " + std::to_string(number) +
          " is not a CHAN line: expected frame, 3 positions, 3 angles and a field of view."};
    }
    auto rot = rotation_from_euler(Eigen::Vector3d(v[3], v[4], v[5]), rotation_order);
    if (!rot.ok()) {
      return Error{rot.error().message};
    }
    out.push_back(CameraSample{.frame = frame,
                               .camera_from_world = camera_io::from_orientation(
                                   rot.value(), {v[0], v[1], v[2]}, cg_convention),
                               .vfov_deg = v[6]});
  }
  if (out.empty()) {
    return Error{"The CHAN file holds no frames."};
  }
  return out;
}

}  // namespace librecam
