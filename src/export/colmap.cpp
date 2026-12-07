#include "librecam/export/colmap.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>

#include "camera_io.hpp"

namespace librecam {

namespace {

using camera_io::num;

constexpr const char* kDefaultPattern = "frame.####.png";

/// One camera of the model: the pinhole the images of some frames are described by.
struct PinholeKey {
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  auto operator<=>(const PinholeKey&) const = default;
};

Eigen::Vector4d qvec_of(const Sophus::SE3d& camera_from_world) {
  Eigen::Quaterniond q = camera_from_world.unit_quaternion();
  if (q.w() < 0.0) {
    q.coeffs() = -q.coeffs();
  }
  return {q.w(), q.x(), q.y(), q.z()};
}

std::vector<std::string> lines_of(std::string_view text) {
  std::vector<std::string> out;
  std::istringstream in{std::string(text)};
  for (std::string line; std::getline(in, line);) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    out.push_back(std::move(line));
  }
  return out;
}

bool skip(const std::string& line) {
  const auto first = line.find_first_not_of(" \t");
  return first == std::string::npos || line[first] == '#';
}

Error bad_line(const char* file, std::size_t index, const std::string& why) {
  return Error{std::string(file) + " line " + std::to_string(index + 1) + ": " + why};
}

class ColmapExporter final : public Exporter {
 public:
  [[nodiscard]] std::string id() const override {
    return "colmap";
  }
  [[nodiscard]] std::string title() const override {
    return "COLMAP sparse model (cameras, images, points3D; for Gaussian Splatting and NeRF trainers)";
  }
  [[nodiscard]] std::vector<std::string> extensions() const override {
    return {"txt"};
  }

  [[nodiscard]] Result<ExportResult> run(const ExportInput& input, const nlohmann::json& settings) const override {
    const Project& p = *input.project;
    auto s = camera_io::parse_settings(settings, /*default_cg=*/false);
    if (!s.ok()) {
      return Error{s.error().message};
    }
    std::string pattern = kDefaultPattern;
    if (settings.is_object()) {
      if (settings.contains("image_pattern")) {
        const nlohmann::json& v = settings["image_pattern"];
        if (!v.is_string() || v.get<std::string>().empty() ||
            v.get<std::string>().find('#') == std::string::npos) {
          return Error{"The image pattern must be a file name with a run of # for the frame number."};
        }
        pattern = v.get<std::string>();
        if (pattern.find_first_of(" \t\n\r") != std::string::npos) {
          return Error{"COLMAP image names cannot hold spaces."};
        }
      }
    }
    if (p.camera.image_width <= 0 || p.camera.image_height <= 0 || !(p.camera.fx > 0.0) || !(p.camera.fy > 0.0)) {
      return Error{"The camera has no usable image size and focal length."};
    }
    auto poses = camera_io::selected_poses(p, s.value());
    if (!poses.ok()) {
      return Error{poses.error().message};
    }

    // With a lens the model describes the undistorted, overscanned plate.
    const bool lens = static_cast<bool>(input.lens);
    Overscan o;
    if (lens) {
      auto margins = overscan_setting(settings, p.camera.image_width, p.camera.image_height, input.overscan);
      if (!margins.ok()) {
        return margins.error();
      }
      o = margins.value();
    }
    const int width = p.camera.image_width + o.left + o.right;
    const int height = p.camera.image_height + o.top + o.bottom;
    const double aspect = p.camera.fy / p.camera.fx;

    // Cameras: one, or one per distinct pinhole on a zoom.
    std::map<PinholeKey, int> camera_ids;
    std::map<int, int> camera_of_frame;
    std::map<int, PinholeKey> pinhole_of_frame;
    for (const FramePose& fp : poses.value()) {
      const double fx = input.zoom.frames.empty() ? p.camera.fx : input.zoom.at(fp.frame);
      const PinholeKey key{.fx = fx, .fy = fx * aspect, .cx = p.camera.cx + o.left, .cy = p.camera.cy + o.top};
      const auto [it, added] = camera_ids.try_emplace(key, static_cast<int>(camera_ids.size()) + 1);
      camera_of_frame[fp.frame] = it->second;
      pinhole_of_frame[fp.frame] = key;
    }
    std::string cameras = "# Camera list with one line of data per camera:\n";
    cameras += "#   CAMERA_ID, MODEL, WIDTH, HEIGHT, PARAMS[]\n";
    cameras += "# Number of cameras: " + std::to_string(camera_ids.size()) + "\n";
    std::vector<std::pair<int, PinholeKey>> ordered;
    for (const auto& [key, cid] : camera_ids) {
      ordered.emplace_back(cid, key);
    }
    std::ranges::sort(ordered, {}, &std::pair<int, PinholeKey>::first);
    for (const auto& [cid, k] : ordered) {
      // COLMAP's pixel centres are half a pixel on from LibreCam's.
      cameras += std::to_string(cid) + " PINHOLE " + std::to_string(width) + " " + std::to_string(height) + " " +
                 num(k.fx) + " " + num(k.fy) + " " + num(k.cx + 0.5) + " " + num(k.cy + 0.5) + "\n";
    }

    // Which points go in: solved, selected.
    const std::set<int> wanted(input.tracker_ids.begin(), input.tracker_ids.end());
    std::map<int, Eigen::Vector3d> point_of_track;
    for (const PointEntry& pe : p.points) {
      if (wanted.empty() || wanted.contains(pe.track_id)) {
        point_of_track[pe.track_id] = pe.position;
      }
    }

    // The observations per frame, undistorted through the lens when there is one.
    struct Obs {
      Eigen::Vector2d uv;  ///< LibreCam pixel coordinates in the described image.
      int track_id = 0;
    };
    std::map<int, std::vector<Obs>> obs_of_frame;
    int dropped = 0;
    for (const Track& t : p.tracks) {
      if (!point_of_track.contains(t.id) || t.weight <= 0.0) {
        continue;
      }
      for (const Observation& ob : t.observations) {
        const auto pin = pinhole_of_frame.find(ob.frame);
        if (pin == pinhole_of_frame.end()) {
          continue;
        }
        Eigen::Vector2d uv = ob.uv;
        if (lens) {
          const auto per = input.lens_params_by_frame.find(ob.frame);
          const std::vector<double>& params = per != input.lens_params_by_frame.end() ? per->second : input.lens_params;
          // The plate's own pinhole (no overscan) takes the observation to normalised coordinates.
          const double fx = pin->second.fx;
          const double fy = pin->second.fy;
          const Vec2 distorted((ob.uv.x() - p.camera.cx) / fx, (ob.uv.y() - p.camera.cy) / fy);
          Vec2 undistorted = Vec2::Zero();
          if (params.size() != static_cast<std::size_t>(input.lens->parameter_count()) ||
              !input.lens->undistort(params.data(), distorted, undistorted)) {
            ++dropped;
            continue;
          }
          uv = Eigen::Vector2d(fx * undistorted.x() + pin->second.cx, fy * undistorted.y() + pin->second.cy);
        } else {
          uv = Eigen::Vector2d(ob.uv.x() + o.left, ob.uv.y() + o.top);
        }
        obs_of_frame[ob.frame].push_back(Obs{.uv = uv, .track_id = t.id});
      }
    }

    // Images, and each point's track as (image, index) pairs; the error is the RMS deviation in the described image.
    std::map<int, std::vector<std::pair<int, int>>> track_of_point;
    std::map<int, std::pair<double, int>> error_of_point;
    std::string images = "# Image list with two lines of data per image:\n";
    images += "#   IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME\n";
    images += "#   POINTS2D[] as (X, Y, POINT3D_ID)\n";
    images += "# Number of images: " + std::to_string(poses.value().size()) + "\n";
    int image_id = 0;
    for (const FramePose& fp : poses.value()) {
      ++image_id;
      const Eigen::Vector4d q = qvec_of(fp.camera_from_world);
      const Eigen::Vector3d t = fp.camera_from_world.translation();
      images += std::to_string(image_id) + " " + num(q[0]) + " " + num(q[1]) + " " + num(q[2]) + " " + num(q[3]) + " " +
                num(t[0]) + " " + num(t[1]) + " " + num(t[2]) + " " + std::to_string(camera_of_frame[fp.frame]) + " " +
                colmap_image_name(pattern, fp.frame) + "\n";
      std::string row;
      int index = 0;
      const PinholeKey& k = pinhole_of_frame[fp.frame];
      for (const Obs& ob : obs_of_frame[fp.frame]) {
        row += (row.empty() ? "" : " ") + num(ob.uv.x() + 0.5) + " " + num(ob.uv.y() + 0.5) + " " +
               std::to_string(ob.track_id);
        track_of_point[ob.track_id].emplace_back(image_id, index++);
        const Eigen::Vector3d c = fp.camera_from_world * point_of_track[ob.track_id];
        if (c.z() > 0.0) {
          const Eigen::Vector2d proj(k.fx * c.x() / c.z() + k.cx, k.fy * c.y() / c.z() + k.cy);
          auto& [sum, n] = error_of_point[ob.track_id];
          sum += (proj - ob.uv).squaredNorm();
          ++n;
        }
      }
      images += row + "\n";
    }

    std::string points = "# 3D point list with one line of data per point:\n";
    points += "#   POINT3D_ID, X, Y, Z, R, G, B, ERROR, TRACK[] as (IMAGE_ID, POINT2D_IDX)\n";
    std::string body;
    int written = 0;
    int unseen = 0;
    for (const auto& [track_id, xyz] : point_of_track) {
      const auto track = track_of_point.find(track_id);
      if (track == track_of_point.end()) {
        ++unseen;
        continue;
      }
      const auto& [sum, n] = error_of_point[track_id];
      body += std::to_string(track_id) + " " + num(xyz[0]) + " " + num(xyz[1]) + " " + num(xyz[2]) + " 128 128 128 " +
              num(n > 0 ? std::sqrt(sum / n) : 0.0);
      for (const auto& [img, idx] : track->second) {
        body += " " + std::to_string(img) + " " + std::to_string(idx);
      }
      body += "\n";
      ++written;
    }
    points += "# Number of points: " + std::to_string(written) + "\n" + body;

    ExportReport report = make_report(input, id());
    report.target = "COLMAP text model";
    report.target_verified = false;
    report.warnings.emplace_back(
        "The image names follow the pattern " + pattern +
        "; the images must be written with those names into the dataset's images folder.");
    if (lens) {
      report.warnings.emplace_back(
          "The cameras are pinholes for the plate undistorted with this export's undistort STMap at " +
          std::to_string(width) + " x " + std::to_string(height) + " (overscan " + std::to_string(o.left) + ", " +
          std::to_string(o.top) + ", " + std::to_string(o.right) + ", " + std::to_string(o.bottom) +
          " px). Feed the trainer those undistorted images, not the plate.");
    }
    if (dropped > 0) {
      report.warnings.emplace_back(std::to_string(dropped) +
                                   " observations lie outside the lens's valid region and were left out.");
    }
    if (unseen > 0) {
      report.warnings.emplace_back(std::to_string(unseen) +
                                   " solved points have no observation in the exported frames and were left out.");
    }
    report.warnings.emplace_back("Point colours are a flat grey: the trainer's own initialisation should colour them.");
    report.warnings.emplace_back(
        "The three files keep COLMAP's fixed names (cameras.txt, images.txt, points3D.txt) whatever the export is "
        "called: write it into a folder of its own.");

    ExportResult result;
    result.report = std::move(report);
    result.files.push_back(ExportFile{.name = "cameras.txt", .bytes = std::move(cameras)});
    result.files.push_back(ExportFile{.name = "images.txt", .bytes = std::move(images)});
    result.files.push_back(ExportFile{.name = "points3D.txt", .bytes = std::move(points)});
    return result;
  }
};

}  // namespace

std::string colmap_image_name(std::string_view pattern, int frame) {
  const auto first = pattern.find('#');
  if (first == std::string_view::npos) {
    return std::string(pattern);
  }
  auto last = pattern.find_first_not_of('#', first);
  if (last == std::string_view::npos) {
    last = pattern.size();
  }
  const std::size_t width = last - first;
  std::string digits = std::to_string(std::abs(frame));
  if (digits.size() < width) {
    digits.insert(0, width - digits.size(), '0');
  }
  if (frame < 0) {
    digits.insert(0, 1, '-');
  }
  return std::string(pattern.substr(0, first)) + digits + std::string(pattern.substr(last));
}

Result<ColmapModel> read_colmap_text(std::string_view cameras, std::string_view images, std::string_view points) {
  ColmapModel m;
  const auto cam_lines = lines_of(cameras);
  for (std::size_t i = 0; i < cam_lines.size(); ++i) {
    if (skip(cam_lines[i])) {
      continue;
    }
    std::istringstream in(cam_lines[i]);
    ColmapCamera c;
    if (!(in >> c.id >> c.model >> c.width >> c.height)) {
      return bad_line("cameras.txt", i, "expected CAMERA_ID MODEL WIDTH HEIGHT PARAMS");
    }
    for (double v = 0.0; in >> v;) {
      c.params.push_back(v);
    }
    m.cameras[c.id] = std::move(c);
  }

  const auto img_lines = lines_of(images);
  for (std::size_t i = 0; i < img_lines.size(); ++i) {
    if (skip(img_lines[i])) {
      continue;
    }
    std::istringstream in(img_lines[i]);
    ColmapImage im;
    Eigen::Vector4d& q = im.qvec;
    Eigen::Vector3d& t = im.tvec;
    if (!(in >> im.id >> q[0] >> q[1] >> q[2] >> q[3] >> t[0] >> t[1] >> t[2] >> im.camera_id >> im.name)) {
      return bad_line("images.txt", i, "expected IMAGE_ID QW QX QY QZ TX TY TZ CAMERA_ID NAME");
    }
    if (i + 1 >= img_lines.size()) {
      return bad_line("images.txt", i, "the line of 2D points is missing");
    }
    ++i;  // the 2D points line, which may be empty
    std::istringstream pts(img_lines[i]);
    double x = 0.0;
    double y = 0.0;
    long long pid = 0;
    while (pts >> x >> y >> pid) {
      im.points2d.emplace_back(x, y);
      im.point3d_ids.push_back(pid);
    }
    if (!m.cameras.contains(im.camera_id)) {
      return bad_line("images.txt", i - 1, "camera " + std::to_string(im.camera_id) + " is not in cameras.txt");
    }
    m.images[im.id] = std::move(im);
  }

  const auto pt_lines = lines_of(points);
  for (std::size_t i = 0; i < pt_lines.size(); ++i) {
    if (skip(pt_lines[i])) {
      continue;
    }
    std::istringstream in(pt_lines[i]);
    ColmapPoint pt;
    if (!(in >> pt.id >> pt.xyz[0] >> pt.xyz[1] >> pt.xyz[2] >> pt.rgb[0] >> pt.rgb[1] >> pt.rgb[2] >> pt.error)) {
      return bad_line("points3D.txt", i, "expected POINT3D_ID X Y Z R G B ERROR TRACK");
    }
    int img = 0;
    int idx = 0;
    while (in >> img >> idx) {
      const auto it = m.images.find(img);
      if (it == m.images.end() || idx < 0 || static_cast<std::size_t>(idx) >= it->second.points2d.size()) {
        return bad_line("points3D.txt", i, "the track names an image or 2D point that does not exist");
      }
      pt.track.emplace_back(img, idx);
    }
    m.points[pt.id] = std::move(pt);
  }
  return m;
}

Status register_colmap_exporter(ExporterRegistry& registry) {
  return registry.add(std::make_unique<ColmapExporter>());
}

}  // namespace librecam
