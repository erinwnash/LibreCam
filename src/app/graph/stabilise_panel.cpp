#include "graph/stabilise_panel.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <numbers>
#include <system_error>
#include <utility>

namespace librecam {

namespace {

namespace fs = std::filesystem;

constexpr std::size_t kMinPairs = 2;

std::string frame_path(const std::string& pattern, int frame) {
  std::string out(pattern.size() + 32, '\0');
  // NOLINTNEXTLINE(cert-err33-c,clang-diagnostic-format-nonliteral): the pattern is the user's.
  const int n = std::snprintf(out.data(), out.size(), pattern.c_str(), frame);
  out.resize(n > 0 ? static_cast<std::size_t>(n) : 0);
  return out;
}

bool has_frame_number(const std::string& pattern) {
  return pattern.find('%') != std::string::npos && frame_path(pattern, 7) != frame_path(pattern, 8);
}

Intrinsics intrinsics_of(const Project& p) {
  return Intrinsics{.fx = p.camera.fx, .fy = p.camera.fy, .cx = p.camera.cx, .cy = p.camera.cy};
}

double rms(const std::vector<Vec2>& a, const std::vector<Vec2>& b) {
  double sum = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    sum += (a[i] - b[i]).squaredNorm();
  }
  return a.empty() ? 0.0 : std::sqrt(sum / static_cast<double>(a.size()));
}

}  // namespace

StabilisePanelModel::StabilisePanelModel(Project project, std::vector<int> ids,
                                         const PathFilterStrengths& strengths)
    : project_(std::move(project)),
      ids_(std::move(ids)),
      strengths_(strengths),
      registry_(std::make_unique<NodeRegistry>()) {
  register_v1_nodes(*registry_);
}

Result<StabilisePanelModel> StabilisePanelModel::create(const Project& project,
                                                        const PathFilterStrengths& strengths,
                                                        std::vector<int> stabilising_ids) {
  if (project.poses.size() < 2 || project.camera.image_width <= 0 ||
      project.camera.image_height <= 0) {
    return Error{"The project has no solved camera path to stabilise from."};
  }
  if (stabilising_ids.empty()) {
    stabilising_ids = select_stabilising_points(project, 5);
  }
  std::erase_if(stabilising_ids, [&](int id) {
    return std::ranges::none_of(project.points,
                                [&](const PointEntry& pt) { return pt.track_id == id; });
  });
  if (stabilising_ids.empty()) {
    return Error{"No tracked point can serve as a stabilising point in this solved shot."};
  }
  StabilisePanelModel model(project, std::move(stabilising_ids), strengths);
  model.recompute();
  return model;
}

void StabilisePanelModel::set_strengths(const PathFilterStrengths& strengths) {
  strengths_ = strengths;
  recompute();
}

std::size_t StabilisePanelModel::index_of(int frame) const {
  const auto it = std::ranges::lower_bound(frames_, frame);
  return it != frames_.end() && *it == frame ? static_cast<std::size_t>(it - frames_.begin())
                                             : frames_.size();
}

void StabilisePanelModel::recompute() {
  std::vector<FramePose> poses = project_.poses;
  std::ranges::sort(poses, {}, &FramePose::frame);
  frames_.clear();
  std::vector<Sophus::SE3d> cameras;
  for (const FramePose& p : poses) {
    frames_.push_back(p.frame);
    cameras.push_back(p.camera_from_world);
  }
  filtered_ = filter_path(frames_, cameras, ZoomCurve{}, strengths_);

  const Intrinsics k = intrinsics_of(project_);
  const Vec2 centre(project_.camera.image_width / 2.0, project_.camera.image_height / 2.0);
  params_.assign(frames_.size(), StabiliseParams{});
  before_px_.assign(frames_.size(), 0.0);
  after_px_.assign(frames_.size(), 0.0);

  for (std::size_t i = 0; i < frames_.size(); ++i) {
    std::vector<Vec2> seen;    // where the plate shows the points
    std::vector<Vec2> target;  // where the filtered path would put them
    for (const int id : ids_) {
      const auto pt = std::ranges::find_if(project_.points,
                                           [&](const PointEntry& e) { return e.track_id == id; });
      if (pt == project_.points.end()) {
        continue;
      }
      const auto a = project(Pose{cameras[i]}, k, pt->position);
      const auto b = project(Pose{filtered_.cameras[i]}, k, pt->position);
      if (a && b) {
        seen.push_back(*a);
        target.push_back(*b);
      }
    }
    if (seen.size() < kMinPairs) {
      continue;
    }
    // Rigid fit p_target = R p_seen + t, then the node's own form T(p) = R(p + d - c) + c, so
    // d = R^T (t - c) + c.
    Eigen::Matrix<double, 2, Eigen::Dynamic> from(2, static_cast<Eigen::Index>(seen.size()));
    Eigen::Matrix<double, 2, Eigen::Dynamic> to(2, static_cast<Eigen::Index>(seen.size()));
    for (std::size_t j = 0; j < seen.size(); ++j) {
      from.col(static_cast<Eigen::Index>(j)) = seen[j];
      to.col(static_cast<Eigen::Index>(j)) = target[j];
    }
    const Eigen::Matrix3d m = Eigen::umeyama(from, to, false);
    const Eigen::Matrix2d rot = m.topLeftCorner<2, 2>();
    const Vec2 t = m.topRightCorner<2, 1>();
    const Vec2 d = rot.transpose() * (t - centre) + centre;
    params_[i] =
        StabiliseParams{.dx = d.x(),
                        .dy = d.y(),
                        .roll_deg = std::atan2(rot(1, 0), rot(0, 0)) * 180.0 / std::numbers::pi,
                        .valid = true};

    std::vector<Vec2> corrected;
    corrected.reserve(seen.size());
    for (const Vec2& p : seen) {
      corrected.emplace_back(rot * (p + d - centre) + centre);
    }
    before_px_[i] = rms(seen, target);
    after_px_[i] = rms(corrected, target);
  }
}

StabiliseParams StabilisePanelModel::params_for_frame(int frame) const {
  const std::size_t i = index_of(frame);
  return i < params_.size() ? params_[i] : StabiliseParams{};
}

nlohmann::json StabilisePanelModel::node_params(int frame) const {
  const StabiliseParams p = params_for_frame(frame);
  return {{"dx", p.dx}, {"dy", p.dy}, {"roll_deg", p.roll_deg}};
}

double StabilisePanelModel::residual_px(int frame, bool corrected) const {
  const std::size_t i = index_of(frame);
  if (i >= params_.size()) {
    return 0.0;
  }
  return corrected ? after_px_[i] : before_px_[i];
}

Result<ImageFrame> StabilisePanelModel::preview(const ImageFrame& source, int frame) const {
  if (!params_for_frame(frame).valid) {
    return Error{"Frame " + std::to_string(frame) + " is not on the solved path."};
  }
  NodeRegistry reg = *registry_;
  NodeType input;
  input.name = "plate";
  input.outputs = {PortSpec{.name = "out", .type = "image"}};
  input.eval = [&source](const nlohmann::json&, const std::map<std::string, GraphValue>&) {
    return Result<std::map<std::string, GraphValue>>(
        std::map<std::string, GraphValue>{{"out", image_value(source)}});
  };
  reg.add(std::move(input));
  Graph g(reg);
  if (const Status s = g.add_node({.id = "plate", .type = "plate", .params = {}}); !s.ok()) {
    return Error{s.error().message};
  }
  if (const Status s =
          g.add_node({.id = "stabilise", .type = "stabilize", .params = node_params(frame)});
      !s.ok()) {
    return Error{s.error().message};
  }
  if (const Status s = g.connect(
          {.from_node = "plate", .from_port = "out", .to_node = "stabilise", .to_port = "in"});
      !s.ok()) {
    return Error{s.error().message};
  }
  const auto out = g.evaluate("stabilise");
  if (!out.ok()) {
    return Error{out.error().message};
  }
  return *std::any_cast<ImagePtr>(out.value().at("out").data);
}

Result<int> StabilisePanelModel::export_plates(const std::string& input_pattern,
                                               const std::string& output_pattern, int first,
                                               int last) const {
  if (!has_frame_number(input_pattern) || !has_frame_number(output_pattern)) {
    return Error{"Both file patterns need a frame number, such as plate.%04d.exr."};
  }
  if (last < first) {
    return Error{"The last frame comes before the first."};
  }
  for (int f = first; f <= last; ++f) {
    if (!params_for_frame(f).valid) {
      return Error{"Frame " + std::to_string(f) +
                   " is not on the solved path; nothing was written."};
    }
  }
  std::error_code ec;
  fs::create_directories(fs::path(frame_path(output_pattern, first)).parent_path(), ec);
  if (ec) {
    return Error{"Cannot create the output folder: " + ec.message()};
  }
  int written = 0;
  for (int f = first; f <= last; ++f) {
    Graph g(*registry_);
    const std::string out_path = frame_path(output_pattern, f);
    const Status added = g.add_node(
        {.id = "read",
         .type = "read",
         .params = {{"path", input_pattern}, {"frame", f}}});  // the run, then the frame in it
    if (!added.ok()) {
      return Error{added.error().message};
    }
    if (!g.add_node({.id = "stabilise", .type = "stabilize", .params = node_params(f)}).ok() ||
        !g.add_node({.id = "write", .type = "write", .params = {{"path", out_path}}}).ok() ||
        !g.connect(
              {.from_node = "read", .from_port = "out", .to_node = "stabilise", .to_port = "in"})
             .ok() ||
        !g.connect(
              {.from_node = "stabilise", .from_port = "out", .to_node = "write", .to_port = "in"})
             .ok()) {
      return Error{"Could not build the export graph."};
    }
    const auto result = g.evaluate("write");
    if (!result.ok()) {
      return Error{"Frame " + std::to_string(f) + ": " + result.error().message};
    }
    ++written;
  }
  return written;
}

}  // namespace librecam
