#include "view3d/alignment_tools.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>
#include <ranges>

namespace librecam {

namespace {

using nlohmann::json;

[[nodiscard]] double distance_2d(const LibreCam::Point2& a, const LibreCam::Point2& b) noexcept {
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return std::sqrt(dx * dx + dy * dy);
}

[[nodiscard]] LibreCam::DrawCommand make_line_cmd(const LibreCam::Point2& a,
                                                  const LibreCam::Point2& b,
                                                  std::string colour = "accent") {
  return LibreCam::DrawCommand{
      .kind = LibreCam::DrawKind::kLine,
      .a = a,
      .b = b,
      .colour = std::move(colour),
  };
}

[[nodiscard]] LibreCam::DrawCommand make_circle_cmd(const LibreCam::Point2& center, double radius,
                                                    std::string colour = "accent") {
  return LibreCam::DrawCommand{
      .kind = LibreCam::DrawKind::kCircle,
      .a = center,
      .radius = radius,
      .colour = std::move(colour),
  };
}

[[nodiscard]] LibreCam::DrawCommand make_label_cmd(const LibreCam::Point2& anchor, std::string text,
                                                   std::string colour = "accent") {
  return LibreCam::DrawCommand{
      .kind = LibreCam::DrawKind::kLabel,
      .a = anchor,
      .text = std::move(text),
      .colour = std::move(colour),
  };
}

[[nodiscard]] LibreCam::DrawCommand make_arrow_cmd(const LibreCam::Point2& from,
                                                   const LibreCam::Point2& to,
                                                   std::string colour = "accent") {
  return LibreCam::DrawCommand{
      .kind = LibreCam::DrawKind::kArrow,
      .a = from,
      .b = to,
      .colour = std::move(colour),
  };
}

[[nodiscard]] const FramePose* find_pose_for_frame(const Project& project, int frame) {
  for (const auto& p : project.poses) {
    if (p.frame == frame) {
      return &p;
    }
  }
  return project.poses.empty() ? nullptr : &project.poses.front();
}

[[nodiscard]] std::optional<Vec2> project_world_point(const Project& project, int frame,
                                                      const Vec3& pt_world) {
  const FramePose* pose = find_pose_for_frame(project, frame);
  if (!pose) {
    return std::nullopt;
  }
  const Pose cam_pose{.camera_from_world = pose->camera_from_world};
  const Intrinsics k{
      .fx = project.camera.fx,
      .fy = project.camera.fy,
      .cx = project.camera.cx,
      .cy = project.camera.cy,
  };
  return ::librecam::project(cam_pose, k, pt_world);
}

}  // namespace

// ---------------------------------------------------------------------------
// ApplyAlignmentCommand
// ---------------------------------------------------------------------------

ApplyAlignmentCommand::ApplyAlignmentCommand(
    std::vector<FramePose> before_poses, std::vector<FramePose> after_poses,
    std::vector<PointEntry> before_points, std::vector<PointEntry> after_points,
    nlohmann::json before_alignment, nlohmann::json after_alignment, nlohmann::json before_history,
    nlohmann::json after_history, SyncCallback sync_cb)
    : Command(Kind::kNone),
      before_poses_(std::move(before_poses)),
      after_poses_(std::move(after_poses)),
      before_points_(std::move(before_points)),
      after_points_(std::move(after_points)),
      before_alignment_(std::move(before_alignment)),
      after_alignment_(std::move(after_alignment)),
      before_history_(std::move(before_history)),
      after_history_(std::move(after_history)),
      sync_cb_(std::move(sync_cb)) {}

void ApplyAlignmentCommand::do_edit(Project& project) const {
  project.poses = after_poses_;
  project.points = after_points_;
  if (after_alignment_.is_null() || after_alignment_.empty()) {
    project.extra.erase("alignment");
  } else {
    project.extra["alignment"] = after_alignment_;
  }
  if (after_history_.is_null() || after_history_.empty()) {
    project.extra.erase("alignment_history");
  } else {
    project.extra["alignment_history"] = after_history_;
  }
  if (sync_cb_) {
    sync_cb_(true);
  }
}

void ApplyAlignmentCommand::undid_on(Project& project) const {
  project.poses = before_poses_;
  project.points = before_points_;
  if (before_alignment_.is_null() || before_alignment_.empty()) {
    project.extra.erase("alignment");
  } else {
    project.extra["alignment"] = before_alignment_;
  }
  if (before_history_.is_null() || before_history_.empty()) {
    project.extra.erase("alignment_history");
  } else {
    project.extra["alignment_history"] = before_history_;
  }
  if (sync_cb_) {
    sync_cb_(false);
  }
}

// ---------------------------------------------------------------------------
// SurveyPointsCommand
// ---------------------------------------------------------------------------

SurveyPointsCommand::SurveyPointsCommand(std::vector<SurveyPointEntry> before,
                                         std::vector<SurveyPointEntry> after,
                                         ApplyCallback apply_cb)
    : Command(Kind::kNone),
      before_(std::move(before)),
      after_(std::move(after)),
      apply_cb_(std::move(apply_cb)) {}

void SurveyPointsCommand::do_edit(Project& project) const {
  json arr = json::array();
  for (const auto& sp : after_) {
    arr.push_back({
        {"track_id", sp.track_id},
        {"position", {sp.position.x(), sp.position.y(), sp.position.z()}},
        {"sigma", sp.sigma},
        {"label", sp.label},
    });
  }
  project.extra["survey_points"] = arr;
  if (apply_cb_) {
    apply_cb_(after_);
  }
}

void SurveyPointsCommand::undid_on(Project& project) const {
  json arr = json::array();
  for (const auto& sp : before_) {
    arr.push_back({
        {"track_id", sp.track_id},
        {"position", {sp.position.x(), sp.position.y(), sp.position.z()}},
        {"sigma", sp.sigma},
        {"label", sp.label},
    });
  }
  project.extra["survey_points"] = arr;
  if (apply_cb_) {
    apply_cb_(before_);
  }
}

// ---------------------------------------------------------------------------
// DummyPlacementCommand
// ---------------------------------------------------------------------------

DummyPlacementCommand::DummyPlacementCommand(std::vector<Dummy> before, std::vector<Dummy> after,
                                             ApplyCallback apply_cb)
    : Command(Kind::kNone),
      before_(std::move(before)),
      after_(std::move(after)),
      apply_cb_(std::move(apply_cb)) {}

void DummyPlacementCommand::do_edit(Project& project) const {
  set_dummies(project, after_);
  if (apply_cb_) {
    apply_cb_(after_);
  }
}

void DummyPlacementCommand::undid_on(Project& project) const {
  set_dummies(project, before_);
  if (apply_cb_) {
    apply_cb_(before_);
  }
}

// ---------------------------------------------------------------------------
// AlignmentSpecCommand
// ---------------------------------------------------------------------------

AlignmentSpecCommand::AlignmentSpecCommand(AlignmentSpec before, AlignmentSpec after,
                                           ApplyCallback apply_cb)
    : Command(Kind::kNone),
      before_(std::move(before)),
      after_(std::move(after)),
      apply_cb_(std::move(apply_cb)) {}

void AlignmentSpecCommand::do_edit(Project& project) const {
  (void)project;
  if (apply_cb_) {
    apply_cb_(after_);
  }
}

void AlignmentSpecCommand::undid_on(Project& project) const {
  (void)project;
  if (apply_cb_) {
    apply_cb_(before_);
  }
}

// ---------------------------------------------------------------------------
// AlignmentOverlay Implementation
// ---------------------------------------------------------------------------

AlignmentOverlay::AlignmentOverlay(AlignmentTools* tools) : tools_(tools) {}

void AlignmentOverlay::draw(const LibreCam::OverlayContext& context,
                            std::vector<LibreCam::DrawCommand>& out) const {
  if (!tools_ || !tools_->project()) {
    return;
  }
  const Project& proj = *tools_->project();
  const int frame = context.frame;

  // 1. Horizon & Ground Plane Grid
  double horizon_y = 0.0;
  double horizon_roll = 0.0;
  if (tools_->compute_horizon_parameters(frame, horizon_y, horizon_roll)) {
    const double half_w = static_cast<double>(context.imageWidth) * 0.5;
    const double dy = std::tan(horizon_roll) * half_w;
    out.push_back(make_line_cmd(
        LibreCam::Point2{.x = 0.0, .y = horizon_y + dy},
        LibreCam::Point2{.x = static_cast<double>(context.imageWidth), .y = horizon_y - dy},
        "accent"));

    // Perspective vanishing lines converging to vanishing point
    const LibreCam::Point2 vp{.x = half_w, .y = horizon_y};
    constexpr int kGridLines = 4;
    for (int i = -kGridLines; i <= kGridLines; ++i) {
      const double ground_x = half_w + static_cast<double>(i) * (context.imageWidth / 6.0);
      out.push_back(make_line_cmd(
          vp, LibreCam::Point2{.x = ground_x, .y = static_cast<double>(context.imageHeight)},
          "muted"));
    }
  }

  // 2. Alignment Spec Points & Markers
  const AlignmentSpec& spec = tools_->spec();
  for (int tid : spec.ground_tracks) {
    if (const auto pt3d = tools_->find_dummy("dummy_none"); true) {
      // Look up track position in project
      for (const auto& pe : proj.points) {
        if (pe.track_id == tid) {
          if (const auto uv = project_world_point(proj, frame, pe.position)) {
            const LibreCam::Point2 pos{.x = uv->x(), .y = uv->y()};
            out.push_back(make_circle_cmd(pos, 8.0, "tracked"));
            out.push_back(make_label_cmd(LibreCam::Point2{.x = pos.x + 10.0, .y = pos.y - 10.0},
                                         std::format("G{}", tid), "tracked"));
          }
          break;
        }
      }
    }
  }

  if (spec.origin_track) {
    for (const auto& pe : proj.points) {
      if (pe.track_id == *spec.origin_track) {
        if (const auto uv = project_world_point(proj, frame, pe.position)) {
          const LibreCam::Point2 pos{.x = uv->x(), .y = uv->y()};
          out.push_back(make_circle_cmd(pos, 10.0, "warning"));
          out.push_back(make_line_cmd(LibreCam::Point2{.x = pos.x - 12.0, .y = pos.y},
                                      LibreCam::Point2{.x = pos.x + 12.0, .y = pos.y}, "warning"));
          out.push_back(make_line_cmd(LibreCam::Point2{.x = pos.x, .y = pos.y - 12.0},
                                      LibreCam::Point2{.x = pos.x, .y = pos.y + 12.0}, "warning"));
          out.push_back(make_label_cmd(LibreCam::Point2{.x = pos.x + 12.0, .y = pos.y - 12.0},
                                       "Origin (0,0,0)", "warning"));
        }
        break;
      }
    }
  }

  if (spec.x_axis_tracks) {
    std::optional<LibreCam::Point2> pt_a;
    std::optional<LibreCam::Point2> pt_b;
    for (const auto& pe : proj.points) {
      if (pe.track_id == spec.x_axis_tracks->first) {
        if (const auto uv = project_world_point(proj, frame, pe.position)) {
          pt_a = LibreCam::Point2{.x = uv->x(), .y = uv->y()};
        }
      } else if (pe.track_id == spec.x_axis_tracks->second) {
        if (const auto uv = project_world_point(proj, frame, pe.position)) {
          pt_b = LibreCam::Point2{.x = uv->x(), .y = uv->y()};
        }
      }
    }
    if (pt_a && pt_b) {
      out.push_back(make_arrow_cmd(*pt_a, *pt_b, "accent"));
      const LibreCam::Point2 mid{
          .x = (pt_a->x + pt_b->x) * 0.5 + 8.0,
          .y = (pt_a->y + pt_b->y) * 0.5 - 8.0,
      };
      out.push_back(make_label_cmd(mid, "+X Axis", "accent"));
    }
  }

  if (spec.scale) {
    std::optional<LibreCam::Point2> pt_a;
    std::optional<LibreCam::Point2> pt_b;
    for (const auto& pe : proj.points) {
      if (pe.track_id == spec.scale->track_a) {
        if (const auto uv = project_world_point(proj, frame, pe.position)) {
          pt_a = LibreCam::Point2{.x = uv->x(), .y = uv->y()};
        }
      } else if (pe.track_id == spec.scale->track_b) {
        if (const auto uv = project_world_point(proj, frame, pe.position)) {
          pt_b = LibreCam::Point2{.x = uv->x(), .y = uv->y()};
        }
      }
    }
    if (pt_a && pt_b) {
      out.push_back(make_line_cmd(*pt_a, *pt_b, "idle"));
      const LibreCam::Point2 mid{
          .x = (pt_a->x + pt_b->x) * 0.5 + 6.0,
          .y = (pt_a->y + pt_b->y) * 0.5 - 6.0,
      };
      out.push_back(make_label_cmd(mid, std::format("{:.2f} m", spec.scale->distance), "idle"));
    }
  }

  // 3. Dummy Objects Projected in 2D
  for (const auto& d : tools_->dummies()) {
    const Vec3 pos_w = d.world_from_dummy.translation();
    const auto center_uv = project_world_point(proj, frame, pos_w);
    if (!center_uv) {
      continue;
    }
    const LibreCam::Point2 center{.x = center_uv->x(), .y = center_uv->y()};

    if (d.kind == "locator") {
      out.push_back(make_circle_cmd(center, 7.0, "accent"));
      out.push_back(make_line_cmd(LibreCam::Point2{.x = center.x - 10.0, .y = center.y},
                                  LibreCam::Point2{.x = center.x + 10.0, .y = center.y}, "accent"));
      out.push_back(make_line_cmd(LibreCam::Point2{.x = center.x, .y = center.y - 10.0},
                                  LibreCam::Point2{.x = center.x, .y = center.y + 10.0}, "accent"));
      out.push_back(make_label_cmd(LibreCam::Point2{.x = center.x + 8.0, .y = center.y - 8.0},
                                   d.name, "accent"));
    } else if (d.kind == "plane") {
      const double hx = d.size.x() * 0.5;
      const double hz = d.size.z() * 0.5;
      const std::array<Vec3, 4> corners = {
          d.world_from_dummy * Vec3(-hx, 0.0, -hz),
          d.world_from_dummy * Vec3(hx, 0.0, -hz),
          d.world_from_dummy * Vec3(hx, 0.0, hz),
          d.world_from_dummy * Vec3(-hx, 0.0, hz),
      };
      std::vector<LibreCam::Point2> quad_uvs;
      quad_uvs.reserve(4);
      for (const auto& c : corners) {
        if (const auto uv = project_world_point(proj, frame, c)) {
          quad_uvs.push_back(LibreCam::Point2{.x = uv->x(), .y = uv->y()});
        }
      }
      if (quad_uvs.size() == 4) {
        for (std::size_t i = 0; i < 4; ++i) {
          out.push_back(make_line_cmd(quad_uvs[i], quad_uvs[(i + 1) % 4], "accent"));
        }
        out.push_back(make_label_cmd(LibreCam::Point2{.x = center.x + 8.0, .y = center.y - 8.0},
                                     d.name, "accent"));
      }
    } else if (d.kind == "box") {
      const double hx = d.size.x() * 0.5;
      const double hy = d.size.y() * 0.5;
      const double hz = d.size.z() * 0.5;
      const std::array<Vec3, 8> corners = {
          d.world_from_dummy * Vec3(-hx, -hy, -hz), d.world_from_dummy * Vec3(hx, -hy, -hz),
          d.world_from_dummy * Vec3(hx, hy, -hz),   d.world_from_dummy * Vec3(-hx, hy, -hz),
          d.world_from_dummy * Vec3(-hx, -hy, hz),  d.world_from_dummy * Vec3(hx, -hy, hz),
          d.world_from_dummy * Vec3(hx, hy, hz),    d.world_from_dummy * Vec3(-hx, hy, hz),
      };
      std::array<std::optional<LibreCam::Point2>, 8> uvs{};
      for (std::size_t i = 0; i < 8; ++i) {
        if (const auto uv = project_world_point(proj, frame, corners[i])) {
          uvs[i] = LibreCam::Point2{.x = uv->x(), .y = uv->y()};
        }
      }
      constexpr std::array<std::pair<int, int>, 12> kEdges = {{
          {0, 1},
          {1, 2},
          {2, 3},
          {3, 0},
          {4, 5},
          {5, 6},
          {6, 7},
          {7, 4},
          {0, 4},
          {1, 5},
          {2, 6},
          {3, 7},
      }};
      for (const auto& [i0, i1] : kEdges) {
        if (uvs[static_cast<std::size_t>(i0)] && uvs[static_cast<std::size_t>(i1)]) {
          out.push_back(make_line_cmd(*uvs[static_cast<std::size_t>(i0)],
                                      *uvs[static_cast<std::size_t>(i1)], "accent"));
        }
      }
      out.push_back(make_label_cmd(LibreCam::Point2{.x = center.x + 8.0, .y = center.y - 8.0},
                                   d.name, "accent"));
    }
  }
}

std::optional<LibreCam::Hit> AlignmentOverlay::hitTest(
    const LibreCam::Point2& point, double tolerance_px,
    const LibreCam::OverlayContext& context) const {
  if (!tools_ || !tools_->project()) {
    return std::nullopt;
  }
  const Project& proj = *tools_->project();
  const double tol = tolerance_px / std::max(context.zoom, 1e-9);

  // Check dummies first
  for (const auto& d : tools_->dummies()) {
    const auto uv = project_world_point(proj, context.frame, d.world_from_dummy.translation());
    if (uv) {
      const LibreCam::Point2 pos{.x = uv->x(), .y = uv->y()};
      const double dist = distance_2d(point, pos);
      if (dist <= 10.0 + tol) {
        return LibreCam::Hit{
            .overlayId = id(),
            .itemId = d.name,
            .handleId = "center",
            .distancePx = dist,
        };
      }
    }
  }

  // Check origin track
  if (tools_->spec().origin_track) {
    for (const auto& pe : proj.points) {
      if (pe.track_id == *tools_->spec().origin_track) {
        if (const auto uv = project_world_point(proj, context.frame, pe.position)) {
          const LibreCam::Point2 pos{.x = uv->x(), .y = uv->y()};
          const double dist = distance_2d(point, pos);
          if (dist <= 10.0 + tol) {
            return LibreCam::Hit{
                .overlayId = id(),
                .itemId = "origin",
                .handleId = "",
                .distancePx = dist,
            };
          }
        }
        break;
      }
    }
  }
  return std::nullopt;
}

std::vector<LibreCam::Handle> AlignmentOverlay::handlesOf(const std::string& item_id) const {
  if (!tools_ || !tools_->project()) {
    return {};
  }
  const Project& proj = *tools_->project();
  if (const Dummy* d = tools_->find_dummy(item_id)) {
    if (const auto uv =
            project_world_point(proj, tools_->current_frame(), d->world_from_dummy.translation())) {
      return {LibreCam::Handle{
          .id = "center",
          .kind = LibreCam::HandleKind::kMove,
          .position = LibreCam::Point2{.x = uv->x(), .y = uv->y()},
      }};
    }
  }
  return {};
}

bool AlignmentOverlay::dragHandle(const std::string& item_id, const std::string& handle_id,
                                  const LibreCam::Point2& to) {
  if (!tools_ || !tools_->project() || handle_id != "center") {
    return false;
  }
  const Dummy* d = tools_->find_dummy(item_id);
  if (!d) {
    return false;
  }

  // Unproject to ground plane y = 0 or dummy's current world depth
  const Project& proj = *tools_->project();
  const FramePose* pose = find_pose_for_frame(proj, tools_->current_frame());
  if (!pose) {
    return false;
  }

  const Intrinsics k{
      .fx = proj.camera.fx,
      .fy = proj.camera.fy,
      .cx = proj.camera.cx,
      .cy = proj.camera.cy,
  };
  const Vec3 ray_cam = ::librecam::unproject(k, Vec2(to.x, to.y)).normalized();
  const Vec3 ray_world = pose->camera_from_world.so3().inverse() * ray_cam;
  const Vec3 eye = pose->camera_from_world.inverse().translation();

  Vec3 new_pos = d->world_from_dummy.translation();
  // Intersect with ground plane y = 0 if ray points towards it
  if (std::abs(ray_world.y()) > 1e-4) {
    const double t = -eye.y() / ray_world.y();
    if (t > 0.0) {
      new_pos = eye + t * ray_world;
    }
  } else {
    // Keep distance from eye
    const double dist = (new_pos - eye).norm();
    new_pos = eye + dist * ray_world;
  }

  Sophus::SE3d new_pose = d->world_from_dummy;
  new_pose.translation() = new_pos;
  return tools_->update_dummy_pose(item_id, new_pose).ok();
}

// ---------------------------------------------------------------------------
// SurveyOverlay2D Implementation
// ---------------------------------------------------------------------------

SurveyOverlay2D::SurveyOverlay2D(AlignmentTools* tools) : tools_(tools) {}

void SurveyOverlay2D::draw(const LibreCam::OverlayContext& context,
                           std::vector<LibreCam::DrawCommand>& out) const {
  if (!tools_ || !tools_->project()) {
    return;
  }
  const Project& proj = *tools_->project();
  const int frame = context.frame;

  for (const auto& sp : tools_->survey_points()) {
    const auto surveyed_uv = project_world_point(proj, frame, sp.position);
    if (!surveyed_uv) {
      continue;
    }
    const LibreCam::Point2 pos{.x = surveyed_uv->x(), .y = surveyed_uv->y()};

    // Draw survey marker (diamond / circle with accent color)
    out.push_back(make_circle_cmd(pos, 6.0, "accent"));

    // Label showing ID and weight
    const std::string label = std::format("S{} (w={:.1f})", sp.track_id, sp.weight());
    out.push_back(
        make_label_cmd(LibreCam::Point2{.x = pos.x + 8.0, .y = pos.y - 8.0}, label, "accent"));

    // If track is observed in current frame, draw line connecting observation to survey projection
    for (const auto& trk : proj.tracks) {
      if (trk.id == sp.track_id) {
        for (const auto& obs : trk.observations) {
          if (obs.frame == frame) {
            const LibreCam::Point2 obs_pos{.x = obs.uv.x(), .y = obs.uv.y()};
            out.push_back(make_line_cmd(obs_pos, pos, "warning"));
            break;
          }
        }
        break;
      }
    }
  }
}

std::optional<LibreCam::Hit> SurveyOverlay2D::hitTest(
    const LibreCam::Point2& point, double tolerance_px,
    const LibreCam::OverlayContext& context) const {
  if (!tools_ || !tools_->project()) {
    return std::nullopt;
  }
  const Project& proj = *tools_->project();
  const double tol = tolerance_px / std::max(context.zoom, 1e-9);

  for (const auto& sp : tools_->survey_points()) {
    if (const auto uv = project_world_point(proj, context.frame, sp.position)) {
      const LibreCam::Point2 pos{.x = uv->x(), .y = uv->y()};
      const double dist = distance_2d(point, pos);
      if (dist <= 6.0 + tol) {
        return LibreCam::Hit{
            .overlayId = id(),
            .itemId = std::format("survey_{}", sp.track_id),
            .handleId = "",
            .distancePx = dist,
        };
      }
    }
  }
  return std::nullopt;
}

// ---------------------------------------------------------------------------
// AlignmentTools Implementation
// ---------------------------------------------------------------------------

AlignmentTools::AlignmentTools() = default;

AlignmentTools::AlignmentTools(Project& project, EditStack* edit_stack, View3D* view3d,
                               LibreCam::OverlayRegistry* overlay_registry)
    : project_(&project),
      edit_stack_(edit_stack),
      view3d_(view3d),
      overlay_registry_(overlay_registry) {
  load_from_project();
}

AlignmentTools::~AlignmentTools() = default;

AlignmentTools::AlignmentTools(AlignmentTools&&) noexcept = default;
AlignmentTools& AlignmentTools::operator=(AlignmentTools&&) noexcept = default;

void AlignmentTools::set_project(Project* project) {
  project_ = project;
  load_from_project();
  sync_views();
}

void AlignmentTools::set_current_frame(int frame) {
  current_frame_ = frame;
  if (view3d_) {
    view3d_->set_current_frame(frame);
  }
  notify_observers();
}

void AlignmentTools::load_from_project() {
  if (!project_) {
    return;
  }
  dummies_ = dummies_of(*project_);
  load_survey_points_from_project();
}

void AlignmentTools::sync_views() {
  if (view3d_) {
    sync_to_view_3d(*view3d_);
  }
  notify_observers();
}

void AlignmentTools::save_survey_points_to_project() {
  if (!project_) {
    return;
  }
  json arr = json::array();
  for (const auto& sp : survey_points_) {
    arr.push_back({
        {"track_id", sp.track_id},
        {"position", {sp.position.x(), sp.position.y(), sp.position.z()}},
        {"sigma", sp.sigma},
        {"label", sp.label},
    });
  }
  project_->extra["survey_points"] = arr;
}

void AlignmentTools::load_survey_points_from_project() {
  survey_points_.clear();
  if (!project_ || !project_->extra.contains("survey_points")) {
    return;
  }
  for (const auto& j : project_->extra.value("survey_points", json::array())) {
    if (!j.contains("track_id") || !j.contains("position") || j.at("position").size() != 3) {
      continue;
    }
    const auto& pos = j.at("position");
    SurveyPointEntry sp{
        .track_id = j.at("track_id").get<int>(),
        .position = Vec3(pos[0].get<double>(), pos[1].get<double>(), pos[2].get<double>()),
        .sigma = j.value("sigma", 0.01),
        .label = j.value("label", ""),
    };
    if (sp.label.empty()) {
      sp.label = std::format("Survey #{}", sp.track_id);
    }
    survey_points_.push_back(std::move(sp));
  }
}

std::optional<Vec3> AlignmentTools::solved_point_pos(int track_id) const {
  if (!project_) {
    return std::nullopt;
  }
  for (const auto& p : project_->points) {
    if (p.track_id == track_id) {
      return p.position;
    }
  }
  return std::nullopt;
}

std::vector<int> AlignmentTools::get_selected_track_ids() const {
  std::vector<int> res;
  if (view3d_) {
    res = view3d_->selected_point_ids();
  }
  if (res.empty() && selection_model_) {
    if (const auto t = selection_model_->selected_track()) {
      res.push_back(*t);
    } else if (const auto p = selection_model_->selected_point()) {
      res.push_back(*p);
    }
  }
  return res;
}

// ---------------------------------------------------------------------------
// Alignment Spec Management
// ---------------------------------------------------------------------------

void AlignmentTools::set_spec(AlignmentSpec spec) {
  if (edit_stack_ && project_) {
    auto cmd = std::make_unique<AlignmentSpecCommand>(spec_, spec, [this](const AlignmentSpec& s) {
      spec_ = s;
      sync_views();
    });
    edit_stack_->record(*project_, std::move(cmd));
  } else {
    spec_ = std::move(spec);
    sync_views();
  }
}

void AlignmentTools::clear_spec() {
  set_spec(AlignmentSpec{});
}

void AlignmentTools::set_ground_tracks(std::vector<int> tracks) {
  AlignmentSpec s = spec_;
  s.ground_tracks = std::move(tracks);
  set_spec(std::move(s));
}

void AlignmentTools::add_ground_track(int track_id) {
  if (std::ranges::find(spec_.ground_tracks, track_id) == spec_.ground_tracks.end()) {
    AlignmentSpec s = spec_;
    s.ground_tracks.push_back(track_id);
    set_spec(std::move(s));
  }
}

void AlignmentTools::remove_ground_track(int track_id) {
  AlignmentSpec s = spec_;
  std::erase(s.ground_tracks, track_id);
  set_spec(std::move(s));
}

bool AlignmentTools::set_ground_from_selection() {
  const std::vector<int> sel = get_selected_track_ids();
  if (sel.size() >= 3) {
    set_ground_tracks(sel);
    return true;
  }
  if (!sel.empty()) {
    for (int id : sel) {
      add_ground_track(id);
    }
    return true;
  }
  return false;
}

void AlignmentTools::set_origin_track(std::optional<int> track_id) {
  AlignmentSpec s = spec_;
  s.origin_track = track_id;
  set_spec(std::move(s));
}

bool AlignmentTools::set_origin_from_selection() {
  const std::vector<int> sel = get_selected_track_ids();
  if (!sel.empty()) {
    set_origin_track(sel.front());
    return true;
  }
  return false;
}

void AlignmentTools::set_x_axis_tracks(std::optional<std::pair<int, int>> tracks) {
  AlignmentSpec s = spec_;
  s.x_axis_tracks = std::move(tracks);
  set_spec(std::move(s));
}

void AlignmentTools::set_x_axis_tracks(int track_a, int track_b) {
  set_x_axis_tracks(std::make_pair(track_a, track_b));
}

bool AlignmentTools::set_x_axis_from_selection() {
  const std::vector<int> sel = get_selected_track_ids();
  if (sel.size() >= 2) {
    set_x_axis_tracks(sel[0], sel[1]);
    return true;
  }
  return false;
}

void AlignmentTools::set_scale(int track_a, int track_b, double distance) {
  AlignmentSpec s = spec_;
  s.scale = AlignmentSpec::Scale{.track_a = track_a, .track_b = track_b, .distance = distance};
  set_spec(std::move(s));
}

void AlignmentTools::clear_scale() {
  AlignmentSpec s = spec_;
  s.scale = std::nullopt;
  set_spec(std::move(s));
}

bool AlignmentTools::set_scale_from_selection(double distance) {
  const std::vector<int> sel = get_selected_track_ids();
  if (sel.size() >= 2 && distance > 0.0) {
    set_scale(sel[0], sel[1], distance);
    return true;
  }
  return false;
}

Result<Similarity> AlignmentTools::compute_alignment() const {
  if (!project_) {
    return Error{"alignment: no project bound"};
  }
  return ::librecam::compute_alignment(*project_, spec_);
}

bool AlignmentTools::can_align() const {
  return compute_alignment().ok();
}

void AlignmentTools::set_preview_enabled(bool enabled) {
  preview_enabled_ = enabled;
  sync_views();
}

std::optional<Similarity> AlignmentTools::preview_similarity() const {
  if (!preview_enabled_) {
    return std::nullopt;
  }
  const auto res = compute_alignment();
  if (res.ok()) {
    return res.value();
  }
  return std::nullopt;
}

Status AlignmentTools::apply_alignment() {
  if (!project_) {
    return Status(Error{"alignment: no project bound"});
  }
  const auto sim_res = compute_alignment();
  if (!sim_res.ok()) {
    return Status{sim_res.error()};
  }
  const Similarity similarity = sim_res.value();

  // Prepare before and after snapshots
  const std::vector<FramePose> before_poses = project_->poses;
  const std::vector<PointEntry> before_points = project_->points;
  const json before_alignment = project_->extra.value("alignment", json::object());
  const json before_history = project_->extra.value("alignment_history", json::array());

  // Apply similarity to a temporary copy
  Project temp = *project_;
  ::librecam::apply_alignment(temp, similarity);

  const std::vector<FramePose> after_poses = temp.poses;
  const std::vector<PointEntry> after_points = temp.points;
  const json after_alignment = temp.extra.at("alignment");
  const json after_history = temp.extra.at("alignment_history");

  auto sync_cb = [this](bool) {
    if (view3d_) {
      view3d_->load_from_project();
      view3d_->ground_plane_config().visible = true;
      view3d_->ground_plane_config().y_level = 0.0;
    }
    sync_views();
  };

  if (edit_stack_) {
    auto cmd = std::make_unique<ApplyAlignmentCommand>(
        before_poses, after_poses, before_points, after_points, before_alignment, after_alignment,
        before_history, after_history, sync_cb);
    edit_stack_->record(*project_, std::move(cmd));
  } else {
    project_->poses = after_poses;
    project_->points = after_points;
    project_->extra["alignment"] = after_alignment;
    project_->extra["alignment_history"] = after_history;
    sync_cb(true);
  }
  return ok_status();
}

Status AlignmentTools::reset_alignment() {
  if (!project_) {
    return Status(Error{"alignment: no project bound"});
  }
  const auto history_list = history();
  if (history_list.empty()) {
    return ok_status();
  }

  // To undo all alignments, invert each alignment in reverse order
  const std::vector<FramePose> before_poses = project_->poses;
  const std::vector<PointEntry> before_points = project_->points;
  const json before_alignment = project_->extra.value("alignment", json::object());
  const json before_history = project_->extra.value("alignment_history", json::array());

  Project temp = *project_;
  for (const auto& sim : std::ranges::reverse_view(history_list)) {
    // Invert similarity: x' = s R x + t => x = (1/s) R^T (x' - t)
    const Similarity inv{
        .scale = 1.0 / sim.scale,
        .rotation = sim.rotation.transpose(),
        .translation = -(1.0 / sim.scale) * (sim.rotation.transpose() * sim.translation),
    };
    for (FramePose& p : temp.poses) {
      const Sophus::SO3d rot(
          Eigen::Matrix3d(p.camera_from_world.so3().matrix() * inv.rotation.transpose()));
      p.camera_from_world = Sophus::SE3d(
          rot, inv.scale * p.camera_from_world.translation() - rot.matrix() * inv.translation);
    }
    for (PointEntry& p : temp.points) {
      p.position = inv.scale * (inv.rotation * p.position) + inv.translation;
    }
  }
  temp.extra.erase("alignment");
  temp.extra.erase("alignment_history");

  const std::vector<FramePose> after_poses = temp.poses;
  const std::vector<PointEntry> after_points = temp.points;

  auto sync_cb = [this](bool) {
    if (view3d_) {
      view3d_->load_from_project();
    }
    sync_views();
  };

  if (edit_stack_) {
    auto cmd = std::make_unique<ApplyAlignmentCommand>(
        before_poses, after_poses, before_points, after_points, before_alignment, json::object(),
        before_history, json::array(), sync_cb);
    edit_stack_->record(*project_, std::move(cmd));
  } else {
    project_->poses = after_poses;
    project_->points = after_points;
    project_->extra.erase("alignment");
    project_->extra.erase("alignment_history");
    sync_cb(false);
  }
  return ok_status();
}

bool AlignmentTools::is_aligned() const {
  return project_ && project_->extra.contains("alignment");
}

std::vector<Similarity> AlignmentTools::history() const {
  if (!project_) {
    return {};
  }
  return alignment_history(*project_);
}

// ---------------------------------------------------------------------------
// Survey Points Entry & Weights
// ---------------------------------------------------------------------------

const SurveyPointEntry* AlignmentTools::find_survey_point(int track_id) const noexcept {
  for (const auto& sp : survey_points_) {
    if (sp.track_id == track_id) {
      return &sp;
    }
  }
  return nullptr;
}

Status AlignmentTools::set_survey_points(const std::vector<SurveyPointEntry>& points) {
  if (!project_) {
    return Status(Error{"alignment: no project bound"});
  }
  const std::vector<SurveyPointEntry> before = survey_points_;
  auto apply_cb = [this](const std::vector<SurveyPointEntry>& sps) {
    survey_points_ = sps;
    sync_views();
  };

  if (edit_stack_) {
    auto cmd = std::make_unique<SurveyPointsCommand>(before, points, apply_cb);
    edit_stack_->record(*project_, std::move(cmd));
  } else {
    survey_points_ = points;
    save_survey_points_to_project();
    sync_views();
  }
  return ok_status();
}

Status AlignmentTools::add_survey_point(int track_id, const Vec3& position, double sigma,
                                        std::string_view label) {
  if (sigma <= 0.0) {
    return Status(Error{"alignment: survey point sigma must be strictly positive"});
  }
  std::vector<SurveyPointEntry> next = survey_points_;
  const auto it =
      std::ranges::find_if(next, [track_id](const auto& sp) { return sp.track_id == track_id; });
  const std::string name = label.empty() ? std::format("Survey #{}", track_id) : std::string(label);

  if (it != next.end()) {
    it->position = position;
    it->sigma = sigma;
    it->label = name;
  } else {
    next.push_back(SurveyPointEntry{
        .track_id = track_id,
        .position = position,
        .sigma = sigma,
        .label = name,
    });
  }
  return set_survey_points(next);
}

Status AlignmentTools::add_survey_point_with_weight(int track_id, const Vec3& position,
                                                    double weight, std::string_view label) {
  if (weight <= 0.0) {
    return Status(Error{"alignment: survey point weight must be strictly positive"});
  }
  return add_survey_point(track_id, position, 1.0 / weight, label);
}

Status AlignmentTools::add_survey_point_from_track(int track_id, double sigma) {
  const auto pos = solved_point_pos(track_id);
  if (!pos) {
    return Status(Error{std::format("alignment: track {} has no solved 3D point", track_id)});
  }
  return add_survey_point(track_id, *pos, sigma);
}

Status AlignmentTools::update_survey_point_position(int track_id, const Vec3& position) {
  const auto* sp = find_survey_point(track_id);
  if (!sp) {
    return Status(Error{std::format("alignment: survey point for track {} not found", track_id)});
  }
  return add_survey_point(track_id, position, sp->sigma, sp->label);
}

Status AlignmentTools::update_survey_point_sigma(int track_id, double sigma) {
  if (sigma <= 0.0) {
    return Status(Error{"alignment: survey point sigma must be positive"});
  }
  const auto* sp = find_survey_point(track_id);
  if (!sp) {
    return Status(Error{std::format("alignment: survey point for track {} not found", track_id)});
  }
  return add_survey_point(track_id, sp->position, sigma, sp->label);
}

Status AlignmentTools::update_survey_point_weight(int track_id, double weight) {
  if (weight <= 0.0) {
    return Status(Error{"alignment: survey point weight must be positive"});
  }
  return update_survey_point_sigma(track_id, 1.0 / weight);
}

Status AlignmentTools::remove_survey_point(int track_id) {
  std::vector<SurveyPointEntry> next = survey_points_;
  const auto removed =
      std::erase_if(next, [track_id](const auto& sp) { return sp.track_id == track_id; });
  if (removed == 0) {
    return Status(Error{std::format("alignment: survey point for track {} not found", track_id)});
  }
  return set_survey_points(next);
}

Status AlignmentTools::clear_survey_points() {
  return set_survey_points({});
}

// ---------------------------------------------------------------------------
// Survey Alignment (Procrustes / Horn's Method)
// ---------------------------------------------------------------------------

Result<Similarity> AlignmentTools::compute_alignment_from_survey() const {
  if (!project_) {
    return Error{"alignment: no project bound"};
  }
  std::vector<Vec3> src;
  std::vector<Vec3> dst;
  std::vector<double> weights;

  for (const auto& sp : survey_points_) {
    const auto p_opt = solved_point_pos(sp.track_id);
    if (!p_opt) {
      continue;
    }
    src.push_back(*p_opt);
    dst.push_back(sp.position);
    weights.push_back(sp.weight());
  }

  if (src.size() < 3) {
    return Error{"alignment from survey needs at least three surveyed tracks with solved points"};
  }

  double total_w = 0.0;
  for (double w : weights) {
    total_w += w;
  }
  if (total_w <= 1e-12) {
    return Error{"alignment: survey point weights are zero"};
  }

  Vec3 mu_src = Vec3::Zero();
  Vec3 mu_dst = Vec3::Zero();
  for (std::size_t i = 0; i < src.size(); ++i) {
    mu_src += weights[i] * src[i];
    mu_dst += weights[i] * dst[i];
  }
  mu_src /= total_w;
  mu_dst /= total_w;

  Eigen::Matrix3d cov_h = Eigen::Matrix3d::Zero();
  double var_src = 0.0;
  for (std::size_t i = 0; i < src.size(); ++i) {
    const Vec3 d_src = src[i] - mu_src;
    const Vec3 d_dst = dst[i] - mu_dst;
    cov_h += weights[i] * (d_dst * d_src.transpose());
    var_src += weights[i] * d_src.squaredNorm();
  }
  var_src /= total_w;

  if (var_src < 1e-12) {
    return Error{"alignment: solved points are coincident"};
  }

  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(cov_h, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const Eigen::Matrix3d& u_mat = svd.matrixU();
  const Eigen::Matrix3d& v_mat = svd.matrixV();

  const double det = (u_mat * v_mat.transpose()).determinant();
  Eigen::Matrix3d s_mat = Eigen::Matrix3d::Identity();
  if (det < 0.0) {
    s_mat(2, 2) = -1.0;
  }

  const Eigen::Matrix3d rot_r = u_mat * s_mat * v_mat.transpose();
  const double scale = (svd.singularValues().dot(s_mat.diagonal())) / (total_w * var_src);
  if (scale <= 1e-9) {
    return Error{"alignment: survey points configuration is degenerate"};
  }

  const Vec3 t = mu_dst - scale * (rot_r * mu_src);
  return Similarity{.scale = scale, .rotation = rot_r, .translation = t};
}

Status AlignmentTools::apply_alignment_from_survey() {
  if (!project_) {
    return Status(Error{"alignment: no project bound"});
  }
  const auto sim_res = compute_alignment_from_survey();
  if (!sim_res.ok()) {
    return Status{sim_res.error()};
  }
  const Similarity similarity = sim_res.value();

  const std::vector<FramePose> before_poses = project_->poses;
  const std::vector<PointEntry> before_points = project_->points;
  const json before_alignment = project_->extra.value("alignment", json::object());
  const json before_history = project_->extra.value("alignment_history", json::array());

  Project temp = *project_;
  ::librecam::apply_alignment(temp, similarity);

  const std::vector<FramePose> after_poses = temp.poses;
  const std::vector<PointEntry> after_points = temp.points;
  const json after_alignment = temp.extra.at("alignment");
  const json after_history = temp.extra.at("alignment_history");

  auto sync_cb = [this](bool) {
    if (view3d_) {
      view3d_->load_from_project();
    }
    sync_views();
  };

  if (edit_stack_) {
    auto cmd = std::make_unique<ApplyAlignmentCommand>(
        before_poses, after_poses, before_points, after_points, before_alignment, after_alignment,
        before_history, after_history, sync_cb);
    edit_stack_->record(*project_, std::move(cmd));
  } else {
    project_->poses = after_poses;
    project_->points = after_points;
    project_->extra["alignment"] = after_alignment;
    project_->extra["alignment_history"] = after_history;
    sync_cb(true);
  }
  return ok_status();
}

// ---------------------------------------------------------------------------
// Dummy Placement
// ---------------------------------------------------------------------------

const Dummy* AlignmentTools::find_dummy(std::string_view name) const noexcept {
  for (const auto& d : dummies_) {
    if (d.name == name) {
      return &d;
    }
  }
  return nullptr;
}

Status AlignmentTools::set_dummies(const std::vector<Dummy>& dummies) {
  if (!project_) {
    return Status(Error{"alignment: no project bound"});
  }
  const std::vector<Dummy> before = dummies_;
  auto apply_cb = [this](const std::vector<Dummy>& ds) {
    dummies_ = ds;
    sync_views();
  };

  if (edit_stack_) {
    auto cmd = std::make_unique<DummyPlacementCommand>(before, dummies, apply_cb);
    edit_stack_->record(*project_, std::move(cmd));
  } else {
    dummies_ = dummies;
    ::librecam::set_dummies(*project_, dummies_);
    sync_views();
  }
  return ok_status();
}

Status AlignmentTools::add_dummy(Dummy dummy) {
  if (dummy.name.empty()) {
    return Status(Error{"alignment: dummy name cannot be empty"});
  }
  if (dummy.kind != "locator" && dummy.kind != "plane" && dummy.kind != "box") {
    dummy.kind = "locator";
  }
  std::vector<Dummy> next = dummies_;
  const auto it =
      std::ranges::find_if(next, [&dummy](const auto& d) { return d.name == dummy.name; });
  if (it != next.end()) {
    *it = std::move(dummy);
  } else {
    next.push_back(std::move(dummy));
  }
  return set_dummies(next);
}

Status AlignmentTools::place_dummy(std::string name, std::string kind, const Vec3& position,
                                   const Vec3& size) {
  Dummy d{
      .name = std::move(name),
      .kind = std::move(kind),
      .world_from_dummy = Sophus::SE3d(Sophus::SO3d(), position),
      .size = size,
  };
  return add_dummy(std::move(d));
}

Status AlignmentTools::place_dummy_at_track(std::string name, std::string kind, int track_id,
                                            const Vec3& size) {
  const auto pos = solved_point_pos(track_id);
  if (!pos) {
    return Status(Error{std::format("alignment: track {} has no solved point", track_id)});
  }
  return place_dummy(std::move(name), std::move(kind), *pos, size);
}

Status AlignmentTools::place_dummy_on_ground(std::string name, std::string kind, double x, double z,
                                             const Vec3& size) {
  return place_dummy(std::move(name), std::move(kind), Vec3(x, 0.0, z), size);
}

Status AlignmentTools::update_dummy(Dummy dummy) {
  return add_dummy(std::move(dummy));
}

Status AlignmentTools::update_dummy_pose(std::string_view name, const Sophus::SE3d& pose) {
  const Dummy* d = find_dummy(name);
  if (!d) {
    return Status(Error{std::format("alignment: dummy '{}' not found", name)});
  }
  Dummy updated = *d;
  updated.world_from_dummy = pose;
  return add_dummy(std::move(updated));
}

Status AlignmentTools::update_dummy_size(std::string_view name, const Vec3& size) {
  const Dummy* d = find_dummy(name);
  if (!d) {
    return Status(Error{std::format("alignment: dummy '{}' not found", name)});
  }
  Dummy updated = *d;
  updated.size = size;
  return add_dummy(std::move(updated));
}

Status AlignmentTools::remove_dummy(std::string_view name) {
  std::vector<Dummy> next = dummies_;
  const auto removed = std::erase_if(next, [name](const auto& d) { return d.name == name; });
  if (removed == 0) {
    return Status(Error{std::format("alignment: dummy '{}' not found", name)});
  }
  return set_dummies(next);
}

Status AlignmentTools::clear_dummies() {
  return set_dummies({});
}

// ---------------------------------------------------------------------------
// 3D Live Feedback Generation (Requirement 1)
// ---------------------------------------------------------------------------

std::vector<LineSegment3D> AlignmentTools::generate_preview_3d_lines() const {
  std::vector<LineSegment3D> lines;

  // 1. Ground tracks polygon & normal
  if (spec_.ground_tracks.size() >= 3) {
    std::vector<Vec3> pts;
    for (int tid : spec_.ground_tracks) {
      if (const auto p = solved_point_pos(tid)) {
        pts.push_back(*p);
      }
    }
    if (pts.size() >= 3) {
      const ColorRGBA ground_color{.r = 0.2f, .g = 0.9f, .b = 0.3f, .a = 0.8f};
      for (std::size_t i = 0; i < pts.size(); ++i) {
        lines.push_back(LineSegment3D{
            .p0 = pts[i],
            .p1 = pts[(i + 1) % pts.size()],
            .color = ground_color,
            .width = 2.0f,
        });
      }
      // Centroid and normal
      Vec3 c = Vec3::Zero();
      for (const auto& pt : pts) {
        c += pt;
      }
      c /= static_cast<double>(pts.size());

      Eigen::MatrixXd mat(static_cast<Eigen::Index>(pts.size()), 3);
      for (std::size_t i = 0; i < pts.size(); ++i) {
        mat.row(static_cast<Eigen::Index>(i)) = (pts[i] - c).transpose();
      }
      const Eigen::JacobiSVD<Eigen::MatrixXd> svd(mat, Eigen::ComputeThinV);
      if (svd.singularValues()(1) > 1e-6) {
        Vec3 up = svd.matrixV().col(2).normalized();
        lines.push_back(LineSegment3D{
            .p0 = c,
            .p1 = c + up * 1.5,
            .color = ColorRGBA{.r = 0.2f, .g = 1.0f, .b = 0.2f, .a = 1.0f},
            .width = 3.0f,
        });
      }
    }
  }

  // 2. Origin tripod
  if (spec_.origin_track) {
    if (const auto origin_pt = solved_point_pos(*spec_.origin_track)) {
      constexpr double kLen = 0.6;
      lines.push_back(LineSegment3D{
          .p0 = *origin_pt,
          .p1 = *origin_pt + Vec3::UnitX() * kLen,
          .color = ColorRGBA{.r = 1.0f, .g = 0.2f, .b = 0.2f, .a = 1.0f},
          .width = 2.5f,
      });
      lines.push_back(LineSegment3D{
          .p0 = *origin_pt,
          .p1 = *origin_pt + Vec3::UnitY() * kLen,
          .color = ColorRGBA{.r = 0.2f, .g = 1.0f, .b = 0.2f, .a = 1.0f},
          .width = 2.5f,
      });
      lines.push_back(LineSegment3D{
          .p0 = *origin_pt,
          .p1 = *origin_pt + Vec3::UnitZ() * kLen,
          .color = ColorRGBA{.r = 0.2f, .g = 0.4f, .b = 1.0f, .a = 1.0f},
          .width = 2.5f,
      });
    }
  }

  // 3. X-Axis arrow
  if (spec_.x_axis_tracks) {
    const auto pa = solved_point_pos(spec_.x_axis_tracks->first);
    const auto pb = solved_point_pos(spec_.x_axis_tracks->second);
    if (pa && pb) {
      lines.push_back(LineSegment3D{
          .p0 = *pa,
          .p1 = *pb,
          .color = ColorRGBA{.r = 1.0f, .g = 0.4f, .b = 0.1f, .a = 1.0f},
          .width = 2.5f,
      });
    }
  }

  // 4. Scale line
  if (spec_.scale) {
    const auto pa = solved_point_pos(spec_.scale->track_a);
    const auto pb = solved_point_pos(spec_.scale->track_b);
    if (pa && pb) {
      lines.push_back(LineSegment3D{
          .p0 = *pa,
          .p1 = *pb,
          .color = ColorRGBA{.r = 0.9f, .g = 0.9f, .b = 0.2f, .a = 1.0f},
          .width = 2.0f,
      });
    }
  }

  return lines;
}

std::vector<LineSegment3D> AlignmentTools::generate_survey_3d_lines() const {
  std::vector<LineSegment3D> lines;
  constexpr double kHalf = 0.15;

  for (const auto& sp : survey_points_) {
    const Vec3& p = sp.position;
    const ColorRGBA col{.r = 0.3f, .g = 0.8f, .b = 1.0f, .a = 0.9f};

    // 3D Crosshair / diamond marker at surveyed position
    lines.push_back(LineSegment3D{.p0 = p - Vec3::UnitX() * kHalf,
                                  .p1 = p + Vec3::UnitX() * kHalf,
                                  .color = col,
                                  .width = 1.5f});
    lines.push_back(LineSegment3D{.p0 = p - Vec3::UnitY() * kHalf,
                                  .p1 = p + Vec3::UnitY() * kHalf,
                                  .color = col,
                                  .width = 1.5f});
    lines.push_back(LineSegment3D{.p0 = p - Vec3::UnitZ() * kHalf,
                                  .p1 = p + Vec3::UnitZ() * kHalf,
                                  .color = col,
                                  .width = 1.5f});

    // Residual deviation line connecting solved 3D point to surveyed target
    if (const auto solved = solved_point_pos(sp.track_id)) {
      const double err = (*solved - p).norm();
      const ColorRGBA res_col = err < 0.05 ? ColorRGBA{.r = 0.2f, .g = 0.9f, .b = 0.2f, .a = 0.8f}
                                           : ColorRGBA{.r = 1.0f, .g = 0.3f, .b = 0.1f, .a = 0.8f};
      lines.push_back(LineSegment3D{
          .p0 = *solved,
          .p1 = p,
          .color = res_col,
          .width = 2.0f,
      });
    }
  }
  return lines;
}

std::vector<LineSegment3D> AlignmentTools::generate_all_3d_lines() const {
  std::vector<LineSegment3D> all = generate_preview_3d_lines();
  const std::vector<LineSegment3D> survey_lines = generate_survey_3d_lines();
  all.insert(all.end(), survey_lines.begin(), survey_lines.end());
  return all;
}

bool AlignmentTools::compute_horizon_parameters(int frame, double& out_y, double& out_roll) const {
  if (!project_ || project_->poses.empty()) {
    return false;
  }
  const FramePose* pose = find_pose_for_frame(*project_, frame);
  if (!pose) {
    return false;
  }

  Vec3 up_w = Vec3::UnitY();
  if (is_aligned()) {
    up_w = Vec3::UnitY();
  } else if (spec_.ground_tracks.size() >= 3) {
    std::vector<Vec3> pts;
    for (int tid : spec_.ground_tracks) {
      if (const auto p = solved_point_pos(tid)) {
        pts.push_back(*p);
      }
    }
    if (pts.size() >= 3) {
      Vec3 c = Vec3::Zero();
      for (const auto& pt : pts) {
        c += pt;
      }
      c /= static_cast<double>(pts.size());

      Eigen::MatrixXd mat(static_cast<Eigen::Index>(pts.size()), 3);
      for (std::size_t i = 0; i < pts.size(); ++i) {
        mat.row(static_cast<Eigen::Index>(i)) = (pts[i] - c).transpose();
      }
      const Eigen::JacobiSVD<Eigen::MatrixXd> svd(mat, Eigen::ComputeThinV);
      if (svd.singularValues()(1) > 1e-6) {
        up_w = svd.matrixV().col(2).normalized();
        Vec3 cam_c = Vec3::Zero();
        for (const auto& fp : project_->poses) {
          cam_c += fp.camera_from_world.inverse().translation();
        }
        cam_c /= static_cast<double>(project_->poses.size());
        if (up_w.dot(cam_c - c) < 0.0) {
          up_w = -up_w;
        }
      }
    }
  }

  const Vec3 up_c = pose->camera_from_world.so3() * up_w;
  if (std::abs(up_c.y()) < 1e-4 && std::abs(up_c.x()) < 1e-4) {
    return false;
  }

  const double fx = project_->camera.fx;
  const double fy = project_->camera.fy;
  const double cx = project_->camera.cx;
  const double cy = project_->camera.cy;
  const double width =
      project_->camera.image_width > 0 ? static_cast<double>(project_->camera.image_width) : 1920.0;
  const double height = project_->camera.image_height > 0
                            ? static_cast<double>(project_->camera.image_height)
                            : 1080.0;

  const double u_center = width * 0.5;
  if (std::abs(up_c.y()) >= 1e-4) {
    out_y = cy - (fy / up_c.y()) * (up_c.x() * (u_center - cx) / fx + up_c.z());
    out_roll = std::atan2(fy * up_c.x(), fx * up_c.y());
  } else {
    out_y = height * 0.5;
    out_roll = std::numbers::pi * 0.5;
  }
  return true;
}

void AlignmentTools::sync_to_view_3d(View3D& view3d) const {
  std::vector<Dummy3D> d3ds;
  d3ds.reserve(dummies_.size());
  for (const auto& d : dummies_) {
    d3ds.push_back(Dummy3D{
        .name = d.name,
        .kind = d.kind,
        .world_from_dummy = d.world_from_dummy,
        .size = d.size,
        .selected = false,
    });
  }
  view3d.set_dummies(std::move(d3ds));
}

void AlignmentTools::register_with_overlay_registry(LibreCam::OverlayRegistry& registry) {
  registry.registerOverlay(std::make_unique<AlignmentOverlay>(this));
  registry.registerOverlay(std::make_unique<SurveyOverlay2D>(this));
}

void AlignmentTools::update_overlays(int frame) {
  current_frame_ = frame;
  notify_observers();
}

void AlignmentTools::add_observer(Observer obs) {
  observers_.push_back(std::move(obs));
}

void AlignmentTools::notify_observers() {
  for (const auto& obs : observers_) {
    if (obs) {
      obs();
    }
  }
}

LibreCam::PanelRegistry::Descriptor AlignmentTools::descriptor() {
  return LibreCam::PanelRegistry::Descriptor{
      .id = std::string(kPanelId),
      .name = "Alignment & Survey",
  };
}

}  // namespace librecam
