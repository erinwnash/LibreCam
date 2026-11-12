#include "curves/curve_editor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>
#include <string>
#include <utility>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/tracker.hpp"
#include "librecam/zoom.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"

namespace librecam {

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kRadToDeg = 180.0 / std::numbers::pi;
constexpr double kDegToRad = std::numbers::pi / 180.0;

// Odd reflection sample helper for boundary conditions (mirrors slope rather than flattening)
double sample_with_odd_reflection(const std::vector<CurvePoint>& points, long idx) {
  const auto count = static_cast<long>(points.size());
  if (count == 0) {
    return 0.0;
  }
  if (count == 1) {
    return points.front().value;
  }
  if (idx < 0) {
    const auto mirror = static_cast<std::size_t>(std::min(-idx, count - 1));
    return 2.0 * points.front().value - points[mirror].value;
  }
  if (idx >= count) {
    const auto mirror = static_cast<std::size_t>(std::max(2 * count - 2 - idx, 0L));
    return 2.0 * points.back().value - points[mirror].value;
  }
  return points[static_cast<std::size_t>(idx)].value;
}

}  // namespace

// ---------------------------------------------------------------------------
// CurveChannel
// ---------------------------------------------------------------------------

void CurveChannel::update_bounds() const noexcept {
  if (points.empty()) {
    cached_min_val = 0.0;
    cached_max_val = 0.0;
    cached_min_frame = 0;
    cached_max_frame = 0;
  } else {
    cached_min_frame = points.front().frame;
    cached_max_frame = points.back().frame;
    cached_min_val = points.front().value;
    cached_max_val = points.front().value;
    for (const auto& pt : points) {
      if (pt.frame < cached_min_frame) {
        cached_min_frame = pt.frame;
      }
      if (pt.frame > cached_max_frame) {
        cached_max_frame = pt.frame;
      }
      if (pt.value < cached_min_val) {
        cached_min_val = pt.value;
      }
      if (pt.value > cached_max_val) {
        cached_max_val = pt.value;
      }
    }
  }
  bounds_dirty = false;
}

int CurveChannel::min_frame() const noexcept {
  if (bounds_dirty) {
    update_bounds();
  }
  return cached_min_frame;
}

int CurveChannel::max_frame() const noexcept {
  if (bounds_dirty) {
    update_bounds();
  }
  return cached_max_frame;
}

double CurveChannel::min_value() const noexcept {
  if (bounds_dirty) {
    update_bounds();
  }
  return cached_min_val;
}

double CurveChannel::max_value() const noexcept {
  if (bounds_dirty) {
    update_bounds();
  }
  return cached_max_val;
}

std::size_t CurveChannel::lower_bound_index(int frame) const noexcept {
  const auto it = std::ranges::lower_bound(points, frame, {}, &CurvePoint::frame);
  return static_cast<std::size_t>(it - points.begin());
}

const CurvePoint* CurveChannel::point_at_frame(int frame) const noexcept {
  const std::size_t idx = lower_bound_index(frame);
  if (idx < points.size() && points[idx].frame == frame) {
    return &points[idx];
  }
  return nullptr;
}

CurvePoint* CurveChannel::mutable_point_at_frame(int frame) noexcept {
  const std::size_t idx = lower_bound_index(frame);
  if (idx < points.size() && points[idx].frame == frame) {
    return &points[idx];
  }
  return nullptr;
}

std::optional<double> CurveChannel::evaluate(double frame) const noexcept {
  if (points.empty()) {
    return std::nullopt;
  }
  if (frame <= static_cast<double>(points.front().frame)) {
    return points.front().value;
  }
  if (frame >= static_cast<double>(points.back().frame)) {
    return points.back().value;
  }

  const int target_frame = static_cast<int>(std::floor(frame));
  const std::size_t idx = lower_bound_index(target_frame);
  if (idx == 0) {
    return points.front().value;
  }

  const auto& p0 = points[idx - 1];
  const auto& p1 = points[idx];
  if (p1.frame == p0.frame) {
    return p0.value;
  }

  const double t =
      (frame - static_cast<double>(p0.frame)) / static_cast<double>(p1.frame - p0.frame);
  return p0.value + t * (p1.value - p0.value);
}

// ---------------------------------------------------------------------------
// DeviationOverlay
// ---------------------------------------------------------------------------

const DeviationPoint* DeviationOverlay::point_at_frame(int frame) const noexcept {
  const auto it = std::ranges::lower_bound(points, frame, {}, &DeviationPoint::frame);
  if (it != points.end() && it->frame == frame) {
    return &(*it);
  }
  return nullptr;
}

double DeviationOverlay::deviation_at_frame(int frame) const noexcept {
  const auto* pt = point_at_frame(frame);
  return pt ? pt->deviation_px : 0.0;
}

bool DeviationOverlay::is_flagged_at_frame(int frame) const noexcept {
  const auto* pt = point_at_frame(frame);
  return pt ? pt->flagged : false;
}

void DeviationOverlay::recompute_stats() noexcept {
  if (points.empty()) {
    max_deviation_px = 0.0;
    avg_deviation_px = 0.0;
    rms_deviation_px = 0.0;
    worst_frame = 0;
    return;
  }

  double sum = 0.0;
  double sum_sq = 0.0;
  max_deviation_px = 0.0;
  worst_frame = points.front().frame;

  for (auto& pt : points) {
    pt.flagged = (pt.deviation_px > threshold_px);
    sum += pt.deviation_px;
    sum_sq += pt.deviation_px * pt.deviation_px;
    if (pt.deviation_px > max_deviation_px) {
      max_deviation_px = pt.deviation_px;
      worst_frame = pt.frame;
    }
  }

  const auto count = static_cast<double>(points.size());
  avg_deviation_px = sum / count;
  rms_deviation_px = std::sqrt(sum_sq / count);
}

// ---------------------------------------------------------------------------
// CurveEditCommand
// ---------------------------------------------------------------------------

CurveEditCommand::CurveEditCommand(std::string description, std::vector<Delta> deltas,
                                   ApplyFn apply_fn, int target_curve_id, bool is_drag)
    : Command(Kind::kNone),
      description_(std::move(description)),
      deltas_(std::move(deltas)),
      apply_fn_(std::move(apply_fn)),
      target_curve_id_(target_curve_id),
      is_drag_(is_drag) {}

void CurveEditCommand::do_edit(Project& project) const {
  (void)project;
  if (apply_fn_) {
    apply_fn_(deltas_, false);
  }
}

void CurveEditCommand::undid_on(Project& project) const {
  (void)project;
  if (apply_fn_) {
    apply_fn_(deltas_, true);
  }
}

bool CurveEditCommand::mergeable_with(const Command& other) const {
  if (!is_drag_ || other.kind() != Kind::kNone) {
    return false;
  }
  const auto* cmd = dynamic_cast<const CurveEditCommand*>(&other);
  if (!cmd || !cmd->is_drag()) {
    return false;
  }
  return target_curve_id_ == cmd->target_curve_id_;
}

void CurveEditCommand::absorb(const Command& other) {
  const auto* cmd = dynamic_cast<const CurveEditCommand*>(&other);
  if (!cmd) {
    return;
  }
  for (const auto& incoming : cmd->deltas_) {
    bool found = false;
    for (auto& existing : deltas_) {
      if (existing.curve_id == incoming.curve_id && existing.frame == incoming.frame) {
        existing.after_val = incoming.after_val;
        found = true;
        break;
      }
    }
    if (!found) {
      deltas_.push_back(incoming);
    }
  }
}

std::size_t CurveEditCommand::byte_cost() const noexcept {
  return sizeof(CurveEditCommand) + deltas_.size() * sizeof(Delta) + description_.capacity();
}

// ---------------------------------------------------------------------------
// CurveEditor
// ---------------------------------------------------------------------------

LibreCam::PanelRegistry::Descriptor CurveEditor::descriptor() {
  return LibreCam::PanelRegistry::Descriptor{.id = std::string(kPanelId), .name = "Curve Editor"};
}

CurveEditor::CurveEditor(Project* project, EditStack* edit_stack, SelectionModel* selection)
    : project_(project), edit_stack_(edit_stack), selection_(selection) {
  if (project_) {
    load_from_project(*project_);
  }
  if (selection_) {
    set_selection_model(selection_);
  }
}

CurveEditor::~CurveEditor() = default;

CurveEditor::CurveEditor(CurveEditor&&) noexcept = default;
CurveEditor& CurveEditor::operator=(CurveEditor&&) noexcept = default;

void CurveEditor::set_project(Project* project) {
  project_ = project;
  if (project_) {
    load_from_project(*project_);
  }
}

void CurveEditor::set_selection_model(SelectionModel* selection) {
  selection_ = selection;
  if (selection_) {
    selection_->observe([this]() {
      if (updating_from_selection_) {
        return;
      }
      updating_from_selection_ = true;
      if (const auto f = selection_->selected_frame()) {
        current_frame_ = *f;
        if (on_frame_changed_) {
          on_frame_changed_(current_frame_);
        }
      }
      if (const auto tr = selection_->selected_track()) {
        const auto ch = find_channel_by_kind_and_source(CurveKind::kTrackerX, *tr);
        if (ch) {
          active_channel_id_ = ch;
        }
      }
      updating_from_selection_ = false;
    });
  }
}

void CurveEditor::load_from_project(const Project& project) {
  clear_channels();

  // 1. Camera path curves (Position & Rotation)
  if (!project.poses.empty()) {
    CurveChannel pos_x{.id = next_channel_id_++,
                       .source_id = -1,
                       .name = "Camera Pos X",
                       .kind = CurveKind::kCameraPosX,
                       .unit = "m",
                       .color = "#ff4d4d"};
    CurveChannel pos_y{.id = next_channel_id_++,
                       .source_id = -1,
                       .name = "Camera Pos Y",
                       .kind = CurveKind::kCameraPosY,
                       .unit = "m",
                       .color = "#4dff4d"};
    CurveChannel pos_z{.id = next_channel_id_++,
                       .source_id = -1,
                       .name = "Camera Pos Z",
                       .kind = CurveKind::kCameraPosZ,
                       .unit = "m",
                       .color = "#4d4dff"};

    CurveChannel rot_x{.id = next_channel_id_++,
                       .source_id = -1,
                       .name = "Camera Rot X",
                       .kind = CurveKind::kCameraRotX,
                       .unit = "deg",
                       .color = "#ff9999"};
    CurveChannel rot_y{.id = next_channel_id_++,
                       .source_id = -1,
                       .name = "Camera Rot Y",
                       .kind = CurveKind::kCameraRotY,
                       .unit = "deg",
                       .color = "#99ff99"};
    CurveChannel rot_z{.id = next_channel_id_++,
                       .source_id = -1,
                       .name = "Camera Rot Z",
                       .kind = CurveKind::kCameraRotZ,
                       .unit = "deg",
                       .color = "#9999ff"};

    for (const auto& pose : project.poses) {
      const Vec3 pos = pose.camera_from_world.inverse().translation();
      const Vec3 rot = pose.camera_from_world.so3().log() * kRadToDeg;

      pos_x.points.push_back(CurvePoint{.frame = pose.frame, .value = pos.x()});
      pos_y.points.push_back(CurvePoint{.frame = pose.frame, .value = pos.y()});
      pos_z.points.push_back(CurvePoint{.frame = pose.frame, .value = pos.z()});

      rot_x.points.push_back(CurvePoint{.frame = pose.frame, .value = rot.x()});
      rot_y.points.push_back(CurvePoint{.frame = pose.frame, .value = rot.y()});
      rot_z.points.push_back(CurvePoint{.frame = pose.frame, .value = rot.z()});
    }

    add_channel(std::move(pos_x));
    add_channel(std::move(pos_y));
    add_channel(std::move(pos_z));
    add_channel(std::move(rot_x));
    add_channel(std::move(rot_y));
    add_channel(std::move(rot_z));
  }

  // 2. Camera focal curve
  if (project.camera.fx > 0.0) {
    CurveChannel focal{.id = next_channel_id_++,
                       .source_id = -1,
                       .name = "Focal Length",
                       .kind = CurveKind::kFocal,
                       .unit = "px",
                       .color = "#ffff4d"};
    if (!project.poses.empty()) {
      for (const auto& pose : project.poses) {
        focal.points.push_back(CurvePoint{.frame = pose.frame, .value = project.camera.fx});
      }
    } else {
      focal.points.push_back(CurvePoint{.frame = 0, .value = project.camera.fx});
    }
    add_channel(std::move(focal));
  }

  // 3. Trackers curves
  for (const auto& tracker : project.trackers) {
    CurveChannel track_u{.id = next_channel_id_++,
                         .source_id = tracker.id,
                         .name = tracker.name.empty()
                                     ? ("Tracker " + std::to_string(tracker.id) + " U")
                                     : (tracker.name + " U"),
                         .kind = CurveKind::kTrackerX,
                         .unit = "px",
                         .color = "#00e5ff"};
    CurveChannel track_v{.id = next_channel_id_++,
                         .source_id = tracker.id,
                         .name = tracker.name.empty()
                                     ? ("Tracker " + std::to_string(tracker.id) + " V")
                                     : (tracker.name + " V"),
                         .kind = CurveKind::kTrackerY,
                         .unit = "px",
                         .color = "#ff00e5"};

    for (const auto& [frame, sample] : tracker.samples()) {
      track_u.points.push_back(CurvePoint{.frame = frame,
                                          .value = sample.position.x(),
                                          .is_keyframe = (sample.state == TrackerState::kUserKey ||
                                                          sample.state == TrackerState::kStart ||
                                                          sample.state == TrackerState::kEnd)});
      track_v.points.push_back(CurvePoint{.frame = frame,
                                          .value = sample.position.y(),
                                          .is_keyframe = (sample.state == TrackerState::kUserKey ||
                                                          sample.state == TrackerState::kStart ||
                                                          sample.state == TrackerState::kEnd)});
    }

    if (!track_u.points.empty()) {
      add_channel(std::move(track_u));
      add_channel(std::move(track_v));
    }
  }

  // 4. Update deviation overlay
  update_deviation_from_project();
}

void CurveEditor::sync_to_project(Project& project) const {
  // Sync camera position and orientation back to project poses
  const auto pos_x_id = find_channel_by_kind_and_source(CurveKind::kCameraPosX, -1);
  const auto pos_y_id = find_channel_by_kind_and_source(CurveKind::kCameraPosY, -1);
  const auto pos_z_id = find_channel_by_kind_and_source(CurveKind::kCameraPosZ, -1);
  const auto rot_x_id = find_channel_by_kind_and_source(CurveKind::kCameraRotX, -1);
  const auto rot_y_id = find_channel_by_kind_and_source(CurveKind::kCameraRotY, -1);
  const auto rot_z_id = find_channel_by_kind_and_source(CurveKind::kCameraRotZ, -1);

  if (pos_x_id && pos_y_id && pos_z_id && rot_x_id && rot_y_id && rot_z_id) {
    const auto* ch_x = find_channel(*pos_x_id);
    const auto* ch_y = find_channel(*pos_y_id);
    const auto* ch_z = find_channel(*pos_z_id);
    const auto* ch_rx = find_channel(*rot_x_id);
    const auto* ch_ry = find_channel(*rot_y_id);
    const auto* ch_rz = find_channel(*rot_z_id);

    if (ch_x && ch_y && ch_z && ch_rx && ch_ry && ch_rz) {
      for (auto& pose : project.poses) {
        const auto* pt_x = ch_x->point_at_frame(pose.frame);
        const auto* pt_y = ch_y->point_at_frame(pose.frame);
        const auto* pt_z = ch_z->point_at_frame(pose.frame);
        const auto* pt_rx = ch_rx->point_at_frame(pose.frame);
        const auto* pt_ry = ch_ry->point_at_frame(pose.frame);
        const auto* pt_rz = ch_rz->point_at_frame(pose.frame);

        if (pt_x && pt_y && pt_z && pt_rx && pt_ry && pt_rz) {
          const Vec3 pos(pt_x->value, pt_y->value, pt_z->value);
          const Vec3 rot = Vec3(pt_rx->value, pt_ry->value, pt_rz->value) * kDegToRad;
          const Sophus::SO3d rotation = Sophus::SO3d::exp(rot);
          pose.camera_from_world = Sophus::SE3d(rotation, -(rotation * pos));
        }
      }
    }
  }

  // Sync focal back
  if (const auto focal_id = find_channel_by_kind_and_source(CurveKind::kFocal, -1)) {
    if (const auto* ch = find_channel(*focal_id)) {
      if (!ch->points.empty()) {
        project.camera.fx = ch->points.front().value;
        project.camera.fy = ch->points.front().value;
      }
    }
  }

  // Sync tracker coordinates back
  for (auto& tracker : project.trackers) {
    const auto u_id = find_channel_by_kind_and_source(CurveKind::kTrackerX, tracker.id);
    const auto v_id = find_channel_by_kind_and_source(CurveKind::kTrackerY, tracker.id);
    if (!u_id || !v_id) {
      continue;
    }
    const auto* ch_u = find_channel(*u_id);
    const auto* ch_v = find_channel(*v_id);
    if (!ch_u || !ch_v) {
      continue;
    }

    for (const auto& pt_u : ch_u->points) {
      if (const auto* pt_v = ch_v->point_at_frame(pt_u.frame)) {
        if (tracker.sample(pt_u.frame).has_value()) {
          tracker.set_key(pt_u.frame, Vec2(pt_u.value, pt_v->value));
        }
      }
    }
  }
}

int CurveEditor::add_channel(CurveChannel channel) {
  if (channel.id <= 0) {
    channel.id = next_channel_id_++;
  } else if (channel.id >= next_channel_id_) {
    next_channel_id_ = channel.id + 1;
  }
  channel.mark_bounds_dirty();
  channels_.push_back(std::move(channel));
  if (!active_channel_id_.has_value()) {
    active_channel_id_ = channels_.back().id;
  }
  notify_curves_changed();
  return channels_.back().id;
}

bool CurveEditor::remove_channel(int curve_id) {
  const auto it = std::ranges::remove_if(
      channels_, [curve_id](const CurveChannel& c) { return c.id == curve_id; });
  if (it.begin() != channels_.end()) {
    channels_.erase(it.begin(), channels_.end());
    if (active_channel_id_ == curve_id) {
      active_channel_id_ =
          channels_.empty() ? std::nullopt : std::optional<int>(channels_.front().id);
    }
    notify_curves_changed();
    return true;
  }
  return false;
}

bool CurveEditor::has_channel(int curve_id) const noexcept {
  return find_channel(curve_id) != nullptr;
}

const CurveChannel* CurveEditor::find_channel(int curve_id) const noexcept {
  for (const auto& ch : channels_) {
    if (ch.id == curve_id) {
      return &ch;
    }
  }
  return nullptr;
}

CurveChannel* CurveEditor::find_channel_mut(int curve_id) noexcept {
  for (auto& ch : channels_) {
    if (ch.id == curve_id) {
      return &ch;
    }
  }
  return nullptr;
}

void CurveEditor::clear_channels() {
  channels_.clear();
  active_channel_id_ = std::nullopt;
  notify_curves_changed();
}

void CurveEditor::set_channel_visible(int curve_id, bool visible) {
  if (auto* ch = find_channel_mut(curve_id)) {
    ch->visible = visible;
    notify_curves_changed();
  }
}

void CurveEditor::set_channel_locked(int curve_id, bool locked) {
  if (auto* ch = find_channel_mut(curve_id)) {
    ch->locked = locked;
    notify_curves_changed();
  }
}

bool CurveEditor::is_channel_visible(int curve_id) const {
  const auto* ch = find_channel(curve_id);
  return ch ? ch->visible : false;
}

bool CurveEditor::is_channel_locked(int curve_id) const {
  const auto* ch = find_channel(curve_id);
  return ch ? ch->locked : false;
}

void CurveEditor::set_active_channel(int curve_id) {
  if (has_channel(curve_id)) {
    active_channel_id_ = curve_id;
    if (selection_ && !updating_from_selection_) {
      if (const auto* ch = find_channel(curve_id)) {
        if (ch->source_id >= 0) {
          updating_from_selection_ = true;
          selection_->select_track(ch->source_id);
          updating_from_selection_ = false;
        }
      }
    }
    notify_curves_changed();
  }
}

std::vector<int> CurveEditor::channels_of_kind(CurveKind kind) const {
  std::vector<int> result;
  for (const auto& ch : channels_) {
    if (ch.kind == kind) {
      result.push_back(ch.id);
    }
  }
  return result;
}

std::optional<int> CurveEditor::find_channel_by_kind_and_source(CurveKind kind,
                                                                int source_id) const {
  for (const auto& ch : channels_) {
    if (ch.kind == kind && ch.source_id == source_id) {
      return ch.id;
    }
  }
  return std::nullopt;
}

// ---------------------------------------------------------------------------
// Selection
// ---------------------------------------------------------------------------

void CurveEditor::select_point(int curve_id, int frame, bool extend) {
  if (!extend) {
    clear_selection();
  }
  if (auto* ch = find_channel_mut(curve_id)) {
    if (auto* pt = ch->mutable_point_at_frame(frame)) {
      pt->selected = true;
      active_channel_id_ = curve_id;
      scrub_to_frame(frame);
    }
  }
  notify_curves_changed();
}

void CurveEditor::deselect_point(int curve_id, int frame) {
  if (auto* ch = find_channel_mut(curve_id)) {
    if (auto* pt = ch->mutable_point_at_frame(frame)) {
      pt->selected = false;
    }
  }
  notify_curves_changed();
}

void CurveEditor::select_range(int min_frame, int max_frame, std::optional<int> curve_id,
                               bool extend) {
  if (!extend) {
    clear_selection();
  }
  const int low = std::min(min_frame, max_frame);
  const int high = std::max(min_frame, max_frame);

  for (auto& ch : channels_) {
    if (curve_id.has_value() && ch.id != *curve_id) {
      continue;
    }
    if (ch.locked || !ch.visible) {
      continue;
    }
    const std::size_t start_idx = ch.lower_bound_index(low);
    for (std::size_t i = start_idx; i < ch.points.size(); ++i) {
      if (ch.points[i].frame > high) {
        break;
      }
      ch.points[i].selected = true;
    }
  }
  notify_curves_changed();
}

void CurveEditor::box_select(double min_frame, double min_val, double max_frame, double max_val,
                             std::optional<int> curve_id, bool extend) {
  if (!extend) {
    clear_selection();
  }
  const double f_min = std::min(min_frame, max_frame);
  const double f_max = std::max(min_frame, max_frame);
  const double v_min = std::min(min_val, max_val);
  const double v_max = std::max(min_val, max_val);

  for (auto& ch : channels_) {
    if (curve_id.has_value() && ch.id != *curve_id) {
      continue;
    }
    if (ch.locked || !ch.visible) {
      continue;
    }
    const std::size_t start_idx = ch.lower_bound_index(static_cast<int>(std::floor(f_min)));
    for (std::size_t i = start_idx; i < ch.points.size(); ++i) {
      const auto& pt = ch.points[i];
      if (static_cast<double>(pt.frame) > f_max) {
        break;
      }
      if (static_cast<double>(pt.frame) >= f_min && pt.value >= v_min && pt.value <= v_max) {
        ch.points[i].selected = true;
      }
    }
  }
  notify_curves_changed();
}

void CurveEditor::select_all(std::optional<int> curve_id) {
  for (auto& ch : channels_) {
    if (curve_id.has_value() && ch.id != *curve_id) {
      continue;
    }
    if (ch.locked || !ch.visible) {
      continue;
    }
    for (auto& pt : ch.points) {
      pt.selected = true;
    }
  }
  notify_curves_changed();
}

void CurveEditor::clear_selection() {
  for (auto& ch : channels_) {
    for (auto& pt : ch.points) {
      pt.selected = false;
    }
  }
  notify_curves_changed();
}

void CurveEditor::invert_selection(std::optional<int> curve_id) {
  for (auto& ch : channels_) {
    if (curve_id.has_value() && ch.id != *curve_id) {
      continue;
    }
    if (ch.locked || !ch.visible) {
      continue;
    }
    for (auto& pt : ch.points) {
      pt.selected = !pt.selected;
    }
  }
  notify_curves_changed();
}

bool CurveEditor::is_point_selected(int curve_id, int frame) const {
  const auto* ch = find_channel(curve_id);
  if (!ch) {
    return false;
  }
  const auto* pt = ch->point_at_frame(frame);
  return pt ? pt->selected : false;
}

std::vector<SelectedPointRef> CurveEditor::selected_points() const {
  std::vector<SelectedPointRef> result;
  for (const auto& ch : channels_) {
    for (const auto& pt : ch.points) {
      if (pt.selected) {
        result.push_back(SelectedPointRef{.curve_id = ch.id, .frame = pt.frame, .value = pt.value});
      }
    }
  }
  return result;
}

std::size_t CurveEditor::selected_point_count() const {
  std::size_t count = 0;
  for (const auto& ch : channels_) {
    for (const auto& pt : ch.points) {
      if (pt.selected) {
        ++count;
      }
    }
  }
  return count;
}

bool CurveEditor::has_selection() const {
  return selected_point_count() > 0;
}

// ---------------------------------------------------------------------------
// Dragging (Requirement: drag)
// ---------------------------------------------------------------------------

bool CurveEditor::drag_selected(int frame_delta, double value_delta) {
  std::vector<CurveEditCommand::Delta> deltas;
  for (const auto& ch : channels_) {
    if (ch.locked || !ch.visible) {
      continue;
    }
    for (const auto& pt : ch.points) {
      if (pt.selected) {
        deltas.push_back(CurveEditCommand::Delta{.curve_id = ch.id,
                                                 .frame = pt.frame,
                                                 .before_val = pt.value,
                                                 .after_val = pt.value + value_delta});
      }
    }
  }

  if (deltas.empty()) {
    return false;
  }

  // Handle frame translation if requested
  if (frame_delta != 0) {
    for (auto& ch : channels_) {
      if (ch.locked || !ch.visible) {
        continue;
      }
      for (auto& pt : ch.points) {
        if (pt.selected) {
          pt.frame += frame_delta;
        }
      }
      std::ranges::sort(ch.points,
                        [](const CurvePoint& a, const CurvePoint& b) { return a.frame < b.frame; });
      ch.mark_bounds_dirty();
    }
  }

  // Apply value deltas
  for (const auto& d : deltas) {
    if (auto* ch = find_channel_mut(d.curve_id)) {
      if (auto* pt = ch->mutable_point_at_frame(d.frame + frame_delta)) {
        pt->value = d.after_val;
        ch->mark_bounds_dirty();
        sync_point_to_project(d.curve_id, pt->frame, pt->value);
      }
    }
  }

  auto cmd = std::make_unique<CurveEditCommand>(
      "Drag Selected Points", deltas,
      [this](const std::vector<CurveEditCommand::Delta>& ds, bool undo) {
        apply_deltas_internal(ds, undo);
      },
      active_channel_id_.value_or(-1), dragging_);

  push_command(std::move(cmd));
  notify_curves_changed();
  return true;
}

bool CurveEditor::drag_point(int curve_id, int frame, double new_value, int falloff_frames) {
  auto* ch = find_channel_mut(curve_id);
  if (!ch || ch->locked || !ch->visible) {
    return false;
  }
  auto* center_pt = ch->mutable_point_at_frame(frame);
  if (!center_pt) {
    return false;
  }

  const double current_val = center_pt->value;
  const double total_delta = new_value - current_val;
  if (std::abs(total_delta) < 1e-12) {
    return false;
  }

  std::vector<CurveEditCommand::Delta> deltas;

  if (falloff_frames <= 0) {
    deltas.push_back(CurveEditCommand::Delta{
        .curve_id = curve_id, .frame = frame, .before_val = current_val, .after_val = new_value});
    center_pt->value = new_value;
    sync_point_to_project(curve_id, frame, new_value);
  } else {
    for (auto& pt : ch->points) {
      const int dist = std::abs(pt.frame - frame);
      if (dist <= falloff_frames) {
        const double t = static_cast<double>(dist) / static_cast<double>(falloff_frames);
        const double bump = 0.5 * (1.0 + std::cos(kPi * t));
        const double delta = total_delta * bump;
        deltas.push_back(CurveEditCommand::Delta{.curve_id = curve_id,
                                                 .frame = pt.frame,
                                                 .before_val = pt.value,
                                                 .after_val = pt.value + delta});
        pt.value += delta;
        sync_point_to_project(curve_id, pt.frame, pt.value);
      }
    }
  }

  ch->mark_bounds_dirty();

  auto cmd = std::make_unique<CurveEditCommand>(
      "Drag Point", deltas,
      [this](const std::vector<CurveEditCommand::Delta>& ds, bool undo) {
        apply_deltas_internal(ds, undo);
      },
      curve_id, dragging_);

  push_command(std::move(cmd));
  notify_curves_changed();
  return true;
}

void CurveEditor::begin_drag() {
  dragging_ = true;
  drag_target_curve_ = active_channel_id_.value_or(-1);
  drag_initial_deltas_.clear();
  if (edit_stack_) {
    edit_stack_->begin_drag();
  }
}

bool CurveEditor::drag_to(int frame_delta, double value_delta) {
  if (!dragging_) {
    begin_drag();
  }
  return drag_selected(frame_delta, value_delta);
}

void CurveEditor::end_drag() {
  dragging_ = false;
  drag_target_curve_ = -1;
  drag_initial_deltas_.clear();
  if (edit_stack_) {
    edit_stack_->end_drag();
  }
}

// ---------------------------------------------------------------------------
// Direct Point Modification
// ---------------------------------------------------------------------------

bool CurveEditor::set_point_value(int curve_id, int frame, double new_value) {
  return drag_point(curve_id, frame, new_value, 0);
}

bool CurveEditor::insert_point(int curve_id, int frame, double value, bool is_keyframe) {
  auto* ch = find_channel_mut(curve_id);
  if (!ch || ch->locked) {
    return false;
  }
  if (auto* existing = ch->mutable_point_at_frame(frame)) {
    return set_point_value(curve_id, frame, value);
  }

  const std::size_t idx = ch->lower_bound_index(frame);
  ch->points.insert(ch->points.begin() + static_cast<long>(idx),
                    CurvePoint{.frame = frame, .value = value, .is_keyframe = is_keyframe});
  ch->mark_bounds_dirty();
  sync_point_to_project(curve_id, frame, value);

  std::vector<CurveEditCommand::Delta> deltas{CurveEditCommand::Delta{
      .curve_id = curve_id, .frame = frame, .before_val = 0.0, .after_val = value}};

  auto cmd = std::make_unique<CurveEditCommand>(
      "Insert Point", deltas,
      [this, is_keyframe](const std::vector<CurveEditCommand::Delta>& ds, bool undo) {
        for (const auto& d : ds) {
          if (undo) {
            remove_point(d.curve_id, d.frame);
          } else {
            insert_point(d.curve_id, d.frame, d.after_val, is_keyframe);
          }
        }
      },
      curve_id, false);

  push_command(std::move(cmd));
  notify_curves_changed();
  return true;
}

bool CurveEditor::remove_point(int curve_id, int frame) {
  auto* ch = find_channel_mut(curve_id);
  if (!ch || ch->locked) {
    return false;
  }
  const auto it = std::ranges::lower_bound(ch->points, frame, {}, &CurvePoint::frame);
  if (it != ch->points.end() && it->frame == frame) {
    const double val = it->value;
    const bool key = it->is_keyframe;
    ch->points.erase(it);
    ch->mark_bounds_dirty();

    std::vector<CurveEditCommand::Delta> deltas{CurveEditCommand::Delta{
        .curve_id = curve_id, .frame = frame, .before_val = val, .after_val = 0.0}};

    auto cmd = std::make_unique<CurveEditCommand>(
        "Remove Point", deltas,
        [this, key](const std::vector<CurveEditCommand::Delta>& ds, bool undo) {
          for (const auto& d : ds) {
            if (undo) {
              insert_point(d.curve_id, d.frame, d.before_val, key);
            } else {
              remove_point(d.curve_id, d.frame);
            }
          }
        },
        curve_id, false);

    push_command(std::move(cmd));
    notify_curves_changed();
    return true;
  }
  return false;
}

bool CurveEditor::delete_selected_points() {
  bool deleted_any = false;
  for (auto& ch : channels_) {
    if (ch.locked || !ch.visible) {
      continue;
    }
    const auto it =
        std::ranges::remove_if(ch.points, [](const CurvePoint& pt) { return pt.selected; });
    if (it.begin() != ch.points.end()) {
      ch.points.erase(it.begin(), ch.points.end());
      ch.mark_bounds_dirty();
      deleted_any = true;
    }
  }
  if (deleted_any) {
    notify_curves_changed();
  }
  return deleted_any;
}

// ---------------------------------------------------------------------------
// Smoothing (Requirement: smooth)
// ---------------------------------------------------------------------------

bool CurveEditor::smooth_curve(int curve_id, int window_size, double strength,
                               std::optional<int> min_frame, std::optional<int> max_frame) {
  auto* ch = find_channel_mut(curve_id);
  if (!ch || ch->locked || !ch->visible || ch->points.size() < 3) {
    return false;
  }

  const double s = std::clamp(strength, 0.0, 1.0);
  if (s <= 0.0) {
    return false;
  }

  const int radius = std::max(1, (window_size - 1) / 2);
  const auto count = static_cast<long>(ch->points.size());

  const int f_min = min_frame.value_or(std::numeric_limits<int>::min());
  const int f_max = max_frame.value_or(std::numeric_limits<int>::max());

  std::vector<double> smoothed_vals(ch->points.size());
  std::vector<CurveEditCommand::Delta> deltas;

  for (long i = 0; i < count; ++i) {
    const auto& pt = ch->points[static_cast<std::size_t>(i)];
    if (pt.frame < f_min || pt.frame > f_max) {
      smoothed_vals[static_cast<std::size_t>(i)] = pt.value;
      continue;
    }

    double sum = 0.0;
    double weight = 0.0;
    for (int d = -radius; d <= radius; ++d) {
      // Linear triangle / moving average weights
      const double w = 1.0 - static_cast<double>(std::abs(d)) / static_cast<double>(radius + 1);
      sum += w * sample_with_odd_reflection(ch->points, i + d);
      weight += w;
    }
    const double avg = sum / weight;
    const double final_val = (1.0 - s) * pt.value + s * avg;
    smoothed_vals[static_cast<std::size_t>(i)] = final_val;

    deltas.push_back(CurveEditCommand::Delta{
        .curve_id = curve_id, .frame = pt.frame, .before_val = pt.value, .after_val = final_val});
  }

  if (deltas.empty()) {
    return false;
  }

  for (std::size_t i = 0; i < ch->points.size(); ++i) {
    ch->points[i].value = smoothed_vals[i];
    sync_point_to_project(curve_id, ch->points[i].frame, ch->points[i].value);
  }
  ch->mark_bounds_dirty();

  auto cmd = std::make_unique<CurveEditCommand>(
      "Smooth Curve", deltas,
      [this](const std::vector<CurveEditCommand::Delta>& ds, bool undo) {
        apply_deltas_internal(ds, undo);
      },
      curve_id, false);

  push_command(std::move(cmd));
  notify_curves_changed();
  return true;
}

bool CurveEditor::smooth_selected(int window_size, double strength) {
  bool any_smoothed = false;
  for (auto& ch : channels_) {
    if (ch.locked || !ch.visible) {
      continue;
    }
    int min_f = std::numeric_limits<int>::max();
    int max_f = std::numeric_limits<int>::min();
    bool has_sel = false;
    for (const auto& pt : ch.points) {
      if (pt.selected) {
        has_sel = true;
        min_f = std::min(min_f, pt.frame);
        max_f = std::max(max_f, pt.frame);
      }
    }
    if (has_sel) {
      any_smoothed |= smooth_curve(ch.id, window_size, strength, min_f, max_f);
    }
  }
  return any_smoothed;
}

bool CurveEditor::smooth_all_visible(int window_size, double strength) {
  bool any_smoothed = false;
  for (const auto& ch : channels_) {
    if (!ch.locked && ch.visible) {
      any_smoothed |= smooth_curve(ch.id, window_size, strength);
    }
  }
  return any_smoothed;
}

// ---------------------------------------------------------------------------
// Filtering (Requirement: filter)
// ---------------------------------------------------------------------------

bool CurveEditor::filter_curve(int curve_id, double strength, std::optional<int> min_frame,
                               std::optional<int> max_frame) {
  auto* ch = find_channel_mut(curve_id);
  if (!ch || ch->locked || !ch->visible || ch->points.size() < 3) {
    return false;
  }

  const double s = std::clamp(strength, 0.0, 1.0);
  if (s <= 0.0) {
    return false;
  }

  const auto count = static_cast<long>(ch->points.size());
  // Frequency cut-off sigma: scales with strength
  const double sigma = std::max(0.75, s * static_cast<double>(count) / 16.0);
  const int reach = std::min(30, static_cast<int>(std::ceil(3.0 * sigma)));

  const int f_min = min_frame.value_or(std::numeric_limits<int>::min());
  const int f_max = max_frame.value_or(std::numeric_limits<int>::max());

  std::vector<double> filtered_vals(ch->points.size());
  std::vector<CurveEditCommand::Delta> deltas;

  for (long i = 0; i < count; ++i) {
    const auto& pt = ch->points[static_cast<std::size_t>(i)];
    if (pt.frame < f_min || pt.frame > f_max) {
      filtered_vals[static_cast<std::size_t>(i)] = pt.value;
      continue;
    }

    double sum = 0.0;
    double weight = 0.0;
    for (int d = -reach; d <= reach; ++d) {
      const double w = std::exp(-0.5 * static_cast<double>(d * d) / (sigma * sigma));
      sum += w * sample_with_odd_reflection(ch->points, i + d);
      weight += w;
    }
    const double val = sum / weight;
    filtered_vals[static_cast<std::size_t>(i)] = val;

    deltas.push_back(CurveEditCommand::Delta{
        .curve_id = curve_id, .frame = pt.frame, .before_val = pt.value, .after_val = val});
  }

  if (deltas.empty()) {
    return false;
  }

  for (std::size_t i = 0; i < ch->points.size(); ++i) {
    ch->points[i].value = filtered_vals[i];
    sync_point_to_project(curve_id, ch->points[i].frame, ch->points[i].value);
  }
  ch->mark_bounds_dirty();

  auto cmd = std::make_unique<CurveEditCommand>(
      "Filter Curve", deltas,
      [this](const std::vector<CurveEditCommand::Delta>& ds, bool undo) {
        apply_deltas_internal(ds, undo);
      },
      curve_id, false);

  push_command(std::move(cmd));
  notify_curves_changed();
  return true;
}

bool CurveEditor::filter_selected(double strength) {
  bool any_filtered = false;
  for (auto& ch : channels_) {
    if (ch.locked || !ch.visible) {
      continue;
    }
    int min_f = std::numeric_limits<int>::max();
    int max_f = std::numeric_limits<int>::min();
    bool has_sel = false;
    for (const auto& pt : ch.points) {
      if (pt.selected) {
        has_sel = true;
        min_f = std::min(min_f, pt.frame);
        max_f = std::max(max_f, pt.frame);
      }
    }
    if (has_sel) {
      any_filtered |= filter_curve(ch.id, strength, min_f, max_f);
    }
  }
  return any_filtered;
}

bool CurveEditor::filter_all_visible(double strength) {
  bool any_filtered = false;
  for (const auto& ch : channels_) {
    if (!ch.locked && ch.visible) {
      any_filtered |= filter_curve(ch.id, strength);
    }
  }
  return any_filtered;
}

bool CurveEditor::filter_outliers(int curve_id, double threshold, OutlierMode mode) {
  auto* ch = find_channel_mut(curve_id);
  if (!ch || ch->locked || !ch->visible || ch->points.size() < 3) {
    return false;
  }

  std::vector<CurveEditCommand::Delta> deltas;
  const auto count = static_cast<long>(ch->points.size());

  for (long i = 0; i < count; ++i) {
    const double curr = ch->points[static_cast<std::size_t>(i)].value;
    std::vector<double> window;
    window.reserve(5);
    for (int d = -2; d <= 2; ++d) {
      if (d == 0) {
        continue;
      }
      const long idx = i + d;
      if (idx >= 0 && idx < count) {
        window.push_back(ch->points[static_cast<std::size_t>(idx)].value);
      }
    }
    if (window.empty()) {
      continue;
    }
    std::ranges::sort(window);
    const double median = (window.size() % 2 == 1)
                              ? window[window.size() / 2]
                              : 0.5 * (window[window.size() / 2 - 1] + window[window.size() / 2]);
    const double diff = std::abs(curr - median);

    if (diff > threshold) {
      double target_val = curr;
      if (mode == OutlierMode::kInterpolate) {
        target_val = median;
      } else if (mode == OutlierMode::kClamp) {
        target_val = (curr > median) ? (median + threshold) : (median - threshold);
      }

      deltas.push_back(
          CurveEditCommand::Delta{.curve_id = curve_id,
                                  .frame = ch->points[static_cast<std::size_t>(i)].frame,
                                  .before_val = curr,
                                  .after_val = target_val});
    }
  }

  if (deltas.empty()) {
    return false;
  }

  for (const auto& d : deltas) {
    if (auto* pt = ch->mutable_point_at_frame(d.frame)) {
      pt->value = d.after_val;
      sync_point_to_project(curve_id, pt->frame, pt->value);
    }
  }

  ch->mark_bounds_dirty();

  auto cmd = std::make_unique<CurveEditCommand>(
      "Filter Outliers", deltas,
      [this](const std::vector<CurveEditCommand::Delta>& ds, bool undo) {
        apply_deltas_internal(ds, undo);
      },
      curve_id, false);

  push_command(std::move(cmd));
  notify_curves_changed();
  return true;
}

// ---------------------------------------------------------------------------
// Overlay Deviation (Requirement: overlay deviation)
// ---------------------------------------------------------------------------

void CurveEditor::set_deviation_overlay(DeviationOverlay overlay) {
  deviation_overlay_ = std::move(overlay);
  deviation_overlay_.recompute_stats();
  notify_curves_changed();
}

void CurveEditor::clear_deviation_overlay() {
  deviation_overlay_.points.clear();
  deviation_overlay_.recompute_stats();
  notify_curves_changed();
}

void CurveEditor::set_deviation_threshold(double threshold_px) {
  deviation_overlay_.threshold_px = threshold_px;
  deviation_overlay_.recompute_stats();
  notify_curves_changed();
}

bool CurveEditor::is_frame_deviation_flagged(int frame) const {
  return deviation_overlay_.is_flagged_at_frame(frame);
}

double CurveEditor::deviation_at_frame(int frame) const {
  return deviation_overlay_.deviation_at_frame(frame);
}

void CurveEditor::update_deviation_from_project() {
  if (!project_) {
    return;
  }

  DeviationOverlay overlay;
  overlay.name = "Solved Deviation Overlay";
  overlay.threshold_px = deviation_overlay_.threshold_px;

  std::map<int, std::vector<double>> residuals_by_frame;

  // Calculate per-frame reprojection residuals
  const Intrinsics k{.fx = project_->camera.fx,
                     .fy = project_->camera.fy,
                     .cx = project_->camera.cx,
                     .cy = project_->camera.cy};

  std::map<int, Sophus::SE3d> poses_by_frame;
  for (const auto& pose : project_->poses) {
    poses_by_frame[pose.frame] = pose.camera_from_world;
  }

  std::map<int, Vec3> points_by_id;
  for (const auto& pt : project_->points) {
    points_by_id[pt.track_id] = pt.position;
  }

  for (const auto& tr : project_->tracks) {
    const auto pt_it = points_by_id.find(tr.id);
    if (pt_it == points_by_id.end()) {
      continue;
    }
    const Vec3& pt3d = pt_it->second;

    for (const auto& obs : tr.observations) {
      const auto pose_it = poses_by_frame.find(obs.frame);
      if (pose_it == poses_by_frame.end()) {
        continue;
      }
      const Vec3 p_cam = pose_it->second * pt3d;
      if (p_cam.z() <= 1e-4) {
        continue;
      }
      const Vec2 proj(k.fx * p_cam.x() / p_cam.z() + k.cx, k.fy * p_cam.y() / p_cam.z() + k.cy);
      const double err = (proj - obs.uv).norm();
      residuals_by_frame[obs.frame].push_back(err);
    }
  }

  for (const auto& [frame, errs] : residuals_by_frame) {
    if (errs.empty()) {
      continue;
    }
    double sum = 0.0;
    for (double e : errs) {
      sum += e;
    }
    const double avg = sum / static_cast<double>(errs.size());
    overlay.points.push_back(DeviationPoint{.frame = frame, .deviation_px = avg});
  }

  set_deviation_overlay(std::move(overlay));
}

bool CurveEditor::smooth_flagged_regions(int curve_id, int window_size, double strength) {
  if (deviation_overlay_.empty()) {
    return false;
  }
  auto* ch = find_channel_mut(curve_id);
  if (!ch) {
    return false;
  }

  bool any_smoothed = false;
  int run_start = -1;
  int run_end = -1;

  for (const auto& pt : deviation_overlay_.points) {
    if (pt.flagged) {
      if (run_start == -1) {
        run_start = pt.frame;
      }
      run_end = pt.frame;
    } else if (run_start != -1) {
      // Finished a run of flagged frames: smooth with slight padding
      any_smoothed |= smooth_curve(curve_id, window_size, strength, run_start - 2, run_end + 2);
      run_start = -1;
      run_end = -1;
    }
  }
  if (run_start != -1) {
    any_smoothed |= smooth_curve(curve_id, window_size, strength, run_start - 2, run_end + 2);
  }

  return any_smoothed;
}

// ---------------------------------------------------------------------------
// 5,000-Frame Performance & Display Decimation (Requirement 1)
// ---------------------------------------------------------------------------

std::vector<DisplaySample> CurveEditor::sample_for_viewport(int curve_id,
                                                            const CurveViewport& viewport) const {
  const auto* ch = find_channel(curve_id);
  if (!ch || ch->points.empty() || viewport.pixel_width <= 0) {
    return {};
  }

  const double f_min = viewport.min_frame;
  const double f_max = viewport.max_frame;
  if (f_max <= f_min) {
    return {};
  }

  const std::size_t start_idx = ch->lower_bound_index(static_cast<int>(std::floor(f_min)));
  if (start_idx >= ch->points.size()) {
    return {};
  }

  std::vector<DisplaySample> bins(static_cast<std::size_t>(viewport.pixel_width));
  std::vector<bool> bin_populated(static_cast<std::size_t>(viewport.pixel_width), false);

  const double px_scale = static_cast<double>(viewport.pixel_width) / (f_max - f_min);

  for (std::size_t i = start_idx; i < ch->points.size(); ++i) {
    const auto& pt = ch->points[i];
    if (static_cast<double>(pt.frame) > f_max) {
      break;
    }
    const int px = static_cast<int>((static_cast<double>(pt.frame) - f_min) * px_scale);
    if (px < 0 || px >= viewport.pixel_width) {
      continue;
    }

    const auto u_px = static_cast<std::size_t>(px);
    if (!bin_populated[u_px]) {
      bin_populated[u_px] = true;
      bins[u_px].frame = pt.frame;
      bins[u_px].value = pt.value;
      bins[u_px].min_val = pt.value;
      bins[u_px].max_val = pt.value;
      bins[u_px].has_keyframe = pt.is_keyframe;
      bins[u_px].has_selection = pt.selected;
    } else {
      bins[u_px].value = pt.value;  // Keep latest value in column
      if (pt.value < bins[u_px].min_val) {
        bins[u_px].min_val = pt.value;
      }
      if (pt.value > bins[u_px].max_val) {
        bins[u_px].max_val = pt.value;
      }
      bins[u_px].has_keyframe |= pt.is_keyframe;
      bins[u_px].has_selection |= pt.selected;
    }
  }

  std::vector<DisplaySample> result;
  result.reserve(bins.size());
  for (std::size_t i = 0; i < bins.size(); ++i) {
    if (bin_populated[i]) {
      result.push_back(bins[i]);
    }
  }
  return result;
}

// ---------------------------------------------------------------------------
// Scrubbing & Selection Sync
// ---------------------------------------------------------------------------

void CurveEditor::scrub_to_frame(int frame) {
  if (current_frame_ == frame) {
    return;
  }
  current_frame_ = frame;
  if (selection_ && !updating_from_selection_) {
    updating_from_selection_ = true;
    selection_->select_frame(frame);
    updating_from_selection_ = false;
  }
  if (on_frame_changed_) {
    on_frame_changed_(frame);
  }
  notify_curves_changed();
}

// ---------------------------------------------------------------------------
// Private Helpers
// ---------------------------------------------------------------------------

void CurveEditor::push_command(std::unique_ptr<CurveEditCommand> cmd) {
  if (edit_stack_ && project_) {
    edit_stack_->record(*project_, std::move(cmd));
  }
}

void CurveEditor::notify_curves_changed() {
  if (on_curves_changed_) {
    on_curves_changed_();
  }
}

void CurveEditor::sync_point_to_project(int curve_id, int frame, double val) {
  if (!project_) {
    return;
  }
  const auto* ch = find_channel(curve_id);
  if (!ch) {
    return;
  }

  if (ch->kind == CurveKind::kFocal) {
    project_->camera.fx = val;
    project_->camera.fy = val;
  } else if (ch->kind == CurveKind::kTrackerX && ch->source_id >= 0) {
    for (auto& tr : project_->trackers) {
      if (tr.id == ch->source_id) {
        if (const auto s = tr.sample(frame)) {
          tr.set_key(frame, Vec2(val, s->position.y()));
        }
        break;
      }
    }
  } else if (ch->kind == CurveKind::kTrackerY && ch->source_id >= 0) {
    for (auto& tr : project_->trackers) {
      if (tr.id == ch->source_id) {
        if (const auto s = tr.sample(frame)) {
          tr.set_key(frame, Vec2(s->position.x(), val));
        }
        break;
      }
    }
  }
}

void CurveEditor::apply_deltas_internal(const std::vector<CurveEditCommand::Delta>& deltas,
                                        bool undo) {
  for (const auto& d : deltas) {
    if (auto* ch = find_channel_mut(d.curve_id)) {
      if (auto* pt = ch->mutable_point_at_frame(d.frame)) {
        pt->value = undo ? d.before_val : d.after_val;
        ch->mark_bounds_dirty();
        sync_point_to_project(d.curve_id, pt->frame, pt->value);
      }
    }
  }
  notify_curves_changed();
}

}  // namespace librecam
