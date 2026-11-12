#include "tracking/autotrack_panel.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace librecam {

namespace {

std::string default_region_name(RegionKind kind, int id) {
  switch (kind) {
    case RegionKind::kWholeFrame:
      return "Whole Frame " + std::to_string(id);
    case RegionKind::kMatteSequence:
      return "Matte Sequence " + std::to_string(id);
    case RegionKind::kSplineMatte:
      return "Spline Matte " + std::to_string(id);
  }
  return "Region " + std::to_string(id);
}

}  // namespace

// ---- Built-in Presets ------------------------------------------------------------------------

std::vector<AutotrackPreset> built_in_presets() {
  std::vector<AutotrackPreset> list;

  // 1. Default (Standard balanced tracking)
  {
    AutotrackPreset p;
    p.kind = AutotrackPresetKind::kDefault;
    p.name = "default";
    p.description = "Balanced default settings suitable for typical VFX and matchmove shots.";
    p.settings.min_active = 20;
    p.settings.max_active = 60;
    p.settings.min_distance_px = 12.0;
    p.settings.min_track_length = 5;
    p.settings.sensitivity = 0.5;
    p.settings.search_interval = 1;
    p.settings.image_scale = 1;
    p.settings.pattern_half = 8.0;
    p.settings.search_half = 8.0;
    list.push_back(std::move(p));
  }

  // 2. Fast Preview (Quick turnaround, downscaled search)
  {
    AutotrackPreset p;
    p.kind = AutotrackPresetKind::kFastPreview;
    p.name = "fast";
    p.description = "Fast coarse tracking using 2x downscaled detection and 4-frame stride.";
    p.settings.min_active = 12;
    p.settings.max_active = 36;
    p.settings.min_distance_px = 16.0;
    p.settings.min_track_length = 4;
    p.settings.sensitivity = 0.4;
    p.settings.search_interval = 4;
    p.settings.image_scale = 2;
    p.settings.pattern_half = 6.0;
    p.settings.search_half = 10.0;
    list.push_back(std::move(p));
  }

  // 3. Dense (Structure from motion / high density point clouds)
  {
    AutotrackPreset p;
    p.kind = AutotrackPresetKind::kDense;
    p.name = "dense";
    p.description = "High point density and strict spacing for detailed 3D scene reconstruction.";
    p.settings.min_active = 40;
    p.settings.max_active = 100;
    p.settings.min_distance_px = 8.0;
    p.settings.min_track_length = 8;
    p.settings.sensitivity = 0.7;
    p.settings.search_interval = 1;
    p.settings.image_scale = 1;
    p.settings.pattern_half = 8.0;
    p.settings.search_half = 12.0;
    list.push_back(std::move(p));
  }

  // 4. Fast Motion (Rapid camera movement / high displacement)
  {
    AutotrackPreset p;
    p.kind = AutotrackPresetKind::kFastMotion;
    p.name = "fast_motion";
    p.description =
        "Large search window and robust pattern size for rapid pans and hand-held shake.";
    p.settings.min_active = 20;
    p.settings.max_active = 60;
    p.settings.min_distance_px = 14.0;
    p.settings.min_track_length = 4;
    p.settings.sensitivity = 0.6;
    p.settings.search_interval = 1;
    p.settings.image_scale = 1;
    p.settings.pattern_half = 10.0;
    p.settings.search_half = 20.0;
    list.push_back(std::move(p));
  }

  // 5. Slow Subtle (Slow pan / subtle drift)
  {
    AutotrackPreset p;
    p.kind = AutotrackPresetKind::kSlowSubtle;
    p.name = "slow_subtle";
    p.description =
        "Tight search window and long track duration requirement for slow camera moves.";
    p.settings.min_active = 25;
    p.settings.max_active = 70;
    p.settings.min_distance_px = 10.0;
    p.settings.min_track_length = 10;
    p.settings.sensitivity = 0.5;
    p.settings.search_interval = 2;
    p.settings.image_scale = 1;
    p.settings.pattern_half = 6.0;
    p.settings.search_half = 8.0;
    list.push_back(std::move(p));
  }

  // 6. Low Texture (Feature-sparse or low-contrast plates)
  {
    AutotrackPreset p;
    p.kind = AutotrackPresetKind::kLowTexture;
    p.name = "low_texture";
    p.description = "High sensitivity to detect subtle contrast on low-textured or noisy surfaces.";
    p.settings.min_active = 15;
    p.settings.max_active = 45;
    p.settings.min_distance_px = 14.0;
    p.settings.min_track_length = 5;
    p.settings.sensitivity = 0.85;
    p.settings.search_interval = 1;
    p.settings.image_scale = 1;
    p.settings.pattern_half = 10.0;
    p.settings.search_half = 14.0;
    list.push_back(std::move(p));
  }

  return list;
}

AutotrackPreset get_preset(AutotrackPresetKind kind) {
  for (const auto& p : built_in_presets()) {
    if (p.kind == kind) {
      return p;
    }
  }
  return built_in_presets().front();
}

Result<AutotrackPreset> find_preset(std::string_view name) {
  for (const auto& p : built_in_presets()) {
    if (p.name == name) {
      return p;
    }
  }
  return Error{"unknown autotrack preset: " + std::string(name)};
}

// ---- SplineMatte -----------------------------------------------------------------------------

std::vector<int> SplineMatte::keyframes() const {
  std::vector<int> result;
  result.reserve(spline_keys_.size());
  for (const auto& [frame, _] : spline_keys_) {
    result.push_back(frame);
  }
  return result;
}

bool SplineMatte::has_keyframe(int frame) const noexcept {
  return spline_keys_.find(frame) != spline_keys_.end();
}

void SplineMatte::set_keyframe(int frame, std::vector<Vec2> points) {
  spline_keys_[frame] = std::move(points);
}

bool SplineMatte::remove_keyframe(int frame) {
  return spline_keys_.erase(frame) > 0;
}

const std::vector<Vec2>* SplineMatte::keyframe_points(int frame) const {
  const auto it = spline_keys_.find(frame);
  return it != spline_keys_.end() ? &it->second : nullptr;
}

std::vector<Vec2> SplineMatte::control_points_at(int frame) const {
  if (spline_keys_.empty()) {
    return {};
  }
  const auto after = spline_keys_.lower_bound(frame);
  if (after == spline_keys_.begin()) {
    return after->second;
  }
  const auto before = std::prev(after);
  if (after == spline_keys_.end() || after->second.size() != before->second.size()) {
    return before->second;
  }
  const double t = static_cast<double>(frame - before->first) / (after->first - before->first);
  std::vector<Vec2> out(before->second.size());
  for (std::size_t i = 0; i < out.size(); ++i) {
    out[i] = (1.0 - t) * before->second[i] + t * after->second[i];
  }
  return out;
}

std::vector<Vec2> SplineMatte::outline(int frame, int segments_per_span) const {
  const std::vector<Vec2> control = control_points_at(frame);
  if (control.size() < 3) {
    return {};
  }
  return track::spline_outline(control, segments_per_span);
}

bool SplineMatte::contains(int frame, const Vec2& point) const {
  AutotrackRegion region;
  region.kind = RegionKind::kSplineMatte;
  region.spline_keys = spline_keys_;
  return track::region_contains(region, frame, point);
}

std::size_t SplineMatte::point_count() const noexcept {
  return spline_keys_.empty() ? 0 : spline_keys_.begin()->second.size();
}

void SplineMatte::set_point(int frame, std::size_t point_index, const Vec2& position) {
  const auto it = spline_keys_.find(frame);
  if (it != spline_keys_.end()) {
    if (point_index < it->second.size()) {
      it->second[point_index] = position;
    }
    return;
  }

  std::vector<Vec2> pts = control_points_at(frame);
  if (point_index < pts.size()) {
    pts[point_index] = position;
    spline_keys_[frame] = std::move(pts);
  }
}

void SplineMatte::add_point(const Vec2& position) {
  if (spline_keys_.empty()) {
    spline_keys_[0] = {position};
    return;
  }
  for (auto& [_, pts] : spline_keys_) {
    pts.push_back(position);
  }
}

void SplineMatte::insert_point(std::size_t index, const Vec2& position) {
  if (spline_keys_.empty()) {
    spline_keys_[0] = {position};
    return;
  }
  for (auto& [_, pts] : spline_keys_) {
    if (index <= pts.size()) {
      pts.insert(pts.begin() + static_cast<std::ptrdiff_t>(index), position);
    } else {
      pts.push_back(position);
    }
  }
}

bool SplineMatte::remove_point(std::size_t index) {
  if (spline_keys_.empty()) {
    return false;
  }
  if (index >= spline_keys_.begin()->second.size()) {
    return false;
  }
  for (auto& [_, pts] : spline_keys_) {
    pts.erase(pts.begin() + static_cast<std::ptrdiff_t>(index));
  }
  return true;
}

void SplineMatte::translate_at(int frame, const Vec2& delta) {
  std::vector<Vec2> pts = control_points_at(frame);
  for (Vec2& p : pts) {
    p += delta;
  }
  spline_keys_[frame] = std::move(pts);
}

void SplineMatte::scale_at(int frame, const Vec2& center, double scale_x, double scale_y) {
  std::vector<Vec2> pts = control_points_at(frame);
  for (Vec2& p : pts) {
    p.x() = center.x() + (p.x() - center.x()) * scale_x;
    p.y() = center.y() + (p.y() - center.y()) * scale_y;
  }
  spline_keys_[frame] = std::move(pts);
}

// ---- AutotrackRegionModel --------------------------------------------------------------------

AutotrackRegionModel::AutotrackRegionModel(int id, RegionKind kind, std::string name)
    : id_(id), kind_(kind), name_(std::move(name)) {
  settings_ = get_preset(AutotrackPresetKind::kDefault).settings;
}

void AutotrackRegionModel::apply_preset(AutotrackPresetKind kind) {
  settings_ = get_preset(kind).settings;
}

bool AutotrackRegionModel::apply_preset(std::string_view name) {
  const auto res = find_preset(name);
  if (!res.ok()) {
    return false;
  }
  settings_ = res.value().settings;
  return true;
}

AutotrackRegion AutotrackRegionModel::to_core_region() const {
  AutotrackRegion r;
  r.kind = kind_;
  r.point_group = point_group_;
  r.settings = settings_;
  r.mattes = mattes_;
  r.spline_keys = spline_.keys();
  r.disabled = disabled_ranges_;
  return r;
}

bool AutotrackRegionModel::contains(int frame, const Vec2& position) const {
  if (!enabled_) {
    return false;
  }
  return track::region_contains(to_core_region(), frame, position);
}

// ---- Undoable Commands -----------------------------------------------------------------------

AutotrackAddRegionCommand::AutotrackAddRegionCommand(
    AutotrackRegionModel region, std::function<void(AutotrackRegionModel)> do_fn,
    std::function<void(int)> undo_fn)
    : Command(Kind::kNone),
      region_(std::move(region)),
      do_fn_(std::move(do_fn)),
      undo_fn_(std::move(undo_fn)) {}

void AutotrackAddRegionCommand::do_edit(Project&) const {
  if (do_fn_) {
    do_fn_(region_);
  }
}

void AutotrackAddRegionCommand::undid_on(Project&) const {
  if (undo_fn_) {
    undo_fn_(region_.id());
  }
}

AutotrackCommitCommand::AutotrackCommitCommand(std::vector<Tracker> added_trackers,
                                               SelectionModel* selection)
    : Command(Kind::kTrackDrag),
      added_trackers_(std::move(added_trackers)),
      selection_(selection) {}

void AutotrackCommitCommand::do_edit(Project& project) const {
  for (const Tracker& t : added_trackers_) {
    project.trackers.push_back(t);
  }
  if (selection_ != nullptr && !added_trackers_.empty()) {
    selection_->select_track(added_trackers_.back().id);
  }
}

void AutotrackCommitCommand::undid_on(Project& project) const {
  for (const Tracker& added : added_trackers_) {
    const auto it = std::remove_if(project.trackers.begin(), project.trackers.end(),
                                   [&](const Tracker& t) { return t.id == added.id; });
    project.trackers.erase(it, project.trackers.end());
  }
  if (selection_ != nullptr) {
    selection_->clear();
  }
}

SplineEditCommand::SplineEditCommand(
    int region_id, std::map<int, std::vector<Vec2>> before_keys,
    std::map<int, std::vector<Vec2>> after_keys,
    std::function<void(int, std::map<int, std::vector<Vec2>>)> apply_fn)
    : Command(Kind::kNone),
      region_id_(region_id),
      before_keys_(std::move(before_keys)),
      after_keys_(std::move(after_keys)),
      apply_fn_(std::move(apply_fn)) {}

void SplineEditCommand::do_edit(Project&) const {
  if (apply_fn_) {
    apply_fn_(region_id_, after_keys_);
  }
}

void SplineEditCommand::undid_on(Project&) const {
  if (apply_fn_) {
    apply_fn_(region_id_, before_keys_);
  }
}

// ---- SplineMatteOverlay ----------------------------------------------------------------------

SplineMatteOverlay::SplineMatteOverlay(AutotrackPanel& panel) : panel_(panel) {}

void SplineMatteOverlay::draw(const LibreCam::OverlayContext& context,
                              std::vector<LibreCam::DrawCommand>& out) const {
  const AutotrackRegionModel* reg = panel_.active_region();
  if (reg == nullptr || reg->kind() != RegionKind::kSplineMatte || !reg->enabled()) {
    return;
  }

  const std::vector<Vec2> control = reg->spline().control_points_at(context.frame);
  if (control.size() < 3) {
    return;
  }

  const std::vector<Vec2> outline = reg->spline().outline(context.frame);
  if (outline.size() >= 2) {
    for (std::size_t i = 0; i < outline.size(); ++i) {
      const std::size_t next = (i + 1) % outline.size();
      LibreCam::DrawCommand cmd;
      cmd.kind = LibreCam::DrawKind::kLine;
      cmd.a = LibreCam::Point2{outline[i].x(), outline[i].y()};
      cmd.b = LibreCam::Point2{outline[next].x(), outline[next].y()};
      cmd.colour = "accent";
      out.push_back(cmd);
    }
  }

  // Draw control point handles
  const bool is_key = reg->spline().has_keyframe(context.frame);
  for (const Vec2& cp : control) {
    LibreCam::DrawCommand cmd;
    cmd.kind = LibreCam::DrawKind::kCircle;
    cmd.a = LibreCam::Point2{cp.x(), cp.y()};
    cmd.radius = 4.0;
    cmd.colour = is_key ? "accent" : "idle";
    out.push_back(cmd);
  }
}

std::optional<LibreCam::Hit> SplineMatteOverlay::hitTest(
    const LibreCam::Point2& point, double tolerance_px,
    const LibreCam::OverlayContext& context) const {
  const AutotrackRegionModel* reg = panel_.active_region();
  if (reg == nullptr || reg->kind() != RegionKind::kSplineMatte || !reg->enabled()) {
    return std::nullopt;
  }

  const std::vector<Vec2> control = reg->spline().control_points_at(context.frame);
  const double tol = tolerance_px / std::max(context.zoom, 1e-9);

  // Test control point handles first
  for (std::size_t i = 0; i < control.size(); ++i) {
    const double dist = std::hypot(point.x - control[i].x(), point.y - control[i].y());
    if (dist <= tol) {
      return LibreCam::Hit{
          .overlayId = id(),
          .itemId = "spline",
          .handleId = "cp_" + std::to_string(i),
          .distancePx = dist,
      };
    }
  }

  // Test inside spline polygon
  if (reg->contains(context.frame, Vec2(point.x, point.y))) {
    return LibreCam::Hit{
        .overlayId = id(),
        .itemId = "spline",
        .handleId = "",
        .distancePx = 0.0,
    };
  }

  return std::nullopt;
}

std::vector<LibreCam::Handle> SplineMatteOverlay::handlesOf(const std::string& item_id) const {
  if (item_id != "spline") {
    return {};
  }
  const AutotrackRegionModel* reg = panel_.active_region();
  if (reg == nullptr || reg->kind() != RegionKind::kSplineMatte) {
    return {};
  }

  const std::vector<Vec2> control = reg->spline().control_points_at(panel_.current_frame());
  std::vector<LibreCam::Handle> handles;
  handles.reserve(control.size());
  for (std::size_t i = 0; i < control.size(); ++i) {
    handles.push_back(LibreCam::Handle{
        .id = "cp_" + std::to_string(i),
        .kind = LibreCam::HandleKind::kMove,
        .position = LibreCam::Point2{control[i].x(), control[i].y()},
    });
  }
  return handles;
}

bool SplineMatteOverlay::dragHandle(const std::string& item_id, const std::string& handle_id,
                                    const LibreCam::Point2& to) {
  if (item_id != "spline" || handle_id.rfind("cp_", 0) != 0) {
    return false;
  }
  AutotrackRegionModel* reg = panel_.active_region();
  if (reg == nullptr || reg->kind() != RegionKind::kSplineMatte) {
    return false;
  }

  const std::size_t idx = static_cast<std::size_t>(std::stoul(handle_id.substr(3)));
  reg->spline_mut().set_point(panel_.current_frame(), idx, Vec2(to.x, to.y));
  return true;
}

// ---- AutotrackPanel --------------------------------------------------------------------------

AutotrackPanel::AutotrackPanel(Project& project, EditStack* edit_stack, SelectionModel* selection,
                               LibreCam::JobSystem* job_system)
    : project_(project), edit_stack_(edit_stack), selection_(selection), job_system_(job_system) {
  // Shipped with a default whole frame region ready to run
  add_whole_frame_region();
}

AutotrackPanel::~AutotrackPanel() {
  stop();
  wait();
}

AutotrackPanel::AutotrackPanel(AutotrackPanel&& other) noexcept
    : project_(other.project_),
      edit_stack_(other.edit_stack_),
      selection_(other.selection_),
      job_system_(other.job_system_),
      frames_(other.frames_),
      current_frame_(other.current_frame_),
      seed_(other.seed_),
      driver_options_(other.driver_options_),
      regions_(std::move(other.regions_)),
      next_region_id_(other.next_region_id_),
      active_region_id_(other.active_region_id_),
      handoff_mode_(other.handoff_mode_),
      manual_tracker_ids_(std::move(other.manual_tracker_ids_)),
      recent_auto_tracker_ids_(std::move(other.recent_auto_tracker_ids_)),
      stop_requested_(other.stop_requested_.load()),
      is_running_(other.is_running_.load()),
      active_job_id_(other.active_job_id_),
      last_report_(std::move(other.last_report_)),
      auto_commit_(other.auto_commit_),
      progress_callback_(std::move(other.progress_callback_)) {}

AutotrackPanel& AutotrackPanel::operator=(AutotrackPanel&& other) noexcept {
  if (this != &other) {
    stop();
    wait();
    frames_ = other.frames_;
    current_frame_ = other.current_frame_;
    seed_ = other.seed_;
    driver_options_ = other.driver_options_;
    regions_ = std::move(other.regions_);
    next_region_id_ = other.next_region_id_;
    active_region_id_ = other.active_region_id_;
    handoff_mode_ = other.handoff_mode_;
    manual_tracker_ids_ = std::move(other.manual_tracker_ids_);
    recent_auto_tracker_ids_ = std::move(other.recent_auto_tracker_ids_);
    stop_requested_.store(other.stop_requested_.load());
    is_running_.store(other.is_running_.load());
    active_job_id_ = other.active_job_id_;
    last_report_ = std::move(other.last_report_);
    auto_commit_ = other.auto_commit_;
    progress_callback_ = std::move(other.progress_callback_);
  }
  return *this;
}

int AutotrackPanel::add_region(RegionKind kind, std::string name) {
  const int id = next_region_id_++;
  if (name.empty()) {
    name = default_region_name(kind, id);
  }
  regions_.emplace_back(id, kind, std::move(name));
  active_region_id_ = id;
  return id;
}

int AutotrackPanel::add_whole_frame_region(std::string name) {
  return add_region(RegionKind::kWholeFrame, std::move(name));
}

int AutotrackPanel::add_matte_sequence_region(std::vector<GrayImage> mattes, std::string name) {
  const int id = add_region(RegionKind::kMatteSequence, std::move(name));
  if (AutotrackRegionModel* reg = find_region_mut(id)) {
    reg->set_mattes(std::move(mattes));
  }
  return id;
}

int AutotrackPanel::add_spline_region(std::string name) {
  return add_region(RegionKind::kSplineMatte, std::move(name));
}

bool AutotrackPanel::remove_region(int id) {
  const auto it = std::find_if(regions_.begin(), regions_.end(),
                               [id](const AutotrackRegionModel& r) { return r.id() == id; });
  if (it == regions_.end()) {
    return false;
  }
  regions_.erase(it);
  if (active_region_id_ == id) {
    active_region_id_ = regions_.empty() ? -1 : regions_.front().id();
  }
  return true;
}

void AutotrackPanel::clear_regions() {
  regions_.clear();
  active_region_id_ = -1;
}

const AutotrackRegionModel* AutotrackPanel::find_region(int id) const noexcept {
  const auto it = std::find_if(regions_.begin(), regions_.end(),
                               [id](const AutotrackRegionModel& r) { return r.id() == id; });
  return it != regions_.end() ? &(*it) : nullptr;
}

AutotrackRegionModel* AutotrackPanel::find_region_mut(int id) noexcept {
  const auto it = std::find_if(regions_.begin(), regions_.end(),
                               [id](const AutotrackRegionModel& r) { return r.id() == id; });
  return it != regions_.end() ? &(*it) : nullptr;
}

bool AutotrackPanel::set_active_region_id(int id) noexcept {
  if (find_region(id) != nullptr) {
    active_region_id_ = id;
    return true;
  }
  return false;
}

AutotrackRegionModel* AutotrackPanel::active_region() noexcept {
  return find_region_mut(active_region_id_);
}

const AutotrackRegionModel* AutotrackPanel::active_region() const noexcept {
  return find_region(active_region_id_);
}

bool AutotrackPanel::apply_preset_to_region(int region_id, AutotrackPresetKind kind) {
  AutotrackRegionModel* reg = find_region_mut(region_id);
  if (reg == nullptr) {
    return false;
  }
  reg->apply_preset(kind);
  return true;
}

bool AutotrackPanel::apply_preset_to_region(int region_id, std::string_view preset_name) {
  AutotrackRegionModel* reg = find_region_mut(region_id);
  if (reg == nullptr) {
    return false;
  }
  return reg->apply_preset(preset_name);
}

bool AutotrackPanel::apply_preset_to_active_region(AutotrackPresetKind kind) {
  return apply_preset_to_region(active_region_id_, kind);
}

bool AutotrackPanel::apply_preset_to_active_region(std::string_view preset_name) {
  return apply_preset_to_region(active_region_id_, preset_name);
}

std::vector<Tracker> AutotrackPanel::collect_manual_trackers() const {
  if (handoff_mode_ == ManualHandoffMode::kNone) {
    return {};
  }

  if (handoff_mode_ == ManualHandoffMode::kAllProjectTrackers) {
    return project_.trackers;
  }

  if (handoff_mode_ == ManualHandoffMode::kSelectedTrackers) {
    if (selection_ == nullptr) {
      return project_.trackers;
    }
    std::vector<Tracker> selected;
    for (const Tracker& t : project_.trackers) {
      if (selection_->selected_track() == t.id) {
        selected.push_back(t);
      }
    }
    return selected;
  }

  if (handoff_mode_ == ManualHandoffMode::kExplicitList) {
    std::vector<Tracker> matching;
    for (const Tracker& t : project_.trackers) {
      if (std::find(manual_tracker_ids_.begin(), manual_tracker_ids_.end(), t.id) !=
          manual_tracker_ids_.end()) {
        matching.push_back(t);
      }
    }
    return matching;
  }

  return {};
}

bool AutotrackPanel::promote_to_manual(int tracker_id) {
  auto it = std::find_if(project_.trackers.begin(), project_.trackers.end(),
                         [tracker_id](const Tracker& t) { return t.id == tracker_id; });
  if (it == project_.trackers.end()) {
    return false;
  }

  // Turn anchor points into explicit user keys so it is preserved as an editable manual track
  if (!it->samples().empty()) {
    const int first = it->samples().begin()->first;
    const Vec2 first_pos = it->samples().begin()->second.position;
    const int last = it->samples().rbegin()->first;
    const Vec2 last_pos = it->samples().rbegin()->second.position;
    it->set_start(first, first_pos);
    it->set_end(last, last_pos);
  }

  const auto auto_it =
      std::find(recent_auto_tracker_ids_.begin(), recent_auto_tracker_ids_.end(), tracker_id);
  if (auto_it != recent_auto_tracker_ids_.end()) {
    recent_auto_tracker_ids_.erase(auto_it);
  }
  return true;
}

int AutotrackPanel::promote_all_to_manual() {
  const std::vector<int> ids = recent_auto_tracker_ids_;
  int count = 0;
  for (const int id : ids) {
    if (promote_to_manual(id)) {
      ++count;
    }
  }
  return count;
}

bool AutotrackPanel::is_manual_tracker(int tracker_id) const {
  return !is_auto_tracker(tracker_id);
}

bool AutotrackPanel::is_auto_tracker(int tracker_id) const {
  return std::find(recent_auto_tracker_ids_.begin(), recent_auto_tracker_ids_.end(), tracker_id) !=
         recent_auto_tracker_ids_.end();
}

void AutotrackPanel::disable_tracker_range(int tracker_id, FrameRange range) {
  auto it = std::find_if(project_.trackers.begin(), project_.trackers.end(),
                         [tracker_id](Tracker& t) { return t.id == tracker_id; });
  if (it != project_.trackers.end()) {
    it->disable(range);
  }
}

void AutotrackPanel::enable_tracker_range(int tracker_id, FrameRange range) {
  auto it = std::find_if(project_.trackers.begin(), project_.trackers.end(),
                         [tracker_id](Tracker& t) { return t.id == tracker_id; });
  if (it != project_.trackers.end()) {
    it->enable(range);
  }
}

std::vector<AutotrackRegion> AutotrackPanel::build_core_regions() const {
  std::vector<AutotrackRegion> core_regions;
  core_regions.reserve(regions_.size());
  for (const AutotrackRegionModel& rm : regions_) {
    if (rm.enabled()) {
      core_regions.push_back(rm.to_core_region());
    }
  }
  return core_regions;
}

int AutotrackPanel::next_available_tracker_id() const {
  int max_id = 0;
  for (const Tracker& t : project_.trackers) {
    max_id = std::max(max_id, t.id);
  }
  return max_id + 1;
}

bool AutotrackPanel::commit_report_to_project(const AutotrackReport& report) {
  // 1. Update manual trackers with any newly tracked frames
  for (int i = 0; i < report.manual && i < static_cast<int>(report.trackers.size()); ++i) {
    const Tracker& updated = report.trackers[static_cast<std::size_t>(i)];
    auto it = std::find_if(project_.trackers.begin(), project_.trackers.end(),
                           [&](const Tracker& t) { return t.id == updated.id; });
    if (it != project_.trackers.end()) {
      *it = updated;
    }
  }

  // 2. Add newly created auto trackers
  std::vector<Tracker> created;
  for (std::size_t i = static_cast<std::size_t>(report.manual); i < report.trackers.size(); ++i) {
    created.push_back(report.trackers[i]);
    recent_auto_tracker_ids_.push_back(report.trackers[i].id);
  }

  if (created.empty()) {
    return true;
  }

  if (edit_stack_ != nullptr) {
    edit_stack_->record(project_, std::make_unique<AutotrackCommitCommand>(created, selection_));
  } else {
    for (const Tracker& t : created) {
      project_.trackers.push_back(t);
    }
    if (selection_ != nullptr && !created.empty()) {
      selection_->select_track(created.back().id);
    }
  }

  return true;
}

Result<AutotrackReport> AutotrackPanel::run_sync(std::span<const GrayImage> frames) {
  if (frames.empty()) {
    return Error{"no frames to autotrack"};
  }

  const std::vector<AutotrackRegion> core_regions = build_core_regions();
  if (core_regions.empty()) {
    return Error{"no enabled autotrack regions"};
  }

  stop_requested_.store(false);
  is_running_.store(true);

  AutotrackOptions options;
  options.regions = core_regions;
  options.seed = seed_;
  options.tracking = driver_options_;
  options.first_id = next_available_tracker_id();
  options.progress = [this](int frame, int total_frames, int trackers) {
    if (progress_callback_) {
      progress_callback_(frame, total_frames, trackers);
    }
  };

  const std::vector<Tracker> manual = collect_manual_trackers();
  auto result = track::autotrack(frames, options, manual);

  is_running_.store(false);

  if (result.ok()) {
    last_report_ = result.value();
    if (auto_commit_) {
      commit_report_to_project(result.value());
    }
  }

  return result;
}

std::optional<LibreCam::JobId> AutotrackPanel::run_async(std::span<const GrayImage> frames) {
  if (job_system_ == nullptr || frames.empty()) {
    return std::nullopt;
  }

  const std::vector<AutotrackRegion> core_regions = build_core_regions();
  if (core_regions.empty()) {
    return std::nullopt;
  }

  stop_requested_.store(false);
  is_running_.store(true);

  AutotrackOptions options;
  options.regions = core_regions;
  options.seed = seed_;
  options.tracking = driver_options_;
  options.first_id = next_available_tracker_id();

  const std::vector<Tracker> manual = collect_manual_trackers();

  const LibreCam::JobId id =
      job_system_->submit([this, frames, options, manual](
                              LibreCam::Job& job, LibreCam::CancellationToken& token) mutable {
        options.progress = [this, &job, &token](int frame, int total, int count) {
          job.progress.completedSteps = frame;
          job.progress.totalSteps = total;
          job.progress.fraction =
              total > 0 ? static_cast<double>(frame) / static_cast<double>(total) : 0.0;
          if (progress_callback_) {
            progress_callback_(frame, total, count);
          }
        };

        auto result = track::autotrack(frames, options, manual);

        if (token.isCancellationRequested() || stop_requested_.load()) {
          is_running_.store(false);
          active_job_id_ = std::nullopt;
          return;
        }

        if (result.ok()) {
          last_report_ = result.value();
          if (auto_commit_) {
            commit_report_to_project(result.value());
          }
        }

        is_running_.store(false);
        active_job_id_ = std::nullopt;
      });

  active_job_id_ = id;
  return id;
}

void AutotrackPanel::stop() noexcept {
  stop_requested_.store(true);
  if (active_job_id_.has_value() && job_system_ != nullptr) {
    (void)job_system_->cancel(*active_job_id_);
  }
}

void AutotrackPanel::wait() {
  if (active_job_id_.has_value() && job_system_ != nullptr) {
    job_system_->quiesce();
    active_job_id_ = std::nullopt;
  }
}

std::unique_ptr<LibreCam::Overlay> AutotrackPanel::create_spline_overlay() {
  return std::make_unique<SplineMatteOverlay>(*this);
}

}  // namespace librecam
