#include "curves/path_tools.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <numbers>
#include <numeric>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "curves/curve_editor.hpp"
#include "librecam/geometry.hpp"
#include "librecam/path_edit.hpp"
#include "librecam/path_filter.hpp"
#include "librecam/path_prior.hpp"
#include "librecam/project.hpp"
#include "librecam/zoom.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"

namespace librecam {

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kRadToDeg = 180.0 / kPi;

std::string format_double(double val, int precision = 2) {
  std::ostringstream ss;
  ss.precision(precision);
  ss << std::fixed << val;
  return ss.str();
}

}  // namespace

// ============================================================================
// ApplyPathFilterCommand
// ============================================================================

ApplyPathFilterCommand::ApplyPathFilterCommand(std::vector<FramePose> before_poses,
                                               std::vector<FramePose> after_poses,
                                               ZoomCurve before_zoom, ZoomCurve after_zoom)
    : Command(Kind::kNone),
      before_poses_(std::move(before_poses)),
      after_poses_(std::move(after_poses)),
      before_zoom_(std::move(before_zoom)),
      after_zoom_(std::move(after_zoom)) {}

void ApplyPathFilterCommand::do_edit(Project& project) const {
  project.poses = after_poses_;
  if (!after_zoom_.frames.empty()) {
    project.extra["zoom_curve"] = {
        {"frames", after_zoom_.frames},
        {"focal", after_zoom_.focal},
    };
  }
}

void ApplyPathFilterCommand::undid_on(Project& project) const {
  project.poses = before_poses_;
  if (!before_zoom_.frames.empty()) {
    project.extra["zoom_curve"] = {
        {"frames", before_zoom_.frames},
        {"focal", before_zoom_.focal},
    };
  } else {
    project.extra.erase("zoom_curve");
  }
}

std::size_t ApplyPathFilterCommand::byte_cost() const noexcept {
  return sizeof(ApplyPathFilterCommand) +
         (before_poses_.size() + after_poses_.size()) * sizeof(FramePose) +
         (before_zoom_.frames.size() + after_zoom_.frames.size()) * sizeof(double);
}

// ============================================================================
// PathTools
// ============================================================================

LibreCam::PanelRegistry::Descriptor PathTools::descriptor() {
  return LibreCam::PanelRegistry::Descriptor{
      .id = std::string(kPanelId),
      .name = "Path Tools",
  };
}

PathTools::PathTools() {
  curve_editor_.clear_channels();
}

PathTools::PathTools(Project* project, EditStack* edit_stack, SelectionModel* selection)
    : project_(project), edit_stack_(edit_stack), selection_(selection) {
  curve_editor_.set_project(project);
  curve_editor_.set_edit_stack(edit_stack);
  curve_editor_.set_selection_model(selection);
  if (project_) {
    load_from_project(*project_);
  }
}

PathTools::PathTools(Project& project, EditStack* edit_stack, SelectionModel* selection)
    : PathTools(&project, edit_stack, selection) {}

PathTools::~PathTools() = default;

PathTools::PathTools(PathTools&&) noexcept = default;
PathTools& PathTools::operator=(PathTools&&) noexcept = default;

void PathTools::set_project(Project* project) {
  project_ = project;
  curve_editor_.set_project(project);
  if (project_) {
    load_from_project(*project_);
  } else {
    frames_.clear();
    cameras_.clear();
    zoom_ = ZoomCurve{};
    filtered_path_ = FilteredPath{};
    warning_ = PathToolsWarning{};
    path_editor_.reset();
    edit_records_.clear();
    stabilising_points_.clear();
    curve_editor_.clear_channels();
    notify_changed();
  }
}

void PathTools::set_selection_model(SelectionModel* selection) noexcept {
  selection_ = selection;
  curve_editor_.set_selection_model(selection);
}

void PathTools::load_from_project(const Project& project) {
  frames_.clear();
  cameras_.clear();
  zoom_ = ZoomCurve{};

  // Sort poses by frame number
  std::vector<FramePose> sorted_poses = project.poses;
  std::ranges::sort(sorted_poses,
                    [](const FramePose& a, const FramePose& b) { return a.frame < b.frame; });

  frames_.reserve(sorted_poses.size());
  cameras_.reserve(sorted_poses.size());
  for (const FramePose& p : sorted_poses) {
    frames_.push_back(p.frame);
    cameras_.push_back(p.camera_from_world);
  }

  // Load zoom curve if available in extra
  if (project.extra.contains("zoom_curve")) {
    const auto& zc = project.extra["zoom_curve"];
    if (zc.contains("frames") && zc.contains("focal")) {
      zoom_.frames = zc["frames"].get<std::vector<int>>();
      zoom_.focal = zc["focal"].get<std::vector<double>>();
    }
  }

  curve_editor_.load_from_project(project);
  path_editor_ = std::make_unique<PathEditor>(project);
  edit_records_.clear();

  recompute_filter();

  if (stabilising_points_.empty()) {
    select_stabilising_points(stabilising_point_count_);
  }

  notify_changed();
}

void PathTools::apply_to_project(Project& project) const {
  if (path_editor_) {
    project = path_editor_->project();
  } else if (!cameras_.empty()) {
    project.poses.clear();
    for (std::size_t i = 0; i < frames_.size(); ++i) {
      project.poses.push_back(FramePose{.frame = frames_[i], .camera_from_world = cameras_[i]});
    }
  }
}

// ----------------------------------------------------------------------------
// Strengths & Filtering
// ----------------------------------------------------------------------------

void PathTools::set_strengths(const PathFilterStrengths& strengths) {
  strengths_.position = std::clamp(strengths.position, 0.0, 1.0);
  strengths_.orientation = std::clamp(strengths.orientation, 0.0, 1.0);
  strengths_.zoom = std::clamp(strengths.zoom, 0.0, 1.0);
  recompute_filter();
  notify_changed();
}

void PathTools::set_position_strength(double val) {
  strengths_.position = std::clamp(val, 0.0, 1.0);
  recompute_filter();
  notify_changed();
}

void PathTools::set_orientation_strength(double val) {
  strengths_.orientation = std::clamp(val, 0.0, 1.0);
  recompute_filter();
  notify_changed();
}

void PathTools::set_zoom_strength(double val) {
  strengths_.zoom = std::clamp(val, 0.0, 1.0);
  recompute_filter();
  notify_changed();
}

void PathTools::recompute_filter() {
  if (frames_.empty() || cameras_.empty()) {
    filtered_path_ = FilteredPath{};
    warning_ = PathToolsWarning{};
    return;
  }

  filtered_path_ = filter_path(frames_, cameras_, zoom_, strengths_, budget_);
  evaluate_warning();
  sync_curve_editor_overlay();
}

std::vector<Sophus::SE3d> PathTools::filtered_poses() const {
  return filtered_path_.cameras;
}

std::optional<Sophus::SE3d> PathTools::filtered_pose(int frame) const {
  const auto it = std::ranges::lower_bound(frames_, frame);
  if (it != frames_.end() && *it == frame) {
    const auto idx = static_cast<std::size_t>(std::distance(frames_.begin(), it));
    if (idx < filtered_path_.cameras.size()) {
      return filtered_path_.cameras[idx];
    }
  }
  return std::nullopt;
}

std::optional<Sophus::SE3d> PathTools::unfiltered_pose(int frame) const {
  const auto it = std::ranges::lower_bound(frames_, frame);
  if (it != frames_.end() && *it == frame) {
    const auto idx = static_cast<std::size_t>(std::distance(frames_.begin(), it));
    if (idx < cameras_.size()) {
      return cameras_[idx];
    }
  }
  return std::nullopt;
}

bool PathTools::apply_filter_to_project() {
  if (!has_filtered_path() || !project_) {
    return false;
  }

  std::vector<FramePose> before_poses = project_->poses;
  ZoomCurve before_zoom = zoom_;

  std::vector<FramePose> after_poses;
  after_poses.reserve(frames_.size());
  for (std::size_t i = 0; i < frames_.size(); ++i) {
    after_poses.push_back(
        FramePose{.frame = frames_[i], .camera_from_world = filtered_path_.cameras[i]});
  }
  ZoomCurve after_zoom = filtered_path_.zoom;

  if (edit_stack_) {
    edit_stack_->record(*project_, std::make_unique<ApplyPathFilterCommand>(
                                       before_poses, after_poses, before_zoom, after_zoom));
  }

  project_->poses = std::move(after_poses);
  if (!after_zoom.frames.empty()) {
    project_->extra["zoom_curve"] = {
        {"frames", after_zoom.frames},
        {"focal", after_zoom.focal},
    };
  }

  load_from_project(*project_);
  return true;
}

// ----------------------------------------------------------------------------
// Deviation Readout
// ----------------------------------------------------------------------------

double PathTools::max_zoom_deviation() const noexcept {
  if (zoom_.focal.empty() || filtered_path_.zoom.focal.empty()) {
    return 0.0;
  }
  double max_diff = 0.0;
  const std::size_t n = std::min(zoom_.focal.size(), filtered_path_.zoom.focal.size());
  for (std::size_t i = 0; i < n; ++i) {
    max_diff = std::max(max_diff, std::abs(zoom_.focal[i] - filtered_path_.zoom.focal[i]));
  }
  return max_diff;
}

double PathTools::rms_zoom_deviation() const noexcept {
  if (zoom_.focal.empty() || filtered_path_.zoom.focal.empty()) {
    return 0.0;
  }
  double sum_sq = 0.0;
  const std::size_t n = std::min(zoom_.focal.size(), filtered_path_.zoom.focal.size());
  if (n == 0) {
    return 0.0;
  }
  for (std::size_t i = 0; i < n; ++i) {
    const double diff = zoom_.focal[i] - filtered_path_.zoom.focal[i];
    sum_sq += diff * diff;
  }
  return std::sqrt(sum_sq / static_cast<double>(n));
}

std::string PathTools::deviation_readout() const {
  if (filtered_path_.cameras.empty()) {
    return "No path loaded";
  }

  const double pos_max = max_position_deviation();
  const double pos_rms = rms_position_deviation();
  const double rot_max = max_rotation_deviation_degrees();
  const double rot_rms = rms_rotation_deviation_degrees();

  std::ostringstream ss;
  ss << "Pos max: " << format_double(pos_max, 3) << " m (RMS: " << format_double(pos_rms, 3)
     << " m), Rot max: " << format_double(rot_max, 2) << " deg (RMS: " << format_double(rot_rms, 2)
     << " deg)";

  if (!zoom_.focal.empty()) {
    ss << ", Zoom max: " << format_double(max_zoom_deviation(), 1)
       << " px (RMS: " << format_double(rms_zoom_deviation(), 1) << " px)";
  }

  if (has_warning()) {
    ss << " [OVER-SMOOTHED: " << warning_.message << "]";
  }

  return ss.str();
}

std::optional<FrameDeviationInfo> PathTools::deviation_at_frame(int frame) const {
  const auto it = std::ranges::lower_bound(frames_, frame);
  if (it == frames_.end() || *it != frame) {
    return std::nullopt;
  }
  const auto idx = static_cast<std::size_t>(std::distance(frames_.begin(), it));
  if (idx >= cameras_.size() || idx >= filtered_path_.cameras.size()) {
    return std::nullopt;
  }

  FrameDeviationInfo info;
  info.frame = frame;
  const Vec3 c_orig = cameras_[idx].inverse().translation();
  const Vec3 c_filt = filtered_path_.cameras[idx].inverse().translation();
  info.position_deviation = (c_filt - c_orig).norm();

  const Sophus::SO3d r_orig = cameras_[idx].so3();
  const Sophus::SO3d r_filt = filtered_path_.cameras[idx].so3();
  info.rotation_deviation_degrees = (r_orig.inverse() * r_filt).log().norm() * kRadToDeg;

  if (idx < zoom_.focal.size() && idx < filtered_path_.zoom.focal.size()) {
    info.zoom_deviation_px = std::abs(zoom_.focal[idx] - filtered_path_.zoom.focal[idx]);
  }

  info.is_warned = is_frame_warned(frame);
  return info;
}

std::vector<FrameDeviationInfo> PathTools::all_frame_deviations() const {
  std::vector<FrameDeviationInfo> result;
  result.reserve(frames_.size());
  for (int f : frames_) {
    const auto info = deviation_at_frame(f);
    if (info) {
      result.push_back(*info);
    }
  }
  return result;
}

// ----------------------------------------------------------------------------
// Requirement 1: Thresholds & Warnings
// ----------------------------------------------------------------------------

void PathTools::set_deviation_budget(const DeviationBudget& budget) {
  budget_ = budget;
  recompute_filter();
  notify_changed();
}

void PathTools::set_position_threshold_fraction(double fraction) {
  budget_.position_fraction_of_extent = std::max(0.0, fraction);
  recompute_filter();
  notify_changed();
}

void PathTools::set_rotation_threshold_degrees(double degrees) {
  budget_.rotation_degrees = std::max(0.0, degrees);
  recompute_filter();
  notify_changed();
}

void PathTools::set_absolute_position_threshold(std::optional<double> threshold) {
  if (threshold.has_value()) {
    absolute_position_threshold_ = std::max(0.0, *threshold);
  } else {
    absolute_position_threshold_ = std::nullopt;
  }
  evaluate_warning();
  notify_changed();
}

bool PathTools::is_frame_warned(int frame) const {
  return std::ranges::binary_search(warning_.warned_frames, frame);
}

void PathTools::evaluate_warning() {
  warning_ = PathToolsWarning{};
  if (cameras_.empty() || filtered_path_.cameras.empty()) {
    return;
  }

  Vec3 low = cameras_.front().inverse().translation();
  Vec3 high = low;
  for (const Sophus::SE3d& c : cameras_) {
    low = low.cwiseMin(c.inverse().translation());
    high = high.cwiseMax(c.inverse().translation());
  }
  const double extent = (high - low).maxCoeff();

  const double pos_thresh = absolute_position_threshold_.has_value()
                                ? *absolute_position_threshold_
                                : budget_.position_fraction_of_extent * extent;
  const double rot_thresh = budget_.rotation_degrees;

  std::vector<int> warned_frames;
  const std::size_t n = std::min(cameras_.size(), filtered_path_.cameras.size());
  for (std::size_t i = 0; i < n; ++i) {
    const Vec3 c_orig = cameras_[i].inverse().translation();
    const Vec3 c_filt = filtered_path_.cameras[i].inverse().translation();
    const double pos_dev = (c_filt - c_orig).norm();

    const Sophus::SO3d r_orig = cameras_[i].so3();
    const Sophus::SO3d r_filt = filtered_path_.cameras[i].so3();
    const double rot_dev = (r_orig.inverse() * r_filt).log().norm() * kRadToDeg;

    if (pos_dev > pos_thresh || rot_dev > rot_thresh) {
      warned_frames.push_back(frames_[i]);
    }
  }

  const bool pos_exceeded = filtered_path_.deviation.position_max > pos_thresh;
  const bool rot_exceeded = filtered_path_.deviation.rotation_max_degrees > rot_thresh;
  const bool oversmoothed = filtered_path_.oversmoothed || pos_exceeded || rot_exceeded;

  if (oversmoothed || !warned_frames.empty()) {
    warning_.is_warned = true;
    warning_.max_position_deviation = filtered_path_.deviation.position_max;
    warning_.position_threshold = pos_thresh;
    warning_.max_rotation_deviation_degrees = filtered_path_.deviation.rotation_max_degrees;
    warning_.rotation_threshold_degrees = rot_thresh;
    warning_.warned_frames = std::move(warned_frames);

    std::ostringstream ss;
    ss << "Path filtering deviates from unfiltered path by ";
    if (pos_exceeded) {
      ss << format_double(warning_.max_position_deviation, 3) << " m (threshold "
         << format_double(pos_thresh, 3) << " m)";
    }
    if (rot_exceeded) {
      if (pos_exceeded) {
        ss << ", ";
      }
      ss << format_double(warning_.max_rotation_deviation_degrees, 2) << " deg (threshold "
         << format_double(rot_thresh, 2) << " deg)";
    }
    ss << " - over-smoothing warning across " << warning_.warned_frames.size() << " frames.";
    warning_.message = ss.str();
  }

  if (on_warning_changed_) {
    on_warning_changed_(warning_.is_warned, warning_.message);
  }
}

// ----------------------------------------------------------------------------
// Edit-then-restore-consistency Actions
// ----------------------------------------------------------------------------

void PathTools::update_project_pose(int frame, const Sophus::SE3d& pose) {
  if (project_) {
    for (FramePose& fp : project_->poses) {
      if (fp.frame == frame) {
        fp.camera_from_world = pose;
        break;
      }
    }
  }
  const auto it = std::ranges::lower_bound(frames_, frame);
  if (it != frames_.end() && *it == frame) {
    const auto idx = static_cast<std::size_t>(std::distance(frames_.begin(), it));
    cameras_[idx] = pose;
  }
}

bool PathTools::edit_position(int frame, const Vec3& new_centre) {
  if (!path_editor_) {
    return false;
  }
  const auto pose_opt = path_editor_->pose(frame);
  if (!pose_opt) {
    return false;
  }
  const Sophus::SE3d before = *pose_opt;
  const double dev_before = path_editor_->deviation(frame);

  if (!path_editor_->edit_position(frame, new_centre)) {
    return false;
  }

  const double dev_after = path_editor_->deviation(frame);
  const auto after_opt = path_editor_->pose(frame);
  if (!after_opt) {
    return false;
  }
  const Sophus::SE3d after = *after_opt;

  auto& record = edit_records_[frame];
  record.readout.frame = frame;
  record.readout.deviation_before_edit = dev_before;
  record.readout.deviation_after_edit = dev_after;
  record.readout.deviation_after_restore = 0.0;
  record.readout.restored_lower_than_edit = false;
  record.last_edit = LastEditKind::kPosition;

  update_project_pose(frame, after);

  if (edit_stack_ && project_) {
    edit_stack_->record(*project_, std::make_unique<FramePoseCommand>(frame, before, after));
  }

  recompute_filter();
  notify_changed();
  return true;
}

bool PathTools::edit_rotation(int frame, const Sophus::SO3d& camera_from_world) {
  if (!path_editor_) {
    return false;
  }
  const auto pose_opt = path_editor_->pose(frame);
  if (!pose_opt) {
    return false;
  }
  const Sophus::SE3d before = *pose_opt;
  const double dev_before = path_editor_->deviation(frame);

  if (!path_editor_->edit_rotation(frame, camera_from_world)) {
    return false;
  }

  const double dev_after = path_editor_->deviation(frame);
  const auto after_opt = path_editor_->pose(frame);
  if (!after_opt) {
    return false;
  }
  const Sophus::SE3d after = *after_opt;

  auto& record = edit_records_[frame];
  record.readout.frame = frame;
  record.readout.deviation_before_edit = dev_before;
  record.readout.deviation_after_edit = dev_after;
  record.readout.deviation_after_restore = 0.0;
  record.readout.restored_lower_than_edit = false;
  record.last_edit = LastEditKind::kRotation;

  update_project_pose(frame, after);

  if (edit_stack_ && project_) {
    edit_stack_->record(*project_, std::make_unique<FramePoseCommand>(frame, before, after));
  }

  recompute_filter();
  notify_changed();
  return true;
}

bool PathTools::edit_pose(int frame, const Sophus::SE3d& camera_from_world) {
  if (!path_editor_) {
    return false;
  }
  const auto pose_opt = path_editor_->pose(frame);
  if (!pose_opt) {
    return false;
  }
  const Sophus::SE3d before = *pose_opt;
  const double dev_before = path_editor_->deviation(frame);

  const Vec3 centre = camera_from_world.inverse().translation();
  if (!path_editor_->edit_position(frame, centre) ||
      !path_editor_->edit_rotation(frame, camera_from_world.so3())) {
    return false;
  }

  const double dev_after = path_editor_->deviation(frame);
  const auto after_opt = path_editor_->pose(frame);
  if (!after_opt) {
    return false;
  }
  const Sophus::SE3d after = *after_opt;

  auto& record = edit_records_[frame];
  record.readout.frame = frame;
  record.readout.deviation_before_edit = dev_before;
  record.readout.deviation_after_edit = dev_after;
  record.readout.deviation_after_restore = 0.0;
  record.readout.restored_lower_than_edit = false;
  record.last_edit = LastEditKind::kPosition;

  update_project_pose(frame, after);

  if (edit_stack_ && project_) {
    edit_stack_->record(*project_, std::make_unique<FramePoseCommand>(frame, before, after));
  }

  recompute_filter();
  notify_changed();
  return true;
}

bool PathTools::restore_rotation(int frame) {
  if (!path_editor_) {
    return false;
  }
  const auto pose_opt = path_editor_->pose(frame);
  if (!pose_opt) {
    return false;
  }
  const Sophus::SE3d before = *pose_opt;
  const double dev_before_restore = path_editor_->deviation(frame);

  if (!path_editor_->restore_rotation(frame)) {
    return false;
  }

  const double dev_restored = path_editor_->deviation(frame);
  const auto after_opt = path_editor_->pose(frame);
  if (!after_opt) {
    return false;
  }
  const Sophus::SE3d after = *after_opt;

  auto& record = edit_records_[frame];
  if (record.readout.frame == 0 && record.readout.deviation_after_edit == 0.0) {
    record.readout.frame = frame;
    record.readout.deviation_before_edit = dev_before_restore;
    record.readout.deviation_after_edit = dev_before_restore;
  }
  record.readout.deviation_after_restore = dev_restored;
  record.readout.restored_lower_than_edit = (dev_restored < record.readout.deviation_after_edit);

  update_project_pose(frame, after);

  if (edit_stack_ && project_) {
    edit_stack_->record(*project_, std::make_unique<FramePoseCommand>(frame, before, after));
  }

  recompute_filter();
  notify_changed();
  return true;
}

bool PathTools::restore_position(int frame) {
  if (!path_editor_) {
    return false;
  }
  const auto pose_opt = path_editor_->pose(frame);
  if (!pose_opt) {
    return false;
  }
  const Sophus::SE3d before = *pose_opt;
  const double dev_before_restore = path_editor_->deviation(frame);

  if (!path_editor_->restore_position(frame)) {
    return false;
  }

  const double dev_restored = path_editor_->deviation(frame);
  const auto after_opt = path_editor_->pose(frame);
  if (!after_opt) {
    return false;
  }
  const Sophus::SE3d after = *after_opt;

  auto& record = edit_records_[frame];
  if (record.readout.frame == 0 && record.readout.deviation_after_edit == 0.0) {
    record.readout.frame = frame;
    record.readout.deviation_before_edit = dev_before_restore;
    record.readout.deviation_after_edit = dev_before_restore;
  }
  record.readout.deviation_after_restore = dev_restored;
  record.readout.restored_lower_than_edit = (dev_restored < record.readout.deviation_after_edit);

  update_project_pose(frame, after);

  if (edit_stack_ && project_) {
    edit_stack_->record(*project_, std::make_unique<FramePoseCommand>(frame, before, after));
  }

  recompute_filter();
  notify_changed();
  return true;
}

bool PathTools::restore_consistency(int frame) {
  const auto it = edit_records_.find(frame);
  if (it != edit_records_.end()) {
    if (it->second.last_edit == LastEditKind::kPosition) {
      return restore_rotation(frame);
    }
    if (it->second.last_edit == LastEditKind::kRotation) {
      return restore_position(frame);
    }
  }
  // If unknown, prefer rotation restore first; if that fails, try position restore
  if (restore_rotation(frame)) {
    return true;
  }
  return restore_position(frame);
}

bool PathTools::restore_selected_frames() {
  if (selection_) {
    const auto sel = selection_->selected_frame();
    if (sel.has_value()) {
      return restore_consistency(*sel);
    }
  }
  return false;
}

double PathTools::deviation_before_edit(int frame) const {
  const auto it = edit_records_.find(frame);
  return (it != edit_records_.end()) ? it->second.readout.deviation_before_edit : 0.0;
}

double PathTools::deviation_after_edit(int frame) const {
  const auto it = edit_records_.find(frame);
  return (it != edit_records_.end()) ? it->second.readout.deviation_after_edit : 0.0;
}

double PathTools::deviation_after_restore(int frame) const {
  const auto it = edit_records_.find(frame);
  return (it != edit_records_.end()) ? it->second.readout.deviation_after_restore : 0.0;
}

double PathTools::reprojection_error(int frame) const {
  return path_editor_ ? path_editor_->deviation(frame) : 0.0;
}

ConsistencyDeviationReadout PathTools::consistency_readout(int frame) const {
  const auto it = edit_records_.find(frame);
  if (it != edit_records_.end()) {
    return it->second.readout;
  }
  const double current_dev = reprojection_error(frame);
  return ConsistencyDeviationReadout{
      .frame = frame,
      .deviation_before_edit = current_dev,
      .deviation_after_edit = current_dev,
      .deviation_after_restore = current_dev,
      .restored_lower_than_edit = false,
  };
}

std::string PathTools::format_consistency_readout(int frame) const {
  const auto cr = consistency_readout(frame);
  std::ostringstream ss;
  ss << "Frame " << frame << ": ";
  if (cr.deviation_after_restore > 0.0) {
    const double reduction = (cr.deviation_after_edit > 1e-9)
                                 ? 100.0 * (cr.deviation_after_edit - cr.deviation_after_restore) /
                                       cr.deviation_after_edit
                                 : 0.0;
    ss << "Edited dev " << format_double(cr.deviation_after_edit, 2) << " px -> Restored to "
       << format_double(cr.deviation_after_restore, 2) << " px (" << format_double(reduction, 1)
       << "% reduction)";
  } else if (cr.deviation_after_edit > 0.0) {
    ss << "Edited dev " << format_double(cr.deviation_after_edit, 2)
       << " px (consistency not yet restored)";
  } else {
    ss << "Reprojection dev " << format_double(reprojection_error(frame), 2) << " px";
  }
  return ss.str();
}

bool PathTools::can_undo() const {
  if (edit_stack_) {
    return edit_stack_->can_undo();
  }
  return path_editor_ && path_editor_->can_undo();
}

bool PathTools::can_redo() const {
  if (edit_stack_) {
    return edit_stack_->can_redo();
  }
  return path_editor_ && path_editor_->can_redo();
}

bool PathTools::undo() {
  if (edit_stack_ && project_) {
    if (edit_stack_->undo(*project_)) {
      load_from_project(*project_);
      return true;
    }
    return false;
  }
  if (path_editor_ && path_editor_->undo()) {
    if (project_) {
      *project_ = path_editor_->project();
      load_from_project(*project_);
    }
    return true;
  }
  return false;
}

bool PathTools::redo() {
  if (edit_stack_ && project_) {
    if (edit_stack_->redo(*project_)) {
      load_from_project(*project_);
      return true;
    }
    return false;
  }
  if (path_editor_ && path_editor_->redo()) {
    if (project_) {
      *project_ = path_editor_->project();
      load_from_project(*project_);
    }
    return true;
  }
  return false;
}

// ----------------------------------------------------------------------------
// Stabilising Points
// ----------------------------------------------------------------------------

std::vector<int> PathTools::select_stabilising_points(int count) {
  stabilising_point_count_ = std::max(1, count);
  if (!project_ || project_->tracks.empty()) {
    stabilising_points_.clear();
    return stabilising_points_;
  }
  stabilising_points_ = ::librecam::select_stabilising_points(*project_, stabilising_point_count_);
  return stabilising_points_;
}

void PathTools::set_stabilising_point_count(int count) {
  stabilising_point_count_ = std::max(1, count);
  select_stabilising_points(stabilising_point_count_);
  notify_changed();
}

bool PathTools::is_stabilising_point(int track_id) const noexcept {
  return std::ranges::find(stabilising_points_, track_id) != stabilising_points_.end();
}

void PathTools::add_stabilising_point(int track_id) {
  if (!is_stabilising_point(track_id)) {
    stabilising_points_.push_back(track_id);
    notify_changed();
  }
}

void PathTools::remove_stabilising_point(int track_id) {
  const auto it = std::ranges::find(stabilising_points_, track_id);
  if (it != stabilising_points_.end()) {
    stabilising_points_.erase(it);
    notify_changed();
  }
}

void PathTools::clear_stabilising_points() {
  stabilising_points_.clear();
  notify_changed();
}

std::vector<StabilisingPointInfo> PathTools::stabilising_points_info() const {
  std::vector<StabilisingPointInfo> result;
  if (!project_) {
    return result;
  }

  std::unordered_map<int, Vec3> points;
  for (const PointEntry& pe : project_->points) {
    points[pe.track_id] = pe.position;
  }

  std::unordered_map<int, Sophus::SE3d> cameras;
  for (const FramePose& fp : project_->poses) {
    cameras[fp.frame] = fp.camera_from_world;
  }

  const Intrinsics k{.fx = project_->camera.fx,
                     .fy = project_->camera.fy,
                     .cx = project_->camera.cx,
                     .cy = project_->camera.cy};
  const int middle = cameras.empty() ? 0 : frames_[frames_.size() / 2];

  result.reserve(stabilising_points_.size());
  for (int tid : stabilising_points_) {
    const Track* track = nullptr;
    for (const Track& t : project_->tracks) {
      if (t.id == tid) {
        track = &t;
        break;
      }
    }
    if (!track) {
      continue;
    }

    StabilisingPointInfo info;
    info.track_id = tid;
    for (const Tracker& tr : project_->trackers) {
      if (tr.id == tid) {
        info.name = tr.name;
        break;
      }
    }
    if (info.name.empty()) {
      info.name = "Track " + std::to_string(tid);
    }
    info.observation_count = track->observations.size();

    const auto pt_it = points.find(tid);
    if (pt_it != points.end()) {
      double sum_sq = 0.0;
      int used = 0;
      for (const Observation& obs : track->observations) {
        const auto cam_it = cameras.find(obs.frame);
        if (cam_it != cameras.end()) {
          const auto uv = ::librecam::project(Pose{cam_it->second}, k, pt_it->second);
          if (uv) {
            sum_sq += (*uv - obs.uv).squaredNorm();
            ++used;
          }
        }
        if (obs.frame == middle) {
          info.middle_frame_uv = obs.uv;
        }
      }
      info.reprojection_rms = (used > 0) ? std::sqrt(sum_sq / used) : 0.0;
      info.score = static_cast<double>(info.observation_count) / (1.0 + info.reprojection_rms);
    }

    if (selection_) {
      const auto sel = selection_->selected_track();
      if (sel.has_value()) {
        info.is_selected = (*sel == tid);
      }
    }

    result.push_back(info);
  }

  return result;
}

void PathTools::sync_stabilising_points_to_selection() {
  if (selection_ && !stabilising_points_.empty()) {
    selection_->select_track(stabilising_points_.front());
  }
}

// ----------------------------------------------------------------------------
// Internal Helpers
// ----------------------------------------------------------------------------

void PathTools::sync_curve_editor_overlay() {
  DeviationOverlay dev;
  dev.name = "Postfilter Trajectory Deviation";
  dev.threshold_px = budget_.rotation_degrees;  // Display metric
  for (int f : frames_) {
    const auto info = deviation_at_frame(f);
    if (info) {
      dev.points.push_back(DeviationPoint{
          .frame = f,
          .deviation_px = info->position_deviation,
          .flagged = info->is_warned,
      });
    }
  }
  dev.recompute_stats();
  curve_editor_.set_deviation_overlay(std::move(dev));
}

void PathTools::notify_changed() {
  if (on_changed_) {
    on_changed_();
  }
}

}  // namespace librecam
