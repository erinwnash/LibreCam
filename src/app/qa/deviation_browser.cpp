#include "qa/deviation_browser.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <nlohmann/json.hpp>
#include <numeric>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "librecam/bad_tracks.hpp"
#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/track/quality.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"
#include "solve/solve_actions.hpp"
#include "tracking/range_gating.hpp"

namespace librecam {

namespace {

using Json = nlohmann::json;

std::string normalize_key(std::string_view key) {
  std::string lower;
  lower.reserve(key.size());
  for (const char c : key) {
    lower.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
  }
  return lower;
}

}  // namespace

// ---- TrackerDeviationCurve ----

const DeviationPoint* TrackerDeviationCurve::point_at_frame(int frame) const noexcept {
  for (const auto& pt : points) {
    if (pt.frame == frame) {
      return &pt;
    }
  }
  return nullptr;
}

double TrackerDeviationCurve::deviation_at_frame(int frame) const noexcept {
  const auto* pt = point_at_frame(frame);
  return pt ? pt->deviation_px : 0.0;
}

bool TrackerDeviationCurve::is_flagged_at_frame(int frame) const noexcept {
  const auto* pt = point_at_frame(frame);
  return pt ? pt->flagged : false;
}

// ---- AverageDeviationCurve ----

const AverageDeviationPoint* AverageDeviationCurve::point_at_frame(int frame) const noexcept {
  for (const auto& pt : points) {
    if (pt.frame == frame) {
      return &pt;
    }
  }
  return nullptr;
}

double AverageDeviationCurve::average_at_frame(int frame) const noexcept {
  const auto* pt = point_at_frame(frame);
  return pt ? pt->avg_deviation_px : 0.0;
}

double AverageDeviationCurve::rms_at_frame(int frame) const noexcept {
  const auto* pt = point_at_frame(frame);
  return pt ? pt->rms_deviation_px : 0.0;
}

double AverageDeviationCurve::max_at_frame(int frame) const noexcept {
  const auto* pt = point_at_frame(frame);
  return pt ? pt->max_deviation_px : 0.0;
}

// ---- DeleteSelectedTrackersCommand ----

DeleteSelectedTrackersCommand::DeleteSelectedTrackersCommand(const Project& current_project,
                                                             std::vector<int> doomed_track_ids,
                                                             SelectionModel* selection)
    : Command(Kind::kTrackDrag),
      doomed_track_ids_(std::move(doomed_track_ids)),
      selection_(selection) {
  const std::set<int> doomed_set(doomed_track_ids_.begin(), doomed_track_ids_.end());

  for (std::size_t i = 0; i < current_project.trackers.size(); ++i) {
    if (doomed_set.count(current_project.trackers[i].id) > 0) {
      removed_trackers_.emplace_back(i, current_project.trackers[i]);
    }
  }

  for (std::size_t i = 0; i < current_project.tracks.size(); ++i) {
    if (doomed_set.count(current_project.tracks[i].id) > 0) {
      removed_tracks_.emplace_back(i, current_project.tracks[i]);
    }
  }

  for (std::size_t i = 0; i < current_project.points.size(); ++i) {
    if (doomed_set.count(current_project.points[i].track_id) > 0) {
      removed_points_.emplace_back(i, current_project.points[i]);
    }
  }

  if (selection_ != nullptr && selection_->selected_track().has_value() &&
      doomed_set.count(*selection_->selected_track()) > 0) {
    was_selected_ = selection_->selected_track();
  }
}

void DeleteSelectedTrackersCommand::do_edit(Project& project) const {
  const std::set<int> doomed_set(doomed_track_ids_.begin(), doomed_track_ids_.end());

  std::erase_if(project.trackers, [&](const Tracker& t) { return doomed_set.count(t.id) > 0; });
  std::erase_if(project.tracks, [&](const Track& t) { return doomed_set.count(t.id) > 0; });
  std::erase_if(project.points,
                [&](const PointEntry& p) { return doomed_set.count(p.track_id) > 0; });

  if (selection_ != nullptr && was_selected_.has_value()) {
    selection_->clear();
  }
}

void DeleteSelectedTrackersCommand::undid_on(Project& project) const {
  // Restore trackers at recorded indices
  for (const auto& [idx, tracker] : removed_trackers_) {
    if (idx <= project.trackers.size()) {
      project.trackers.insert(project.trackers.begin() + static_cast<std::ptrdiff_t>(idx), tracker);
    } else {
      project.trackers.push_back(tracker);
    }
  }

  // Restore tracks
  for (const auto& [idx, track] : removed_tracks_) {
    if (idx <= project.tracks.size()) {
      project.tracks.insert(project.tracks.begin() + static_cast<std::ptrdiff_t>(idx), track);
    } else {
      project.tracks.push_back(track);
    }
  }

  // Restore 3D points
  for (const auto& [idx, point] : removed_points_) {
    if (idx <= project.points.size()) {
      project.points.insert(project.points.begin() + static_cast<std::ptrdiff_t>(idx), point);
    } else {
      project.points.push_back(point);
    }
  }

  if (selection_ != nullptr && was_selected_.has_value()) {
    selection_->select_track(*was_selected_);
  }
}

// ---- DeviationBrowser ----

LibreCam::PanelRegistry::Descriptor DeviationBrowser::descriptor() {
  return LibreCam::PanelRegistry::Descriptor{.id = std::string(kPanelId),
                                             .name = "Deviation Browser"};
}

DeviationBrowser::DeviationBrowser(Project& project, EditStack* edit_stack,
                                   SelectionModel* selection, SolveActions* solve_actions,
                                   RangeGatingManager* range_gating)
    : project_(project),
      edit_stack_(edit_stack),
      selection_(selection),
      solve_actions_(solve_actions),
      range_gating_(range_gating) {
  if (solve_actions_ == nullptr) {
    owned_solve_actions_ = std::make_unique<SolveActions>(project_, edit_stack_);
    solve_actions_ = owned_solve_actions_.get();
  }

  if (range_gating_ == nullptr) {
    owned_range_gating_ = std::make_unique<RangeGatingManager>(project_, edit_stack_, selection_);
    range_gating_ = owned_range_gating_.get();
  }

  if (selection_ != nullptr) {
    selection_->observe([this] { on_selection_model_changed(); });
  }

  refresh();
}

DeviationBrowser::~DeviationBrowser() = default;

DeviationBrowser::DeviationBrowser(DeviationBrowser&& other) noexcept
    : project_(other.project_),
      edit_stack_(other.edit_stack_),
      selection_(other.selection_),
      owned_solve_actions_(std::move(other.owned_solve_actions_)),
      solve_actions_(owned_solve_actions_ ? owned_solve_actions_.get() : other.solve_actions_),
      owned_range_gating_(std::move(other.owned_range_gating_)),
      range_gating_(owned_range_gating_ ? owned_range_gating_.get() : other.range_gating_),
      threshold_px_(other.threshold_px_),
      sort_column_(other.sort_column_),
      sort_direction_(other.sort_direction_),
      tracker_curves_(std::move(other.tracker_curves_)),
      average_curve_(std::move(other.average_curve_)),
      sorted_rows_(std::move(other.sorted_rows_)),
      selected_ids_(std::move(other.selected_ids_)),
      last_rubber_band_hits_(std::move(other.last_rubber_band_hits_)),
      current_frame_(other.current_frame_),
      jump_callback_(std::move(other.jump_callback_)),
      delete_and_resolve_shortcut_(std::move(other.delete_and_resolve_shortcut_)) {
  if (selection_ != nullptr) {
    selection_->observe([this] { on_selection_model_changed(); });
  }
}

DeviationBrowser& DeviationBrowser::operator=(DeviationBrowser&& other) noexcept {
  if (this != &other) {
    edit_stack_ = other.edit_stack_;
    selection_ = other.selection_;
    owned_solve_actions_ = std::move(other.owned_solve_actions_);
    solve_actions_ = owned_solve_actions_ ? owned_solve_actions_.get() : other.solve_actions_;
    owned_range_gating_ = std::move(other.owned_range_gating_);
    range_gating_ = owned_range_gating_ ? owned_range_gating_.get() : other.range_gating_;
    threshold_px_ = other.threshold_px_;
    sort_column_ = other.sort_column_;
    sort_direction_ = other.sort_direction_;
    tracker_curves_ = std::move(other.tracker_curves_);
    average_curve_ = std::move(other.average_curve_);
    sorted_rows_ = std::move(other.sorted_rows_);
    selected_ids_ = std::move(other.selected_ids_);
    last_rubber_band_hits_ = std::move(other.last_rubber_band_hits_);
    current_frame_ = other.current_frame_;
    jump_callback_ = std::move(other.jump_callback_);
    delete_and_resolve_shortcut_ = std::move(other.delete_and_resolve_shortcut_);
    syncing_selection_ = false;

    if (selection_ != nullptr) {
      selection_->observe([this] { on_selection_model_changed(); });
    }
  }
  return *this;
}

void DeviationBrowser::refresh() {
  compute_curves_and_rows();
}

void DeviationBrowser::set_threshold(double threshold_px) {
  if (threshold_px <= 0.0) {
    threshold_px = 0.1;
  }
  threshold_px_ = threshold_px;
  refresh();
}

void DeviationBrowser::compute_curves_and_rows() {
  tracker_curves_.clear();
  sorted_rows_.clear();
  average_curve_ = AverageDeviationCurve{};

  std::map<int, std::vector<double>> frame_devs;
  double overall_sum = 0.0;
  double overall_sum_sq = 0.0;
  std::size_t overall_count = 0;
  double global_max_dev = 0.0;
  int global_worst_frame = 0;

  for (const auto& tracker : project_.trackers) {
    TrackerDeviationCurve curve;
    curve.track_id = tracker.id;
    curve.name = tracker.name.empty() ? ("Track_" + std::to_string(tracker.id)) : tracker.name;

    const std::map<int, double> residuals = track::solved_residuals(project_, tracker.id);
    if (!residuals.empty()) {
      curve.points.reserve(residuals.size());
      double sum = 0.0;
      double sum_sq = 0.0;
      double max_dev = 0.0;
      int worst_f = 0;

      for (const auto& [frame, res_val] : residuals) {
        const double abs_dev = std::abs(res_val);
        const bool flagged = abs_dev > threshold_px_;
        curve.points.push_back(
            DeviationPoint{.frame = frame, .deviation_px = abs_dev, .flagged = flagged});
        sum += abs_dev;
        sum_sq += abs_dev * abs_dev;

        if (abs_dev > max_dev) {
          max_dev = abs_dev;
          worst_f = frame;
        }

        frame_devs[frame].push_back(abs_dev);
        overall_sum += abs_dev;
        overall_sum_sq += abs_dev * abs_dev;
        ++overall_count;

        if (abs_dev > global_max_dev) {
          global_max_dev = abs_dev;
          global_worst_frame = frame;
        }
      }

      curve.max_deviation_px = max_dev;
      curve.rms_deviation_px = std::sqrt(sum_sq / static_cast<double>(residuals.size()));
      curve.avg_deviation_px = sum / static_cast<double>(residuals.size());
      curve.worst_frame = worst_f;
    } else {
      // Fallback: derive from tracking samples / quality scores if no 3D solve residuals yet
      const ErrorCurve err_curve = compute_error_curve(project_, tracker.id, threshold_px_);
      curve.points.reserve(err_curve.points.size());
      int worst_f = 0;

      for (const auto& pt : err_curve.points) {
        curve.points.push_back(
            DeviationPoint{.frame = pt.frame, .deviation_px = pt.error_px, .flagged = pt.flagged});
        if (pt.error_px == err_curve.max_error_px && worst_f == 0) {
          worst_f = pt.frame;
        }

        frame_devs[pt.frame].push_back(pt.error_px);
        overall_sum += pt.error_px;
        overall_sum_sq += pt.error_px * pt.error_px;
        ++overall_count;

        if (pt.error_px > global_max_dev) {
          global_max_dev = pt.error_px;
          global_worst_frame = pt.frame;
        }
      }

      curve.max_deviation_px = err_curve.max_error_px;
      curve.rms_deviation_px = err_curve.rms_error_px;
      double sum = 0.0;
      for (const auto& p : curve.points) {
        sum += p.deviation_px;
      }
      curve.avg_deviation_px =
          curve.points.empty() ? 0.0 : (sum / static_cast<double>(curve.points.size()));
      curve.worst_frame = worst_f;
    }

    int first_f = 0;
    int last_f = 0;
    if (!curve.points.empty()) {
      first_f = curve.points.front().frame;
      last_f = curve.points.back().frame;
    } else if (!tracker.samples().empty()) {
      first_f = tracker.samples().begin()->first;
      last_f = tracker.samples().rbegin()->first;
    }

    DeviationRow row;
    row.track_id = tracker.id;
    row.name = curve.name;
    row.max_deviation_px = curve.max_deviation_px;
    row.rms_deviation_px = curve.rms_deviation_px;
    row.avg_deviation_px = curve.avg_deviation_px;
    row.worst_frame = curve.worst_frame;
    row.first_frame = first_f;
    row.last_frame = last_f;
    row.num_frames = curve.points.size();
    row.is_bad =
        (curve.max_deviation_px > threshold_px_) || (curve.rms_deviation_px > threshold_px_);
    row.selected = (selected_ids_.find(tracker.id) != selected_ids_.end());

    sorted_rows_.push_back(row);
    tracker_curves_.push_back(std::move(curve));
  }

  // Construct AverageDeviationCurve across all frames (Requirement 2)
  for (const auto& [frame, devs] : frame_devs) {
    if (devs.empty()) {
      continue;
    }
    double sum = 0.0;
    double sum_sq = 0.0;
    double max_dev = 0.0;
    for (const double d : devs) {
      sum += d;
      sum_sq += d * d;
      if (d > max_dev) {
        max_dev = d;
      }
    }
    const double avg = sum / static_cast<double>(devs.size());
    const double rms = std::sqrt(sum_sq / static_cast<double>(devs.size()));

    average_curve_.points.push_back(AverageDeviationPoint{
        .frame = frame,
        .avg_deviation_px = avg,
        .rms_deviation_px = rms,
        .max_deviation_px = max_dev,
        .sample_count = devs.size(),
    });
  }

  average_curve_.overall_avg_deviation_px =
      overall_count > 0 ? (overall_sum / static_cast<double>(overall_count)) : 0.0;
  average_curve_.overall_rms_deviation_px =
      overall_count > 0 ? std::sqrt(overall_sum_sq / static_cast<double>(overall_count)) : 0.0;
  average_curve_.max_deviation_px = global_max_dev;
  average_curve_.worst_frame = global_worst_frame;

  sort_rows();
}

void DeviationBrowser::sort_rows() {
  std::ranges::sort(sorted_rows_, [this](const DeviationRow& a, const DeviationRow& b) {
    const bool desc = (sort_direction_ == DeviationSortDirection::kDescending);
    switch (sort_column_) {
      case DeviationSortColumn::kMaxDeviation:
        if (std::abs(a.max_deviation_px - b.max_deviation_px) > 1e-9) {
          return desc ? (a.max_deviation_px > b.max_deviation_px)
                      : (a.max_deviation_px < b.max_deviation_px);
        }
        break;
      case DeviationSortColumn::kRmsDeviation:
        if (std::abs(a.rms_deviation_px - b.rms_deviation_px) > 1e-9) {
          return desc ? (a.rms_deviation_px > b.rms_deviation_px)
                      : (a.rms_deviation_px < b.rms_deviation_px);
        }
        break;
      case DeviationSortColumn::kAvgDeviation:
        if (std::abs(a.avg_deviation_px - b.avg_deviation_px) > 1e-9) {
          return desc ? (a.avg_deviation_px > b.avg_deviation_px)
                      : (a.avg_deviation_px < b.avg_deviation_px);
        }
        break;
      case DeviationSortColumn::kTrackId:
        if (a.track_id != b.track_id) {
          return desc ? (a.track_id > b.track_id) : (a.track_id < b.track_id);
        }
        break;
      case DeviationSortColumn::kName:
        if (a.name != b.name) {
          return desc ? (a.name > b.name) : (a.name < b.name);
        }
        break;
      case DeviationSortColumn::kWorstFrame:
        if (a.worst_frame != b.worst_frame) {
          return desc ? (a.worst_frame > b.worst_frame) : (a.worst_frame < b.worst_frame);
        }
        break;
      case DeviationSortColumn::kNumFrames:
        if (a.num_frames != b.num_frames) {
          return desc ? (a.num_frames > b.num_frames) : (a.num_frames < b.num_frames);
        }
        break;
    }
    // Secondary tie-breaker: track ID ascending
    return a.track_id < b.track_id;
  });
}

const DeviationRow& DeviationBrowser::row_at(std::size_t index) const {
  static const DeviationRow k_empty_row{};
  if (index >= sorted_rows_.size()) {
    return k_empty_row;
  }
  return sorted_rows_[index];
}

const DeviationRow* DeviationBrowser::find_row(int track_id) const {
  for (const auto& row : sorted_rows_) {
    if (row.track_id == track_id) {
      return &row;
    }
  }
  return nullptr;
}

std::vector<DeviationRow> DeviationBrowser::visible_rows(std::size_t offset,
                                                         std::size_t count) const {
  if (offset >= sorted_rows_.size()) {
    return {};
  }
  const std::size_t end = std::min(offset + count, sorted_rows_.size());
  return {sorted_rows_.begin() + static_cast<std::ptrdiff_t>(offset),
          sorted_rows_.begin() + static_cast<std::ptrdiff_t>(end)};
}

void DeviationBrowser::set_sort(DeviationSortColumn column, DeviationSortDirection direction) {
  sort_column_ = column;
  sort_direction_ = direction;
  sort_rows();
}

// ---- Curve Queries & Unified Plot (Requirement 2) ----

const TrackerDeviationCurve* DeviationBrowser::curve_for_track(int track_id) const {
  for (const auto& curve : tracker_curves_) {
    if (curve.track_id == track_id) {
      return &curve;
    }
  }
  return nullptr;
}

CombinedDeviationPlot DeviationBrowser::combined_plot_data() const {
  CombinedDeviationPlot plot;
  plot.average_curve = average_curve_;
  plot.tracker_curves = tracker_curves_;
  plot.threshold_px = threshold_px_;

  int min_f = std::numeric_limits<int>::max();
  int max_f = std::numeric_limits<int>::min();
  double max_dev = 0.0;
  std::size_t total_pts = 0;

  for (const auto& curve : tracker_curves_) {
    for (const auto& pt : curve.points) {
      min_f = std::min(min_f, pt.frame);
      max_f = std::max(max_f, pt.frame);
      max_dev = std::max(max_dev, pt.deviation_px);
      ++total_pts;
    }
  }

  if (min_f <= max_f) {
    plot.min_frame = min_f;
    plot.max_frame = max_f;
  }
  plot.max_deviation_px = max_dev;
  plot.total_points = total_pts;

  return plot;
}

double DeviationBrowser::average_deviation_at_frame(int frame) const {
  return average_curve_.average_at_frame(frame);
}

double DeviationBrowser::rms_deviation_at_frame(int frame) const {
  return average_curve_.rms_at_frame(frame);
}

double DeviationBrowser::max_deviation_at_frame(int frame) const {
  return average_curve_.max_at_frame(frame);
}

std::size_t DeviationBrowser::active_track_count_at_frame(int frame) const {
  const auto* pt = average_curve_.point_at_frame(frame);
  return pt ? pt->sample_count : 0;
}

bool DeviationBrowser::is_frame_flagged(int frame) const {
  const auto* pt = average_curve_.point_at_frame(frame);
  return pt ? (pt->max_deviation_px > threshold_px_) : false;
}

// ---- Rubber-Band Outlier Selection ----

std::vector<int> DeviationBrowser::rubber_band_select(double frame1, double dev1, double frame2,
                                                      double dev2, bool extend) {
  const RubberBandBox box{
      .min_frame = std::min(frame1, frame2),
      .max_frame = std::max(frame1, frame2),
      .min_deviation_px = std::min(dev1, dev2),
      .max_deviation_px = std::max(dev1, dev2),
  };
  return rubber_band_select(box, extend);
}

std::vector<int> DeviationBrowser::rubber_band_select(const RubberBandBox& box, bool extend) {
  last_rubber_band_hits_.clear();
  std::vector<int> newly_selected;

  for (const auto& curve : tracker_curves_) {
    bool hit = false;
    for (const auto& pt : curve.points) {
      if (box.contains(pt.frame, pt.deviation_px)) {
        last_rubber_band_hits_.push_back(OutlierHit{
            .track_id = curve.track_id,
            .frame = pt.frame,
            .deviation_px = pt.deviation_px,
        });
        hit = true;
      }
    }
    if (hit) {
      newly_selected.push_back(curve.track_id);
    }
  }

  if (!extend) {
    selected_ids_.clear();
  }
  for (const int id : newly_selected) {
    selected_ids_.insert(id);
  }

  sync_selection_to_rows();

  if (selection_ != nullptr && !selected_ids_.empty()) {
    syncing_selection_ = true;
    selection_->select_track(*selected_ids_.begin());
    syncing_selection_ = false;
  }

  return newly_selected;
}

std::vector<int> DeviationBrowser::select_outliers_above(double threshold_px, bool extend) {
  const RubberBandBox box{
      .min_frame = -1e9,
      .max_frame = 1e9,
      .min_deviation_px = threshold_px,
      .max_deviation_px = 1e9,
  };
  return rubber_band_select(box, extend);
}

// ---- Selection State ----

std::vector<int> DeviationBrowser::selected_track_ids() const {
  std::vector<int> out(selected_ids_.begin(), selected_ids_.end());
  std::ranges::sort(out);
  return out;
}

bool DeviationBrowser::is_track_selected(int track_id) const {
  return selected_ids_.find(track_id) != selected_ids_.end();
}

void DeviationBrowser::select_track(int track_id, bool extend) {
  if (!extend) {
    selected_ids_.clear();
  }
  selected_ids_.insert(track_id);
  sync_selection_to_rows();

  if (selection_ != nullptr) {
    syncing_selection_ = true;
    selection_->select_track(track_id);
    syncing_selection_ = false;
  }
}

void DeviationBrowser::set_selected_tracks(const std::vector<int>& track_ids) {
  selected_ids_.clear();
  for (const int id : track_ids) {
    selected_ids_.insert(id);
  }
  sync_selection_to_rows();

  if (selection_ != nullptr && !selected_ids_.empty()) {
    syncing_selection_ = true;
    selection_->select_track(*selected_ids_.begin());
    syncing_selection_ = false;
  }
}

void DeviationBrowser::clear_selection() {
  selected_ids_.clear();
  sync_selection_to_rows();
  if (selection_ != nullptr) {
    syncing_selection_ = true;
    selection_->clear();
    syncing_selection_ = false;
  }
}

void DeviationBrowser::select_all() {
  for (const auto& row : sorted_rows_) {
    selected_ids_.insert(row.track_id);
  }
  sync_selection_to_rows();
}

void DeviationBrowser::sync_selection_to_rows() {
  for (auto& row : sorted_rows_) {
    row.selected = (selected_ids_.find(row.track_id) != selected_ids_.end());
  }
}

void DeviationBrowser::on_selection_model_changed() {
  if (syncing_selection_ || selection_ == nullptr) {
    return;
  }

  if (selection_->selected_track().has_value()) {
    const int track_id = *selection_->selected_track();
    selected_ids_.clear();
    selected_ids_.insert(track_id);
    sync_selection_to_rows();
  } else if (selection_->selected_frame().has_value()) {
    const int f = *selection_->selected_frame();
    if (current_frame_ != f) {
      current_frame_ = f;
      if (jump_callback_) {
        jump_callback_(f);
      }
    }
  } else {
    selected_ids_.clear();
    sync_selection_to_rows();
  }
}

// ---- Clicking & Viewer Frame Jumping ----

void DeviationBrowser::click_row(std::size_t row_index) {
  if (row_index >= sorted_rows_.size()) {
    return;
  }
  const auto& row = sorted_rows_[row_index];
  select_track(row.track_id, false);
  jump_to_frame(row.worst_frame);
}

void DeviationBrowser::click_track(int track_id) {
  const auto* row = find_row(track_id);
  if (row == nullptr) {
    return;
  }
  select_track(track_id, false);
  jump_to_frame(row->worst_frame);
}

void DeviationBrowser::click_point(int track_id, int frame) {
  select_track(track_id, false);
  jump_to_frame(frame);
}

bool DeviationBrowser::click_plot(double frame, double deviation_px, double frame_tolerance,
                                  double dev_tolerance) {
  const int target_frame = static_cast<int>(std::round(frame));
  int best_track_id = -1;
  int best_frame = target_frame;
  double min_dist_sq = std::numeric_limits<double>::max();

  for (const auto& curve : tracker_curves_) {
    for (const auto& pt : curve.points) {
      const double df = (pt.frame - frame) / (frame_tolerance > 0.0 ? frame_tolerance : 1.0);
      const double dd =
          (pt.deviation_px - deviation_px) / (dev_tolerance > 0.0 ? dev_tolerance : 1.0);
      const double dist_sq = df * df + dd * dd;
      if (dist_sq <= 1.0 && dist_sq < min_dist_sq) {
        min_dist_sq = dist_sq;
        best_track_id = curve.track_id;
        best_frame = pt.frame;
      }
    }
  }

  if (best_track_id >= 0) {
    select_track(best_track_id, false);
    jump_to_frame(best_frame);
    return true;
  }

  // No specific point hit; jump to clicked frame directly
  jump_to_frame(target_frame);
  return false;
}

void DeviationBrowser::jump_to_frame(int frame) {
  current_frame_ = frame;
  if (selection_ != nullptr) {
    syncing_selection_ = true;
    selection_->select_frame(frame);
    syncing_selection_ = false;
  }
  if (jump_callback_) {
    jump_callback_(frame);
  }
}

void DeviationBrowser::set_jump_callback(JumpCallback callback) {
  jump_callback_ = std::move(callback);
}

// ---- Removal & Re-solve (Requirement 1) ----

Result<SolveResult> DeviationBrowser::delete_selected_and_resolve() {
  if (selected_ids_.empty()) {
    return Error{"No trackers selected for deletion"};
  }

  const std::vector<int> doomed(selected_ids_.begin(), selected_ids_.end());
  auto cmd = std::make_unique<DeleteSelectedTrackersCommand>(project_, doomed, selection_);

  if (edit_stack_ != nullptr) {
    edit_stack_->record(project_, std::move(cmd));
  } else {
    cmd->do_edit(project_);
  }

  selected_ids_.clear();

  // Re-solve with updated project
  SolveResult res = solve_actions_->solve_sync();

  refresh();

  return res;
}

bool DeviationBrowser::handle_key(std::string_view key_sequence) {
  const std::string lower = normalize_key(key_sequence);
  const std::string shortcut_lower = normalize_key(delete_and_resolve_shortcut_);

  if (lower == shortcut_lower || lower == "delete" || lower == "del" || lower == "x" ||
      lower == "backspace") {
    if (!selected_ids_.empty()) {
      const auto res = delete_selected_and_resolve();
      return res.ok();
    }
    return true;  // Handled shortcut event, though selection was empty
  }
  return false;
}

void DeviationBrowser::set_delete_and_resolve_shortcut(std::string_view shortcut) {
  delete_and_resolve_shortcut_ = std::string(shortcut);
}

std::string DeviationBrowser::delete_and_resolve_shortcut() const {
  return delete_and_resolve_shortcut_;
}

ClearConfirmation DeviationBrowser::prepare_clear_bad_tracks(double threshold_px) const {
  return range_gating_->prepare_clear_bad_tracks(threshold_px);
}

Result<std::size_t> DeviationBrowser::clear_bad_tracks(bool confirmed, double threshold_px) {
  if (!confirmed) {
    return Error{"Clear bad tracks cancelled: user confirmation is required"};
  }

  const auto res = range_gating_->execute_clear_bad_tracks(true, threshold_px);
  if (!res.ok()) {
    return res;
  }

  refresh();
  return res;
}

// ---- Partial-Range Gating (Requirement 1: from 09M) ----

RangeGatingManager& DeviationBrowser::range_gating() {
  return *range_gating_;
}

const RangeGatingManager& DeviationBrowser::range_gating() const {
  return *range_gating_;
}

std::vector<GatingProposal> DeviationBrowser::gating_proposals_for_track(int track_id) const {
  return range_gating_->proposals_for_track(track_id);
}

bool DeviationBrowser::accept_gating_proposal(int proposal_id) {
  const bool ok = range_gating_->accept_proposal(proposal_id);
  if (ok) {
    refresh();
  }
  return ok;
}

bool DeviationBrowser::ignore_gating_proposal(int proposal_id) {
  return range_gating_->ignore_proposal(proposal_id);
}

bool DeviationBrowser::gate_track_range(int track_id, FrameRange range) {
  const bool ok = range_gating_->force_disable_range(track_id, range);
  if (ok) {
    refresh();
  }
  return ok;
}

SolveActions& DeviationBrowser::solve_actions() {
  return *solve_actions_;
}

// ---- Scripting / JSON Interface ----

std::string DeviationBrowser::to_json() const {
  Json j;
  j["threshold_px"] = threshold_px_;
  j["total_trackers"] = sorted_rows_.size();
  j["overall_avg_deviation_px"] = average_curve_.overall_avg_deviation_px;
  j["overall_rms_deviation_px"] = average_curve_.overall_rms_deviation_px;
  j["max_deviation_px"] = average_curve_.max_deviation_px;
  j["worst_frame"] = average_curve_.worst_frame;

  Json rows = Json::array();
  for (const auto& r : sorted_rows_) {
    rows.push_back({
        {"track_id", r.track_id},
        {"name", r.name},
        {"max_deviation_px", r.max_deviation_px},
        {"rms_deviation_px", r.rms_deviation_px},
        {"avg_deviation_px", r.avg_deviation_px},
        {"worst_frame", r.worst_frame},
        {"num_frames", r.num_frames},
        {"is_bad", r.is_bad},
        {"selected", r.selected},
    });
  }
  j["rows"] = std::move(rows);

  Json avg_pts = Json::array();
  for (const auto& pt : average_curve_.points) {
    avg_pts.push_back({
        {"frame", pt.frame},
        {"avg_deviation_px", pt.avg_deviation_px},
        {"rms_deviation_px", pt.rms_deviation_px},
        {"max_deviation_px", pt.max_deviation_px},
        {"sample_count", pt.sample_count},
    });
  }
  j["average_curve"] = std::move(avg_pts);

  return j.dump();
}

std::string DeviationBrowser::execute_script_action(const std::string& action,
                                                    const std::string& json_args) {
  Json res;
  res["success"] = false;

  try {
    const Json args = json_args.empty() ? Json::object() : Json::parse(json_args);

    if (action == "select") {
      const int track_id = args.value("track_id", 0);
      const bool extend = args.value("extend", false);
      select_track(track_id, extend);
      res["success"] = true;
      res["selected_tracks"] = selected_track_ids();
    } else if (action == "rubber_band_select") {
      const double min_f = args.value("min_frame", 0.0);
      const double max_f = args.value("max_frame", 0.0);
      const double min_d = args.value("min_dev", 0.0);
      const double max_d = args.value("max_dev", 0.0);
      const bool extend = args.value("extend", false);
      const auto hits = rubber_band_select(min_f, min_d, max_f, max_d, extend);
      res["success"] = true;
      res["selected_tracks"] = hits;
    } else if (action == "jump_to_frame") {
      const int frame = args.value("frame", 0);
      jump_to_frame(frame);
      res["success"] = true;
      res["current_frame"] = current_frame_;
    } else if (action == "click_row") {
      const std::size_t row_idx = args.value("row", static_cast<std::size_t>(0));
      click_row(row_idx);
      res["success"] = true;
      res["current_frame"] = current_frame_;
    } else if (action == "delete_selected_and_resolve") {
      const auto solve_res = delete_selected_and_resolve();
      res["success"] = solve_res.ok();
      if (solve_res.ok()) {
        res["rms_px"] = solve_res.value().rms_px;
      } else {
        res["error"] = solve_res.error().message;
      }
    } else if (action == "clear_bad_tracks") {
      const bool confirmed = args.value("confirmed", false);
      const double th = args.value("threshold", threshold_px_);
      const auto clear_res = clear_bad_tracks(confirmed, th);
      res["success"] = clear_res.ok();
      if (clear_res.ok()) {
        res["cleared_count"] = clear_res.value();
      } else {
        res["error"] = clear_res.error().message;
      }
    } else if (action == "set_threshold") {
      set_threshold(args.value("threshold", 3.0));
      res["success"] = true;
      res["threshold_px"] = threshold_px_;
    } else {
      res["error"] = "Unknown action: " + action;
    }
  } catch (const std::exception& e) {
    res["error"] = e.what();
  }

  return res.dump();
}

}  // namespace librecam
