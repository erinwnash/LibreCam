#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"

namespace librecam {

/// Column used for sorting the tracker list.
enum class SortColumn : std::uint8_t {
  kId = 0,
  kName = 1,
  kLength = 2,
  kQuality = 3,
  kState = 4,
  kGroup = 5,
};

/// Direction of sorting.
enum class SortOrder : std::uint8_t {
  kAscending = 0,
  kDescending = 1,
};

/// Row data presented for display in virtualised views.
struct TrackerRow {
  int id = 0;
  std::string name;
  int length = 0;
  double quality = 0.0;
  TrackerState state = TrackerState::kInvalid;
  int group = 0;
  int point_group = 0;
  bool selected = false;
};

/// Result of querying a virtualised slice of rows.
struct TrackerListDrawList {
  std::vector<TrackerRow> rows;
  std::vector<int> visible_rows;
  int highlighted_row = -1;
  std::size_t total_count = 0;
};

/// Criteria for filtering tracker items.
struct TrackerFilter {
  std::optional<int> min_length;
  std::optional<int> max_length;
  std::optional<double> min_quality;
  std::optional<double> max_quality;
  std::optional<TrackerState> state;
  std::optional<int> group;
  std::string name_query;
  std::function<bool(const Tracker&)> custom;
};

/// Undoable command for renaming a tracker.
class RenameTrackerCommand final : public Command {
 public:
  RenameTrackerCommand(int tracker_id, std::string before_name, std::string after_name);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kTrackDrag;
  }
  [[nodiscard]] int target() const noexcept override {
    return tracker_id_;
  }

  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

  [[nodiscard]] const std::string& before_name() const noexcept {
    return before_name_;
  }
  [[nodiscard]] const std::string& after_name() const noexcept {
    return after_name_;
  }

 private:
  int tracker_id_{-1};
  std::string before_name_;
  std::string after_name_;
};

/// Undoable command for reassigning a tracker's point group.
class AssignGroupCommand final : public Command {
 public:
  AssignGroupCommand(int tracker_id, int before_group, int after_group);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kTrackDrag;
  }
  [[nodiscard]] int target() const noexcept override {
    return tracker_id_;
  }

  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

  [[nodiscard]] int before_group() const noexcept {
    return before_group_;
  }
  [[nodiscard]] int after_group() const noexcept {
    return after_group_;
  }

 private:
  int tracker_id_{-1};
  int before_group_{0};
  int after_group_{0};
};

/// Model for the sortable, filterable, virtualised tracker list panel.
class TrackerList {
 public:
  explicit TrackerList(SelectionModel& selection, Project* project = nullptr,
                       EditStack* edit_stack = nullptr);

  // ---- Data population ----
  void set_trackers(const std::vector<Tracker>& trackers);
  void set_project(Project* project) noexcept {
    project_ = project;
  }
  void set_edit_stack(EditStack* edit_stack) noexcept {
    edit_stack_ = edit_stack;
  }
  void set_current_frame(std::optional<int> frame);

  [[nodiscard]] const std::vector<Tracker>& trackers() const noexcept {
    return trackers_;
  }
  [[nodiscard]] std::size_t total_count() const noexcept {
    return trackers_.size();
  }
  [[nodiscard]] std::size_t row_count() const noexcept {
    return filtered_indices_.size();
  }
  [[nodiscard]] std::size_t lane_count() const noexcept {
    return row_count();
  }
  [[nodiscard]] std::optional<int> current_frame() const noexcept {
    return current_frame_;
  }

  [[nodiscard]] const Tracker* find_tracker(int id) const;
  [[nodiscard]] const Tracker* tracker_at_row(std::size_t row) const;
  [[nodiscard]] int tracker_id_of_row(std::size_t row) const;
  [[nodiscard]] int tracker_id_of_lane(std::size_t lane) const {
    return tracker_id_of_row(lane);
  }

  // ---- Sorting ----
  void sort_by(SortColumn column, bool ascending = true);
  void set_sort(SortColumn column, SortOrder order);
  [[nodiscard]] SortColumn sort_column() const noexcept {
    return sort_column_;
  }
  [[nodiscard]] SortOrder sort_order() const noexcept {
    return sort_order_;
  }
  [[nodiscard]] bool is_ascending() const noexcept {
    return sort_order_ == SortOrder::kAscending;
  }

  // ---- Filtering ----
  void set_filter(const TrackerFilter& filter);
  void set_length_filter(std::optional<int> min_len, std::optional<int> max_len = std::nullopt);
  void set_min_length(int min_len);
  void set_quality_filter(std::optional<double> min_q, std::optional<double> max_q = std::nullopt);
  void set_min_quality(double min_q);
  void set_state_filter(std::optional<TrackerState> state);
  void set_group_filter(std::optional<int> group);
  void set_name_filter(std::string_view query);
  void clear_filters();
  [[nodiscard]] const TrackerFilter& filter() const noexcept {
    return filter_;
  }

  // ---- Virtualised drawing / row access ----
  [[nodiscard]] TrackerListDrawList draw_list(std::size_t scroll_rows,
                                              std::size_t visible_rows) const;
  [[nodiscard]] std::vector<TrackerRow> visible_rows(std::size_t scroll_rows,
                                                     std::size_t visible_rows) const;
  [[nodiscard]] TrackerRow row_at(std::size_t row) const;

  // ---- Selection ----
  bool select_track(int id, bool extend = false);
  bool select_row(std::size_t row, bool extend = false);
  bool select_lane(std::size_t lane, bool extend = false) {
    return select_row(lane, extend);
  }
  void set_selected_tracks(const std::vector<int>& ids);
  void select_range(std::size_t start_row, std::size_t end_row);
  void toggle_selection(int id);
  void add_to_selection(int id);
  void remove_from_selection(int id);
  void select_all();
  void deselect_all();
  void clear_selection();

  [[nodiscard]] std::vector<int> selected_tracks() const;
  [[nodiscard]] std::optional<int> selected_track() const;
  [[nodiscard]] std::optional<int> primary_selected_track() const;
  [[nodiscard]] int selected_row() const;
  [[nodiscard]] int selected_lane() const {
    return selected_row();
  }
  [[nodiscard]] bool is_selected(int tracker_id) const;
  [[nodiscard]] bool is_row_selected(std::size_t row) const;
  [[nodiscard]] std::size_t selected_count() const noexcept {
    return selected_set_.size();
  }

  // ---- Editing actions ----
  bool rename_tracker(int tracker_id, std::string_view new_name);
  bool rename_selected(std::string_view new_name);
  bool assign_group(int tracker_id, int group);
  bool assign_group(const std::vector<int>& tracker_ids, int group);
  bool assign_selected_to_group(int group);

 private:
  void rebuild_filtered_indices();
  [[nodiscard]] bool matches_filter(std::size_t index) const;
  [[nodiscard]] bool compare_trackers(std::size_t a_idx, std::size_t b_idx) const;
  [[nodiscard]] TrackerRow build_row(const Tracker& tracker) const;
  void on_selection_model_changed();

  SelectionModel& selection_;
  Project* project_{nullptr};
  EditStack* edit_stack_{nullptr};

  std::vector<Tracker> trackers_;
  std::vector<TrackerRow> cached_rows_;
  std::unordered_map<int, std::size_t> id_to_index_;
  std::vector<std::size_t> filtered_indices_;

  SortColumn sort_column_{SortColumn::kId};
  SortOrder sort_order_{SortOrder::kAscending};
  TrackerFilter filter_;

  std::unordered_set<int> selected_set_;
  std::optional<int> primary_selected_id_{std::nullopt};
  std::optional<int> current_frame_{std::nullopt};
  bool syncing_selection_{false};
};

using TrackerListPanel = TrackerList;

}  // namespace librecam

namespace LibreCam {  // NOLINT(readability-identifier-naming)
using librecam::AssignGroupCommand;
using librecam::RenameTrackerCommand;
using librecam::SortColumn;
using librecam::SortOrder;
using librecam::TrackerFilter;
using librecam::TrackerList;
using librecam::TrackerListDrawList;
using librecam::TrackerListPanel;
using librecam::TrackerRow;
}  // namespace LibreCam
