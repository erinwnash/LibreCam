#include "tracking/tracker_list.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>
#include <utility>

namespace librecam {

namespace {

int compute_length(const Tracker& tracker) {
  if (tracker.samples().empty()) {
    return 0;
  }
  const int first = tracker.samples().begin()->first;
  const int last = tracker.samples().rbegin()->first;
  return (last >= first) ? (last - first + 1) : 0;
}

double compute_quality(const Tracker& tracker, std::optional<int> current_frame) {
  if (current_frame.has_value()) {
    const auto it = tracker.quality.find(*current_frame);
    if (it != tracker.quality.end()) {
      return it->second;
    }
  }
  if (tracker.quality.empty()) {
    return 0.0;
  }
  double sum = 0.0;
  for (const auto& [frame, score] : tracker.quality) {
    sum += score;
  }
  return sum / static_cast<double>(tracker.quality.size());
}

TrackerState compute_state(const Tracker& tracker, std::optional<int> current_frame) {
  if (current_frame.has_value()) {
    const auto s = tracker.sample(*current_frame);
    if (s.has_value()) {
      return s->state;
    }
  }
  if (!tracker.samples().empty()) {
    return tracker.samples().rbegin()->second.state;
  }
  return TrackerState::kInvalid;
}

bool contains_ignore_case(std::string_view haystack, std::string_view needle) {
  if (needle.empty()) {
    return true;
  }
  if (needle.size() > haystack.size()) {
    return false;
  }
  auto it = std::ranges::search(haystack, needle, [](char ch1, char ch2) {
    return std::tolower(static_cast<unsigned char>(ch1)) ==
           std::tolower(static_cast<unsigned char>(ch2));
  });
  return !it.empty();
}

}  // namespace

RenameTrackerCommand::RenameTrackerCommand(int tracker_id, std::string before_name,
                                           std::string after_name)
    : Command(Kind::kTrackDrag),
      tracker_id_(tracker_id),
      before_name_(std::move(before_name)),
      after_name_(std::move(after_name)) {}

void RenameTrackerCommand::do_edit(Project& project) const {
  for (auto& t : project.trackers) {
    if (t.id == tracker_id_) {
      t.name = after_name_;
      break;
    }
  }
}

void RenameTrackerCommand::undid_on(Project& project) const {
  for (auto& t : project.trackers) {
    if (t.id == tracker_id_) {
      t.name = before_name_;
      break;
    }
  }
}

AssignGroupCommand::AssignGroupCommand(int tracker_id, int before_group, int after_group)
    : Command(Kind::kTrackDrag),
      tracker_id_(tracker_id),
      before_group_(before_group),
      after_group_(after_group) {}

void AssignGroupCommand::do_edit(Project& project) const {
  for (auto& t : project.trackers) {
    if (t.id == tracker_id_) {
      t.point_group = after_group_;
      break;
    }
  }
}

void AssignGroupCommand::undid_on(Project& project) const {
  for (auto& t : project.trackers) {
    if (t.id == tracker_id_) {
      t.point_group = before_group_;
      break;
    }
  }
}

TrackerList::TrackerList(SelectionModel& selection, Project* project, EditStack* edit_stack)
    : selection_(selection), project_(project), edit_stack_(edit_stack) {
  selection_.observe([this] { on_selection_model_changed(); });
}

void TrackerList::set_trackers(const std::vector<Tracker>& trackers) {
  trackers_ = trackers;
  id_to_index_.clear();
  id_to_index_.reserve(trackers_.size());
  cached_rows_.clear();
  cached_rows_.reserve(trackers_.size());
  for (std::size_t i = 0; i < trackers_.size(); ++i) {
    id_to_index_[trackers_[i].id] = i;
    cached_rows_.push_back(build_row(trackers_[i]));
  }

  // Remove any selections for trackers that no longer exist
  for (auto it = selected_set_.begin(); it != selected_set_.end();) {
    if (id_to_index_.find(*it) == id_to_index_.end()) {
      it = selected_set_.erase(it);
    } else {
      ++it;
    }
  }
  if (primary_selected_id_.has_value() &&
      id_to_index_.find(*primary_selected_id_) == id_to_index_.end()) {
    primary_selected_id_ = std::nullopt;
  }

  rebuild_filtered_indices();
}

void TrackerList::set_current_frame(std::optional<int> frame) {
  if (current_frame_ == frame) {
    return;
  }
  current_frame_ = frame;
  for (std::size_t i = 0; i < trackers_.size(); ++i) {
    cached_rows_[i].quality = compute_quality(trackers_[i], current_frame_);
    cached_rows_[i].state = compute_state(trackers_[i], current_frame_);
  }
  if (sort_column_ == SortColumn::kQuality || sort_column_ == SortColumn::kState ||
      filter_.state.has_value() || filter_.min_quality.has_value() ||
      filter_.max_quality.has_value()) {
    rebuild_filtered_indices();
  }
}

const Tracker* TrackerList::find_tracker(int id) const {
  const auto it = id_to_index_.find(id);
  if (it == id_to_index_.end()) {
    return nullptr;
  }
  return &trackers_[it->second];
}

const Tracker* TrackerList::tracker_at_row(std::size_t row) const {
  if (row >= filtered_indices_.size()) {
    return nullptr;
  }
  return &trackers_[filtered_indices_[row]];
}

int TrackerList::tracker_id_of_row(std::size_t row) const {
  const Tracker* t = tracker_at_row(row);
  return t != nullptr ? t->id : -1;
}

void TrackerList::sort_by(SortColumn column, bool ascending) {
  sort_column_ = column;
  sort_order_ = ascending ? SortOrder::kAscending : SortOrder::kDescending;
  rebuild_filtered_indices();
}

void TrackerList::set_sort(SortColumn column, SortOrder order) {
  sort_column_ = column;
  sort_order_ = order;
  rebuild_filtered_indices();
}

void TrackerList::set_filter(const TrackerFilter& filter) {
  filter_ = filter;
  rebuild_filtered_indices();
}

void TrackerList::set_length_filter(std::optional<int> min_len, std::optional<int> max_len) {
  filter_.min_length = min_len;
  filter_.max_length = max_len;
  rebuild_filtered_indices();
}

void TrackerList::set_min_length(int min_len) {
  filter_.min_length = min_len;
  rebuild_filtered_indices();
}

void TrackerList::set_quality_filter(std::optional<double> min_q, std::optional<double> max_q) {
  filter_.min_quality = min_q;
  filter_.max_quality = max_q;
  rebuild_filtered_indices();
}

void TrackerList::set_min_quality(double min_q) {
  filter_.min_quality = min_q;
  rebuild_filtered_indices();
}

void TrackerList::set_state_filter(std::optional<TrackerState> state) {
  filter_.state = state;
  rebuild_filtered_indices();
}

void TrackerList::set_group_filter(std::optional<int> group) {
  filter_.group = group;
  rebuild_filtered_indices();
}

void TrackerList::set_name_filter(std::string_view query) {
  filter_.name_query = std::string(query);
  rebuild_filtered_indices();
}

void TrackerList::clear_filters() {
  filter_ = TrackerFilter{};
  rebuild_filtered_indices();
}

TrackerListDrawList TrackerList::draw_list(std::size_t scroll_rows,
                                           std::size_t visible_rows) const {
  TrackerListDrawList out;
  out.total_count = filtered_indices_.size();
  out.highlighted_row = -1;

  if (scroll_rows >= filtered_indices_.size() || visible_rows == 0) {
    return out;
  }

  const std::size_t end = std::min(scroll_rows + visible_rows, filtered_indices_.size());
  out.rows.reserve(end - scroll_rows);
  out.visible_rows.reserve(end - scroll_rows);

  const auto primary = primary_selected_track();
  const bool has_selection = !selected_set_.empty() || selection_.selected_track().has_value();

  for (std::size_t r = scroll_rows; r < end; ++r) {
    const std::size_t idx = filtered_indices_[r];
    TrackerRow row = cached_rows_[idx];
    row.selected = has_selection && is_selected(row.id);
    if (primary.has_value() && row.id == *primary) {
      out.highlighted_row = static_cast<int>(r);
    }
    out.rows.push_back(std::move(row));
    out.visible_rows.push_back(static_cast<int>(r));
  }

  return out;
}

std::vector<TrackerRow> TrackerList::visible_rows(std::size_t scroll_rows,
                                                  std::size_t visible_rows) const {
  return draw_list(scroll_rows, visible_rows).rows;
}

TrackerRow TrackerList::row_at(std::size_t row) const {
  if (row >= filtered_indices_.size()) {
    return TrackerRow{};
  }
  const std::size_t idx = filtered_indices_[row];
  TrackerRow r = cached_rows_[idx];
  r.selected = is_selected(r.id);
  return r;
}

bool TrackerList::select_track(int id, bool extend) {
  if (id_to_index_.find(id) == id_to_index_.end()) {
    return false;
  }
  if (!extend) {
    selected_set_.clear();
  }
  selected_set_.insert(id);
  primary_selected_id_ = id;

  syncing_selection_ = true;
  selection_.select_track(id);
  syncing_selection_ = false;

  return true;
}

bool TrackerList::select_row(std::size_t row, bool extend) {
  if (row >= filtered_indices_.size()) {
    return false;
  }
  return select_track(trackers_[filtered_indices_[row]].id, extend);
}

void TrackerList::set_selected_tracks(const std::vector<int>& ids) {
  selected_set_.clear();
  primary_selected_id_ = std::nullopt;

  for (const int id : ids) {
    if (id_to_index_.find(id) != id_to_index_.end()) {
      selected_set_.insert(id);
      if (!primary_selected_id_.has_value()) {
        primary_selected_id_ = id;
      }
    }
  }

  syncing_selection_ = true;
  if (primary_selected_id_.has_value()) {
    selection_.select_track(*primary_selected_id_);
  } else {
    selection_.clear();
  }
  syncing_selection_ = false;
}

void TrackerList::select_range(std::size_t start_row, std::size_t end_row) {
  if (filtered_indices_.empty()) {
    return;
  }
  if (start_row > end_row) {
    std::swap(start_row, end_row);
  }
  end_row = std::min(end_row, filtered_indices_.size() - 1);

  for (std::size_t r = start_row; r <= end_row; ++r) {
    const int tid = trackers_[filtered_indices_[r]].id;
    selected_set_.insert(tid);
  }

  primary_selected_id_ = trackers_[filtered_indices_[end_row]].id;
  syncing_selection_ = true;
  selection_.select_track(*primary_selected_id_);
  syncing_selection_ = false;
}

void TrackerList::toggle_selection(int id) {
  if (id_to_index_.find(id) == id_to_index_.end()) {
    return;
  }
  const auto it = selected_set_.find(id);
  if (it != selected_set_.end()) {
    selected_set_.erase(it);
    if (primary_selected_id_ == id) {
      primary_selected_id_ =
          selected_set_.empty() ? std::nullopt : std::optional<int>(*selected_set_.begin());
    }
  } else {
    selected_set_.insert(id);
    primary_selected_id_ = id;
  }

  syncing_selection_ = true;
  if (primary_selected_id_.has_value()) {
    selection_.select_track(*primary_selected_id_);
  } else {
    selection_.clear();
  }
  syncing_selection_ = false;
}

void TrackerList::add_to_selection(int id) {
  select_track(id, true);
}

void TrackerList::remove_from_selection(int id) {
  if (selected_set_.erase(id) > 0) {
    if (primary_selected_id_ == id) {
      primary_selected_id_ =
          selected_set_.empty() ? std::nullopt : std::optional<int>(*selected_set_.begin());
    }
    syncing_selection_ = true;
    if (primary_selected_id_.has_value()) {
      selection_.select_track(*primary_selected_id_);
    } else {
      selection_.clear();
    }
    syncing_selection_ = false;
  }
}

void TrackerList::select_all() {
  selected_set_.clear();
  for (const std::size_t idx : filtered_indices_) {
    selected_set_.insert(trackers_[idx].id);
  }
  if (!filtered_indices_.empty()) {
    primary_selected_id_ = trackers_[filtered_indices_.front()].id;
    syncing_selection_ = true;
    selection_.select_track(*primary_selected_id_);
    syncing_selection_ = false;
  }
}

void TrackerList::deselect_all() {
  clear_selection();
}

void TrackerList::clear_selection() {
  if (selected_set_.empty() && !primary_selected_id_.has_value()) {
    return;
  }
  selected_set_.clear();
  primary_selected_id_ = std::nullopt;

  syncing_selection_ = true;
  selection_.clear();
  syncing_selection_ = false;
}

std::vector<int> TrackerList::selected_tracks() const {
  std::vector<int> out(selected_set_.begin(), selected_set_.end());
  std::ranges::sort(out);
  return out;
}

std::optional<int> TrackerList::selected_track() const {
  return primary_selected_track();
}

std::optional<int> TrackerList::primary_selected_track() const {
  if (primary_selected_id_.has_value() &&
      selected_set_.find(*primary_selected_id_) != selected_set_.end()) {
    return primary_selected_id_;
  }
  if (!selected_set_.empty()) {
    return *selected_set_.begin();
  }
  const auto track = selection_.selected_track();
  if (track.has_value() && id_to_index_.find(*track) != id_to_index_.end()) {
    return track;
  }
  return std::nullopt;
}

int TrackerList::selected_row() const {
  const auto sel = primary_selected_track();
  if (!sel.has_value()) {
    return -1;
  }
  for (std::size_t r = 0; r < filtered_indices_.size(); ++r) {
    if (trackers_[filtered_indices_[r]].id == *sel) {
      return static_cast<int>(r);
    }
  }
  return -1;
}

bool TrackerList::is_selected(int tracker_id) const {
  return selected_set_.find(tracker_id) != selected_set_.end() ||
         (selected_set_.empty() && selection_.selected_track() == tracker_id);
}

bool TrackerList::is_row_selected(std::size_t row) const {
  if (row >= filtered_indices_.size()) {
    return false;
  }
  return is_selected(trackers_[filtered_indices_[row]].id);
}

bool TrackerList::rename_tracker(int tracker_id, std::string_view new_name) {
  const auto it = id_to_index_.find(tracker_id);
  if (it == id_to_index_.end()) {
    return false;
  }
  const std::size_t idx = it->second;
  const std::string before = trackers_[idx].name;
  trackers_[idx].name = std::string(new_name);
  cached_rows_[idx].name = trackers_[idx].name;

  if (project_ != nullptr) {
    for (auto& t : project_->trackers) {
      if (t.id == tracker_id) {
        t.name = std::string(new_name);
        break;
      }
    }
    if (edit_stack_ != nullptr) {
      edit_stack_->record(*project_, std::make_unique<RenameTrackerCommand>(tracker_id, before,
                                                                            std::string(new_name)));
    }
  }

  if (sort_column_ == SortColumn::kName || !filter_.name_query.empty()) {
    rebuild_filtered_indices();
  }
  return true;
}

bool TrackerList::rename_selected(std::string_view new_name) {
  const auto sel = primary_selected_track();
  if (!sel.has_value()) {
    return false;
  }
  return rename_tracker(*sel, new_name);
}

bool TrackerList::assign_group(int tracker_id, int group) {
  const auto it = id_to_index_.find(tracker_id);
  if (it == id_to_index_.end()) {
    return false;
  }
  const std::size_t idx = it->second;
  const int before = trackers_[idx].point_group;
  trackers_[idx].point_group = group;
  cached_rows_[idx].group = group;
  cached_rows_[idx].point_group = group;

  if (project_ != nullptr) {
    for (auto& t : project_->trackers) {
      if (t.id == tracker_id) {
        t.point_group = group;
        break;
      }
    }
    if (edit_stack_ != nullptr) {
      edit_stack_->record(*project_,
                          std::make_unique<AssignGroupCommand>(tracker_id, before, group));
    }
  }

  if (sort_column_ == SortColumn::kGroup || filter_.group.has_value()) {
    rebuild_filtered_indices();
  }
  return true;
}

bool TrackerList::assign_group(const std::vector<int>& tracker_ids, int group) {
  bool any_assigned = false;
  for (const int tid : tracker_ids) {
    if (assign_group(tid, group)) {
      any_assigned = true;
    }
  }
  return any_assigned;
}

bool TrackerList::assign_selected_to_group(int group) {
  const std::vector<int> sel = selected_tracks();
  return assign_group(sel, group);
}

void TrackerList::rebuild_filtered_indices() {
  filtered_indices_.clear();
  filtered_indices_.reserve(trackers_.size());

  for (std::size_t i = 0; i < trackers_.size(); ++i) {
    if (matches_filter(i)) {
      filtered_indices_.push_back(i);
    }
  }

  std::ranges::sort(filtered_indices_, [this](std::size_t a_idx, std::size_t b_idx) {
    return compare_trackers(a_idx, b_idx);
  });
}

bool TrackerList::matches_filter(std::size_t index) const {
  const TrackerRow& row = cached_rows_[index];
  if (filter_.min_length.has_value()) {
    if (row.length < *filter_.min_length) {
      return false;
    }
  }
  if (filter_.max_length.has_value()) {
    if (row.length > *filter_.max_length) {
      return false;
    }
  }
  if (filter_.min_quality.has_value()) {
    if (row.quality < *filter_.min_quality) {
      return false;
    }
  }
  if (filter_.max_quality.has_value()) {
    if (row.quality > *filter_.max_quality) {
      return false;
    }
  }
  if (filter_.state.has_value()) {
    if (row.state != *filter_.state) {
      return false;
    }
  }
  if (filter_.group.has_value()) {
    if (row.point_group != *filter_.group) {
      return false;
    }
  }
  if (!filter_.name_query.empty()) {
    const std::string id_str = std::to_string(row.id);
    if (!contains_ignore_case(row.name, filter_.name_query) &&
        !contains_ignore_case(id_str, filter_.name_query)) {
      return false;
    }
  }
  if (filter_.custom) {
    if (!filter_.custom(trackers_[index])) {
      return false;
    }
  }
  return true;
}

bool TrackerList::compare_trackers(std::size_t a_idx, std::size_t b_idx) const {
  const TrackerRow& a = cached_rows_[a_idx];
  const TrackerRow& b = cached_rows_[b_idx];
  const bool asc = (sort_order_ == SortOrder::kAscending);

  switch (sort_column_) {
    case SortColumn::kId:
      return asc ? (a.id < b.id) : (a.id > b.id);

    case SortColumn::kName: {
      if (a.name != b.name) {
        return asc ? (a.name < b.name) : (a.name > b.name);
      }
      return a.id < b.id;
    }

    case SortColumn::kLength: {
      if (a.length != b.length) {
        return asc ? (a.length < b.length) : (a.length > b.length);
      }
      return a.id < b.id;
    }

    case SortColumn::kQuality: {
      if (std::abs(a.quality - b.quality) > 1e-9) {
        return asc ? (a.quality < b.quality) : (a.quality > b.quality);
      }
      return a.id < b.id;
    }

    case SortColumn::kState: {
      if (a.state != b.state) {
        return asc ? (static_cast<int>(a.state) < static_cast<int>(b.state))
                   : (static_cast<int>(a.state) > static_cast<int>(b.state));
      }
      return a.id < b.id;
    }

    case SortColumn::kGroup: {
      if (a.point_group != b.point_group) {
        return asc ? (a.point_group < b.point_group) : (a.point_group > b.point_group);
      }
      return a.id < b.id;
    }
  }
  return a.id < b.id;
}

TrackerRow TrackerList::build_row(const Tracker& tracker) const {
  TrackerRow row;
  row.id = tracker.id;
  row.name = tracker.name;
  row.length = compute_length(tracker);
  row.quality = compute_quality(tracker, current_frame_);
  row.state = compute_state(tracker, current_frame_);
  row.group = tracker.point_group;
  row.point_group = tracker.point_group;
  row.selected = is_selected(tracker.id);
  return row;
}

void TrackerList::on_selection_model_changed() {
  if (syncing_selection_) {
    return;
  }
  const auto track = selection_.selected_track();
  if (track.has_value()) {
    selected_set_.clear();
    if (id_to_index_.find(*track) != id_to_index_.end()) {
      selected_set_.insert(*track);
      primary_selected_id_ = track;
    } else {
      primary_selected_id_ = std::nullopt;
    }
  } else if (selection_.selected_frame().has_value()) {
    const int f = *selection_.selected_frame();
    if (!current_frame_.has_value() || *current_frame_ != f) {
      set_current_frame(f);
    }
  } else {
    selected_set_.clear();
    primary_selected_id_ = std::nullopt;
  }
}

}  // namespace librecam
