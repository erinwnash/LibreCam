#include "tracking/tracker_tool.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <ranges>
#include <utility>

namespace librecam {

namespace {

std::optional<int> parse_int(std::string_view s) {
  int val = 0;
  const char* begin = s.data();
  const char* end = s.data() + s.size();
  auto [ptr, ec] = std::from_chars(begin, end, val);
  if (ec == std::errc() && ptr == end) {
    return val;
  }
  return std::nullopt;
}

double distance_pt(const LibreCam::Point2& a, const LibreCam::Point2& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

}  // namespace

// ---- CreateTrackerCommand ----------------------------------------------------

CreateTrackerCommand::CreateTrackerCommand(Tracker tracker, SelectionModel* selection)
    : Command(Kind::kTrackDrag),
      tracker_(std::move(tracker)),
      selection_(selection),
      previous_track_id_(selection != nullptr ? selection->selected_track() : std::nullopt) {}

void CreateTrackerCommand::do_edit(Project& project) const {
  auto it = std::ranges::find_if(project.trackers,
                                 [this](const Tracker& t) { return t.id == tracker_.id; });
  if (it != project.trackers.end()) {
    *it = tracker_;
  } else {
    project.trackers.push_back(tracker_);
  }
  if (selection_ != nullptr) {
    selection_->select_track(tracker_.id);
  }
}

void CreateTrackerCommand::undid_on(Project& project) const {
  std::erase_if(project.trackers, [this](const Tracker& t) { return t.id == tracker_.id; });
  if (selection_ != nullptr) {
    if (previous_track_id_.has_value()) {
      selection_->select_track(*previous_track_id_);
    } else {
      selection_->clear();
    }
  }
}

// ---- TrackerEditCommand ------------------------------------------------------

TrackerEditCommand::TrackerEditCommand(int tracker_id, Tracker before, Tracker after,
                                       SelectionModel* selection)
    : Command(Kind::kTrackDrag),
      tracker_id_(tracker_id),
      before_(std::move(before)),
      after_(std::move(after)),
      selection_(selection) {}

void TrackerEditCommand::do_edit(Project& project) const {
  for (Tracker& t : project.trackers) {
    if (t.id == tracker_id_) {
      t = after_;
      break;
    }
  }
  if (selection_ != nullptr) {
    selection_->select_track(tracker_id_);
  }
}

void TrackerEditCommand::undid_on(Project& project) const {
  for (Tracker& t : project.trackers) {
    if (t.id == tracker_id_) {
      t = before_;
      break;
    }
  }
  if (selection_ != nullptr) {
    selection_->select_track(tracker_id_);
  }
}

bool TrackerEditCommand::mergeable_with(const Command& other) const {
  if (other.kind() != kind()) {
    return false;
  }
  return other.target() == tracker_id_ && tracker_id_ >= 0;
}

void TrackerEditCommand::absorb(const Command& other) {
  if (other.kind() == kind() && other.target() == tracker_id_) {
    const auto& typed = static_cast<const TrackerEditCommand&>(other);
    after_ = typed.after_;
  }
}

// ---- TrackerTool -------------------------------------------------------------

TrackerTool::TrackerTool(Project& project, EditStack& edit_stack, SelectionModel& selection)
    : project_(project), edit_stack_(edit_stack), selection_(selection) {}

int TrackerTool::next_tracker_id() const {
  int max_id = 0;
  for (const auto& t : project_.trackers) {
    if (t.id > max_id) {
      max_id = t.id;
    }
  }
  return max_id + 1;
}

const Tracker* TrackerTool::find_tracker(int id) const {
  for (const auto& t : project_.trackers) {
    if (t.id == id) {
      return &t;
    }
  }
  return nullptr;
}

Tracker* TrackerTool::find_tracker(int id) {
  for (auto& t : project_.trackers) {
    if (t.id == id) {
      return &t;
    }
  }
  return nullptr;
}

const Tracker* TrackerTool::selected_tracker() const {
  const auto id = selection_.selected_track();
  if (!id) {
    return nullptr;
  }
  return find_tracker(*id);
}

Tracker* TrackerTool::selected_tracker() {
  const auto id = selection_.selected_track();
  if (!id) {
    return nullptr;
  }
  return find_tracker(*id);
}

int TrackerTool::create_tracker(const LibreCam::Point2& pos) {
  const int id = next_tracker_id();
  Tracker t;
  t.id = id;
  t.name = "tracker_" + std::to_string(id);
  t.pattern = default_pattern_;
  t.search = default_search_;
  t.set_start(current_frame_, Vec2(pos.x, pos.y));
  edit_stack_.record(project_, std::make_unique<CreateTrackerCommand>(t, &selection_));
  return id;
}

int TrackerTool::create_tracker(const Vec2& pos) {
  return create_tracker(LibreCam::Point2{.x = pos.x(), .y = pos.y()});
}

int TrackerTool::create_tracker(double x, double y) {
  return create_tracker(LibreCam::Point2{.x = x, .y = y});
}

std::optional<LibreCam::Hit> TrackerTool::hit_test(const LibreCam::Point2& pos,
                                                   double tolerance_px) const {
  const double tolerance = tolerance_px / std::max(zoom_, 1e-9);
  std::optional<LibreCam::Hit> best_handle;
  std::optional<LibreCam::Hit> best_body;

  for (const Tracker& t : std::views::reverse(project_.trackers)) {
    const auto sample = t.sample(current_frame_);
    if (!sample.has_value()) {
      continue;
    }
    const Vec2 at = t.shown_position(current_frame_).value_or(sample->position);
    const LibreCam::Point2 centre{.x = at.x(), .y = at.y()};
    const std::string id_str = std::to_string(t.id);

    // 1. Check handles
    const double d_centre = distance_pt(pos, centre);
    if (d_centre <= tolerance && (!best_handle || d_centre < best_handle->distancePx)) {
      best_handle = LibreCam::Hit{
          .overlayId = "trackers", .itemId = id_str, .handleId = "centre", .distancePx = d_centre};
    }

    const LibreCam::Point2 pattern_h{.x = centre.x + t.pattern.half_width,
                                     .y = centre.y + t.pattern.half_height};
    const double d_pattern = distance_pt(pos, pattern_h);
    if (d_pattern <= tolerance && (!best_handle || d_pattern < best_handle->distancePx)) {
      best_handle = LibreCam::Hit{.overlayId = "trackers",
                                  .itemId = id_str,
                                  .handleId = "pattern",
                                  .distancePx = d_pattern};
    }

    const LibreCam::Point2 search_h{.x = centre.x + t.search.half_width,
                                    .y = centre.y + t.search.half_height};
    const double d_search = distance_pt(pos, search_h);
    if (d_search <= tolerance && (!best_handle || d_search < best_handle->distancePx)) {
      best_handle = LibreCam::Hit{
          .overlayId = "trackers", .itemId = id_str, .handleId = "search", .distancePx = d_search};
    }

    // 2. Check body (inside search box)
    if (std::abs(pos.x - centre.x) <= t.search.half_width + tolerance &&
        std::abs(pos.y - centre.y) <= t.search.half_height + tolerance) {
      if (!best_body || d_centre < best_body->distancePx) {
        best_body = LibreCam::Hit{
            .overlayId = "trackers", .itemId = id_str, .handleId = "", .distancePx = d_centre};
      }
    }
  }

  if (best_handle.has_value()) {
    return best_handle;
  }
  return best_body;
}

bool TrackerTool::pointer_press(const LibreCam::Point2& pos, double tolerance_px) {
  const auto hit = hit_test(pos, tolerance_px);
  if (hit.has_value() && !hit->itemId.empty()) {
    const auto id = parse_int(hit->itemId);
    if (id.has_value()) {
      selection_.select_track(*id);
      if (!hit->handleId.empty()) {
        start_drag(*id, hit->handleId);
      } else {
        start_drag(*id, "centre");
      }
      return true;
    }
  }

  // Click on empty space: create tracker
  create_tracker(pos);
  return true;
}

bool TrackerTool::pointer_move(const LibreCam::Point2& pos) {
  if (dragging_) {
    return drag_to(pos);
  }
  return false;
}

bool TrackerTool::pointer_release(const LibreCam::Point2& pos) {
  if (dragging_) {
    drag_to(pos);
    end_drag();
    return true;
  }
  return false;
}

bool TrackerTool::click(const LibreCam::Point2& pos, double tolerance_px) {
  const auto hit = hit_test(pos, tolerance_px);
  if (hit.has_value() && !hit->itemId.empty()) {
    const auto id = parse_int(hit->itemId);
    if (id.has_value()) {
      selection_.select_track(*id);
      return true;
    }
  }
  create_tracker(pos);
  return true;
}

void TrackerTool::start_drag(int tracker_id, std::string_view handle_id) {
  active_drag_tracker_ = tracker_id;
  active_drag_handle_ = std::string(handle_id);
  dragging_ = true;
  edit_stack_.begin_drag();
}

bool TrackerTool::drag_to(const LibreCam::Point2& to) {
  if (!dragging_ || active_drag_tracker_ < 0) {
    return false;
  }
  return drag_handle(active_drag_tracker_, active_drag_handle_, to);
}

void TrackerTool::end_drag() {
  if (dragging_) {
    edit_stack_.end_drag();
    dragging_ = false;
    active_drag_tracker_ = -1;
    active_drag_handle_.clear();
  }
}

bool TrackerTool::drag_handle(int tracker_id, std::string_view handle_id,
                              const LibreCam::Point2& to) {
  Tracker* t = find_tracker(tracker_id);
  if (t == nullptr) {
    return false;
  }
  const Tracker before = *t;

  if (handle_id == "centre") {
    t->set_key(current_frame_, Vec2(to.x, to.y));
  } else if (handle_id == "pattern") {
    const auto sample = t->sample(current_frame_);
    const Vec2 pos = sample.has_value() ? t->shown_position(current_frame_).value_or(sample->position) : Vec2::Zero();
    const double half =
        std::clamp(std::max(to.x - pos.x(), to.y - pos.y()), 2.0, t->search.half_width);
    t->pattern.half_width = half;
    t->pattern.half_height = half;
  } else if (handle_id == "search") {
    const auto sample = t->sample(current_frame_);
    const Vec2 pos = sample.has_value() ? t->shown_position(current_frame_).value_or(sample->position) : Vec2::Zero();
    const double half = std::max({to.x - pos.x(), to.y - pos.y(), t->pattern.half_width});
    t->search.half_width = half;
    t->search.half_height = half;
  } else {
    return false;
  }

  edit_stack_.record(project_,
                     std::make_unique<TrackerEditCommand>(tracker_id, before, *t, &selection_));
  return true;
}

bool TrackerTool::drag_handle(std::string_view tracker_id_str, std::string_view handle_id,
                              const LibreCam::Point2& to) {
  const auto id = parse_int(tracker_id_str);
  if (!id.has_value()) {
    return false;
  }
  return drag_handle(*id, handle_id, to);
}

bool TrackerTool::nudge(double dx, double dy) {
  const auto track_id = selection_.selected_track();
  if (!track_id.has_value()) {
    return false;
  }
  Tracker* t = find_tracker(*track_id);
  if (t == nullptr) {
    return false;
  }
  const auto sample = t->sample(current_frame_);
  if (!sample.has_value()) {
    return false;
  }

  const Tracker before = *t;
  const Vec2 new_pos = sample->position + Vec2(dx, dy);
  t->set_key(current_frame_, new_pos);

  edit_stack_.record(project_,
                     std::make_unique<TrackerEditCommand>(*track_id, before, *t, &selection_));
  return true;
}

bool TrackerTool::nudge(NudgeDirection dir, NudgeStep step) {
  const double step_size = (step == NudgeStep::kSubPixel) ? subpixel_step_ : pixel_step_;
  double dx = 0.0;
  double dy = 0.0;
  switch (dir) {
    case NudgeDirection::kLeft:
      dx = -step_size;
      break;
    case NudgeDirection::kRight:
      dx = step_size;
      break;
    case NudgeDirection::kUp:
      dy = -step_size;
      break;
    case NudgeDirection::kDown:
      dy = step_size;
      break;
  }
  return nudge(dx, dy);
}

bool TrackerTool::key_press(Key key, unsigned int modifiers) {
  const bool subpixel = (modifiers & modifier::kShift) != 0U || (modifiers & modifier::kAlt) != 0U;
  const NudgeStep step = subpixel ? NudgeStep::kSubPixel : NudgeStep::kPixel;

  switch (key) {
    case Key::kLeft:
      return nudge(NudgeDirection::kLeft, step);
    case Key::kRight:
      return nudge(NudgeDirection::kRight, step);
    case Key::kUp:
      return nudge(NudgeDirection::kUp, step);
    case Key::kDown:
      return nudge(NudgeDirection::kDown, step);
  }
  return false;
}

std::vector<LibreCam::TrackerMark> TrackerTool::marks() const {
  std::vector<LibreCam::TrackerMark> out;
  for (const auto& t : project_.trackers) {
    const auto sample = t.sample(current_frame_);
    if (sample.has_value()) {
      const Vec2 at = t.shown_position(current_frame_).value_or(sample->position);
      LibreCam::TrackerMark m{
          .id = std::to_string(t.id),
          .position = LibreCam::Point2{.x = at.x(), .y = at.y()},
          .patternHalf = t.pattern.half_width,
          .searchHalf = t.search.half_width,
          .state = to_string(sample->state)};
      out.push_back(m);
    }
  }
  return out;
}

std::unique_ptr<LibreCam::Overlay> TrackerTool::create_overlay() const {
  return LibreCam::makeTrackerOverlay(marks(), [this](const LibreCam::TrackerMark& m) {
    const auto id = parse_int(m.id);
    if (!id.has_value()) {
      return;
    }
    Tracker* t = const_cast<TrackerTool*>(this)->find_tracker(*id);
    if (t == nullptr) {
      return;
    }
    const Tracker before = *t;
    t->set_key(current_frame_, Vec2(m.position.x, m.position.y));
    t->pattern.half_width = m.patternHalf;
    t->pattern.half_height = m.patternHalf;
    t->search.half_width = m.searchHalf;
    t->search.half_height = m.searchHalf;
    edit_stack_.record(project_,
                       std::make_unique<TrackerEditCommand>(*id, before, *t, &selection_));
  });
}

}  // namespace librecam
