#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/track/driver.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"

namespace librecam {

class TrackActions;

/// Command representing a timeline edit on one or more trackers (undoable).
class TimelineEditCommand final : public Command {
 public:
  struct TrackerDiff {
    int id{0};
    Tracker before;
    Tracker after;
  };

  explicit TimelineEditCommand(std::vector<TrackerDiff> diffs, SelectionModel* selection = nullptr,
                               std::string description = "Timeline Edit");

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kTrackDrag;
  }
  [[nodiscard]] int target() const noexcept override {
    return diffs_.empty() ? -1 : diffs_.front().id;
  }

  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

  [[nodiscard]] bool mergeable_with(const Command& other) const override;
  void absorb(const Command& other) override;

  [[nodiscard]] const std::vector<TrackerDiff>& diffs() const noexcept {
    return diffs_;
  }

  [[nodiscard]] const std::string& description() const noexcept {
    return description_;
  }

 private:
  std::vector<TrackerDiff> diffs_;
  SelectionModel* selection_{nullptr};
  std::string description_;
};

/// Summary of a keyframe or range editing operation.
struct KeyEditResult {
  bool ok{true};
  std::string message;
  int keys_affected{0};
  int trackers_affected{0};
  int frames_retracked{0};
};

/// Controls keyframe manipulation, invalid range marking, and enable/disable ranges
/// from the timeline, with undo/redo and optional neighbouring retracking.
class KeyEdit {
 public:
  explicit KeyEdit(Project& project, EditStack* edit_stack = nullptr,
                   SelectionModel* selection = nullptr, TrackActions* track_actions = nullptr);

  KeyEdit(Project& project, EditStack& edit_stack, SelectionModel& selection);

  // --- Frame Source & Tracking Options ---
  void set_frames(std::span<const track::GrayImage> frames) noexcept {
    frames_ = frames;
  }
  [[nodiscard]] std::span<const track::GrayImage> frames() const noexcept {
    return frames_;
  }

  void set_track_actions(TrackActions* actions) noexcept {
    track_actions_ = actions;
  }
  [[nodiscard]] TrackActions* track_actions() const noexcept {
    return track_actions_;
  }

  void set_driver_options(const track::DriverOptions& options) noexcept {
    driver_options_ = options;
  }
  [[nodiscard]] const track::DriverOptions& driver_options() const noexcept {
    return driver_options_;
  }
  [[nodiscard]] track::DriverOptions& driver_options() noexcept {
    return driver_options_;
  }

  // --- Single Tracker Key Operations ---

  /// Insert or update a key at `frame`. If position is omitted, uses existing sample or
  /// interpolates. When `retrack` is true, retracks only neighbouring frames between adjacent
  /// anchors.
  Result<KeyEditResult> insert_key(int tracker_id, int frame,
                                   std::optional<Vec2> position = std::nullopt,
                                   bool retrack = false);

  /// Move an existing key from `from_frame` to `to_frame`.
  /// When `retrack` is true, retracks neighbouring frames.
  Result<KeyEditResult> move_key(int tracker_id, int from_frame, int to_frame,
                                 std::optional<Vec2> new_position = std::nullopt,
                                 bool retrack = false);

  /// Delete a key at `frame`.
  /// When `retrack` is true, retracks neighbouring frames between remaining adjacent anchors.
  Result<KeyEditResult> delete_key(int tracker_id, int frame, bool retrack = false);

  // --- Multi-Tracker Key Operations ---

  /// Insert a key at `frame` across multiple trackers.
  Result<KeyEditResult> insert_key(std::span<const int> tracker_ids, int frame,
                                   bool retrack = false);
  Result<KeyEditResult> insert_key(const std::vector<int>& tracker_ids, int frame,
                                   bool retrack = false) {
    return insert_key(std::span<const int>(tracker_ids), frame, retrack);
  }

  /// Delete a key at `frame` across multiple trackers.
  Result<KeyEditResult> delete_key(std::span<const int> tracker_ids, int frame,
                                   bool retrack = false);
  Result<KeyEditResult> delete_key(const std::vector<int>& tracker_ids, int frame,
                                   bool retrack = false) {
    return delete_key(std::span<const int>(tracker_ids), frame, retrack);
  }

  // --- Multi-Tracker Range Operations ---

  /// Mark frames in `range` as invalid across `tracker_ids`.
  Result<KeyEditResult> mark_invalid_range(std::span<const int> tracker_ids, FrameRange range);
  Result<KeyEditResult> mark_invalid_range(const std::vector<int>& tracker_ids, FrameRange range) {
    return mark_invalid_range(std::span<const int>(tracker_ids), range);
  }
  Result<KeyEditResult> mark_invalid_range(int tracker_id, FrameRange range);

  /// Disable frames in `range` across `tracker_ids`.
  Result<KeyEditResult> disable_range(std::span<const int> tracker_ids, FrameRange range);
  Result<KeyEditResult> disable_range(const std::vector<int>& tracker_ids, FrameRange range) {
    return disable_range(std::span<const int>(tracker_ids), range);
  }
  Result<KeyEditResult> disable_range(int tracker_id, FrameRange range);

  /// Enable frames in `range` across `tracker_ids`.
  Result<KeyEditResult> enable_range(std::span<const int> tracker_ids, FrameRange range);
  Result<KeyEditResult> enable_range(const std::vector<int>& tracker_ids, FrameRange range) {
    return enable_range(std::span<const int>(tracker_ids), range);
  }
  Result<KeyEditResult> enable_range(int tracker_id, FrameRange range);

  /// Force disable frames in `range` across `tracker_ids` (human decision override).
  Result<KeyEditResult> force_disable_range(std::span<const int> tracker_ids, FrameRange range);
  Result<KeyEditResult> force_disable_range(const std::vector<int>& tracker_ids, FrameRange range) {
    return force_disable_range(std::span<const int>(tracker_ids), range);
  }
  Result<KeyEditResult> force_disable_range(int tracker_id, FrameRange range);

  /// Force enable frames in `range` across `tracker_ids` (human decision override).
  Result<KeyEditResult> force_enable_range(std::span<const int> tracker_ids, FrameRange range);
  Result<KeyEditResult> force_enable_range(const std::vector<int>& tracker_ids, FrameRange range) {
    return force_enable_range(std::span<const int>(tracker_ids), range);
  }
  Result<KeyEditResult> force_enable_range(int tracker_id, FrameRange range);

  /// Clear forced overrides across `tracker_ids`.
  Result<KeyEditResult> clear_overrides(std::span<const int> tracker_ids);
  Result<KeyEditResult> clear_overrides(const std::vector<int>& tracker_ids) {
    return clear_overrides(std::span<const int>(tracker_ids));
  }
  Result<KeyEditResult> clear_overrides(int tracker_id);

  /// Delete all keys in `range` across `tracker_ids`.
  Result<KeyEditResult> delete_keys_in_range(std::span<const int> tracker_ids, FrameRange range,
                                             bool retrack = false);
  Result<KeyEditResult> delete_keys_in_range(const std::vector<int>& tracker_ids, FrameRange range,
                                             bool retrack = false) {
    return delete_keys_in_range(std::span<const int>(tracker_ids), range, retrack);
  }
  Result<KeyEditResult> delete_keys_in_range(int tracker_id, FrameRange range,
                                             bool retrack = false);

  // --- Retracking Neighbouring Frames ---

  /// Retrack ONLY neighbouring frames between the closest anchors adjacent to `frame`.
  Result<int> retrack_neighbours(int tracker_id, int frame,
                                 const track::DriverOptions* options = nullptr);
  Result<int> retrack_neighbours(std::span<const int> tracker_ids, int frame,
                                 const track::DriverOptions* options = nullptr);

  // --- Accessors ---
  [[nodiscard]] const Project& project() const noexcept {
    return project_;
  }
  [[nodiscard]] Project& project() noexcept {
    return project_;
  }
  [[nodiscard]] EditStack* edit_stack() const noexcept {
    return edit_stack_;
  }
  [[nodiscard]] SelectionModel* selection() const noexcept {
    return selection_;
  }

 private:
  [[nodiscard]] Tracker* find_tracker_mut(int id);
  [[nodiscard]] const Tracker* find_tracker_const(int id) const;
  [[nodiscard]] std::span<const track::GrayImage> active_frames() const;
  [[nodiscard]] std::vector<int> resolve_tracker_ids(std::span<const int> tracker_ids) const;

  void apply_diffs(std::vector<TimelineEditCommand::TrackerDiff> diffs,
                   const std::string& description);

  int retrack_neighbours_impl(Tracker& tracker, int frame, const track::DriverOptions& options);

  Project& project_;
  EditStack* edit_stack_{nullptr};
  SelectionModel* selection_{nullptr};
  TrackActions* track_actions_{nullptr};
  std::span<const track::GrayImage> frames_;
  track::DriverOptions driver_options_;
};

using KeyEditor = KeyEdit;

}  // namespace librecam

namespace LibreCam {  // NOLINT(readability-identifier-naming)
using librecam::KeyEdit;
using librecam::KeyEditor;
using librecam::KeyEditResult;
using librecam::TimelineEditCommand;
}  // namespace LibreCam
