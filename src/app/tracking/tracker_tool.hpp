#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "viewer/overlay.hpp"

namespace librecam {

/// Direction for nudging a tracker with the keyboard or directional actions.
enum class NudgeDirection : std::uint8_t {
  kLeft = 0,
  kRight = 1,
  kUp = 2,
  kDown = 3,
};

/// Step size for nudging: 1 full pixel or a fractional sub-pixel.
enum class NudgeStep : std::uint8_t {
  kPixel = 0,
  kSubPixel = 1,
};

/// Keyboard key representation for tracker navigation and nudging without Qt dependencies.
enum class Key : std::uint8_t {
  kLeft = 0,
  kRight = 1,
  kUp = 2,
  kDown = 3,
};

namespace modifier {
inline constexpr unsigned int kNone = 0;
inline constexpr unsigned int kShift = 1U << 0U;
inline constexpr unsigned int kAlt = 1U << 1U;
inline constexpr unsigned int kCtrl = 1U << 2U;
}  // namespace modifier

/// Undoable command for adding a tracker to the project.
class CreateTrackerCommand final : public Command {
 public:
  explicit CreateTrackerCommand(Tracker tracker, SelectionModel* selection = nullptr);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kTrackDrag;
  }
  [[nodiscard]] int target() const noexcept override {
    return tracker_.id;
  }

  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

  [[nodiscard]] const Tracker& tracker() const noexcept {
    return tracker_;
  }

 private:
  Tracker tracker_;
  SelectionModel* selection_{nullptr};
  std::optional<int> previous_track_id_{std::nullopt};
};

/// Undoable command for modifying tracker state (position, keyframes, pattern/search regions).
/// Consecutive edits during a drag session are absorbed and collapse into a single undo step.
class TrackerEditCommand final : public Command {
 public:
  TrackerEditCommand(int tracker_id, Tracker before, Tracker after,
                     SelectionModel* selection = nullptr);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kTrackDrag;
  }
  [[nodiscard]] int target() const noexcept override {
    return tracker_id_;
  }

  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

  [[nodiscard]] bool mergeable_with(const Command& other) const override;
  void absorb(const Command& other) override;

  [[nodiscard]] const Tracker& before_state() const noexcept {
    return before_;
  }
  [[nodiscard]] const Tracker& after_state() const noexcept {
    return after_;
  }

 private:
  int tracker_id_{-1};
  Tracker before_;
  Tracker after_;
  SelectionModel* selection_{nullptr};
};

/// Interactive tool for creating, selecting, dragging, and nudging trackers in the viewer panel
/// (chunk S09 09A).
///
/// Plain C++ with no Qt dependency so it can be tested headless.
class TrackerTool {
 public:
  TrackerTool(Project& project, EditStack& edit_stack, SelectionModel& selection);

  // --- Frame and Zoom ---
  [[nodiscard]] int current_frame() const noexcept {
    return current_frame_;
  }
  void set_current_frame(int frame) noexcept {
    current_frame_ = frame;
  }

  [[nodiscard]] double zoom() const noexcept {
    return zoom_;
  }
  void set_zoom(double zoom) noexcept {
    zoom_ = zoom > 0.0 ? zoom : 1.0;
  }

  // --- Nudge Step Configuration ---
  [[nodiscard]] double pixel_step() const noexcept {
    return pixel_step_;
  }
  void set_pixel_step(double step) noexcept {
    pixel_step_ = step > 0.0 ? step : 1.0;
  }

  [[nodiscard]] double subpixel_step() const noexcept {
    return subpixel_step_;
  }
  void set_subpixel_step(double step) noexcept {
    subpixel_step_ = step > 0.0 ? step : 0.1;
  }

  // --- Default Region Configuration ---
  [[nodiscard]] TrackerRegion default_pattern() const noexcept {
    return default_pattern_;
  }
  void set_default_pattern(TrackerRegion region) noexcept {
    default_pattern_ = region;
  }

  [[nodiscard]] TrackerRegion default_search() const noexcept {
    return default_search_;
  }
  void set_default_search(TrackerRegion region) noexcept {
    default_search_ = region;
  }

  // --- Creation ---
  /// Creates a tracker at the given image position at current_frame, records an undoable command,
  /// and selects the newly created tracker. Returns the new tracker ID.
  int create_tracker(const LibreCam::Point2& pos);
  int create_tracker(const Vec2& pos);
  int create_tracker(double x, double y);

  // --- Hit Testing & Selection ---
  [[nodiscard]] std::optional<LibreCam::Hit> hit_test(const LibreCam::Point2& pos,
                                                      double tolerance_px = 6.0) const;

  // --- Mouse / Pointer Interactions ---
  /// Handles a pointer press: hits handles/trackers or creates a new tracker if clicking empty
  /// space. If clicking a handle or body, begins drag.
  bool pointer_press(const LibreCam::Point2& pos, double tolerance_px = 6.0);
  bool pointer_move(const LibreCam::Point2& pos);
  bool pointer_release(const LibreCam::Point2& pos);

  /// Direct click: if empty space, creates a tracker. If hit on tracker, selects it.
  bool click(const LibreCam::Point2& pos, double tolerance_px = 6.0);

  // --- Dragging Handles ---
  void start_drag(int tracker_id, std::string_view handle_id);
  bool drag_to(const LibreCam::Point2& to);
  void end_drag();
  [[nodiscard]] bool is_dragging() const noexcept {
    return dragging_;
  }
  [[nodiscard]] int active_drag_tracker_id() const noexcept {
    return active_drag_tracker_;
  }
  [[nodiscard]] std::string_view active_drag_handle() const noexcept {
    return active_drag_handle_;
  }

  /// Drags a handle directly (undoable).
  bool drag_handle(int tracker_id, std::string_view handle_id, const LibreCam::Point2& to);
  bool drag_handle(std::string_view tracker_id_str, std::string_view handle_id,
                   const LibreCam::Point2& to);

  // --- Nudging ---
  /// Nudges the currently selected tracker by (dx, dy) image pixels (undoable).
  bool nudge(double dx, double dy);

  /// Nudges the currently selected tracker in direction by pixel or subpixel step (undoable).
  bool nudge(NudgeDirection dir, NudgeStep step = NudgeStep::kPixel);
  bool nudge_pixel(NudgeDirection dir) {
    return nudge(dir, NudgeStep::kPixel);
  }
  bool nudge_subpixel(NudgeDirection dir) {
    return nudge(dir, NudgeStep::kSubPixel);
  }

  /// Handles a key press: Arrow keys nudge. Shift or Alt modifier triggers sub-pixel nudge.
  bool key_press(Key key, unsigned int modifiers = modifier::kNone);

  // --- Overlay Integration ---
  [[nodiscard]] std::vector<LibreCam::TrackerMark> marks() const;
  [[nodiscard]] std::unique_ptr<LibreCam::Overlay> create_overlay() const;

  // --- Accessors ---
  [[nodiscard]] const Tracker* find_tracker(int id) const;
  [[nodiscard]] Tracker* find_tracker(int id);
  [[nodiscard]] const Tracker* selected_tracker() const;
  [[nodiscard]] Tracker* selected_tracker();
  [[nodiscard]] int next_tracker_id() const;

 private:
  Project& project_;
  EditStack& edit_stack_;
  SelectionModel& selection_;

  int current_frame_{0};
  double zoom_{1.0};
  double pixel_step_{1.0};
  double subpixel_step_{0.1};

  TrackerRegion default_pattern_{.half_width = 8.0, .half_height = 8.0};
  TrackerRegion default_search_{.half_width = 16.0, .half_height = 16.0};

  bool dragging_{false};
  int active_drag_tracker_{-1};
  std::string active_drag_handle_;
};

}  // namespace librecam

namespace LibreCam {
using librecam::CreateTrackerCommand;
using librecam::Key;
using librecam::NudgeDirection;
using librecam::NudgeStep;
using librecam::TrackerEditCommand;
using librecam::TrackerTool;
namespace modifier = librecam::modifier;
}  // namespace LibreCam
