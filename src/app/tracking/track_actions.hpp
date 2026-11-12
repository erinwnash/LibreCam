#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "jobs/job_system.hpp"
#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/track/driver.hpp"
#include "librecam/track/modes.hpp"
#include "librecam/track/template_update.hpp"
#include "librecam/track/zncc.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"

namespace librecam {

using track::DriverOptions;
using track::GrayImage;
using track::StopEvent;
using track::StopReason;
using track::TrackDirection;

/// Configuration options for tracking execution and error-based stopping.
struct TrackOptions {
  TrackDirection direction = TrackDirection::kForward;
  double min_correlation = 0.75;
  double max_forward_backward_px = 1.0;
  double max_residual_jump = 0.15;
  bool reacquire = false;
  int reacquire_max_gap = 40;
  double reacquire_min_correlation = 0.9;
  track::SequenceOptions sequence;
  bool update_selection_frame = true;
  std::optional<int> start_frame = std::nullopt;
  std::optional<int> stop_frame = std::nullopt;

  [[nodiscard]] DriverOptions to_driver_options() const {
    DriverOptions opts;
    opts.direction = direction;
    opts.min_correlation = min_correlation;
    opts.max_forward_backward_px = max_forward_backward_px;
    opts.max_residual_jump = max_residual_jump;
    opts.reacquire = reacquire;
    opts.reacquire_max_gap = reacquire_max_gap;
    opts.reacquire_min_correlation = reacquire_min_correlation;
    opts.sequence = sequence;
    return opts;
  }
};

/// Live feedback event emitted on every tracked frame.
struct TrackFeedback {
  int tracker_id = 0;
  int frame = 0;
  Vec2 position = Vec2::Zero();
  double score = 0.0;
  bool found = false;
  std::optional<StopReason> stop_reason = std::nullopt;
  bool cancelled = false;
  int completed_steps = 0;
  int total_steps = 0;
};

using TrackFeedbackCallback = std::function<void(const TrackFeedback&)>;

/// Outcome of a tracking pass.
struct TrackResult {
  bool ok = true;
  bool cancelled = false;
  int frames_tracked = 0;
  int first_frame = -1;
  int last_frame = -1;
  std::vector<StopEvent> stops;
  std::string message;
};

/// Controller managing forward, backward, bidirectional, and step tracking from the UI.
class TrackActions {
 public:
  explicit TrackActions(Project& project, EditStack* edit_stack = nullptr,
                        SelectionModel* selection = nullptr,
                        LibreCam::JobSystem* job_system = nullptr);
  ~TrackActions();

  TrackActions(const TrackActions&) = delete;
  TrackActions& operator=(const TrackActions&) = delete;
  TrackActions(TrackActions&&) noexcept;
  TrackActions& operator=(TrackActions&&) noexcept;

  // --- Frame Source ---
  void set_frames(std::span<const GrayImage> frames);
  [[nodiscard]] std::span<const GrayImage> frames() const noexcept {
    return frames_;
  }
  [[nodiscard]] bool has_frames() const noexcept {
    return !frames_.empty();
  }

  // --- Configuration ---
  void set_options(const TrackOptions& options);
  [[nodiscard]] const TrackOptions& options() const noexcept {
    return options_;
  }
  [[nodiscard]] TrackOptions& options() noexcept {
    return options_;
  }

  void set_direction(TrackDirection dir) noexcept {
    options_.direction = dir;
  }
  [[nodiscard]] TrackDirection direction() const noexcept {
    return options_.direction;
  }

  void set_min_correlation(double val) noexcept {
    options_.min_correlation = val;
  }
  [[nodiscard]] double min_correlation() const noexcept {
    return options_.min_correlation;
  }

  void set_max_forward_backward_px(double val) noexcept {
    options_.max_forward_backward_px = val;
  }
  [[nodiscard]] double max_forward_backward_px() const noexcept {
    return options_.max_forward_backward_px;
  }

  void set_max_residual_jump(double val) noexcept {
    options_.max_residual_jump = val;
  }
  [[nodiscard]] double max_residual_jump() const noexcept {
    return options_.max_residual_jump;
  }

  void set_reacquire(bool enable) noexcept {
    options_.reacquire = enable;
  }
  [[nodiscard]] bool reacquire() const noexcept {
    return options_.reacquire;
  }

  void set_reacquire_max_gap(int gap) noexcept {
    options_.reacquire_max_gap = gap;
  }
  [[nodiscard]] int reacquire_max_gap() const noexcept {
    return options_.reacquire_max_gap;
  }

  void set_reacquire_min_correlation(double val) noexcept {
    options_.reacquire_min_correlation = val;
  }
  [[nodiscard]] double reacquire_min_correlation() const noexcept {
    return options_.reacquire_min_correlation;
  }

  void set_feedback_callback(TrackFeedbackCallback callback) {
    feedback_callback_ = std::move(callback);
  }

  // --- Synchronous Tracking Execution ---
  [[nodiscard]] Result<TrackResult> track_sync(TrackDirection direction,
                                               std::span<const GrayImage> frames);
  [[nodiscard]] Result<TrackResult> track_sync(TrackDirection direction);

  [[nodiscard]] Result<TrackResult> track_forward_sync(std::span<const GrayImage> frames) {
    return track_sync(TrackDirection::kForward, frames);
  }
  [[nodiscard]] Result<TrackResult> track_forward_sync() {
    return track_sync(TrackDirection::kForward);
  }

  [[nodiscard]] Result<TrackResult> track_backward_sync(std::span<const GrayImage> frames) {
    return track_sync(TrackDirection::kBackward, frames);
  }
  [[nodiscard]] Result<TrackResult> track_backward_sync() {
    return track_sync(TrackDirection::kBackward);
  }

  [[nodiscard]] Result<TrackResult> track_both_sync(std::span<const GrayImage> frames) {
    return track_sync(TrackDirection::kBoth, frames);
  }
  [[nodiscard]] Result<TrackResult> track_both_sync() {
    return track_sync(TrackDirection::kBoth);
  }

  [[nodiscard]] Result<TrackResult> step_forward_sync(std::span<const GrayImage> frames);
  [[nodiscard]] Result<TrackResult> step_forward_sync() {
    return step_forward_sync(frames_);
  }

  [[nodiscard]] Result<TrackResult> step_backward_sync(std::span<const GrayImage> frames);
  [[nodiscard]] Result<TrackResult> step_backward_sync() {
    return step_backward_sync(frames_);
  }

  // --- Tracking for Specific Tracker ---
  [[nodiscard]] Result<TrackResult> track_tracker_sync(int tracker_id, TrackDirection direction,
                                                       std::span<const GrayImage> frames);
  [[nodiscard]] Result<TrackResult> track_tracker_sync(int tracker_id, TrackDirection direction) {
    return track_tracker_sync(tracker_id, direction, frames_);
  }

  // --- UI Action Handlers (dispatches async if JobSystem available, else sync) ---
  bool track_forward();
  bool track_backward();
  bool track_both();
  bool step_forward();
  bool step_backward();

  // --- Asynchronous Execution via JobSystem ---
  [[nodiscard]] std::optional<LibreCam::JobId> track_async(TrackDirection direction,
                                                           std::span<const GrayImage> frames);
  [[nodiscard]] std::optional<LibreCam::JobId> track_async(TrackDirection direction) {
    return track_async(direction, frames_);
  }

  [[nodiscard]] std::optional<LibreCam::JobId> track_forward_async() {
    return track_async(TrackDirection::kForward, frames_);
  }
  [[nodiscard]] std::optional<LibreCam::JobId> track_backward_async() {
    return track_async(TrackDirection::kBackward, frames_);
  }
  [[nodiscard]] std::optional<LibreCam::JobId> track_both_async() {
    return track_async(TrackDirection::kBoth, frames_);
  }

  // --- Control and State ---
  void stop();
  void cancel() {
    stop();
  }
  [[nodiscard]] bool is_running() const noexcept;
  [[nodiscard]] std::optional<LibreCam::JobId> active_job_id() const noexcept;
  void wait();

  // --- Accessors ---
  [[nodiscard]] const Project& project() const noexcept {
    return project_;
  }
  [[nodiscard]] Project& project() noexcept {
    return project_;
  }

 private:
  [[nodiscard]] std::vector<int> target_tracker_ids() const;
  [[nodiscard]] Tracker* find_tracker_mut(int id);
  [[nodiscard]] const Tracker* find_tracker_const(int id) const;

  [[nodiscard]] Result<TrackResult> run_tracker_impl(Tracker& tracker,
                                                     std::span<const GrayImage> frames,
                                                     const TrackOptions& options,
                                                     LibreCam::CancellationToken* token,
                                                     LibreCam::Job* job);

  Project& project_;
  EditStack* edit_stack_{nullptr};
  SelectionModel* selection_{nullptr};
  LibreCam::JobSystem* job_system_{nullptr};

  std::span<const GrayImage> frames_;
  TrackOptions options_;
  TrackFeedbackCallback feedback_callback_;

  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> is_running_{false};
  std::optional<LibreCam::JobId> active_job_id_{std::nullopt};
};

}  // namespace librecam

namespace LibreCam {  // NOLINT(readability-identifier-naming)
using librecam::TrackActions;
using librecam::TrackDirection;
using librecam::TrackFeedback;
using librecam::TrackFeedbackCallback;
using librecam::TrackOptions;
using librecam::TrackResult;
}  // namespace LibreCam
