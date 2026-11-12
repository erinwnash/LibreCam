#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "jobs/job_system.hpp"
#include "librecam/geometry.hpp"
#include "librecam/loss.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/solver.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"

namespace librecam {

/// Stages of the staged solve workflow.
/// Requirement 2: Progress shows stage names (init, calibrate, refine).
enum class SolveStageKind : std::uint8_t {
  kInit = 0,
  kCalibrate = 1,
  kRefine = 2,
};

[[nodiscard]] constexpr const char* to_string(SolveStageKind stage) noexcept {
  switch (stage) {
    case SolveStageKind::kInit:
      return "init";
    case SolveStageKind::kCalibrate:
      return "calibrate";
    case SolveStageKind::kRefine:
      return "refine";
  }
  return "unknown";
}

/// Precision control limiting how many frames participate in camera adjustment.
enum class SolvePrecision : std::uint8_t {
  kFast = 0,    ///< Fast rough pass with frame stride on a subset of frames.
  kMedium = 1,  ///< Balanced pass with moderate frame stride.
  kFull = 2,    ///< Full pass with every frame participating.
};

[[nodiscard]] constexpr const char* to_string(SolvePrecision precision) noexcept {
  switch (precision) {
    case SolvePrecision::kFast:
      return "fast";
    case SolvePrecision::kMedium:
      return "medium";
    case SolvePrecision::kFull:
      return "full";
  }
  return "full";
}

/// Overall outcome status of a solve execution.
enum class SolveResultStatus : std::uint8_t {
  kConverged = 0,
  kStopped = 1,
  kFailed = 2,
};

[[nodiscard]] constexpr const char* to_string(SolveResultStatus status) noexcept {
  switch (status) {
    case SolveResultStatus::kConverged:
      return "converged";
    case SolveResultStatus::kStopped:
      return "stopped";
    case SolveResultStatus::kFailed:
      return "failed";
  }
  return "failed";
}

/// A single observation point on the live cost curve.
struct CostCurvePoint {
  int iteration = 0;
  std::string stage_name;  ///< Stage name: "init", "calibrate", "refine".
  SolveStageKind stage = SolveStageKind::kInit;
  double cost = 0.0;     ///< Current objective cost value.
  double rms_px = 0.0;   ///< Current reprojection RMS in pixels.
  bool is_best = false;  ///< Whether this point achieved the best RMS so far.
  double elapsed_seconds = 0.0;
};

/// Live cost curve tracking solver cost and RMS over iterations and stages.
class CostCurve {
 public:
  void add_point(CostCurvePoint point);
  void clear() noexcept;

  [[nodiscard]] const std::vector<CostCurvePoint>& points() const noexcept {
    return points_;
  }
  [[nodiscard]] bool empty() const noexcept {
    return points_.empty();
  }
  [[nodiscard]] std::size_t size() const noexcept {
    return points_.size();
  }
  [[nodiscard]] std::optional<CostCurvePoint> best_point() const noexcept;
  [[nodiscard]] std::optional<CostCurvePoint> latest_point() const noexcept;
  [[nodiscard]] double min_cost() const noexcept;
  [[nodiscard]] double min_rms() const noexcept;
  [[nodiscard]] double max_cost() const noexcept;
  [[nodiscard]] double max_rms() const noexcept;
  [[nodiscard]] std::vector<CostCurvePoint> sample(std::size_t max_points) const;

 private:
  std::vector<CostCurvePoint> points_;
  double min_cost_{std::numeric_limits<double>::infinity()};
  double min_rms_{std::numeric_limits<double>::infinity()};
  double max_cost_{-std::numeric_limits<double>::infinity()};
  double max_rms_{-std::numeric_limits<double>::infinity()};
};

/// Solved project state snapshot.
/// Requirement 1: Stop returns the best state so far.
struct SolvedState {
  std::vector<FramePose> poses;
  std::vector<PointEntry> points;
  CameraDef camera;
  double rms_px = std::numeric_limits<double>::infinity();
  double cost = std::numeric_limits<double>::infinity();
  int iteration = 0;
  std::string stage_name;
  bool is_valid = false;
};

/// Live staged progress report.
/// Requirement 2: Progress shows stage names (init, calibrate, refine) and current RMS.
struct SolveProgress {
  std::string stage_name = "init";  ///< Stage name: "init", "calibrate", "refine".
  SolveStageKind stage_kind = SolveStageKind::kInit;
  int stage_index = 0;  ///< 0 for init, 1 for calibrate, 2 for refine.
  int total_stages = 3;
  double current_rms = 0.0;  ///< Current RMS reprojection error in pixels.
  double best_rms = 0.0;     ///< Best RMS reprojection error achieved so far.
  double current_cost = 0.0;
  double best_cost = 0.0;
  int iteration = 0;
  int total_iterations = 0;
  double progress_fraction = 0.0;  ///< Normalised progress [0.0, 1.0].
  std::string message;
  bool is_running = false;
  bool is_finished = false;
  bool stopped_early = false;
};

using SolveProgressCallback = std::function<void(const SolveProgress&)>;

/// Solve configuration options.
struct SolveOptions {
  SolvePrecision precision = SolvePrecision::kFull;
  int precision_frame_step = 1;
  int fine_tuning_cycles = 2;  ///< Fine-tuning cycles in refine stage.
  int max_iterations_per_stage = 60;
  bool self_calibrate = true;
  double min_relative_improvement = 1e-4;
  LossConfig loss{LossKind::kCauchy, 2.0};
};

/// Result returned from solve execution.
struct SolveResult {
  SolveResultStatus status = SolveResultStatus::kFailed;
  bool was_stopped = false;
  double rms_px = 0.0;
  double cost = 0.0;
  SolvedState best_state;
  std::string message;
  int total_iterations = 0;
  std::vector<CostCurvePoint> cost_curve;
};

/// Undo command for recording solve application.
class SolveCommand final : public Command {
 public:
  SolveCommand(Project before, Project after);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kNone;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;
  [[nodiscard]] std::size_t byte_cost() const noexcept override;

 private:
  Project before_;
  Project after_;
};

/// Controller managing one-key solve, live cost curve, staged progress, stop-and-keep-best,
/// precision control, and fine-tuning cycles.
class SolveActions {
 public:
  explicit SolveActions(Project& project, EditStack* edit_stack = nullptr,
                        LibreCam::JobSystem* job_system = nullptr,
                        SelectionModel* selection = nullptr);
  ~SolveActions();

  SolveActions(const SolveActions&) = delete;
  SolveActions& operator=(const SolveActions&) = delete;
  SolveActions(SolveActions&&) noexcept;
  SolveActions& operator=(SolveActions&&) noexcept;

  /// Executes synchronous one-key solve with given options.
  SolveResult solve_sync(const SolveOptions& options);
  SolveResult solve_sync();

  /// Submits an asynchronous background solve through JobSystem.
  std::optional<LibreCam::JobId> solve_async(const SolveOptions& options);
  std::optional<LibreCam::JobId> solve_async();

  /// One-key solve entry point: runs async if JobSystem is attached, else sync.
  bool solve();

  /// Stops an in-progress solve immediately; returns best state so far.
  /// Requirement 1: Stop returns the best state so far.
  void stop();

  [[nodiscard]] bool is_running() const noexcept;
  void wait();

  [[nodiscard]] SolveProgress current_progress() const;
  [[nodiscard]] const CostCurve& cost_curve() const;
  [[nodiscard]] const SolvedState& best_state() const;
  [[nodiscard]] double best_rms() const;
  [[nodiscard]] std::optional<LibreCam::JobId> active_job_id() const noexcept;

  void set_options(const SolveOptions& options);
  [[nodiscard]] const SolveOptions& options() const noexcept;
  [[nodiscard]] SolveOptions& options() noexcept;

  void set_precision(SolvePrecision precision);
  [[nodiscard]] SolvePrecision precision() const noexcept;

  void set_fine_tuning_cycles(int cycles);
  [[nodiscard]] int fine_tuning_cycles() const noexcept;

  void set_progress_callback(SolveProgressCallback callback);

 private:
  SolveResult solve_internal(const SolveOptions& options,
                             LibreCam::CancellationToken* token = nullptr);

  Project& project_;
  EditStack* edit_stack_{nullptr};
  LibreCam::JobSystem* job_system_{nullptr};
  SelectionModel* selection_{nullptr};

  SolveOptions options_;
  SolveProgressCallback progress_callback_;

  mutable std::mutex mutex_;
  SolveProgress current_progress_;
  CostCurve cost_curve_;
  SolvedState best_state_;

  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> is_running_{false};
  std::optional<LibreCam::JobId> active_job_id_;
};

/// Panel presenter for solve controls and live progress visualization.
class ProgressPanel {
 public:
  static constexpr std::string_view kPanelId = "solveProgress";
  static LibreCam::PanelRegistry::Descriptor descriptor();

  explicit ProgressPanel(SolveActions& actions);
  explicit ProgressPanel(Project& project, EditStack* edit_stack = nullptr,
                         LibreCam::JobSystem* job_system = nullptr);
  ~ProgressPanel();

  ProgressPanel(const ProgressPanel&) = delete;
  ProgressPanel& operator=(const ProgressPanel&) = delete;
  ProgressPanel(ProgressPanel&&) noexcept;
  ProgressPanel& operator=(ProgressPanel&&) noexcept;

  [[nodiscard]] SolveActions& actions() noexcept;
  [[nodiscard]] const SolveActions& actions() const noexcept;

  /// Progress readouts.
  /// Requirement 2: Progress shows stage names (init, calibrate, refine) and current RMS.
  [[nodiscard]] std::string stage_name() const;
  [[nodiscard]] double current_rms() const;
  [[nodiscard]] double best_rms() const;
  [[nodiscard]] double current_cost() const;
  [[nodiscard]] double progress_fraction() const;
  [[nodiscard]] std::string status_message() const;

  [[nodiscard]] bool is_running() const;
  [[nodiscard]] bool can_solve() const;
  [[nodiscard]] bool can_stop() const;

  /// Trigger one-key solve or stop.
  bool trigger_solve();
  void trigger_stop();

  /// Live cost curve.
  [[nodiscard]] const CostCurve& cost_curve() const;

  /// Precision control.
  [[nodiscard]] SolvePrecision precision() const;
  void set_precision(SolvePrecision precision);

  /// Fine-tuning cycles.
  [[nodiscard]] int fine_tuning_cycles() const;
  void set_fine_tuning_cycles(int cycles);

  /// Human-readable UI formatting helpers.
  [[nodiscard]] std::string formatted_current_rms() const;
  [[nodiscard]] std::string formatted_best_rms() const;
  [[nodiscard]] std::string formatted_stage_name() const;

  using Listener = std::function<void()>;
  void add_listener(Listener listener);

 private:
  void notify_listeners();

  std::unique_ptr<SolveActions> owned_actions_;
  SolveActions* actions_{nullptr};
  std::vector<Listener> listeners_;
};

}  // namespace librecam
