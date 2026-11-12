#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

#include "librecam/bad_tracks.hpp"
#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"
#include "solve/solve_actions.hpp"
#include "tracking/range_gating.hpp"

namespace librecam {

/// Sort column for the worst-first tracker list.
enum class DeviationSortColumn : std::uint8_t {
  kMaxDeviation = 0,
  kRmsDeviation = 1,
  kAvgDeviation = 2,
  kTrackId = 3,
  kName = 4,
  kWorstFrame = 5,
  kNumFrames = 6,
};

/// Direction of list sorting.
enum class DeviationSortDirection : std::uint8_t {
  kAscending = 0,
  kDescending = 1,
};

/// Row data in the worst-first tracker list.
struct DeviationRow {
  int track_id = 0;
  std::string name;
  double max_deviation_px = 0.0;
  double rms_deviation_px = 0.0;
  double avg_deviation_px = 0.0;
  int worst_frame = 0;  ///< Offending frame where maximum deviation occurred.
  int first_frame = 0;
  int last_frame = 0;
  std::size_t num_frames = 0;
  bool is_bad = false;    ///< Flagged bad based on deviation threshold or verdicts.
  bool selected = false;  ///< Selected by user (rubber-band, click, or selection model).
};

/// A single sample along an individual tracker's deviation curve.
struct DeviationPoint {
  int frame = 0;
  double deviation_px = 0.0;
  bool flagged = false;  ///< Exceeds threshold.
};

/// Reprojection deviation curve for a single tracker.
struct TrackerDeviationCurve {
  int track_id = 0;
  std::string name;
  std::vector<DeviationPoint> points{};
  double max_deviation_px = 0.0;
  double rms_deviation_px = 0.0;
  double avg_deviation_px = 0.0;
  int worst_frame = 0;

  [[nodiscard]] bool empty() const noexcept {
    return points.empty();
  }
  [[nodiscard]] std::size_t size() const noexcept {
    return points.size();
  }
  [[nodiscard]] const DeviationPoint* point_at_frame(int frame) const noexcept;
  [[nodiscard]] double deviation_at_frame(int frame) const noexcept;
  [[nodiscard]] bool is_flagged_at_frame(int frame) const noexcept;
};

/// A single frame point on the average deviation curve.
struct AverageDeviationPoint {
  int frame = 0;
  double avg_deviation_px = 0.0;
  double rms_deviation_px = 0.0;
  double max_deviation_px = 0.0;
  std::size_t sample_count = 0;
};

/// Average deviation curve across all active/solved trackers per frame.
struct AverageDeviationCurve {
  std::vector<AverageDeviationPoint> points{};
  double overall_avg_deviation_px = 0.0;
  double overall_rms_deviation_px = 0.0;
  double max_deviation_px = 0.0;
  int worst_frame = 0;

  [[nodiscard]] bool empty() const noexcept {
    return points.empty();
  }
  [[nodiscard]] std::size_t size() const noexcept {
    return points.size();
  }
  [[nodiscard]] const AverageDeviationPoint* point_at_frame(int frame) const noexcept;
  [[nodiscard]] double average_at_frame(int frame) const noexcept;
  [[nodiscard]] double rms_at_frame(int frame) const noexcept;
  [[nodiscard]] double max_at_frame(int frame) const noexcept;
};

/// Unified plot presentation showing average and per-point curves together (Requirement 2).
struct CombinedDeviationPlot {
  AverageDeviationCurve average_curve{};
  std::vector<TrackerDeviationCurve> tracker_curves{};
  double threshold_px = 3.0;
  int min_frame = 0;
  int max_frame = 0;
  double max_deviation_px = 0.0;
  std::size_t total_points = 0;
};

/// Outlier sample hit by rubber-band selection.
struct OutlierHit {
  int track_id = 0;
  int frame = 0;
  double deviation_px = 0.0;
};

/// Rubber-band rectangle in plot space (frame x deviation).
struct RubberBandBox {
  double min_frame = 0.0;
  double max_frame = 0.0;
  double min_deviation_px = 0.0;
  double max_deviation_px = 0.0;

  [[nodiscard]] bool contains(int frame, double deviation_px) const noexcept {
    const auto f = static_cast<double>(frame);
    return f >= min_frame && f <= max_frame && deviation_px >= min_deviation_px &&
           deviation_px <= max_deviation_px;
  }
};

/// Undoable command for deleting selected trackers.
class DeleteSelectedTrackersCommand final : public Command {
 public:
  DeleteSelectedTrackersCommand(const Project& current_project, std::vector<int> doomed_track_ids,
                                SelectionModel* selection = nullptr);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kTrackDrag;
  }
  [[nodiscard]] int target() const noexcept override {
    return -1;
  }

  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

  [[nodiscard]] const std::vector<int>& doomed_track_ids() const noexcept {
    return doomed_track_ids_;
  }
  [[nodiscard]] std::size_t deleted_count() const noexcept {
    return doomed_track_ids_.size();
  }

 private:
  std::vector<int> doomed_track_ids_;
  SelectionModel* selection_{nullptr};
  std::vector<std::pair<std::size_t, Tracker>> removed_trackers_;
  std::vector<std::pair<std::size_t, Track>> removed_tracks_;
  std::vector<std::pair<std::size_t, PointEntry>> removed_points_;
  std::optional<int> was_selected_{std::nullopt};
};

/// Deviation browser panel providing:
/// - Worst-first list
/// - Average and per-point curves shown together (Requirement 2)
/// - Rubber-band outlier selection
/// - Clicking jumping viewer to offending frame
/// - User-choice removal: key deletes selected and re-solves, separate confirmed command clears all
/// bad tracks (Requirement 1)
/// - Partial-range gating integration from 09M
class DeviationBrowser {
 public:
  static constexpr std::string_view kPanelId = "deviationBrowser";
  static LibreCam::PanelRegistry::Descriptor descriptor();

  explicit DeviationBrowser(Project& project, EditStack* edit_stack = nullptr,
                            SelectionModel* selection = nullptr,
                            SolveActions* solve_actions = nullptr,
                            RangeGatingManager* range_gating = nullptr);
  ~DeviationBrowser();

  DeviationBrowser(const DeviationBrowser&) = delete;
  DeviationBrowser& operator=(const DeviationBrowser&) = delete;
  DeviationBrowser(DeviationBrowser&&) noexcept;
  DeviationBrowser& operator=(DeviationBrowser&&) noexcept;

  // ---- Refresh & Threshold ----
  void refresh();
  void set_threshold(double threshold_px);
  [[nodiscard]] double threshold() const noexcept {
    return threshold_px_;
  }

  // ---- Worst-First List ----
  [[nodiscard]] std::size_t row_count() const noexcept {
    return sorted_rows_.size();
  }
  [[nodiscard]] const DeviationRow& row_at(std::size_t index) const;
  [[nodiscard]] const DeviationRow* find_row(int track_id) const;
  [[nodiscard]] std::vector<DeviationRow> visible_rows(std::size_t offset, std::size_t count) const;
  [[nodiscard]] const std::vector<DeviationRow>& all_rows() const noexcept {
    return sorted_rows_;
  }

  void set_sort(DeviationSortColumn column,
                DeviationSortDirection direction = DeviationSortDirection::kDescending);
  [[nodiscard]] DeviationSortColumn sort_column() const noexcept {
    return sort_column_;
  }
  [[nodiscard]] DeviationSortDirection sort_direction() const noexcept {
    return sort_direction_;
  }

  // ---- Curves: Average and per-point curves shown together (Requirement 2) ----
  [[nodiscard]] const AverageDeviationCurve& average_curve() const noexcept {
    return average_curve_;
  }
  [[nodiscard]] const std::vector<TrackerDeviationCurve>& tracker_curves() const noexcept {
    return tracker_curves_;
  }
  [[nodiscard]] const TrackerDeviationCurve* curve_for_track(int track_id) const;
  [[nodiscard]] CombinedDeviationPlot combined_plot_data() const;

  [[nodiscard]] double average_deviation_at_frame(int frame) const;
  [[nodiscard]] double rms_deviation_at_frame(int frame) const;
  [[nodiscard]] double max_deviation_at_frame(int frame) const;
  [[nodiscard]] std::size_t active_track_count_at_frame(int frame) const;
  [[nodiscard]] bool is_frame_flagged(int frame) const;

  [[nodiscard]] double overall_average_deviation() const noexcept {
    return average_curve_.overall_avg_deviation_px;
  }
  [[nodiscard]] double overall_rms_deviation() const noexcept {
    return average_curve_.overall_rms_deviation_px;
  }
  [[nodiscard]] double overall_max_deviation() const noexcept {
    return average_curve_.max_deviation_px;
  }
  [[nodiscard]] int worst_overall_frame() const noexcept {
    return average_curve_.worst_frame;
  }

  // ---- Rubber-Band Outlier Selection ----
  std::vector<int> rubber_band_select(double frame1, double dev1, double frame2, double dev2,
                                      bool extend = false);
  std::vector<int> rubber_band_select(const RubberBandBox& box, bool extend = false);
  std::vector<int> select_outliers_above(double threshold_px, bool extend = false);
  [[nodiscard]] const std::vector<OutlierHit>& last_rubber_band_hits() const noexcept {
    return last_rubber_band_hits_;
  }

  // ---- Selection State ----
  [[nodiscard]] std::vector<int> selected_track_ids() const;
  [[nodiscard]] std::size_t selected_count() const noexcept {
    return selected_ids_.size();
  }
  [[nodiscard]] bool is_track_selected(int track_id) const;
  void select_track(int track_id, bool extend = false);
  void set_selected_tracks(const std::vector<int>& track_ids);
  void clear_selection();
  void select_all();

  // ---- Clicking & Viewer Frame Jumping ----
  /// Clicking a row in the worst-first list jumps the viewer to its offending (worst) frame.
  void click_row(std::size_t row_index);
  /// Clicking a track jumps viewer to its offending (worst) frame and selects the track.
  void click_track(int track_id);
  /// Clicking a specific point jumps viewer to that frame and selects the track.
  void click_point(int track_id, int frame);
  /// Clicking coordinates (frame, deviation) on the plot jumps viewer to offending frame.
  bool click_plot(double frame, double deviation_px, double frame_tolerance = 1.0,
                  double dev_tolerance = 2.0);
  /// Explicitly jump viewer to frame.
  void jump_to_frame(int frame);
  [[nodiscard]] int current_frame() const noexcept {
    return current_frame_;
  }

  using JumpCallback = std::function<void(int frame)>;
  void set_jump_callback(JumpCallback callback);

  // ---- Removal & Re-solve (Requirement 1) ----
  /// User-initiated action: deletes the selected trackers and re-solves.
  /// Neither this nor clear_bad_tracks happens automatically.
  Result<SolveResult> delete_selected_and_resolve();

  /// Shortcut key handler: e.g. 'x' or 'Delete' triggers delete_selected_and_resolve.
  bool handle_key(std::string_view key_sequence);
  void set_delete_and_resolve_shortcut(std::string_view shortcut);
  [[nodiscard]] std::string delete_and_resolve_shortcut() const;

  /// Separate confirmed command to clear all bad tracks (Requirement 1).
  /// Unconfirmed execution refuses to delete anything.
  [[nodiscard]] ClearConfirmation prepare_clear_bad_tracks(double threshold_px = 3.0) const;
  Result<std::size_t> clear_bad_tracks(bool confirmed, double threshold_px = 3.0);

  // ---- Partial-Range Gating (Requirement 1: comes from 09M) ----
  [[nodiscard]] RangeGatingManager& range_gating();
  [[nodiscard]] const RangeGatingManager& range_gating() const;
  [[nodiscard]] std::vector<GatingProposal> gating_proposals_for_track(int track_id) const;
  bool accept_gating_proposal(int proposal_id);
  bool ignore_gating_proposal(int proposal_id);
  bool gate_track_range(int track_id, FrameRange range);

  // ---- Accessors ----
  [[nodiscard]] Project& project() noexcept {
    return project_;
  }
  [[nodiscard]] const Project& project() const noexcept {
    return project_;
  }
  [[nodiscard]] EditStack* edit_stack() noexcept {
    return edit_stack_;
  }
  [[nodiscard]] SelectionModel* selection() noexcept {
    return selection_;
  }
  [[nodiscard]] SolveActions& solve_actions();

  // ---- Scripting / JSON Interface ----
  [[nodiscard]] std::string to_json() const;
  [[nodiscard]] std::string execute_script_action(const std::string& action,
                                                  const std::string& json_args);

 private:
  void compute_curves_and_rows();
  void sort_rows();
  void on_selection_model_changed();
  void sync_selection_to_rows();

  Project& project_;
  EditStack* edit_stack_{nullptr};
  SelectionModel* selection_{nullptr};

  std::unique_ptr<SolveActions> owned_solve_actions_;
  SolveActions* solve_actions_{nullptr};

  std::unique_ptr<RangeGatingManager> owned_range_gating_;
  RangeGatingManager* range_gating_{nullptr};

  double threshold_px_{3.0};
  DeviationSortColumn sort_column_{DeviationSortColumn::kMaxDeviation};
  DeviationSortDirection sort_direction_{DeviationSortDirection::kDescending};

  std::vector<TrackerDeviationCurve> tracker_curves_;
  AverageDeviationCurve average_curve_;
  std::vector<DeviationRow> sorted_rows_;
  std::unordered_set<int> selected_ids_;
  std::vector<OutlierHit> last_rubber_band_hits_;

  int current_frame_{0};
  JumpCallback jump_callback_;
  std::string delete_and_resolve_shortcut_{"Delete"};
  bool syncing_selection_{false};
};

}  // namespace librecam

namespace LibreCam {
using librecam::AverageDeviationCurve;
using librecam::AverageDeviationPoint;
using librecam::CombinedDeviationPlot;
using librecam::DeleteSelectedTrackersCommand;
using librecam::DeviationBrowser;
using librecam::DeviationPoint;
using librecam::DeviationRow;
using librecam::DeviationSortColumn;
using librecam::DeviationSortDirection;
using librecam::OutlierHit;
using librecam::RubberBandBox;
using librecam::TrackerDeviationCurve;
}  // namespace LibreCam
