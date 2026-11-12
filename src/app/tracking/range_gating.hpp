#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "librecam/bad_tracks.hpp"
#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/track/error_gate.hpp"
#include "librecam/track/quality.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "viewer/overlay.hpp"

namespace librecam {

/// A single evaluated frame point along a tracker's error curve.
struct ErrorPoint {
  int frame = 0;
  double error_px = 0.0;
  bool flagged = false;
};

/// Reprojection / tracking error curve for a single tracker over its observed frames.
struct ErrorCurve {
  int track_id = 0;
  std::vector<ErrorPoint> points{};
  double max_error_px = 0.0;
  double rms_error_px = 0.0;
  double threshold_px = 3.0;

  [[nodiscard]] bool empty() const noexcept {
    return points.empty();
  }
  [[nodiscard]] std::size_t size() const noexcept {
    return points.size();
  }
  [[nodiscard]] const ErrorPoint* point_at_frame(int frame) const noexcept;
  [[nodiscard]] double error_at_frame(int frame) const noexcept;
  [[nodiscard]] bool is_frame_flagged(int frame) const noexcept;
};

/// Computes the reprojection / tracking error curve for a single tracker in a project.
[[nodiscard]] ErrorCurve compute_error_curve(const Project& project, int track_id,
                                             double threshold_px = 3.0);

/// Computes error curves for every tracker in a project.
[[nodiscard]] std::vector<ErrorCurve> compute_all_error_curves(const Project& project,
                                                               double threshold_px = 3.0);

/// Lifecycle state of a gate proposal.
enum class ProposalState : std::uint8_t {
  kSuggested = 0,  ///< Automatically proposed by 05Q solver residuals; not yet applied.
  kAccepted = 1,   ///< Accepted by user and applied as a gate (disabled range) on tracker.
  kEdited = 2,     ///< Modified by user (via handle drag or range edit); ready to accept.
  kIgnored = 3,    ///< Explicitly dismissed/ignored by user; will not disable frames.
};

[[nodiscard]] const char* to_string(ProposalState state) noexcept;

/// An individual gate proposal representing a suggested or edited gate range.
struct GatingProposal {
  int id = 0;
  int track_id = 0;
  FrameRange original_range{};
  FrameRange active_range{};
  ProposalState state = ProposalState::kSuggested;
  double max_error_px = 0.0;
  double avg_error_px = 0.0;
  bool has_manual_override = false;
};

/// Kind of manual override applied to a tracker.
enum class OverrideKind : std::uint8_t {
  kForcedEnable = 0,   ///< Human decision: frames must remain usable, beating any proposal.
  kForcedDisable = 1,  ///< Human decision: frames must remain disabled.
};

[[nodiscard]] const char* to_string(OverrideKind kind) noexcept;

/// Displayable info about a manual override stored on a tracker.
struct ManualOverrideInfo {
  int track_id = 0;
  FrameRange range{};
  OverrideKind kind = OverrideKind::kForcedDisable;
  const char* token = "error";
  std::string description;
};

/// Handle kind for interactive gate range handles.
enum class GateHandleKind : std::uint8_t {
  kStart = 0,
  kEnd = 1,
};

/// Confirmation request and summary for "Clear all bad tracks".
struct ClearConfirmation {
  bool confirmed = false;
  std::size_t doomed_count = 0;
  std::vector<int> doomed_track_ids{};
  std::string message;
};

/// Undoable command for clearing all bad tracks from a project.
class ClearBadTracksCommand final : public Command {
 public:
  ClearBadTracksCommand(const Project& current_project, std::vector<int> doomed_track_ids,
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
  [[nodiscard]] std::size_t cleared_count() const noexcept {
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

/// Undoable command for applying gate ranges or manual overrides to trackers.
class ApplyGateCommand final : public Command {
 public:
  struct TrackerGateDiff {
    int track_id = 0;
    Tracker before;
    Tracker after;
  };

  explicit ApplyGateCommand(std::vector<TrackerGateDiff> diffs,
                            std::string description = "Apply Gate");

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kTrackDrag;
  }
  [[nodiscard]] int target() const noexcept override {
    return diffs_.empty() ? -1 : diffs_.front().track_id;
  }

  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

  [[nodiscard]] const std::vector<TrackerGateDiff>& diffs() const noexcept {
    return diffs_;
  }
  [[nodiscard]] const std::string& description() const noexcept {
    return description_;
  }

 private:
  std::vector<TrackerGateDiff> diffs_;
  std::string description_;
};

/// Controller managing track review, range gating, manual overrides, and bad track clearing.
class RangeGatingManager {
 public:
  explicit RangeGatingManager(Project& project, EditStack* edit_stack = nullptr,
                              SelectionModel* selection = nullptr);
  ~RangeGatingManager() = default;

  RangeGatingManager(const RangeGatingManager&) = delete;
  RangeGatingManager& operator=(const RangeGatingManager&) = delete;
  RangeGatingManager(RangeGatingManager&&) = delete;
  RangeGatingManager& operator=(RangeGatingManager&&) = delete;

  // ---- Error Curves ----
  [[nodiscard]] ErrorCurve get_error_curve(int track_id, double threshold_px = 3.0) const;
  [[nodiscard]] std::vector<ErrorCurve> get_all_error_curves(double threshold_px = 3.0) const;

  // ---- Proposals (Requirement 1: proposals from 05Q as suggestions) ----
  void refresh_proposals(const track::GateThresholds& thresholds = {});
  [[nodiscard]] const std::vector<GatingProposal>& proposals() const noexcept {
    return proposals_;
  }
  [[nodiscard]] std::vector<GatingProposal> proposals_for_track(int track_id) const;
  [[nodiscard]] const GatingProposal* find_proposal(int proposal_id) const;

  /// User accepts a proposal: disables the range on the tracker. Manual overrides always win.
  bool accept_proposal(int proposal_id);
  /// User accepts all active (suggested or edited) proposals.
  std::size_t accept_all_proposals();
  /// User modifies a proposal's range; status transitions to kEdited.
  bool edit_proposal(int proposal_id, FrameRange new_range);
  /// User ignores a proposal; status transitions to kIgnored.
  bool ignore_proposal(int proposal_id);
  /// User ignores all proposals.
  std::size_t ignore_all_proposals();
  /// Resets an edited or ignored proposal back to its suggested range.
  bool reset_proposal(int proposal_id);

  // ---- Draggable Gate Handles (Requirement 1) ----
  bool drag_gate_handle(int proposal_id, GateHandleKind kind, int target_frame);

  // ---- Manual Overrides (Requirement 2: visible and always win over proposals) ----
  bool force_enable_range(int track_id, FrameRange range);
  bool force_disable_range(int track_id, FrameRange range);
  bool clear_manual_overrides(int track_id);

  [[nodiscard]] bool is_forced_enabled(int track_id, int frame) const;
  [[nodiscard]] bool is_forced_disabled(int track_id, int frame) const;
  [[nodiscard]] bool is_frame_gated(int track_id, int frame) const;
  [[nodiscard]] std::vector<ManualOverrideInfo> manual_overrides(int track_id) const;
  [[nodiscard]] std::vector<ManualOverrideInfo> all_manual_overrides() const;

  // ---- Clear All Bad Tracks (Requirement 3: distinct command, confirmation, undoable) ----
  void set_bad_track_verdicts(std::vector<TrackVerdict> verdicts);
  [[nodiscard]] ClearConfirmation prepare_clear_bad_tracks(double threshold_px = 3.0) const;
  [[nodiscard]] ClearConfirmation prepare_clear_bad_tracks(
      const std::vector<TrackVerdict>& verdicts) const;
  Result<std::size_t> execute_clear_bad_tracks(bool confirmed, double threshold_px = 3.0);
  Result<std::size_t> execute_clear_bad_tracks(bool confirmed,
                                               const std::vector<TrackVerdict>& verdicts);

  // ---- Python Scripting (Requirement 4: Every action scriptable from Python) ----
  [[nodiscard]] std::string list_proposals_json() const;
  [[nodiscard]] std::string get_error_curves_json(std::optional<int> track_id = std::nullopt) const;
  [[nodiscard]] std::string get_manual_overrides_json(
      std::optional<int> track_id = std::nullopt) const;
  [[nodiscard]] std::string prepare_clear_bad_tracks_json(double threshold_px = 3.0) const;

  bool accept_proposal_json(const std::string& json_spec);
  bool accept_all_proposals_json(const std::string& json_spec = "{}");
  bool edit_proposal_json(const std::string& json_spec);
  bool ignore_proposal_json(const std::string& json_spec);
  bool ignore_all_proposals_json(const std::string& json_spec = "{}");
  bool drag_gate_handle_json(const std::string& json_spec);
  bool set_manual_override_json(const std::string& json_spec);
  bool clear_manual_overrides_json(const std::string& json_spec);
  bool clear_bad_tracks_json(const std::string& json_spec);

  [[nodiscard]] std::string execute_script_action(const std::string& action,
                                                  const std::string& json_args);

  // ---- Action & Command Dispatcher ----
  bool execute_command(const std::string& command_name);
  [[nodiscard]] bool has_command(const std::string& command_name) const;
  [[nodiscard]] std::vector<std::string> supported_commands() const;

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

 private:
  Tracker* find_tracker_mut(int track_id);
  [[nodiscard]] const Tracker* find_tracker(int track_id) const;
  GatingProposal* find_proposal_mut(int proposal_id);
  void apply_gate_to_tracker(Tracker& tracker, FrameRange range);
  [[nodiscard]] std::vector<int> compute_doomed_ids(double threshold_px) const;

  Project& project_;
  EditStack* edit_stack_{nullptr};
  SelectionModel* selection_{nullptr};
  std::vector<GatingProposal> proposals_;
  std::vector<TrackVerdict> custom_verdicts_;
  int next_proposal_id_{1};
};

/// Viewer overlay displaying error curves, suggested/applied gate regions, and draggable gate
/// handles.
class RangeGatingOverlay final : public LibreCam::Overlay {
 public:
  explicit RangeGatingOverlay(RangeGatingManager& manager);
  ~RangeGatingOverlay() override = default;

  [[nodiscard]] std::string id() const override {
    return "range_gating";
  }
  [[nodiscard]] std::string title() const override {
    return "Range Gating & Error Review";
  }

  void draw(const LibreCam::OverlayContext& context,
            std::vector<LibreCam::DrawCommand>& out) const override;

  [[nodiscard]] std::optional<LibreCam::Hit> hitTest(
      const LibreCam::Point2& point, double tolerancePx,
      const LibreCam::OverlayContext& context) const override;

  [[nodiscard]] std::vector<LibreCam::Handle> handlesOf(const std::string& itemId) const override;

  bool dragHandle(const std::string& itemId, const std::string& handleId,
                  const LibreCam::Point2& to) override;

  void set_selected_track(std::optional<int> track_id) noexcept {
    selected_track_id_ = track_id;
  }
  [[nodiscard]] std::optional<int> selected_track() const noexcept {
    return selected_track_id_;
  }

  void set_viewport_rect(double left, double top, double width, double height) noexcept {
    vp_left_ = left;
    vp_top_ = top;
    vp_width_ = width;
    vp_height_ = height;
  }

 private:
  [[nodiscard]] int x_to_frame(double x, int min_frame, int max_frame) const;
  [[nodiscard]] double frame_to_x(int frame, int min_frame, int max_frame) const;

  RangeGatingManager& manager_;
  std::optional<int> selected_track_id_{std::nullopt};
  double vp_left_ = 60.0;
  double vp_top_ = 40.0;
  double vp_width_ = 800.0;
  double vp_height_ = 120.0;
};

}  // namespace librecam

namespace LibreCam {  // NOLINT(readability-identifier-naming)
using librecam::ApplyGateCommand;
using librecam::ClearBadTracksCommand;
using librecam::ClearConfirmation;
using librecam::compute_all_error_curves;
using librecam::compute_error_curve;
using librecam::ErrorCurve;
using librecam::ErrorPoint;
using librecam::GateHandleKind;
using librecam::GatingProposal;
using librecam::ManualOverrideInfo;
using librecam::OverrideKind;
using librecam::ProposalState;
using librecam::RangeGatingManager;
using librecam::RangeGatingOverlay;
}  // namespace LibreCam
