#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "curves/curve_editor.hpp"
#include "librecam/camera_model.hpp"
#include "librecam/geometry.hpp"
#include "librecam/lens_block.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/problem.hpp"
#include "librecam/project.hpp"
#include "librecam/zoom.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"

namespace librecam {

/// A parameter curve representing lens distortion over time (e.g. radial k1, k2, tangential p1).
struct DistortionCurve {
  int param_index = 0;
  std::string name = "k1";
  std::string unit;
  std::vector<int> frames;
  std::vector<double> values;
  bool locked = false;

  [[nodiscard]] double at(int frame) const noexcept;
  [[nodiscard]] DistortionCurve filtered(double strength) const;
  [[nodiscard]] DistortionCurve edited(int frame, double value, int falloff_frames = 0) const;

  [[nodiscard]] bool empty() const noexcept {
    return frames.empty();
  }
  [[nodiscard]] std::size_t size() const noexcept {
    return frames.size();
  }

  void set_value(int frame, double val);
  void insert_point(int frame, double val);
  bool remove_point(int frame);
};

/// A single evaluated frame sample showing the relationship between zoom curve, camera path, and
/// deviation. Requirement 2: Shows relation between zoom curve, path and deviation.
struct ZoomPathRelationPoint {
  int frame = 0;
  double focal_px = 0.0;
  double focal_ratio = 1.0;             ///< f(t) / f_start.
  double focal_change_rate = 0.0;       ///< Rate of focal change df/dt relative to adjacent frames.
  Vec3 camera_position = Vec3::Zero();  ///< Camera position in world space C = -R^T t.
  double path_speed = 0.0;              ///< Distance traveled per frame ||v||.
  double path_acceleration = 0.0;       ///< Speed change per frame squared.
  Vec3 optical_axis = Vec3::UnitZ();    ///< Forward viewing vector in world space.
  double optical_displacement =
      0.0;                    ///< Translation projected along optical axis (dolly direction).
  double deviation_px = 0.0;  ///< Reprojection RMS / residual at this frame.
  bool is_deviation_flagged = false;  ///< True if deviation exceeds error threshold.
  bool is_dolly_zoom =
      false;  ///< True if camera moves along optical axis while focal length changes conversely.
  double dolly_zoom_ratio = 0.0;  ///< Ratio of relative focal change to optical distance change.

  bool operator==(const ZoomPathRelationPoint& other) const = default;
};

/// Comprehensive report and metrics showing the relationship between zoom curve, path, and
/// deviation. Requirement 2: Shows relation between zoom curve, path and deviation.
struct ZoomPathRelation {
  std::vector<ZoomPathRelationPoint> frame_samples;
  double zoom_path_correlation = 0.0;  ///< Pearson r between focal length and path displacement.
  double zoom_speed_path_speed_correlation =
      0.0;  ///< Pearson r between zoom velocity |df/dt| and camera speed.
  double zoom_deviation_correlation =
      0.0;  ///< Pearson r between zoom velocity |df/dt| and reprojection error.
  double path_deviation_correlation =
      0.0;                    ///< Pearson r between camera speed and reprojection error.
  bool is_zoom_shot = false;  ///< True if focal changes across frames (> 1% variation).
  double min_focal_px = 0.0;
  double max_focal_px = 0.0;
  double zoom_range_ratio = 1.0;  ///< max_focal / min_focal.
  bool has_dolly_zoom = false;    ///< True if dolly zoom / vertigo shot pattern is present.
  double dolly_zoom_score = 0.0;  ///< 0.0 to 1.0 matching score for vertigo / dolly-zoom.
  int worst_deviation_frame = 0;
  double worst_deviation_px = 0.0;
  double avg_deviation_during_zoom = 0.0;    ///< Average error during frames with active zoom.
  double avg_deviation_during_steady = 0.0;  ///< Average error during frames with steady focal.
  std::string summary_text;                  ///< Plain language summary explaining the relation.
};

/// Undoable command for locking/unlocking zoom or distortion curves.
class LensCurveLockCommand final : public Command {
 public:
  enum class TargetKind : std::uint8_t { kZoom = 0, kDistortion = 1 };

  LensCurveLockCommand(TargetKind target, int param_index, bool before_locked, bool after_locked,
                       std::function<void(bool)> apply_fn);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kNone;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

  [[nodiscard]] TargetKind target_kind() const noexcept {
    return target_;
  }
  [[nodiscard]] int param_index() const noexcept {
    return param_index_;
  }
  [[nodiscard]] bool before_locked() const noexcept {
    return before_locked_;
  }
  [[nodiscard]] bool after_locked() const noexcept {
    return after_locked_;
  }

 private:
  TargetKind target_{TargetKind::kZoom};
  int param_index_{0};
  bool before_locked_{false};
  bool after_locked_{false};
  std::function<void(bool)> apply_fn_;
};

/// Undoable command for point edits on zoom or distortion curves.
class LensCurveEditCommand final : public Command {
 public:
  enum class TargetKind : std::uint8_t { kZoom = 0, kDistortion = 1 };

  struct Delta {
    int frame = 0;
    double before_val = 0.0;
    double after_val = 0.0;
    bool operator==(const Delta& other) const = default;
  };

  LensCurveEditCommand(TargetKind target, int param_index, std::vector<Delta> deltas,
                       std::function<void(const std::vector<Delta>&, bool undo)> apply_fn,
                       bool is_drag = false);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kNone;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

  [[nodiscard]] bool mergeable_with(const Command& other) const override;
  void absorb(const Command& other) override;

  [[nodiscard]] const std::vector<Delta>& deltas() const noexcept {
    return deltas_;
  }
  [[nodiscard]] bool is_drag() const noexcept {
    return is_drag_;
  }

 private:
  TargetKind target_{TargetKind::kZoom};
  int param_index_{0};
  std::vector<Delta> deltas_;
  std::function<void(const std::vector<Delta>&, bool undo)> apply_fn_;
  bool is_drag_{false};
};

/// Zoom and distortion curves controller and model for zoom shots (Chunk S10 10H).
/// Requirements:
/// 1. Locking a curve changes its solver state.
/// 2. Shows relation between zoom curve, path and deviation.
class LensCurves {
 public:
  static constexpr std::string_view kPanelId = "lensCurves";
  [[nodiscard]] static LibreCam::PanelRegistry::Descriptor descriptor();

  LensCurves();
  explicit LensCurves(Project* project, EditStack* edit_stack = nullptr,
                      SelectionModel* selection = nullptr);
  explicit LensCurves(Project& project, EditStack* edit_stack = nullptr,
                      SelectionModel* selection = nullptr);
  ~LensCurves() = default;

  LensCurves(const LensCurves&) = delete;
  LensCurves& operator=(const LensCurves&) = delete;
  LensCurves(LensCurves&&) noexcept;
  LensCurves& operator=(LensCurves&&) noexcept;

  // ---- Project and Problem Sync ----
  void set_project(Project* project);
  [[nodiscard]] Project* project() noexcept {
    return project_;
  }
  [[nodiscard]] const Project* project() const noexcept {
    return project_;
  }
  void set_edit_stack(EditStack* edit_stack) noexcept {
    edit_stack_ = edit_stack;
  }
  [[nodiscard]] EditStack* edit_stack() noexcept {
    return edit_stack_;
  }
  void set_selection_model(SelectionModel* selection) noexcept;
  [[nodiscard]] SelectionModel* selection_model() noexcept {
    return selection_;
  }

  void load_from_project(const Project& project);
  void apply_to_project(Project& project) const;

  void load_from_problem(const SolveProblem& problem);
  void apply_to_problem(SolveProblem& problem) const;
  void sync_solver_state(SolveProblem& problem) const;

  // ---- Zoom Curve (Focal over time) ----
  [[nodiscard]] const ZoomCurve& zoom_curve() const noexcept {
    return zoom_curve_;
  }
  void set_zoom_curve(ZoomCurve curve);
  [[nodiscard]] bool is_zoom_shot() const noexcept;
  [[nodiscard]] double focal_at(int frame) const;
  [[nodiscard]] double min_focal() const noexcept;
  [[nodiscard]] double max_focal() const noexcept;
  [[nodiscard]] double zoom_range_ratio() const noexcept;

  // Requirement 1: Locking a curve changes its solver state.
  [[nodiscard]] bool is_zoom_locked() const noexcept {
    return zoom_locked_;
  }
  void set_zoom_locked(bool locked);
  void lock_zoom() {
    set_zoom_locked(true);
  }
  void unlock_zoom() {
    set_zoom_locked(false);
  }
  [[nodiscard]] ParamState zoom_solver_state() const noexcept {
    return zoom_locked_ ? ParamState::kFixed : ParamState::kFree;
  }

  // Zoom editing
  bool set_zoom_focal(int frame, double focal_px);
  bool drag_zoom(int frame, double new_focal_px, int falloff_frames = 0);
  bool insert_zoom_point(int frame, double focal_px);
  bool remove_zoom_point(int frame);

  // Zoom filtering
  bool filter_zoom(double strength, std::optional<int> min_frame = std::nullopt,
                   std::optional<int> max_frame = std::nullopt);
  bool smooth_zoom(int window_size = 5, double strength = 1.0,
                   std::optional<int> min_frame = std::nullopt,
                   std::optional<int> max_frame = std::nullopt);
  bool filter_zoom_outliers(double threshold_ratio = 1.5);
  bool smooth_zoom_flagged_regions(int window_size = 5, double strength = 1.0);

  // Focus breathing integration
  [[nodiscard]] FocusBreathing fit_breathing(const std::vector<double>& focus_distance_m) const;

  // ---- Distortion Curves (k1, k2, etc. over time) ----
  [[nodiscard]] std::size_t distortion_curve_count() const noexcept {
    return distortion_curves_.size();
  }
  [[nodiscard]] const std::vector<DistortionCurve>& distortion_curves() const noexcept {
    return distortion_curves_;
  }
  [[nodiscard]] const DistortionCurve* find_distortion_curve(int param_index) const noexcept;
  [[nodiscard]] const DistortionCurve* find_distortion_curve(std::string_view name) const noexcept;
  int add_distortion_curve(DistortionCurve curve);
  bool remove_distortion_curve(int param_index);

  // Requirement 1: Locking a distortion curve changes its solver state.
  [[nodiscard]] bool is_distortion_locked(int param_index) const;
  void set_distortion_locked(int param_index, bool locked);
  void lock_distortion(int param_index) {
    set_distortion_locked(param_index, true);
  }
  void unlock_distortion(int param_index) {
    set_distortion_locked(param_index, false);
  }
  [[nodiscard]] ParamState distortion_solver_state(int param_index) const;

  // Distortion editing
  bool set_distortion_value(int param_index, int frame, double value);
  bool drag_distortion(int param_index, int frame, double new_value, int falloff_frames = 0);
  bool insert_distortion_point(int param_index, int frame, double value);
  bool remove_distortion_point(int param_index, int frame);

  // Distortion filtering
  bool filter_distortion(int param_index, double strength,
                         std::optional<int> min_frame = std::nullopt,
                         std::optional<int> max_frame = std::nullopt);
  bool smooth_distortion(int param_index, int window_size = 5, double strength = 1.0,
                         std::optional<int> min_frame = std::nullopt,
                         std::optional<int> max_frame = std::nullopt);
  bool filter_distortion_outliers(int param_index, double threshold_sigma = 3.0);

  // ---- Deviation Overlay ----
  void set_deviation_overlay(DeviationOverlay overlay);
  [[nodiscard]] const DeviationOverlay& deviation_overlay() const noexcept {
    return deviation_overlay_;
  }
  void update_deviation_from_project();

  // ---- Requirement 2: Relation between zoom curve, path and deviation ----
  [[nodiscard]] ZoomPathRelation compute_relation() const;
  [[nodiscard]] const ZoomPathRelation& relation() const;
  [[nodiscard]] double zoom_path_correlation() const;
  [[nodiscard]] double zoom_deviation_correlation() const;
  [[nodiscard]] bool is_dolly_zoom_detected() const;
  [[nodiscard]] double dolly_zoom_score() const;
  [[nodiscard]] std::string relation_summary() const;
  [[nodiscard]] const ZoomPathRelationPoint* relation_at_frame(int frame) const;
  [[nodiscard]] const std::vector<ZoomPathRelationPoint>& relation_samples() const;

  // ---- Interactive Drag Sessions ----
  void begin_drag(LensCurveEditCommand::TargetKind target = LensCurveEditCommand::TargetKind::kZoom,
                  int param_index = 0);
  bool drag_to(int frame, double new_value, int falloff_frames = 0);
  void end_drag();
  [[nodiscard]] bool is_dragging() const noexcept {
    return dragging_;
  }

  // ---- Underlying CurveEditor Integration ----
  [[nodiscard]] CurveEditor& curve_editor() noexcept {
    return curve_editor_;
  }
  [[nodiscard]] const CurveEditor& curve_editor() const noexcept {
    return curve_editor_;
  }
  void sync_to_curve_editor();
  void sync_from_curve_editor();

  // Scrubbing & Selection sync
  void scrub_to_frame(int frame);
  [[nodiscard]] int current_frame() const noexcept {
    return current_frame_;
  }

  // Change notification
  using ChangedCallback = std::function<void()>;
  void set_on_changed(ChangedCallback cb) {
    on_changed_ = std::move(cb);
  }

 private:
  void notify_changed();
  void mark_relation_dirty() noexcept {
    relation_dirty_ = true;
  }
  void push_command(std::unique_ptr<Command> cmd);

  Project* project_{nullptr};
  EditStack* edit_stack_{nullptr};
  SelectionModel* selection_{nullptr};

  ZoomCurve zoom_curve_{};
  bool zoom_locked_{false};

  std::vector<DistortionCurve> distortion_curves_{};
  DeviationOverlay deviation_overlay_{};

  CurveEditor curve_editor_{};
  int current_frame_{0};

  bool dragging_{false};
  LensCurveEditCommand::TargetKind drag_target_{LensCurveEditCommand::TargetKind::kZoom};
  int drag_param_index_{0};
  std::vector<LensCurveEditCommand::Delta> drag_initial_deltas_{};

  mutable bool relation_dirty_{true};
  mutable ZoomPathRelation cached_relation_{};

  ChangedCallback on_changed_{};
};

}  // namespace librecam
