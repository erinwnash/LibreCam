#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "curves/curve_editor.hpp"
#include "librecam/geometry.hpp"
#include "librecam/path_edit.hpp"
#include "librecam/path_filter.hpp"
#include "librecam/path_prior.hpp"
#include "librecam/project.hpp"
#include "librecam/zoom.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"

namespace librecam {

/// Detailed warning report when postfilter deviation exceeds the budget/threshold.
/// Requirement 1: Warn when filtering deviates from the unfiltered path by more than a threshold.
struct PathToolsWarning {
  bool is_warned = false;
  std::string message;
  double max_position_deviation = 0.0;
  double position_threshold = 0.0;
  double max_rotation_deviation_degrees = 0.0;
  double rotation_threshold_degrees = 0.0;
  std::vector<int> warned_frames{};

  [[nodiscard]] bool empty() const noexcept {
    return !is_warned;
  }
};

/// Per-frame evaluation comparing the filtered path against the unfiltered path.
struct FrameDeviationInfo {
  int frame = 0;
  double position_deviation = 0.0;          ///< World units.
  double rotation_deviation_degrees = 0.0;  ///< Degrees.
  double zoom_deviation_px = 0.0;           ///< Focal pixels.
  bool is_warned = false;
};

/// Metadata and metrics for a candidate or active stabilising point track.
struct StabilisingPointInfo {
  int track_id = 0;
  std::string name;
  std::size_t observation_count = 0;
  double reprojection_rms = 0.0;
  Vec2 middle_frame_uv = Vec2::Zero();
  double score = 0.0;
  bool is_selected = false;
};

/// Reprojection deviation progression through an edit-then-restore cycle.
struct ConsistencyDeviationReadout {
  int frame = 0;
  double deviation_before_edit = 0.0;     ///< Reprojection RMS (px) before edit.
  double deviation_after_edit = 0.0;      ///< Reprojection RMS (px) immediately after edit.
  double deviation_after_restore = 0.0;   ///< Reprojection RMS (px) after consistency restore.
  bool restored_lower_than_edit = false;  ///< True when restore successfully lowered deviation.
};

/// Undoable command applying batch filtered camera poses and zoom to the project.
class ApplyPathFilterCommand final : public Command {
 public:
  ApplyPathFilterCommand(std::vector<FramePose> before_poses, std::vector<FramePose> after_poses,
                         ZoomCurve before_zoom, ZoomCurve after_zoom);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kNone;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;
  [[nodiscard]] std::size_t byte_cost() const noexcept override;

 private:
  std::vector<FramePose> before_poses_;
  std::vector<FramePose> after_poses_;
  ZoomCurve before_zoom_;
  ZoomCurve after_zoom_;
};

/// Path editing and postfilter panel controller and model (Chunk S10 10I).
/// Features:
/// 1. Postfilter strengths with deviation readout (position, orientation, zoom).
/// 2. Warning when filtering deviates from the unfiltered path by more than a threshold (Req 1).
/// 3. Edit-then-restore-consistency actions with exact reversibility and deviation tracking.
/// 4. Stabilising point selection and management.
class PathTools {
 public:
  static constexpr std::string_view kPanelId = "pathTools";
  [[nodiscard]] static LibreCam::PanelRegistry::Descriptor descriptor();

  PathTools();
  explicit PathTools(Project* project, EditStack* edit_stack = nullptr,
                     SelectionModel* selection = nullptr);
  explicit PathTools(Project& project, EditStack* edit_stack = nullptr,
                     SelectionModel* selection = nullptr);
  ~PathTools();

  PathTools(const PathTools&) = delete;
  PathTools& operator=(const PathTools&) = delete;
  PathTools(PathTools&&) noexcept;
  PathTools& operator=(PathTools&&) noexcept;

  // ---- Project Sync ----
  void set_project(Project* project);
  [[nodiscard]] Project* project() noexcept {
    return project_;
  }
  [[nodiscard]] const Project* project() const noexcept {
    return project_;
  }
  void set_edit_stack(EditStack* edit_stack) noexcept {
    edit_stack_ = edit_stack;
    curve_editor_.set_edit_stack(edit_stack);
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

  // ---- Curve Editor Integration ----
  [[nodiscard]] const CurveEditor& curve_editor() const noexcept {
    return curve_editor_;
  }
  [[nodiscard]] CurveEditor& curve_editor() noexcept {
    return curve_editor_;
  }

  // ---- Postfilter Strengths ----
  [[nodiscard]] const PathFilterStrengths& strengths() const noexcept {
    return strengths_;
  }
  void set_strengths(const PathFilterStrengths& strengths);
  void set_position_strength(double val);
  void set_orientation_strength(double val);
  void set_zoom_strength(double val);
  [[nodiscard]] double position_strength() const noexcept {
    return strengths_.position;
  }
  [[nodiscard]] double orientation_strength() const noexcept {
    return strengths_.orientation;
  }
  [[nodiscard]] double zoom_strength() const noexcept {
    return strengths_.zoom;
  }

  // ---- Filter Execution & Results ----
  void recompute_filter();
  [[nodiscard]] const FilteredPath& filtered_path() const noexcept {
    return filtered_path_;
  }
  [[nodiscard]] bool has_filtered_path() const noexcept {
    return !filtered_path_.cameras.empty();
  }
  [[nodiscard]] std::vector<Sophus::SE3d> filtered_poses() const;
  [[nodiscard]] std::optional<Sophus::SE3d> filtered_pose(int frame) const;
  [[nodiscard]] std::optional<Sophus::SE3d> unfiltered_pose(int frame) const;
  [[nodiscard]] const ZoomCurve& filtered_zoom() const noexcept {
    return filtered_path_.zoom;
  }
  bool apply_filter_to_project();

  // ---- Deviation Readout ----
  [[nodiscard]] const PathDeviation& deviation() const noexcept {
    return filtered_path_.deviation;
  }
  [[nodiscard]] double max_position_deviation() const noexcept {
    return filtered_path_.deviation.position_max;
  }
  [[nodiscard]] double rms_position_deviation() const noexcept {
    return filtered_path_.deviation.position_rms.norm();
  }
  [[nodiscard]] const Vec3& position_rms() const noexcept {
    return filtered_path_.deviation.position_rms;
  }
  [[nodiscard]] double max_rotation_deviation_degrees() const noexcept {
    return filtered_path_.deviation.rotation_max_degrees;
  }
  [[nodiscard]] double rms_rotation_deviation_degrees() const noexcept {
    return filtered_path_.deviation.rotation_rms_degrees;
  }
  [[nodiscard]] double max_zoom_deviation() const noexcept;
  [[nodiscard]] double rms_zoom_deviation() const noexcept;
  [[nodiscard]] std::string deviation_readout() const;
  [[nodiscard]] std::optional<FrameDeviationInfo> deviation_at_frame(int frame) const;
  [[nodiscard]] std::vector<FrameDeviationInfo> all_frame_deviations() const;

  // ---- Requirement 1: Thresholds & Deviation Warning ----
  [[nodiscard]] const DeviationBudget& budget() const noexcept {
    return budget_;
  }
  void set_deviation_budget(const DeviationBudget& budget);
  void set_position_threshold_fraction(double fraction);
  void set_rotation_threshold_degrees(double degrees);
  void set_absolute_position_threshold(std::optional<double> threshold);
  [[nodiscard]] std::optional<double> absolute_position_threshold() const noexcept {
    return absolute_position_threshold_;
  }

  [[nodiscard]] bool has_warning() const noexcept {
    return warning_.is_warned;
  }
  [[nodiscard]] bool is_oversmoothed() const noexcept {
    return warning_.is_warned;
  }
  [[nodiscard]] const PathToolsWarning& warning() const noexcept {
    return warning_;
  }
  [[nodiscard]] std::string warning_message() const {
    return warning_.message;
  }
  [[nodiscard]] const std::vector<int>& warned_frames() const noexcept {
    return warning_.warned_frames;
  }
  [[nodiscard]] bool is_frame_warned(int frame) const;

  using WarningCallback = std::function<void(bool has_warning, const std::string& message)>;
  void set_on_warning_changed(WarningCallback cb) {
    on_warning_changed_ = std::move(cb);
  }

  // ---- Edit-then-restore-consistency Actions ----
  bool edit_position(int frame, const Vec3& new_centre);
  bool edit_rotation(int frame, const Sophus::SO3d& camera_from_world);
  bool edit_pose(int frame, const Sophus::SE3d& camera_from_world);

  bool restore_rotation(int frame);
  bool restore_position(int frame);
  bool restore_consistency(int frame);
  bool restore_selected_frames();

  [[nodiscard]] double deviation_before_edit(int frame) const;
  [[nodiscard]] double deviation_after_edit(int frame) const;
  [[nodiscard]] double deviation_after_restore(int frame) const;
  [[nodiscard]] double reprojection_error(int frame) const;
  [[nodiscard]] ConsistencyDeviationReadout consistency_readout(int frame) const;
  [[nodiscard]] std::string format_consistency_readout(int frame) const;

  [[nodiscard]] bool can_undo() const;
  [[nodiscard]] bool can_redo() const;
  bool undo();
  bool redo();

  // ---- Stabilising Points ----
  std::vector<int> select_stabilising_points(int count = 5);
  void set_stabilising_point_count(int count);
  [[nodiscard]] int stabilising_point_count() const noexcept {
    return stabilising_point_count_;
  }
  [[nodiscard]] const std::vector<int>& stabilising_point_ids() const noexcept {
    return stabilising_points_;
  }
  [[nodiscard]] bool is_stabilising_point(int track_id) const noexcept;
  void add_stabilising_point(int track_id);
  void remove_stabilising_point(int track_id);
  void clear_stabilising_points();
  [[nodiscard]] std::vector<StabilisingPointInfo> stabilising_points_info() const;
  void sync_stabilising_points_to_selection();

  // ---- Observer Callback ----
  using ChangedCallback = std::function<void()>;
  void set_on_changed(ChangedCallback cb) {
    on_changed_ = std::move(cb);
  }

 private:
  void evaluate_warning();
  void notify_changed();
  void sync_curve_editor_overlay();
  void update_project_pose(int frame, const Sophus::SE3d& pose);

  Project* project_{nullptr};
  EditStack* edit_stack_{nullptr};
  SelectionModel* selection_{nullptr};

  CurveEditor curve_editor_{};
  std::unique_ptr<PathEditor> path_editor_{nullptr};

  // Path data
  std::vector<int> frames_{};
  std::vector<Sophus::SE3d> cameras_{};
  ZoomCurve zoom_{};

  // Filter settings and results
  PathFilterStrengths strengths_{};
  DeviationBudget budget_{};
  std::optional<double> absolute_position_threshold_{std::nullopt};
  FilteredPath filtered_path_{};
  PathToolsWarning warning_{};

  // Consistency tracking: frame -> consistency history
  enum class LastEditKind : std::uint8_t { kNone = 0, kPosition = 1, kRotation = 2 };
  struct FrameEditRecord {
    ConsistencyDeviationReadout readout;
    LastEditKind last_edit = LastEditKind::kNone;
  };
  std::unordered_map<int, FrameEditRecord> edit_records_{};

  // Stabilising points
  int stabilising_point_count_{5};
  std::vector<int> stabilising_points_{};

  // Callbacks
  WarningCallback on_warning_changed_{};
  ChangedCallback on_changed_{};
};

}  // namespace librecam
