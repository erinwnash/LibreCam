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

#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"

namespace librecam {

/// Semantic kind of curve managed by the editor.
enum class CurveKind : std::uint8_t {
  kCameraPosX = 0,
  kCameraPosY = 1,
  kCameraPosZ = 2,
  kCameraRotX = 3,
  kCameraRotY = 4,
  kCameraRotZ = 5,
  kFocal = 6,
  kDistortionK1 = 7,
  kDistortionK2 = 8,
  kTrackerX = 9,
  kTrackerY = 10,
  kDeviation = 11,
  kCustom = 12,
};

/// A single sample point on an animation/parameter curve.
struct CurvePoint {
  int frame = 0;
  double value = 0.0;
  bool selected = false;
  bool is_keyframe = true;

  bool operator==(const CurvePoint& other) const = default;
};

/// Reference to a selected point across curve channels.
struct SelectedPointRef {
  int curve_id = 0;
  int frame = 0;
  double value = 0.0;

  bool operator==(const SelectedPointRef& other) const = default;
};

/// An individual curve channel (e.g. Camera Translation X, Tracker 42 U, Focal Length).
struct CurveChannel {
  int id = 0;
  int source_id = -1;  ///< Associated tracker id, frame id, or -1 for global/camera.
  std::string name;
  CurveKind kind = CurveKind::kCustom;
  std::string unit;   ///< e.g. "px", "mm", "deg", "m".
  std::string color;  ///< Hex color token.
  bool visible = true;
  bool locked = false;

  std::vector<CurvePoint> points;

  // Cached bounds for fast interactive queries and display scaling.
  mutable bool bounds_dirty = true;
  mutable double cached_min_val = 0.0;
  mutable double cached_max_val = 0.0;
  mutable int cached_min_frame = 0;
  mutable int cached_max_frame = 0;

  void mark_bounds_dirty() noexcept {
    bounds_dirty = true;
  }
  void update_bounds() const noexcept;

  [[nodiscard]] bool empty() const noexcept {
    return points.empty();
  }
  [[nodiscard]] std::size_t size() const noexcept {
    return points.size();
  }
  [[nodiscard]] int min_frame() const noexcept;
  [[nodiscard]] int max_frame() const noexcept;
  [[nodiscard]] double min_value() const noexcept;
  [[nodiscard]] double max_value() const noexcept;

  [[nodiscard]] const CurvePoint* point_at_frame(int frame) const noexcept;
  [[nodiscard]] CurvePoint* mutable_point_at_frame(int frame) noexcept;
  [[nodiscard]] std::optional<double> evaluate(double frame) const noexcept;
  [[nodiscard]] std::size_t lower_bound_index(int frame) const noexcept;
};

/// A single evaluated frame sample along the deviation overlay curve.
struct DeviationPoint {
  int frame = 0;
  double deviation_px = 0.0;
  bool flagged = false;  ///< True when deviation exceeds threshold.

  bool operator==(const DeviationPoint& other) const = default;
};

/// Reprojection or trajectory deviation overlay alongside editable curves.
struct DeviationOverlay {
  std::string name = "Reprojection Deviation";
  std::vector<DeviationPoint> points;
  double threshold_px = 3.0;
  bool visible = true;
  double max_deviation_px = 0.0;
  double avg_deviation_px = 0.0;
  double rms_deviation_px = 0.0;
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
  void recompute_stats() noexcept;
};

/// Viewport definition for display decimation/LOD.
struct CurveViewport {
  double min_frame = 0.0;
  double max_frame = 100.0;
  double min_value = 0.0;
  double max_value = 1.0;
  int pixel_width = 800;
  int pixel_height = 400;

  [[nodiscard]] bool contains(double frame, double value) const noexcept {
    return frame >= min_frame && frame <= max_frame && value >= min_value && value <= max_value;
  }
};

/// Decimated point envelope for high-performance interactive 5,000-frame rendering.
struct DisplaySample {
  int frame = 0;
  double value = 0.0;
  double min_val = 0.0;  ///< Min envelope in pixel bin.
  double max_val = 0.0;  ///< Max envelope in pixel bin.
  bool has_keyframe = false;
  bool has_selection = false;
};

/// How outlier filtering handles samples that exceed deviation threshold.
enum class OutlierMode : std::uint8_t {
  kClamp = 0,
  kInterpolate = 1,
  kRemove = 2,
};

/// Reversible edit command for curve modifications (Requirement 2).
class CurveEditCommand final : public Command {
 public:
  struct Delta {
    int curve_id = 0;
    int frame = 0;
    double before_val = 0.0;
    double after_val = 0.0;

    bool operator==(const Delta& other) const = default;
  };

  using ApplyFn = std::function<void(const std::vector<Delta>& deltas, bool undo)>;

  CurveEditCommand(std::string description, std::vector<Delta> deltas, ApplyFn apply_fn,
                   int target_curve_id = -1, bool is_drag = false);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kNone;
  }
  [[nodiscard]] int target() const noexcept override {
    return target_curve_id_;
  }

  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

  [[nodiscard]] bool mergeable_with(const Command& other) const override;
  void absorb(const Command& other) override;

  [[nodiscard]] std::size_t byte_cost() const noexcept override;
  [[nodiscard]] const std::string& description() const noexcept {
    return description_;
  }
  [[nodiscard]] const std::vector<Delta>& deltas() const noexcept {
    return deltas_;
  }
  [[nodiscard]] bool is_drag() const noexcept {
    return is_drag_;
  }

 private:
  std::string description_;
  std::vector<Delta> deltas_;
  ApplyFn apply_fn_;
  int target_curve_id_{-1};
  bool is_drag_{false};
};

/// General curve editor panel controller and model (Chunk S10 10D).
/// Supports camera path, focal length, distortion, and tracker curves with:
/// - Select, drag, smooth, filter, and overlay deviation.
/// - Interactive handling of 5,000+ frame curves.
/// - Fully undoable command-based edits with drag folding.
class CurveEditor {
 public:
  static constexpr std::string_view kPanelId = "curveEditor";
  [[nodiscard]] static LibreCam::PanelRegistry::Descriptor descriptor();

  explicit CurveEditor(Project* project = nullptr, EditStack* edit_stack = nullptr,
                       SelectionModel* selection = nullptr);
  ~CurveEditor();

  CurveEditor(const CurveEditor&) = delete;
  CurveEditor& operator=(const CurveEditor&) = delete;
  CurveEditor(CurveEditor&&) noexcept;
  CurveEditor& operator=(CurveEditor&&) noexcept;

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
  }
  [[nodiscard]] EditStack* edit_stack() noexcept {
    return edit_stack_;
  }
  void set_selection_model(SelectionModel* selection);

  void load_from_project(const Project& project);
  void sync_to_project(Project& project) const;

  // ---- Channels Management ----
  int add_channel(CurveChannel channel);
  bool remove_channel(int curve_id);
  [[nodiscard]] bool has_channel(int curve_id) const noexcept;
  [[nodiscard]] const CurveChannel* find_channel(int curve_id) const noexcept;
  [[nodiscard]] CurveChannel* find_channel_mut(int curve_id) noexcept;
  [[nodiscard]] const std::vector<CurveChannel>& channels() const noexcept {
    return channels_;
  }
  [[nodiscard]] std::size_t channel_count() const noexcept {
    return channels_.size();
  }
  void clear_channels();

  void set_channel_visible(int curve_id, bool visible);
  void set_channel_locked(int curve_id, bool locked);
  [[nodiscard]] bool is_channel_visible(int curve_id) const;
  [[nodiscard]] bool is_channel_locked(int curve_id) const;

  // Active channel
  void set_active_channel(int curve_id);
  [[nodiscard]] std::optional<int> active_channel_id() const noexcept {
    return active_channel_id_;
  }

  // Channel queries by kind
  [[nodiscard]] std::vector<int> channels_of_kind(CurveKind kind) const;
  [[nodiscard]] std::optional<int> find_channel_by_kind_and_source(CurveKind kind,
                                                                   int source_id = -1) const;

  // ---- Selection ----
  void select_point(int curve_id, int frame, bool extend = false);
  void deselect_point(int curve_id, int frame);
  void select_range(int min_frame, int max_frame, std::optional<int> curve_id = std::nullopt,
                    bool extend = false);
  void box_select(double min_frame, double min_val, double max_frame, double max_val,
                  std::optional<int> curve_id = std::nullopt, bool extend = false);
  void select_all(std::optional<int> curve_id = std::nullopt);
  void clear_selection();
  void invert_selection(std::optional<int> curve_id = std::nullopt);

  [[nodiscard]] bool is_point_selected(int curve_id, int frame) const;
  [[nodiscard]] std::vector<SelectedPointRef> selected_points() const;
  [[nodiscard]] std::size_t selected_point_count() const;
  [[nodiscard]] bool has_selection() const;

  // ---- Dragging ----
  /// Drags all currently selected points by frame_delta and value_delta. Undoable.
  bool drag_selected(int frame_delta, double value_delta);

  /// Drags a single point, optionally with falloff frames (smooth cosine bump). Undoable.
  bool drag_point(int curve_id, int frame, double new_value, int falloff_frames = 0);

  /// Interactive drag session (collapses continuous dragging into a single undo step).
  void begin_drag();
  bool drag_to(int frame_delta, double value_delta);
  void end_drag();
  [[nodiscard]] bool is_dragging() const noexcept {
    return dragging_;
  }

  // ---- Direct Point Modification ----
  bool set_point_value(int curve_id, int frame, double new_value);
  bool insert_point(int curve_id, int frame, double value, bool is_keyframe = true);
  bool remove_point(int curve_id, int frame);
  bool delete_selected_points();

  // ---- Smoothing ----
  /// Smooths curve within [min_frame, max_frame] (or whole curve if unset).
  /// Uses window_size and strength (0.0 to 1.0). Endpoints use odd-reflection. Undoable.
  bool smooth_curve(int curve_id, int window_size = 5, double strength = 1.0,
                    std::optional<int> min_frame = std::nullopt,
                    std::optional<int> max_frame = std::nullopt);
  bool smooth_selected(int window_size = 5, double strength = 1.0);
  bool smooth_all_visible(int window_size = 5, double strength = 1.0);

  // ---- Filtering ----
  /// Gaussian low-pass filter over curve or range. Undoable.
  bool filter_curve(int curve_id, double strength, std::optional<int> min_frame = std::nullopt,
                    std::optional<int> max_frame = std::nullopt);
  bool filter_selected(double strength);
  bool filter_all_visible(double strength);

  /// Outlier filter: clamps or replaces points exceeding deviation threshold with interpolated
  /// neighbors.
  bool filter_outliers(int curve_id, double threshold,
                       OutlierMode mode = OutlierMode::kInterpolate);

  // ---- Overlay Deviation ----
  void set_deviation_overlay(DeviationOverlay overlay);
  void clear_deviation_overlay();
  [[nodiscard]] const DeviationOverlay& deviation_overlay() const noexcept {
    return deviation_overlay_;
  }
  [[nodiscard]] DeviationOverlay& deviation_overlay_mut() noexcept {
    return deviation_overlay_;
  }
  void set_deviation_overlay_visible(bool visible) noexcept {
    deviation_overlay_.visible = visible;
  }
  [[nodiscard]] bool is_deviation_overlay_visible() const noexcept {
    return deviation_overlay_.visible;
  }
  void set_deviation_threshold(double threshold_px);
  [[nodiscard]] double deviation_threshold() const noexcept {
    return deviation_overlay_.threshold_px;
  }
  [[nodiscard]] bool is_frame_deviation_flagged(int frame) const;
  [[nodiscard]] double deviation_at_frame(int frame) const;

  /// Recomputes deviation overlay directly from Project's solved camera path and trackers.
  void update_deviation_from_project();

  /// Smooths only regions where deviation is flagged.
  bool smooth_flagged_regions(int curve_id, int window_size = 5, double strength = 1.0);

  // ---- 5,000-Frame Performance & Display Decimation ----
  /// Samples a 5,000-frame curve for display into an envelope / decimated sample buffer in
  /// sub-millisecond time.
  [[nodiscard]] std::vector<DisplaySample> sample_for_viewport(int curve_id,
                                                               const CurveViewport& viewport) const;

  // ---- Current Frame Scrubbing & Selection Sync ----
  void scrub_to_frame(int frame);
  [[nodiscard]] int current_frame() const noexcept {
    return current_frame_;
  }

  using FrameChangedCallback = std::function<void(int frame)>;
  void set_on_frame_changed(FrameChangedCallback cb) {
    on_frame_changed_ = std::move(cb);
  }

  // ---- Change Notification ----
  using CurvesChangedCallback = std::function<void()>;
  void set_on_curves_changed(CurvesChangedCallback cb) {
    on_curves_changed_ = std::move(cb);
  }

 private:
  void push_command(std::unique_ptr<CurveEditCommand> cmd);
  void notify_curves_changed();
  void sync_point_to_project(int curve_id, int frame, double val);
  void apply_deltas_internal(const std::vector<CurveEditCommand::Delta>& deltas, bool undo);

  Project* project_{nullptr};
  EditStack* edit_stack_{nullptr};
  SelectionModel* selection_{nullptr};

  std::vector<CurveChannel> channels_;
  std::optional<int> active_channel_id_{std::nullopt};
  int next_channel_id_{1};

  DeviationOverlay deviation_overlay_;
  int current_frame_{0};

  bool dragging_{false};
  int drag_target_curve_{-1};
  std::vector<CurveEditCommand::Delta> drag_initial_deltas_;

  FrameChangedCallback on_frame_changed_;
  CurvesChangedCallback on_curves_changed_;
  bool updating_from_selection_{false};
};

}  // namespace librecam
