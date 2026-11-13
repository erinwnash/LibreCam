#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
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

#include "librecam/alignment.hpp"
#include "librecam/constraints.hpp"
#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"
#include "view3d/view3d.hpp"
#include "viewer/overlay.hpp"

namespace librecam {

class AlignmentTools;

/// A survey point entry with user-friendly weight, uncertainty, and label.
struct SurveyPointEntry {
  int track_id = 0;
  Vec3 position = Vec3::Zero();
  double sigma = 0.01;  ///< Survey accuracy / standard deviation in world units.
  std::string label;

  [[nodiscard]] double weight() const noexcept {
    return sigma > 1e-9 ? (1.0 / sigma) : 1e9;
  }

  void set_weight(double w) noexcept {
    sigma = w > 1e-9 ? (1.0 / w) : 1e-4;
  }

  [[nodiscard]] SurveyPoint to_survey_point() const noexcept {
    return SurveyPoint{.track_id = track_id, .position = position, .sigma = sigma};
  }

  [[nodiscard]] static SurveyPointEntry from_survey_point(const SurveyPoint& sp,
                                                          std::string_view name = {}) {
    return SurveyPointEntry{
        .track_id = sp.track_id,
        .position = sp.position,
        .sigma = sp.sigma,
        .label = name.empty() ? ("Survey #" + std::to_string(sp.track_id)) : std::string(name),
    };
  }

  bool operator==(const SurveyPointEntry& other) const = default;
};

// ---------------------------------------------------------------------------
// Undoable Commands (Requirement 1: Undoable)
// ---------------------------------------------------------------------------

/// Undoable command for applying world similarity alignment.
class ApplyAlignmentCommand final : public Command {
 public:
  using SyncCallback = std::function<void(bool is_aligned)>;

  ApplyAlignmentCommand(std::vector<FramePose> before_poses, std::vector<FramePose> after_poses,
                        std::vector<PointEntry> before_points, std::vector<PointEntry> after_points,
                        nlohmann::json before_alignment, nlohmann::json after_alignment,
                        nlohmann::json before_history, nlohmann::json after_history,
                        SyncCallback sync_cb = {});

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kNone;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

 private:
  std::vector<FramePose> before_poses_;
  std::vector<FramePose> after_poses_;
  std::vector<PointEntry> before_points_;
  std::vector<PointEntry> after_points_;
  nlohmann::json before_alignment_;
  nlohmann::json after_alignment_;
  nlohmann::json before_history_;
  nlohmann::json after_history_;
  SyncCallback sync_cb_;
};

/// Undoable command for mutating survey points.
class SurveyPointsCommand final : public Command {
 public:
  using ApplyCallback = std::function<void(const std::vector<SurveyPointEntry>&)>;

  SurveyPointsCommand(std::vector<SurveyPointEntry> before, std::vector<SurveyPointEntry> after,
                      ApplyCallback apply_cb);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kNone;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

 private:
  std::vector<SurveyPointEntry> before_;
  std::vector<SurveyPointEntry> after_;
  ApplyCallback apply_cb_;
};

/// Undoable command for dummy placement, modification, and removal.
class DummyPlacementCommand final : public Command {
 public:
  using ApplyCallback = std::function<void(const std::vector<Dummy>&)>;

  DummyPlacementCommand(std::vector<Dummy> before, std::vector<Dummy> after,
                        ApplyCallback apply_cb);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kNone;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

 private:
  std::vector<Dummy> before_;
  std::vector<Dummy> after_;
  ApplyCallback apply_cb_;
};

/// Undoable command for alignment specification edits.
class AlignmentSpecCommand final : public Command {
 public:
  using ApplyCallback = std::function<void(const AlignmentSpec&)>;

  AlignmentSpecCommand(AlignmentSpec before, AlignmentSpec after, ApplyCallback apply_cb);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kNone;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

 private:
  AlignmentSpec before_;
  AlignmentSpec after_;
  ApplyCallback apply_cb_;
};

// ---------------------------------------------------------------------------
// 2D Viewer Overlays (Requirement 1: live feedback in viewer)
// ---------------------------------------------------------------------------

/// 2D Overlay rendering ground plane vanishing line, horizon, ground/origin/axis/scale tags,
/// and projected dummies.
class AlignmentOverlay final : public LibreCam::Overlay {
 public:
  explicit AlignmentOverlay(AlignmentTools* tools);

  [[nodiscard]] std::string id() const override {
    return "alignment";
  }
  [[nodiscard]] std::string title() const override {
    return "World alignment & dummies";
  }

  void draw(const LibreCam::OverlayContext& context,
            std::vector<LibreCam::DrawCommand>& out) const override;

  [[nodiscard]] std::optional<LibreCam::Hit> hitTest(
      const LibreCam::Point2& point, double tolerance_px,
      const LibreCam::OverlayContext& context) const override;

  [[nodiscard]] std::vector<LibreCam::Handle> handlesOf(const std::string& item_id) const override;
  bool dragHandle(const std::string& item_id, const std::string& handle_id,
                  const LibreCam::Point2& to) override;

 private:
  AlignmentTools* tools_ = nullptr;
};

/// 2D Overlay rendering survey point markers and residual vectors.
class SurveyOverlay2D final : public LibreCam::Overlay {
 public:
  explicit SurveyOverlay2D(AlignmentTools* tools);

  [[nodiscard]] std::string id() const override {
    return "survey";
  }
  [[nodiscard]] std::string title() const override {
    return "Survey points";
  }

  void draw(const LibreCam::OverlayContext& context,
            std::vector<LibreCam::DrawCommand>& out) const override;

  [[nodiscard]] std::optional<LibreCam::Hit> hitTest(
      const LibreCam::Point2& point, double tolerance_px,
      const LibreCam::OverlayContext& context) const override;

 private:
  AlignmentTools* tools_ = nullptr;
};

// ---------------------------------------------------------------------------
// AlignmentTools Controller & Model (Chunk 10J)
// ---------------------------------------------------------------------------

class AlignmentTools {
 public:
  using Observer = std::function<void()>;

  AlignmentTools();
  explicit AlignmentTools(Project& project, EditStack* edit_stack = nullptr,
                          View3D* view3d = nullptr,
                          LibreCam::OverlayRegistry* overlay_registry = nullptr);
  ~AlignmentTools();

  AlignmentTools(const AlignmentTools&) = delete;
  AlignmentTools& operator=(const AlignmentTools&) = delete;
  AlignmentTools(AlignmentTools&&) noexcept;
  AlignmentTools& operator=(AlignmentTools&&) noexcept;

  // Binding
  void set_project(Project* project);
  [[nodiscard]] Project* project() const noexcept {
    return project_;
  }

  void set_edit_stack(EditStack* edit_stack) noexcept {
    edit_stack_ = edit_stack;
  }
  [[nodiscard]] EditStack* edit_stack() const noexcept {
    return edit_stack_;
  }

  void set_view_3d(View3D* view3d) noexcept {
    view3d_ = view3d;
  }
  [[nodiscard]] View3D* view_3d() const noexcept {
    return view3d_;
  }

  void set_selection_model(SelectionModel* sel) noexcept {
    selection_model_ = sel;
  }
  [[nodiscard]] SelectionModel* selection_model() const noexcept {
    return selection_model_;
  }

  void set_overlay_registry(LibreCam::OverlayRegistry* registry) noexcept {
    overlay_registry_ = registry;
  }
  [[nodiscard]] LibreCam::OverlayRegistry* overlay_registry() const noexcept {
    return overlay_registry_;
  }

  void set_current_frame(int frame);
  [[nodiscard]] int current_frame() const noexcept {
    return current_frame_;
  }

  void load_from_project();
  void sync_views();

  // -------------------------------------------------------------------------
  // Goal: Set ground, origin, scale from points
  // -------------------------------------------------------------------------
  [[nodiscard]] const AlignmentSpec& spec() const noexcept {
    return spec_;
  }
  void set_spec(AlignmentSpec spec);
  void clear_spec();

  void set_ground_tracks(std::vector<int> tracks);
  void add_ground_track(int track_id);
  void remove_ground_track(int track_id);
  bool set_ground_from_selection();

  void set_origin_track(std::optional<int> track_id);
  bool set_origin_from_selection();

  void set_x_axis_tracks(std::optional<std::pair<int, int>> tracks);
  void set_x_axis_tracks(int track_a, int track_b);
  bool set_x_axis_from_selection();

  void set_scale(int track_a, int track_b, double distance);
  void clear_scale();
  bool set_scale_from_selection(double distance);

  [[nodiscard]] Result<Similarity> compute_alignment() const;
  [[nodiscard]] bool can_align() const;

  void set_preview_enabled(bool enabled);
  [[nodiscard]] bool is_preview_enabled() const noexcept {
    return preview_enabled_;
  }
  [[nodiscard]] std::optional<Similarity> preview_similarity() const;

  Status apply_alignment();
  Status reset_alignment();
  [[nodiscard]] bool is_aligned() const;
  [[nodiscard]] std::vector<Similarity> history() const;

  // -------------------------------------------------------------------------
  // Goal: Survey point entry and weights
  // -------------------------------------------------------------------------
  [[nodiscard]] const std::vector<SurveyPointEntry>& survey_points() const noexcept {
    return survey_points_;
  }
  [[nodiscard]] const SurveyPointEntry* find_survey_point(int track_id) const noexcept;

  Status add_survey_point(int track_id, const Vec3& position, double sigma = 0.01,
                          std::string_view label = {});
  Status add_survey_point_with_weight(int track_id, const Vec3& position, double weight,
                                      std::string_view label = {});
  Status add_survey_point_from_track(int track_id, double sigma = 0.01);
  Status update_survey_point_position(int track_id, const Vec3& position);
  Status update_survey_point_sigma(int track_id, double sigma);
  Status update_survey_point_weight(int track_id, double weight);
  Status remove_survey_point(int track_id);
  Status clear_survey_points();
  Status set_survey_points(const std::vector<SurveyPointEntry>& points);

  [[nodiscard]] Result<Similarity> compute_alignment_from_survey() const;
  Status apply_alignment_from_survey();

  // -------------------------------------------------------------------------
  // Goal: Dummy placement
  // -------------------------------------------------------------------------
  [[nodiscard]] const std::vector<Dummy>& dummies() const noexcept {
    return dummies_;
  }
  [[nodiscard]] const Dummy* find_dummy(std::string_view name) const noexcept;

  Status add_dummy(Dummy dummy);
  Status place_dummy(std::string name, std::string kind, const Vec3& position,
                     const Vec3& size = Vec3::Ones());
  Status place_dummy_at_track(std::string name, std::string kind, int track_id,
                              const Vec3& size = Vec3::Ones());
  Status place_dummy_on_ground(std::string name, std::string kind, double x, double z,
                               const Vec3& size = Vec3::Ones());
  Status update_dummy(Dummy dummy);
  Status update_dummy_pose(std::string_view name, const Sophus::SE3d& pose);
  Status update_dummy_size(std::string_view name, const Vec3& size);
  Status remove_dummy(std::string_view name);
  Status clear_dummies();
  Status set_dummies(const std::vector<Dummy>& dummies);

  // -------------------------------------------------------------------------
  // Requirement 1: Live feedback in 3D and viewer
  // -------------------------------------------------------------------------
  [[nodiscard]] std::vector<LineSegment3D> generate_preview_3d_lines() const;
  [[nodiscard]] std::vector<LineSegment3D> generate_survey_3d_lines() const;
  [[nodiscard]] std::vector<LineSegment3D> generate_all_3d_lines() const;

  bool compute_horizon_parameters(int frame, double& out_y, double& out_roll) const;

  void sync_to_view_3d(View3D& view3d) const;
  void register_with_overlay_registry(LibreCam::OverlayRegistry& registry);
  void update_overlays(int frame);

  // Observers
  void add_observer(Observer obs);
  void notify_observers();

  // Panel Registry
  static constexpr const char* kPanelId = "alignment";
  [[nodiscard]] static LibreCam::PanelRegistry::Descriptor descriptor();

 private:
  void save_survey_points_to_project();
  void load_survey_points_from_project();
  [[nodiscard]] std::optional<Vec3> solved_point_pos(int track_id) const;
  [[nodiscard]] std::vector<int> get_selected_track_ids() const;

  Project* project_ = nullptr;
  EditStack* edit_stack_ = nullptr;
  View3D* view3d_ = nullptr;
  SelectionModel* selection_model_ = nullptr;
  LibreCam::OverlayRegistry* overlay_registry_ = nullptr;

  AlignmentSpec spec_;
  bool preview_enabled_ = true;
  std::vector<SurveyPointEntry> survey_points_;
  std::vector<Dummy> dummies_;
  int current_frame_ = 0;

  std::vector<Observer> observers_;
};

}  // namespace librecam
