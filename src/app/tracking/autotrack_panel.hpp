#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "jobs/job_system.hpp"
#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/track/autotrack.hpp"
#include "librecam/track/driver.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"
#include "viewer/overlay.hpp"

namespace librecam {

using track::AutotrackOptions;
using track::AutotrackRegion;
using track::AutotrackReport;
using track::AutotrackSettings;
using track::DriverOptions;
using track::GrayImage;
using track::RegionKind;

/// Built-in presets for common autotracking situations (Requirement 2).
enum class AutotrackPresetKind : std::uint8_t {
  kDefault = 0,      ///< Balanced general-purpose settings.
  kFastPreview = 1,  ///< Coarse downscaled search for quick iteration.
  kDense = 2,        ///< High point density for 3D reconstruction / SfM.
  kFastMotion = 3,   ///< Large displacement search window for rapid camera moves.
  kSlowSubtle = 4,   ///< Fine search window and high retention for gentle motion.
  kLowTexture = 5,   ///< High sensitivity for flat or low-contrast plates.
};

/// Preset specification with sensible defaults.
struct AutotrackPreset {
  AutotrackPresetKind kind = AutotrackPresetKind::kDefault;
  std::string name;
  std::string description;
  AutotrackSettings settings;
};

[[nodiscard]] std::vector<AutotrackPreset> built_in_presets();
[[nodiscard]] AutotrackPreset get_preset(AutotrackPresetKind kind);
[[nodiscard]] Result<AutotrackPreset> find_preset(std::string_view name);

/// Mode determining which project trackers participate as manual anchors in autotracking.
enum class ManualHandoffMode : std::uint8_t {
  kAllProjectTrackers = 0,  ///< All trackers in the project serve as manual anchors.
  kSelectedTrackers = 1,    ///< Only trackers selected in SelectionModel participate.
  kExplicitList = 2,        ///< Only trackers in an explicit list of IDs participate.
  kNone = 3,                ///< No manual tracks are handed off; purely automated detection.
};

/// Spline matte model supporting keyframed control points and interpolation (Requirement 1).
class SplineMatte {
 public:
  SplineMatte() = default;

  [[nodiscard]] bool empty() const noexcept {
    return spline_keys_.empty();
  }
  void clear() noexcept {
    spline_keys_.clear();
  }

  [[nodiscard]] std::size_t keyframe_count() const noexcept {
    return spline_keys_.size();
  }
  [[nodiscard]] std::vector<int> keyframes() const;
  [[nodiscard]] bool has_keyframe(int frame) const noexcept;

  void set_keyframe(int frame, std::vector<Vec2> points);
  bool remove_keyframe(int frame);

  [[nodiscard]] const std::vector<Vec2>* keyframe_points(int frame) const;
  [[nodiscard]] std::vector<Vec2> control_points_at(int frame) const;

  [[nodiscard]] std::vector<Vec2> outline(int frame, int segments_per_span = 12) const;
  [[nodiscard]] bool contains(int frame, const Vec2& point) const;

  [[nodiscard]] std::size_t point_count() const noexcept;

  // Keyframe point editing operations
  void set_point(int frame, std::size_t point_index, const Vec2& position);
  void add_point(const Vec2& position);
  void insert_point(std::size_t index, const Vec2& position);
  bool remove_point(std::size_t index);
  void translate_at(int frame, const Vec2& delta);
  void scale_at(int frame, const Vec2& center, double scale_x, double scale_y);

  [[nodiscard]] const std::map<int, std::vector<Vec2>>& keys() const noexcept {
    return spline_keys_;
  }
  void set_keys(std::map<int, std::vector<Vec2>> keys) {
    spline_keys_ = std::move(keys);
  }

 private:
  std::map<int, std::vector<Vec2>> spline_keys_;
};

/// Rich representation of an autotracking region in the panel.
class AutotrackRegionModel {
 public:
  AutotrackRegionModel(int id, RegionKind kind, std::string name);

  [[nodiscard]] int id() const noexcept {
    return id_;
  }
  [[nodiscard]] RegionKind kind() const noexcept {
    return kind_;
  }
  void set_kind(RegionKind kind) noexcept {
    kind_ = kind;
  }

  [[nodiscard]] const std::string& name() const noexcept {
    return name_;
  }
  void set_name(std::string name) {
    name_ = std::move(name);
  }

  [[nodiscard]] int point_group() const noexcept {
    return point_group_;
  }
  void set_point_group(int group) noexcept {
    point_group_ = group;
  }

  [[nodiscard]] bool enabled() const noexcept {
    return enabled_;
  }
  void set_enabled(bool enabled) noexcept {
    enabled_ = enabled;
  }

  [[nodiscard]] const std::vector<FrameRange>& disabled_ranges() const noexcept {
    return disabled_ranges_;
  }
  void set_disabled_ranges(std::vector<FrameRange> ranges) {
    disabled_ranges_ = std::move(ranges);
  }
  void add_disabled_range(FrameRange range) {
    disabled_ranges_.push_back(range);
  }

  [[nodiscard]] const AutotrackSettings& settings() const noexcept {
    return settings_;
  }
  [[nodiscard]] AutotrackSettings& settings() noexcept {
    return settings_;
  }
  void set_settings(const AutotrackSettings& s) noexcept {
    settings_ = s;
  }

  [[nodiscard]] const std::vector<GrayImage>& mattes() const noexcept {
    return mattes_;
  }
  void set_mattes(std::vector<GrayImage> mattes) {
    mattes_ = std::move(mattes);
  }

  [[nodiscard]] const SplineMatte& spline() const noexcept {
    return spline_;
  }
  [[nodiscard]] SplineMatte& spline_mut() noexcept {
    return spline_;
  }
  void set_spline(SplineMatte spline) {
    spline_ = std::move(spline);
  }

  void apply_preset(AutotrackPresetKind kind);
  bool apply_preset(std::string_view name);

  [[nodiscard]] bool contains(int frame, const Vec2& position) const;
  [[nodiscard]] AutotrackRegion to_core_region() const;

 private:
  int id_ = 0;
  RegionKind kind_ = RegionKind::kWholeFrame;
  std::string name_;
  int point_group_ = 0;
  bool enabled_ = true;
  std::vector<FrameRange> disabled_ranges_;
  AutotrackSettings settings_;
  std::vector<GrayImage> mattes_;
  SplineMatte spline_;
};

/// Undoable command for adding a region.
class AutotrackAddRegionCommand final : public Command {
 public:
  AutotrackAddRegionCommand(AutotrackRegionModel region,
                            std::function<void(AutotrackRegionModel)> do_fn,
                            std::function<void(int)> undo_fn);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kNone;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

 private:
  AutotrackRegionModel region_;
  std::function<void(AutotrackRegionModel)> do_fn_;
  std::function<void(int)> undo_fn_;
};

/// Undoable command for committing autotracked tracks into Project.
class AutotrackCommitCommand final : public Command {
 public:
  AutotrackCommitCommand(std::vector<Tracker> added_trackers, SelectionModel* selection = nullptr);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kTrackDrag;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

  [[nodiscard]] const std::vector<Tracker>& added_trackers() const noexcept {
    return added_trackers_;
  }

 private:
  std::vector<Tracker> added_trackers_;
  SelectionModel* selection_{nullptr};
};

/// Undoable command for modifying spline keyframes.
class SplineEditCommand final : public Command {
 public:
  SplineEditCommand(int region_id, std::map<int, std::vector<Vec2>> before_keys,
                    std::map<int, std::vector<Vec2>> after_keys,
                    std::function<void(int, std::map<int, std::vector<Vec2>>)> apply_fn);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kNone;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

 private:
  int region_id_ = 0;
  std::map<int, std::vector<Vec2>> before_keys_;
  std::map<int, std::vector<Vec2>> after_keys_;
  std::function<void(int, std::map<int, std::vector<Vec2>>)> apply_fn_;
};

class AutotrackPanel;

/// Viewer overlay presenting spline matte contour and interactive control point handles.
class SplineMatteOverlay final : public LibreCam::Overlay {
 public:
  explicit SplineMatteOverlay(AutotrackPanel& panel);

  [[nodiscard]] std::string id() const override {
    return "spline_matte";
  }
  [[nodiscard]] std::string title() const override {
    return "Spline Matte";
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
  AutotrackPanel& panel_;
};

/// Controller and data model for the autotracking panel.
class AutotrackPanel {
 public:
  explicit AutotrackPanel(Project& project, EditStack* edit_stack = nullptr,
                          SelectionModel* selection = nullptr,
                          LibreCam::JobSystem* job_system = nullptr);
  ~AutotrackPanel();

  AutotrackPanel(const AutotrackPanel&) = delete;
  AutotrackPanel& operator=(const AutotrackPanel&) = delete;
  AutotrackPanel(AutotrackPanel&&) noexcept;
  AutotrackPanel& operator=(AutotrackPanel&&) noexcept;

  // ---- Frame Source & Current State ----
  void set_frames(std::span<const GrayImage> frames) noexcept {
    frames_ = frames;
  }
  [[nodiscard]] std::span<const GrayImage> frames() const noexcept {
    return frames_;
  }
  [[nodiscard]] bool has_frames() const noexcept {
    return !frames_.empty();
  }

  void set_current_frame(int frame) noexcept {
    current_frame_ = frame;
  }
  [[nodiscard]] int current_frame() const noexcept {
    return current_frame_;
  }

  void set_seed(unsigned seed) noexcept {
    seed_ = seed;
  }
  [[nodiscard]] unsigned seed() const noexcept {
    return seed_;
  }

  void set_driver_options(const DriverOptions& driver) noexcept {
    driver_options_ = driver;
  }
  [[nodiscard]] const DriverOptions& driver_options() const noexcept {
    return driver_options_;
  }

  // ---- Region Management ----
  int add_region(RegionKind kind, std::string name = "");
  int add_whole_frame_region(std::string name = "Whole Frame");
  int add_matte_sequence_region(std::vector<GrayImage> mattes, std::string name = "Matte Sequence");
  int add_spline_region(std::string name = "Spline Matte");

  bool remove_region(int id);
  void clear_regions();

  [[nodiscard]] std::size_t region_count() const noexcept {
    return regions_.size();
  }
  [[nodiscard]] const std::vector<AutotrackRegionModel>& regions() const noexcept {
    return regions_;
  }
  [[nodiscard]] const AutotrackRegionModel* find_region(int id) const noexcept;
  [[nodiscard]] AutotrackRegionModel* find_region_mut(int id) noexcept;

  [[nodiscard]] int active_region_id() const noexcept {
    return active_region_id_;
  }
  bool set_active_region_id(int id) noexcept;
  [[nodiscard]] AutotrackRegionModel* active_region() noexcept;
  [[nodiscard]] const AutotrackRegionModel* active_region() const noexcept;

  // ---- Presets ----
  bool apply_preset_to_region(int region_id, AutotrackPresetKind kind);
  bool apply_preset_to_region(int region_id, std::string_view preset_name);
  bool apply_preset_to_active_region(AutotrackPresetKind kind);
  bool apply_preset_to_active_region(std::string_view preset_name);

  // ---- Manual & Auto Handoff ----
  void set_manual_handoff_mode(ManualHandoffMode mode) noexcept {
    handoff_mode_ = mode;
  }
  [[nodiscard]] ManualHandoffMode manual_handoff_mode() const noexcept {
    return handoff_mode_;
  }

  void set_manual_tracker_ids(std::vector<int> ids) {
    manual_tracker_ids_ = std::move(ids);
  }
  [[nodiscard]] const std::vector<int>& manual_tracker_ids() const noexcept {
    return manual_tracker_ids_;
  }

  [[nodiscard]] std::vector<Tracker> collect_manual_trackers() const;

  bool promote_to_manual(int tracker_id);
  int promote_all_to_manual();

  [[nodiscard]] bool is_manual_tracker(int tracker_id) const;
  [[nodiscard]] bool is_auto_tracker(int tracker_id) const;
  [[nodiscard]] const std::vector<int>& recent_auto_tracker_ids() const noexcept {
    return recent_auto_tracker_ids_;
  }

  void disable_tracker_range(int tracker_id, FrameRange range);
  void enable_tracker_range(int tracker_id, FrameRange range);

  // ---- Execution ----
  void set_progress_callback(std::function<void(int frame, int total_frames, int trackers)> cb) {
    progress_callback_ = std::move(cb);
  }

  [[nodiscard]] Result<AutotrackReport> run_sync(std::span<const GrayImage> frames);
  [[nodiscard]] Result<AutotrackReport> run_sync() {
    return run_sync(frames_);
  }

  [[nodiscard]] std::optional<LibreCam::JobId> run_async(std::span<const GrayImage> frames);
  [[nodiscard]] std::optional<LibreCam::JobId> run_async() {
    return run_async(frames_);
  }

  void stop() noexcept;
  void cancel() noexcept {
    stop();
  }
  [[nodiscard]] bool is_running() const noexcept {
    return is_running_.load();
  }
  void wait();

  [[nodiscard]] const std::optional<AutotrackReport>& last_report() const noexcept {
    return last_report_;
  }

  void set_auto_commit(bool enable) noexcept {
    auto_commit_ = enable;
  }
  [[nodiscard]] bool auto_commit() const noexcept {
    return auto_commit_;
  }

  bool commit_report_to_project(const AutotrackReport& report);

  // ---- Overlay Creation ----
  [[nodiscard]] std::unique_ptr<LibreCam::Overlay> create_spline_overlay();

  // ---- Accessors ----
  [[nodiscard]] const Project& project() const noexcept {
    return project_;
  }
  [[nodiscard]] Project& project() noexcept {
    return project_;
  }

 private:
  [[nodiscard]] std::vector<AutotrackRegion> build_core_regions() const;
  [[nodiscard]] int next_available_tracker_id() const;

  Project& project_;
  EditStack* edit_stack_{nullptr};
  SelectionModel* selection_{nullptr};
  LibreCam::JobSystem* job_system_{nullptr};

  std::span<const GrayImage> frames_;
  int current_frame_ = 0;
  unsigned seed_ = 0;
  DriverOptions driver_options_;

  std::vector<AutotrackRegionModel> regions_;
  int next_region_id_ = 1;
  int active_region_id_ = -1;

  ManualHandoffMode handoff_mode_ = ManualHandoffMode::kAllProjectTrackers;
  std::vector<int> manual_tracker_ids_;
  std::vector<int> recent_auto_tracker_ids_;

  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> is_running_{false};
  std::optional<LibreCam::JobId> active_job_id_{std::nullopt};
  std::optional<AutotrackReport> last_report_{std::nullopt};
  bool auto_commit_ = true;

  std::function<void(int frame, int total_frames, int trackers)> progress_callback_;
};

inline constexpr const char* kAutotrackPanelId = "autotrack";

[[nodiscard]] inline LibreCam::PanelRegistry::Descriptor autotrack_panel_descriptor() {
  return LibreCam::PanelRegistry::Descriptor{.id = kAutotrackPanelId, .name = "Autotrack"};
}

}  // namespace librecam

namespace LibreCam {  // NOLINT(readability-identifier-naming)
using librecam::AutotrackAddRegionCommand;
using librecam::AutotrackCommitCommand;
using librecam::AutotrackPanel;
using librecam::AutotrackPreset;
using librecam::AutotrackPresetKind;
using librecam::AutotrackRegionModel;
using librecam::ManualHandoffMode;
using librecam::SplineEditCommand;
using librecam::SplineMatte;
using librecam::SplineMatteOverlay;
}  // namespace LibreCam
