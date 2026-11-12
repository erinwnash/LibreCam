#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "librecam/camera_model.hpp"
#include "librecam/filmback.hpp"
#include "librecam/geometry.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/param_state.hpp"
#include "librecam/prior.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"
#include "props/properties_panel.hpp"
#include "theme/tokens.hpp"

namespace librecam {

/// Standard filmback format preset.
struct FormatPreset {
  std::string name;
  double width_mm = 0.0;
  double height_mm = 0.0;
  double aspect_ratio = 0.0;
  std::string description;
};

/// Pixel aspect ratio preset.
struct PixelAspectPreset {
  std::string name;
  double ratio = 1.0;
  std::string description;
};

/// Lens parameter specification with state and badge.
struct CameraLensParam {
  std::string name;
  std::string unit;
  double value = 0.0;
  double default_value = 0.0;
  double min_value = -1.0;
  double max_value = 1.0;
  ParamPreset preset = ParamPreset::kFixed;
  bool is_estimated = false;
  std::optional<PropertyBadge> badge;

  [[nodiscard]] bool operator==(const CameraLensParam& other) const = default;
};

/// Summary of a single parameter before solve.
struct SolveFieldSummary {
  std::string name;
  std::string value_string;
  ParamPreset preset = ParamPreset::kUnknown;
  bool is_known = false;
  bool is_derived = false;
  std::string status_description;
};

/// Solve readiness and preflight report.
/// Requirement 1: Filmback and lens entered before solve when known, prominently; unknown never
/// blocks.
struct SolvePreflightReport {
  bool can_solve = true;    ///< Unknown never blocks. Only invalid dimensions (<=0) block solve.
  bool is_blocked = false;  ///< True only if fatal blocker exists (e.g. invalid image dimensions).
  std::string prominent_summary;  ///< Prominently displayed preflight summary before solve.
  std::vector<SolveFieldSummary> fields;
  int known_count = 0;
  int fine_adjust_count = 0;
  int unknown_count = 0;
  std::vector<std::string> notices;
};

/// Full snapshot of camera setup state (used for serialization, restore, and undo/redo).
struct CameraSetupState {
  int image_width = 1920;
  int image_height = 1080;

  // Filmback
  double filmback_width_mm = 36.0;
  double filmback_height_mm = 24.0;
  ParamPreset filmback_preset = ParamPreset::kFixed;
  FilmbackState filmback_source_state = FilmbackState::kEstimated;
  std::string filmback_source = "Full Frame 35mm";
  std::string format_preset_name = "Full Frame 35mm";

  // Focal & Optics
  double focal_length_mm = 50.0;
  ParamPreset focal_preset = ParamPreset::kFixed;
  bool focal_is_estimated = true;
  std::string focal_source = "Default 50mm";

  // Pixel aspect
  double pixel_aspect = 1.0;
  ParamPreset pixel_aspect_preset = ParamPreset::kFixed;
  bool pixel_aspect_is_estimated = false;
  std::string pixel_aspect_preset_name = "Square (1.0)";

  // Principal point / lens centre
  double principal_point_x = 960.0;
  double principal_point_y = 540.0;
  ParamPreset principal_point_preset = ParamPreset::kFixed;
  bool principal_point_is_estimated = false;

  // Lens model & parameters
  std::string lens_model = "pinhole";
  ParamPreset lens_model_preset = ParamPreset::kFixed;
  bool lens_model_is_estimated = false;
  std::vector<CameraLensParam> lens_params;
  double squeeze = 1.0;
  ParamPreset squeeze_preset = ParamPreset::kFixed;

  bool operator==(const CameraSetupState& other) const = default;
};

/// Undoable command for modifying camera setup in a project.
class CameraSetupCommand final : public Command {
 public:
  CameraSetupCommand(CameraSetupState before, CameraSetupState after,
                     std::function<void(const CameraSetupState&)> apply_fn);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kNone;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

  [[nodiscard]] const CameraSetupState& before() const noexcept {
    return before_;
  }
  [[nodiscard]] const CameraSetupState& after() const noexcept {
    return after_;
  }

 private:
  CameraSetupState before_;
  CameraSetupState after_;
  std::function<void(const CameraSetupState&)> apply_fn_;
};

/// Camera Setup Panel controller/model (Chunk S10 10A).
/// Plain C++ with no Qt so it is tested headless.
class CameraPanel {
 public:
  static constexpr const char* kPanelId = "camera";

  CameraPanel();
  explicit CameraPanel(Project& project, EditStack* edit_stack = nullptr);
  explicit CameraPanel(EditStack& edit_stack);

  // Panel descriptor for PanelRegistry
  [[nodiscard]] static LibreCam::PanelRegistry::Descriptor descriptor();

  // ---- Image Dimensions ----
  [[nodiscard]] int image_width() const noexcept {
    return state_.image_width;
  }
  [[nodiscard]] int image_height() const noexcept {
    return state_.image_height;
  }
  Status set_image_dimensions(int width, int height);

  // ---- Filmback ----
  [[nodiscard]] double filmback_width_mm() const noexcept {
    return state_.filmback_width_mm;
  }
  [[nodiscard]] double filmback_height_mm() const noexcept {
    return state_.filmback_height_mm;
  }
  [[nodiscard]] ParamPreset filmback_preset() const noexcept {
    return state_.filmback_preset;
  }
  [[nodiscard]] FilmbackState filmback_source_state() const noexcept {
    return state_.filmback_source_state;
  }
  [[nodiscard]] const std::string& filmback_source() const noexcept {
    return state_.filmback_source;
  }
  [[nodiscard]] const std::string& format_preset_name() const noexcept {
    return state_.format_preset_name;
  }
  [[nodiscard]] PropertyBadge filmback_badge() const;

  Status set_filmback_dimensions(double width_mm, double height_mm);
  void set_filmback_preset(ParamPreset preset);
  void set_filmback_known(double width_mm, double height_mm,
                          std::string source = "Camera metadata");
  void set_filmback_unknown();
  Status confirm_filmback_known(std::string evidence);

  // Format Presets
  [[nodiscard]] static std::vector<FormatPreset> built_in_format_presets();
  [[nodiscard]] static const FormatPreset* find_format_preset(std::string_view name);
  Status apply_format_preset(std::string_view preset_name);

  // Candidate Filmbacks (04G integration)
  [[nodiscard]] std::vector<FilmbackCandidate> candidate_filmbacks(
      const std::optional<FilmbackHints>& custom_hints = std::nullopt) const;
  Status apply_candidate_filmback(std::size_t index);

  // ---- Focal Length and Angle (Focal / Angle) ----
  [[nodiscard]] double focal_length_mm() const noexcept {
    return state_.focal_length_mm;
  }
  [[nodiscard]] ParamPreset focal_preset() const noexcept {
    return state_.focal_preset;
  }
  [[nodiscard]] bool focal_is_estimated() const noexcept {
    return state_.focal_is_estimated;
  }
  [[nodiscard]] PropertyBadge focal_badge() const;

  Status set_focal_length_mm(double focal_mm);
  Status set_focal_from_hfov_deg(double hfov_deg);
  Status set_focal_from_vfov_deg(double vfov_deg);
  void set_focal_preset(ParamPreset preset);
  void set_focal_known(double focal_mm, std::string source = "Lens metadata");
  void set_focal_unknown();

  // ---- Pixel Aspect ----
  [[nodiscard]] double pixel_aspect() const noexcept {
    return state_.pixel_aspect;
  }
  [[nodiscard]] ParamPreset pixel_aspect_preset() const noexcept {
    return state_.pixel_aspect_preset;
  }
  [[nodiscard]] bool pixel_aspect_is_estimated() const noexcept {
    return state_.pixel_aspect_is_estimated;
  }
  [[nodiscard]] const std::string& pixel_aspect_preset_name() const noexcept {
    return state_.pixel_aspect_preset_name;
  }
  [[nodiscard]] PropertyBadge pixel_aspect_badge() const;

  Status set_pixel_aspect(double ratio);
  void set_pixel_aspect_preset(ParamPreset preset);
  [[nodiscard]] static std::vector<PixelAspectPreset> built_in_pixel_aspect_presets();
  [[nodiscard]] static const PixelAspectPreset* find_pixel_aspect_preset(std::string_view name);
  Status apply_pixel_aspect_preset(std::string_view preset_name);

  // ---- Lens Centre (Principal Point) ----
  [[nodiscard]] double principal_point_x() const noexcept {
    return state_.principal_point_x;
  }
  [[nodiscard]] double principal_point_y() const noexcept {
    return state_.principal_point_y;
  }
  [[nodiscard]] ParamPreset principal_point_preset() const noexcept {
    return state_.principal_point_preset;
  }
  [[nodiscard]] bool principal_point_is_estimated() const noexcept {
    return state_.principal_point_is_estimated;
  }
  [[nodiscard]] PropertyBadge principal_point_badge() const;

  Status set_principal_point(double cx, double cy);
  void set_principal_point_preset(ParamPreset preset);
  void center_principal_point();
  void set_principal_point_known(double cx, double cy);
  void set_principal_point_unknown();

  // ---- Lens Model and Parameters ----
  [[nodiscard]] const std::string& lens_model() const noexcept {
    return state_.lens_model;
  }
  [[nodiscard]] ParamPreset lens_model_preset() const noexcept {
    return state_.lens_model_preset;
  }
  [[nodiscard]] bool lens_model_is_estimated() const noexcept {
    return state_.lens_model_is_estimated;
  }
  [[nodiscard]] PropertyBadge lens_model_badge() const;
  [[nodiscard]] const std::vector<CameraLensParam>& lens_parameters() const noexcept {
    return state_.lens_params;
  }
  [[nodiscard]] const CameraLensParam* find_lens_parameter(std::string_view name) const;
  [[nodiscard]] double squeeze() const noexcept {
    return state_.squeeze;
  }
  [[nodiscard]] ParamPreset squeeze_preset() const noexcept {
    return state_.squeeze_preset;
  }

  [[nodiscard]] static std::vector<std::string> available_lens_models();
  Status set_lens_model(std::string_view model_id);
  void set_lens_model_preset(ParamPreset preset);
  Status set_lens_param_value(std::string_view name, double value);
  Status set_lens_param_preset(std::string_view name, ParamPreset preset);
  Status set_squeeze(double squeeze);
  void set_squeeze_preset(ParamPreset preset);
  void set_lens_known(std::string_view model_id, std::span<const double> params);
  void set_lens_unknown();

  // ---- Dependent Derived Fields (Requirement 2: Derived and Locked) ----
  [[nodiscard]] static bool is_dependent_field(std::string_view field_id) noexcept;
  [[nodiscard]] bool is_locked(std::string_view field_id) const noexcept;
  [[nodiscard]] double film_aspect() const noexcept {
    return film_aspect_;
  }
  [[nodiscard]] double hfov_deg() const noexcept {
    return hfov_deg_;
  }
  [[nodiscard]] double vfov_deg() const noexcept {
    return vfov_deg_;
  }
  [[nodiscard]] double dfov_deg() const noexcept {
    return dfov_deg_;
  }
  [[nodiscard]] double fx_pixels() const noexcept {
    return fx_pixels_;
  }
  [[nodiscard]] double fy_pixels() const noexcept {
    return fy_pixels_;
  }
  [[nodiscard]] double lens_centre_offset_x_mm() const noexcept {
    return lens_centre_offset_x_mm_;
  }
  [[nodiscard]] double lens_centre_offset_y_mm() const noexcept {
    return lens_centre_offset_y_mm_;
  }
  [[nodiscard]] double principal_point_norm_x() const noexcept {
    return principal_point_norm_x_;
  }
  [[nodiscard]] double principal_point_norm_y() const noexcept {
    return principal_point_norm_y_;
  }
  [[nodiscard]] double max_undistorted_radius() const noexcept {
    return max_undistorted_radius_;
  }
  [[nodiscard]] bool is_invertible() const noexcept {
    return is_invertible_;
  }

  // Generic field access and validation (rejecting locked derived fields)
  [[nodiscard]] PropertyValue get_field_value(std::string_view field_id) const;
  Status set_field_value(std::string_view field_id, const PropertyValue& val);
  [[nodiscard]] PropertyBadge get_field_badge(std::string_view field_id) const;

  // ---- Pre-solve Readiness & Preflight (Requirement 1) ----
  [[nodiscard]] SolvePreflightReport solve_preflight() const;
  [[nodiscard]] bool can_solve() const noexcept;
  [[nodiscard]] bool is_blocked() const noexcept;
  [[nodiscard]] std::string prominent_summary() const;

  // ---- Project / ParamBlock / Prior Serialization ----
  void load_from_project(const Project& project);
  void apply_to_project(Project& project) const;
  [[nodiscard]] PriorMap export_priors() const;
  void apply_to_param_block(ParamBlock& block) const;

  // ---- Undo / Redo Snapshot State ----
  [[nodiscard]] const CameraSetupState& state() const noexcept {
    return state_;
  }
  void set_state(const CameraSetupState& state);

  // ---- Observers ----
  using Observer = std::function<void(std::string_view field_id)>;
  void observe(Observer cb);

 private:
  CameraSetupState state_;
  Project* project_ = nullptr;
  Project fallback_project_;
  EditStack* edit_stack_ = nullptr;
  std::vector<Observer> observers_;

  // Derived cache
  double film_aspect_ = 1.5;
  double hfov_deg_ = 0.0;
  double vfov_deg_ = 0.0;
  double dfov_deg_ = 0.0;
  double fx_pixels_ = 0.0;
  double fy_pixels_ = 0.0;
  double lens_centre_offset_x_mm_ = 0.0;
  double lens_centre_offset_y_mm_ = 0.0;
  double principal_point_norm_x_ = 0.5;
  double principal_point_norm_y_ = 0.5;
  double max_undistorted_radius_ = 2.0;
  bool is_invertible_ = true;

  void recompute_derived();
  void init_lens_params_for_model(std::string_view model_id);
  void notify_changed(std::string_view field_id);
  void push_undo(const CameraSetupState& before, const CameraSetupState& after);
};

}  // namespace librecam
