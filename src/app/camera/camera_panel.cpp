#include "camera/camera_panel.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numbers>
#include <sstream>
#include <utility>

namespace librecam {

namespace {

constexpr double kRadToDeg = 180.0 / std::numbers::pi;
constexpr double kDegToRad = std::numbers::pi / 180.0;

[[nodiscard]] PropertyBadge make_fixed_badge(std::string tooltip = "Value is fixed or verified") {
  PropertyBadge badge;
  badge.kind = PropertyBadge::Kind::kFixed;
  badge.text = "Fixed";
  badge.tooltip = std::move(tooltip);
  badge.color_hex = LibreCam::Theme::kStateTracked;
  return badge;
}

[[nodiscard]] PropertyBadge make_custom_badge(std::string text, std::string tooltip = "",
                                              const char* color_hex = LibreCam::Theme::kAccent) {
  PropertyBadge badge;
  badge.kind = PropertyBadge::Kind::kCustom;
  badge.text = std::move(text);
  badge.tooltip = std::move(tooltip);
  badge.color_hex = color_hex;
  return badge;
}

const std::vector<FormatPreset>& get_built_in_format_presets() {
  static const std::vector<FormatPreset> k_format_presets = {
      {.name = "Super 35",
       .width_mm = 24.89,
       .height_mm = 18.66,
       .aspect_ratio = 24.89 / 18.66,
       .description = "Standard 35mm motion picture (3-perf/4-perf)"},
      {.name = "Full Frame 35mm",
       .width_mm = 36.0,
       .height_mm = 24.0,
       .aspect_ratio = 1.5,
       .description = "Standard 35mm still / large format cinema (VistaVision)"},
      {.name = "APS-C",
       .width_mm = 23.6,
       .height_mm = 15.7,
       .aspect_ratio = 23.6 / 15.7,
       .description = "DSLR / mirrorless APS-C sensor"},
      {.name = "Four Thirds",
       .width_mm = 17.3,
       .height_mm = 13.0,
       .aspect_ratio = 17.3 / 13.0,
       .description = "Micro Four Thirds (MFT) format"},
      {.name = "1-inch type",
       .width_mm = 13.2,
       .height_mm = 8.8,
       .aspect_ratio = 1.5,
       .description = "1-inch type sensor standard"},
      {.name = "Super 16",
       .width_mm = 12.52,
       .height_mm = 7.41,
       .aspect_ratio = 12.52 / 7.41,
       .description = "16mm motion picture sensor"},
      {.name = "2/3-inch type",
       .width_mm = 8.8,
       .height_mm = 6.6,
       .aspect_ratio = 8.8 / 6.6,
       .description = "Broadcast B4 mount sensor"},
      {.name = "1/2.3-inch type",
       .width_mm = 6.17,
       .height_mm = 4.55,
       .aspect_ratio = 6.17 / 4.55,
       .description = "Action camera / drone sensor"},
      {.name = "70mm IMAX",
       .width_mm = 70.41,
       .height_mm = 52.63,
       .aspect_ratio = 70.41 / 52.63,
       .description = "15-perf 70mm IMAX format"},
      {.name = "ARRI ALEXA LF",
       .width_mm = 36.70,
       .height_mm = 25.54,
       .aspect_ratio = 36.70 / 25.54,
       .description = "ALEXA LF Open Gate 4.5K"},
      {.name = "RED V-RAPTOR 8K VV",
       .width_mm = 40.96,
       .height_mm = 21.60,
       .aspect_ratio = 40.96 / 21.60,
       .description = "RED 8K VistaVision sensor"},
  };
  return k_format_presets;
}

const std::vector<PixelAspectPreset>& get_built_in_pixel_aspect_presets() {
  static const std::vector<PixelAspectPreset> k_pixel_aspect_presets = {
      {.name = "Square (1.0)", .ratio = 1.0, .description = "Square pixels (1:1)"},
      {.name = "Anamorphic 2x", .ratio = 2.0, .description = "Standard 2x anamorphic squeeze"},
      {.name = "Anamorphic 1.8x", .ratio = 1.8, .description = "1.8x anamorphic squeeze"},
      {.name = "Anamorphic 1.5x", .ratio = 1.5, .description = "1.5x anamorphic squeeze"},
      {.name = "Anamorphic 1.33x",
       .ratio = 4.0 / 3.0,
       .description = "1.33x anamorphic squeeze (16:9 to 2.39:1)"},
      {.name = "Anamorphic 1.25x", .ratio = 1.25, .description = "1.25x anamorphic squeeze"},
      {.name = "DVCPRO HD / HDV", .ratio = 1.333333, .description = "1440x1080 anamorphic HD"},
      {.name = "NTSC (0.9091)", .ratio = 0.909091, .description = "Standard NTSC 4:3 (720x480)"},
      {.name = "PAL (1.0926)", .ratio = 1.092593, .description = "Standard PAL 4:3 (720x576)"},
  };
  return k_pixel_aspect_presets;
}

std::string format_float(double val, int precision = 2) {
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(precision) << val;
  return ss.str();
}

}  // namespace

// ---------------------------------------------------------------------------
// CameraSetupCommand (Undo/Redo)
// ---------------------------------------------------------------------------

CameraSetupCommand::CameraSetupCommand(CameraSetupState before, CameraSetupState after,
                                       std::function<void(const CameraSetupState&)> apply_fn)
    : Command(Kind::kNone),
      before_(std::move(before)),
      after_(std::move(after)),
      apply_fn_(std::move(apply_fn)) {}

void CameraSetupCommand::do_edit(Project& project) const {
  (void)project;
  if (apply_fn_) {
    apply_fn_(after_);
  }
}

void CameraSetupCommand::undid_on(Project& project) const {
  (void)project;
  if (apply_fn_) {
    apply_fn_(before_);
  }
}

// ---------------------------------------------------------------------------
// CameraPanel Implementation
// ---------------------------------------------------------------------------

CameraPanel::CameraPanel() {
  init_lens_params_for_model(state_.lens_model);
  recompute_derived();
}

CameraPanel::CameraPanel(Project& project, EditStack* edit_stack)
    : project_(&project), edit_stack_(edit_stack) {
  load_from_project(project);
  init_lens_params_for_model(state_.lens_model);
  recompute_derived();
}

CameraPanel::CameraPanel(EditStack& edit_stack) : edit_stack_(&edit_stack) {
  init_lens_params_for_model(state_.lens_model);
  recompute_derived();
}

LibreCam::PanelRegistry::Descriptor CameraPanel::descriptor() {
  return LibreCam::PanelRegistry::Descriptor{.id = kPanelId, .name = "Camera"};
}

Status CameraPanel::set_image_dimensions(int width, int height) {
  if (width <= 0 || height <= 0) {
    return Status(Error{"Image dimensions must be strictly positive"});
  }
  const CameraSetupState before = state_;
  state_.image_width = width;
  state_.image_height = height;

  // Keep principal point proportionally centered if it was at old center
  state_.principal_point_x = static_cast<double>(width) * 0.5;
  state_.principal_point_y = static_cast<double>(height) * 0.5;

  recompute_derived();
  push_undo(before, state_);
  notify_changed("image_width");
  notify_changed("image_height");
  return ok_status();
}

// ---- Filmback ----

PropertyBadge CameraPanel::filmback_badge() const {
  switch (state_.filmback_source_state) {
    case FilmbackState::kKnown:
      return make_fixed_badge("Known filmback (" + state_.filmback_source + ")");
    case FilmbackState::kUser:
      return make_custom_badge("User", "User specified filmback (" + state_.filmback_source + ")");
    case FilmbackState::kEstimated:
    default:
      return PropertyBadge::estimated("Estimated from " + state_.filmback_source);
  }
}

Status CameraPanel::set_filmback_dimensions(double width_mm, double height_mm) {
  if (width_mm <= 0.0 || height_mm <= 0.0) {
    return Status(Error{"Filmback dimensions must be strictly positive"});
  }
  const CameraSetupState before = state_;
  state_.filmback_width_mm = width_mm;
  state_.filmback_height_mm = height_mm;
  state_.filmback_source_state = FilmbackState::kUser;
  state_.filmback_source = "User entered";

  // Check if dimensions match a known preset
  state_.format_preset_name = "Custom";
  for (const auto& preset : get_built_in_format_presets()) {
    if (std::abs(preset.width_mm - width_mm) < 1e-3 &&
        std::abs(preset.height_mm - height_mm) < 1e-3) {
      state_.format_preset_name = preset.name;
      break;
    }
  }

  recompute_derived();
  push_undo(before, state_);
  notify_changed("filmback_width_mm");
  notify_changed("filmback_height_mm");
  notify_changed("film_aspect");
  return ok_status();
}

void CameraPanel::set_filmback_preset(ParamPreset preset) {
  if (state_.filmback_preset == preset) return;
  const CameraSetupState before = state_;
  state_.filmback_preset = preset;
  push_undo(before, state_);
  notify_changed("filmback_preset");
}

void CameraPanel::set_filmback_known(double width_mm, double height_mm, std::string source) {
  if (width_mm <= 0.0 || height_mm <= 0.0) return;
  const CameraSetupState before = state_;
  state_.filmback_width_mm = width_mm;
  state_.filmback_height_mm = height_mm;
  state_.filmback_preset = ParamPreset::kFixed;
  state_.filmback_source_state = FilmbackState::kKnown;
  state_.filmback_source = std::move(source);

  state_.format_preset_name = "Custom";
  for (const auto& preset : get_built_in_format_presets()) {
    if (std::abs(preset.width_mm - width_mm) < 1e-3 &&
        std::abs(preset.height_mm - height_mm) < 1e-3) {
      state_.format_preset_name = preset.name;
      break;
    }
  }

  recompute_derived();
  push_undo(before, state_);
  notify_changed("filmback_width_mm");
  notify_changed("filmback_height_mm");
  notify_changed("filmback_preset");
  notify_changed("film_aspect");
}

void CameraPanel::set_filmback_unknown() {
  const CameraSetupState before = state_;
  state_.filmback_preset = ParamPreset::kUnknown;
  state_.filmback_source_state = FilmbackState::kEstimated;
  state_.filmback_source = "Unknown (free parameter)";
  push_undo(before, state_);
  notify_changed("filmback_preset");
}

Status CameraPanel::confirm_filmback_known(std::string evidence) {
  if (evidence.empty()) {
    return Status(Error{"Evidence string cannot be empty when confirming filmback as known"});
  }
  const CameraSetupState before = state_;
  state_.filmback_preset = ParamPreset::kFixed;
  state_.filmback_source_state = FilmbackState::kKnown;
  state_.filmback_source = std::move(evidence);
  push_undo(before, state_);
  notify_changed("filmback_preset");
  notify_changed("filmback_source_state");
  return ok_status();
}

std::vector<FormatPreset> CameraPanel::built_in_format_presets() {
  return get_built_in_format_presets();
}

const FormatPreset* CameraPanel::find_format_preset(std::string_view name) {
  for (const auto& preset : get_built_in_format_presets()) {
    if (preset.name == name) {
      return &preset;
    }
  }
  return nullptr;
}

Status CameraPanel::apply_format_preset(std::string_view preset_name) {
  const FormatPreset* preset = find_format_preset(preset_name);
  if (!preset) {
    return Status(Error{"Format preset '" + std::string(preset_name) + "' not found"});
  }
  const CameraSetupState before = state_;
  state_.filmback_width_mm = preset->width_mm;
  state_.filmback_height_mm = preset->height_mm;
  state_.format_preset_name = preset->name;
  state_.filmback_source = "Format Preset: " + preset->name;
  state_.filmback_source_state = FilmbackState::kUser;

  recompute_derived();
  push_undo(before, state_);
  notify_changed("filmback_width_mm");
  notify_changed("filmback_height_mm");
  notify_changed("film_aspect");
  notify_changed("format_preset_name");
  return ok_status();
}

std::vector<FilmbackCandidate> CameraPanel::candidate_filmbacks(
    const std::optional<FilmbackHints>& custom_hints) const {
  FilmbackHints hints;
  if (custom_hints.has_value()) {
    hints = *custom_hints;
  } else {
    hints.image_width = state_.image_width;
    hints.image_height = state_.image_height;
  }
  auto res = librecam::candidate_filmbacks(hints);
  if (!res.ok()) {
    return {};
  }
  return std::move(res.value());
}

Status CameraPanel::apply_candidate_filmback(std::size_t index) {
  const auto candidates = candidate_filmbacks();
  if (index >= candidates.size()) {
    return Status(Error{"Candidate filmback index out of range"});
  }
  const auto& cand = candidates[index];
  const CameraSetupState before = state_;
  state_.filmback_width_mm = cand.filmback.width_mm();
  state_.filmback_height_mm = cand.filmback.height_mm();
  state_.filmback_source_state = cand.filmback.state();
  state_.filmback_source = cand.filmback.source();

  state_.format_preset_name = "Custom";
  for (const auto& preset : get_built_in_format_presets()) {
    if (std::abs(preset.width_mm - state_.filmback_width_mm) < 1e-3 &&
        std::abs(preset.height_mm - state_.filmback_height_mm) < 1e-3) {
      state_.format_preset_name = preset.name;
      break;
    }
  }

  recompute_derived();
  push_undo(before, state_);
  notify_changed("filmback_width_mm");
  notify_changed("filmback_height_mm");
  notify_changed("film_aspect");
  return ok_status();
}

// ---- Focal Length and Angle ----

PropertyBadge CameraPanel::focal_badge() const {
  if (state_.focal_preset == ParamPreset::kFixed && !state_.focal_is_estimated) {
    return make_fixed_badge("Known focal length (" + state_.focal_source + ")");
  }
  if (state_.focal_is_estimated) {
    return PropertyBadge::estimated("Estimated focal length");
  }
  return make_custom_badge("Adjusted", "Fine adjust focal length");
}

Status CameraPanel::set_focal_length_mm(double focal_mm) {
  if (focal_mm <= 0.0) {
    return Status(Error{"Focal length must be strictly positive"});
  }
  const CameraSetupState before = state_;
  state_.focal_length_mm = focal_mm;
  state_.focal_source = "User entered (" + format_float(focal_mm) + " mm)";

  recompute_derived();
  push_undo(before, state_);
  notify_changed("focal_length_mm");
  notify_changed("hfov_deg");
  notify_changed("vfov_deg");
  notify_changed("dfov_deg");
  notify_changed("fx_pixels");
  notify_changed("fy_pixels");
  return ok_status();
}

Status CameraPanel::set_focal_from_hfov_deg(double hfov_deg) {
  if (hfov_deg <= 0.0 || hfov_deg >= 180.0) {
    return Status(Error{"Horizontal FOV must be in range (0, 180) degrees"});
  }
  if (state_.filmback_width_mm <= 0.0) {
    return Status(Error{"Cannot derive focal length from HFOV without positive filmback width"});
  }
  const double focal_mm = state_.filmback_width_mm / (2.0 * std::tan(0.5 * hfov_deg * kDegToRad));
  return set_focal_length_mm(focal_mm);
}

Status CameraPanel::set_focal_from_vfov_deg(double vfov_deg) {
  if (vfov_deg <= 0.0 || vfov_deg >= 180.0) {
    return Status(Error{"Vertical FOV must be in range (0, 180) degrees"});
  }
  if (state_.filmback_height_mm <= 0.0) {
    return Status(Error{"Cannot derive focal length from VFOV without positive filmback height"});
  }
  const double focal_mm = state_.filmback_height_mm / (2.0 * std::tan(0.5 * vfov_deg * kDegToRad));
  return set_focal_length_mm(focal_mm);
}

void CameraPanel::set_focal_preset(ParamPreset preset) {
  if (state_.focal_preset == preset) return;
  const CameraSetupState before = state_;
  state_.focal_preset = preset;
  push_undo(before, state_);
  notify_changed("focal_preset");
}

void CameraPanel::set_focal_known(double focal_mm, std::string source) {
  if (focal_mm <= 0.0) return;
  const CameraSetupState before = state_;
  state_.focal_length_mm = focal_mm;
  state_.focal_preset = ParamPreset::kFixed;
  state_.focal_is_estimated = false;
  state_.focal_source = std::move(source);

  recompute_derived();
  push_undo(before, state_);
  notify_changed("focal_length_mm");
  notify_changed("focal_preset");
  notify_changed("hfov_deg");
  notify_changed("vfov_deg");
  notify_changed("dfov_deg");
  notify_changed("fx_pixels");
  notify_changed("fy_pixels");
}

void CameraPanel::set_focal_unknown() {
  const CameraSetupState before = state_;
  state_.focal_preset = ParamPreset::kUnknown;
  state_.focal_is_estimated = true;
  state_.focal_source = "Unknown (free parameter)";
  push_undo(before, state_);
  notify_changed("focal_preset");
}

// ---- Pixel Aspect ----

PropertyBadge CameraPanel::pixel_aspect_badge() const {
  if (state_.pixel_aspect_preset == ParamPreset::kFixed && !state_.pixel_aspect_is_estimated) {
    return make_fixed_badge("Pixel aspect: " + format_float(state_.pixel_aspect, 4));
  }
  if (state_.pixel_aspect_is_estimated) {
    return PropertyBadge::estimated("Estimated pixel aspect");
  }
  return make_custom_badge("Adjusted", "Fine adjust pixel aspect");
}

Status CameraPanel::set_pixel_aspect(double ratio) {
  if (ratio <= 0.0) {
    return Status(Error{"Pixel aspect ratio must be strictly positive"});
  }
  const CameraSetupState before = state_;
  state_.pixel_aspect = ratio;

  state_.pixel_aspect_preset_name = "Custom";
  for (const auto& preset : get_built_in_pixel_aspect_presets()) {
    if (std::abs(preset.ratio - ratio) < 1e-4) {
      state_.pixel_aspect_preset_name = preset.name;
      break;
    }
  }

  recompute_derived();
  push_undo(before, state_);
  notify_changed("pixel_aspect");
  notify_changed("fy_pixels");
  return ok_status();
}

void CameraPanel::set_pixel_aspect_preset(ParamPreset preset) {
  if (state_.pixel_aspect_preset == preset) return;
  const CameraSetupState before = state_;
  state_.pixel_aspect_preset = preset;
  push_undo(before, state_);
  notify_changed("pixel_aspect_preset");
}

std::vector<PixelAspectPreset> CameraPanel::built_in_pixel_aspect_presets() {
  return get_built_in_pixel_aspect_presets();
}

const PixelAspectPreset* CameraPanel::find_pixel_aspect_preset(std::string_view name) {
  for (const auto& preset : get_built_in_pixel_aspect_presets()) {
    if (preset.name == name) {
      return &preset;
    }
  }
  return nullptr;
}

Status CameraPanel::apply_pixel_aspect_preset(std::string_view preset_name) {
  const PixelAspectPreset* preset = find_pixel_aspect_preset(preset_name);
  if (!preset) {
    return Status(Error{"Pixel aspect preset '" + std::string(preset_name) + "' not found"});
  }
  const CameraSetupState before = state_;
  state_.pixel_aspect = preset->ratio;
  state_.pixel_aspect_preset_name = preset->name;

  recompute_derived();
  push_undo(before, state_);
  notify_changed("pixel_aspect");
  notify_changed("pixel_aspect_preset_name");
  notify_changed("fy_pixels");
  return ok_status();
}

// ---- Lens Centre (Principal Point) ----

PropertyBadge CameraPanel::principal_point_badge() const {
  if (state_.principal_point_preset == ParamPreset::kFixed &&
      !state_.principal_point_is_estimated) {
    return make_fixed_badge("Lens centre fixed");
  }
  if (state_.principal_point_is_estimated) {
    return PropertyBadge::estimated("Estimated lens centre");
  }
  return make_custom_badge("Adjusted", "Fine adjust lens centre");
}

Status CameraPanel::set_principal_point(double cx, double cy) {
  const CameraSetupState before = state_;
  state_.principal_point_x = cx;
  state_.principal_point_y = cy;

  recompute_derived();
  push_undo(before, state_);
  notify_changed("principal_point_x");
  notify_changed("principal_point_y");
  notify_changed("lens_centre_offset_x_mm");
  notify_changed("lens_centre_offset_y_mm");
  notify_changed("principal_point_norm_x");
  notify_changed("principal_point_norm_y");
  return ok_status();
}

void CameraPanel::set_principal_point_preset(ParamPreset preset) {
  if (state_.principal_point_preset == preset) return;
  const CameraSetupState before = state_;
  state_.principal_point_preset = preset;
  push_undo(before, state_);
  notify_changed("principal_point_preset");
}

void CameraPanel::center_principal_point() {
  set_principal_point(static_cast<double>(state_.image_width) * 0.5,
                      static_cast<double>(state_.image_height) * 0.5);
}

void CameraPanel::set_principal_point_known(double cx, double cy) {
  const CameraSetupState before = state_;
  state_.principal_point_x = cx;
  state_.principal_point_y = cy;
  state_.principal_point_preset = ParamPreset::kFixed;
  state_.principal_point_is_estimated = false;

  recompute_derived();
  push_undo(before, state_);
  notify_changed("principal_point_x");
  notify_changed("principal_point_y");
  notify_changed("principal_point_preset");
  notify_changed("lens_centre_offset_x_mm");
  notify_changed("lens_centre_offset_y_mm");
}

void CameraPanel::set_principal_point_unknown() {
  const CameraSetupState before = state_;
  state_.principal_point_preset = ParamPreset::kUnknown;
  state_.principal_point_is_estimated = true;
  push_undo(before, state_);
  notify_changed("principal_point_preset");
}

// ---- Lens Model and Parameters ----

PropertyBadge CameraPanel::lens_model_badge() const {
  if (state_.lens_model_preset == ParamPreset::kFixed && !state_.lens_model_is_estimated) {
    return make_fixed_badge("Known lens model (" + state_.lens_model + ")");
  }
  if (state_.lens_model_is_estimated) {
    return PropertyBadge::estimated("Estimated lens distortion");
  }
  return make_custom_badge("Adjusted", "Fine adjust lens distortion");
}

std::vector<std::string> CameraPanel::available_lens_models() {
  return {"pinhole", "brown_conrady", "division", "fisheye_equidistant", "rational", "anamorphic"};
}

const CameraLensParam* CameraPanel::find_lens_parameter(std::string_view name) const {
  for (const auto& param : state_.lens_params) {
    if (param.name == name) {
      return &param;
    }
  }
  return nullptr;
}

void CameraPanel::init_lens_params_for_model(std::string_view model_id) {
  state_.lens_params.clear();

  if (model_id == "pinhole" || model_id == "identity") {
    // 0 parameters
  } else if (model_id == "brown_conrady" || model_id == "brown") {
    state_.lens_params = {
        {.name = "k1",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -5.0,
         .max_value = 5.0,
         .preset = ParamPreset::kFixed},
        {.name = "k2",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -5.0,
         .max_value = 5.0,
         .preset = ParamPreset::kFixed},
        {.name = "p1",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -2.0,
         .max_value = 2.0,
         .preset = ParamPreset::kFixed},
        {.name = "p2",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -2.0,
         .max_value = 2.0,
         .preset = ParamPreset::kFixed},
        {.name = "k3",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -5.0,
         .max_value = 5.0,
         .preset = ParamPreset::kFixed},
    };
  } else if (model_id == "division") {
    state_.lens_params = {
        {.name = "k1",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -5.0,
         .max_value = 5.0,
         .preset = ParamPreset::kFixed},
    };
  } else if (model_id == "fisheye_equidistant" || model_id == "fisheye") {
    state_.lens_params = {
        {.name = "k1",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -5.0,
         .max_value = 5.0,
         .preset = ParamPreset::kFixed},
        {.name = "k2",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -5.0,
         .max_value = 5.0,
         .preset = ParamPreset::kFixed},
        {.name = "k3",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -5.0,
         .max_value = 5.0,
         .preset = ParamPreset::kFixed},
        {.name = "k4",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -5.0,
         .max_value = 5.0,
         .preset = ParamPreset::kFixed},
    };
  } else if (model_id == "rational") {
    state_.lens_params = {
        {.name = "k1",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -5.0,
         .max_value = 5.0,
         .preset = ParamPreset::kFixed},
        {.name = "k2",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -5.0,
         .max_value = 5.0,
         .preset = ParamPreset::kFixed},
        {.name = "k3",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -5.0,
         .max_value = 5.0,
         .preset = ParamPreset::kFixed},
        {.name = "p1",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -2.0,
         .max_value = 2.0,
         .preset = ParamPreset::kFixed},
        {.name = "p2",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -2.0,
         .max_value = 2.0,
         .preset = ParamPreset::kFixed},
        {.name = "k4",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -5.0,
         .max_value = 5.0,
         .preset = ParamPreset::kFixed},
        {.name = "k5",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -5.0,
         .max_value = 5.0,
         .preset = ParamPreset::kFixed},
        {.name = "k6",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -5.0,
         .max_value = 5.0,
         .preset = ParamPreset::kFixed},
    };
  } else if (model_id == "anamorphic") {
    state_.lens_params = {
        {.name = "k1",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -5.0,
         .max_value = 5.0,
         .preset = ParamPreset::kFixed},
        {.name = "k2",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -5.0,
         .max_value = 5.0,
         .preset = ParamPreset::kFixed},
        {.name = "p1",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -2.0,
         .max_value = 2.0,
         .preset = ParamPreset::kFixed},
        {.name = "p2",
         .unit = "",
         .value = 0.0,
         .default_value = 0.0,
         .min_value = -2.0,
         .max_value = 2.0,
         .preset = ParamPreset::kFixed},
    };
  }
}

Status CameraPanel::set_lens_model(std::string_view model_id) {
  const auto models = available_lens_models();
  const bool found = std::ranges::find(models, model_id) != models.end() || model_id == "brown" ||
                     model_id == "fisheye" || model_id == "identity";
  if (!found) {
    return Status(Error{"Unknown lens model '" + std::string(model_id) + "'"});
  }
  const CameraSetupState before = state_;
  state_.lens_model = std::string(model_id);
  init_lens_params_for_model(model_id);

  recompute_derived();
  push_undo(before, state_);
  notify_changed("lens_model");
  notify_changed("max_undistorted_radius");
  notify_changed("is_invertible");
  return ok_status();
}

void CameraPanel::set_lens_model_preset(ParamPreset preset) {
  if (state_.lens_model_preset == preset) return;
  const CameraSetupState before = state_;
  state_.lens_model_preset = preset;
  for (auto& param : state_.lens_params) {
    param.preset = preset;
  }
  push_undo(before, state_);
  notify_changed("lens_model_preset");
}

Status CameraPanel::set_lens_param_value(std::string_view name, double value) {
  for (auto& param : state_.lens_params) {
    if (param.name == name) {
      if (value < param.min_value || value > param.max_value) {
        return Status(Error{"Parameter '" + std::string(name) + "' value " + std::to_string(value) +
                            " out of range [" + std::to_string(param.min_value) + ", " +
                            std::to_string(param.max_value) + "]"});
      }
      const CameraSetupState before = state_;
      param.value = value;
      recompute_derived();
      push_undo(before, state_);
      notify_changed(param.name);
      notify_changed("max_undistorted_radius");
      notify_changed("is_invertible");
      return ok_status();
    }
  }
  return Status(Error{"Lens parameter '" + std::string(name) + "' not found in model '" +
                      state_.lens_model + "'"});
}

Status CameraPanel::set_lens_param_preset(std::string_view name, ParamPreset preset) {
  for (auto& param : state_.lens_params) {
    if (param.name == name) {
      const CameraSetupState before = state_;
      param.preset = preset;
      push_undo(before, state_);
      notify_changed(param.name + "_preset");
      return ok_status();
    }
  }
  return Status(Error{"Lens parameter '" + std::string(name) + "' not found in model '" +
                      state_.lens_model + "'"});
}

Status CameraPanel::set_squeeze(double squeeze) {
  if (squeeze <= 0.0) {
    return Status(Error{"Anamorphic squeeze must be strictly positive"});
  }
  const CameraSetupState before = state_;
  state_.squeeze = squeeze;
  recompute_derived();
  push_undo(before, state_);
  notify_changed("squeeze");
  return ok_status();
}

void CameraPanel::set_squeeze_preset(ParamPreset preset) {
  if (state_.squeeze_preset == preset) return;
  const CameraSetupState before = state_;
  state_.squeeze_preset = preset;
  push_undo(before, state_);
  notify_changed("squeeze_preset");
}

void CameraPanel::set_lens_known(std::string_view model_id, std::span<const double> params) {
  const CameraSetupState before = state_;
  state_.lens_model = std::string(model_id);
  init_lens_params_for_model(model_id);
  state_.lens_model_preset = ParamPreset::kFixed;
  state_.lens_model_is_estimated = false;

  for (std::size_t i = 0; i < params.size() && i < state_.lens_params.size(); ++i) {
    state_.lens_params[i].value = params[i];
    state_.lens_params[i].preset = ParamPreset::kFixed;
    state_.lens_params[i].is_estimated = false;
  }

  recompute_derived();
  push_undo(before, state_);
  notify_changed("lens_model");
  notify_changed("lens_model_preset");
  notify_changed("max_undistorted_radius");
  notify_changed("is_invertible");
}

void CameraPanel::set_lens_unknown() {
  const CameraSetupState before = state_;
  state_.lens_model_preset = ParamPreset::kUnknown;
  state_.lens_model_is_estimated = true;
  for (auto& param : state_.lens_params) {
    param.preset = ParamPreset::kUnknown;
    param.is_estimated = true;
  }
  push_undo(before, state_);
  notify_changed("lens_model_preset");
}

// ---- Dependent Derived Fields (Requirement 2) ----

bool CameraPanel::is_dependent_field(std::string_view field_id) noexcept {
  return field_id == "film_aspect" || field_id == "hfov_deg" || field_id == "vfov_deg" ||
         field_id == "dfov_deg" || field_id == "fx_pixels" || field_id == "fy_pixels" ||
         field_id == "lens_centre_offset_x_mm" || field_id == "lens_centre_offset_y_mm" ||
         field_id == "principal_point_norm_x" || field_id == "principal_point_norm_y" ||
         field_id == "max_undistorted_radius" || field_id == "is_invertible";
}

bool CameraPanel::is_locked(std::string_view field_id) const noexcept {
  return is_dependent_field(field_id);
}

PropertyValue CameraPanel::get_field_value(std::string_view field_id) const {
  if (field_id == "image_width") return state_.image_width;
  if (field_id == "image_height") return state_.image_height;
  if (field_id == "filmback_width_mm") return state_.filmback_width_mm;
  if (field_id == "filmback_height_mm") return state_.filmback_height_mm;
  if (field_id == "film_aspect") return film_aspect_;
  if (field_id == "focal_length_mm") return state_.focal_length_mm;
  if (field_id == "hfov_deg") return hfov_deg_;
  if (field_id == "vfov_deg") return vfov_deg_;
  if (field_id == "dfov_deg") return dfov_deg_;
  if (field_id == "fx_pixels") return fx_pixels_;
  if (field_id == "fy_pixels") return fy_pixels_;
  if (field_id == "pixel_aspect") return state_.pixel_aspect;
  if (field_id == "principal_point_x") return state_.principal_point_x;
  if (field_id == "principal_point_y") return state_.principal_point_y;
  if (field_id == "lens_centre_offset_x_mm") return lens_centre_offset_x_mm_;
  if (field_id == "lens_centre_offset_y_mm") return lens_centre_offset_y_mm_;
  if (field_id == "principal_point_norm_x") return principal_point_norm_x_;
  if (field_id == "principal_point_norm_y") return principal_point_norm_y_;
  if (field_id == "lens_model") return state_.lens_model;
  if (field_id == "squeeze") return state_.squeeze;
  if (field_id == "max_undistorted_radius") return max_undistorted_radius_;
  if (field_id == "is_invertible") return is_invertible_;

  if (const auto* p = find_lens_parameter(field_id)) {
    return p->value;
  }
  return 0.0;
}

Status CameraPanel::set_field_value(std::string_view field_id, const PropertyValue& val) {
  // Requirement 2: Dependent fields derived and locked.
  if (is_locked(field_id)) {
    return Status(
        Error{"Field '" + std::string(field_id) + "' is derived and locked against direct edits"});
  }

  if (field_id == "image_width") {
    return set_image_dimensions(value_as_int(val), state_.image_height);
  }
  if (field_id == "image_height") {
    return set_image_dimensions(state_.image_width, value_as_int(val));
  }
  if (field_id == "filmback_width_mm") {
    return set_filmback_dimensions(value_as_double(val), state_.filmback_height_mm);
  }
  if (field_id == "filmback_height_mm") {
    return set_filmback_dimensions(state_.filmback_width_mm, value_as_double(val));
  }
  if (field_id == "focal_length_mm") {
    return set_focal_length_mm(value_as_double(val));
  }
  if (field_id == "pixel_aspect") {
    return set_pixel_aspect(value_as_double(val));
  }
  if (field_id == "principal_point_x") {
    return set_principal_point(value_as_double(val), state_.principal_point_y);
  }
  if (field_id == "principal_point_y") {
    return set_principal_point(state_.principal_point_x, value_as_double(val));
  }
  if (field_id == "lens_model") {
    return set_lens_model(value_as_string(val));
  }
  if (field_id == "squeeze") {
    return set_squeeze(value_as_double(val));
  }

  if (find_lens_parameter(field_id)) {
    return set_lens_param_value(field_id, value_as_double(val));
  }

  return Status(Error{"Unknown camera panel property '" + std::string(field_id) + "'"});
}

PropertyBadge CameraPanel::get_field_badge(std::string_view field_id) const {
  if (is_dependent_field(field_id)) {
    return PropertyBadge::derived();
  }
  if (field_id == "filmback_width_mm" || field_id == "filmback_height_mm" ||
      field_id == "filmback") {
    return filmback_badge();
  }
  if (field_id == "focal_length_mm" || field_id == "focal") {
    return focal_badge();
  }
  if (field_id == "pixel_aspect") {
    return pixel_aspect_badge();
  }
  if (field_id == "principal_point_x" || field_id == "principal_point_y" ||
      field_id == "lens_centre") {
    return principal_point_badge();
  }
  if (field_id == "lens_model") {
    return lens_model_badge();
  }
  if (const auto* p = find_lens_parameter(field_id)) {
    if (p->preset == ParamPreset::kFixed && !p->is_estimated) {
      return make_fixed_badge("Fixed parameter " + p->name);
    }
    if (p->is_estimated) {
      return PropertyBadge::estimated("Estimated parameter " + p->name);
    }
    return make_custom_badge("Adjusted", "Fine adjust parameter " + p->name);
  }
  return make_custom_badge("Field", "");
}

void CameraPanel::recompute_derived() {
  if (state_.filmback_height_mm > 0.0) {
    film_aspect_ = state_.filmback_width_mm / state_.filmback_height_mm;
  }
  if (state_.focal_length_mm > 0.0) {
    hfov_deg_ =
        2.0 * std::atan(state_.filmback_width_mm / (2.0 * state_.focal_length_mm)) * kRadToDeg;
    vfov_deg_ =
        2.0 * std::atan(state_.filmback_height_mm / (2.0 * state_.focal_length_mm)) * kRadToDeg;
    const double diag = std::hypot(state_.filmback_width_mm, state_.filmback_height_mm);
    dfov_deg_ = 2.0 * std::atan(diag / (2.0 * state_.focal_length_mm)) * kRadToDeg;
  }
  if (state_.filmback_width_mm > 0.0) {
    fx_pixels_ = state_.focal_length_mm *
                 (static_cast<double>(state_.image_width) / state_.filmback_width_mm);
    fy_pixels_ = fx_pixels_ * state_.pixel_aspect;
  }
  if (state_.image_width > 0) {
    lens_centre_offset_x_mm_ =
        (state_.principal_point_x - static_cast<double>(state_.image_width) * 0.5) *
        (state_.filmback_width_mm / static_cast<double>(state_.image_width));
    principal_point_norm_x_ = state_.principal_point_x / static_cast<double>(state_.image_width);
  }
  if (state_.image_height > 0) {
    lens_centre_offset_y_mm_ =
        (state_.principal_point_y - static_cast<double>(state_.image_height) * 0.5) *
        (state_.filmback_height_mm / static_cast<double>(state_.image_height));
    principal_point_norm_y_ = state_.principal_point_y / static_cast<double>(state_.image_height);
  }

  // Lens model validity check
  if (state_.lens_model == "pinhole" || state_.lens_model == "identity") {
    max_undistorted_radius_ = 10.0;
    is_invertible_ = true;
  } else {
    double k1 = 0.0;
    double k2 = 0.0;
    for (const auto& p : state_.lens_params) {
      if (p.name == "k1") k1 = p.value;
      if (p.name == "k2") k2 = p.value;
    }
    bool mono = true;
    for (int step = 1; step <= 20; ++step) {
      const double r = static_cast<double>(step) * 0.1;
      const double r2 = r * r;
      const double r4 = r2 * r2;
      const double deriv = 1.0 + 3.0 * k1 * r2 + 5.0 * k2 * r4;
      if (deriv <= 0.0) {
        mono = false;
        break;
      }
    }
    is_invertible_ = mono;
    max_undistorted_radius_ = mono ? 2.5 : 1.0;
  }
}

// ---- Pre-solve Readiness & Preflight (Requirement 1) ----

SolvePreflightReport CameraPanel::solve_preflight() const {
  SolvePreflightReport report;
  report.can_solve = (state_.image_width > 0 && state_.image_height > 0);
  report.is_blocked = !report.can_solve;

  // Filmback summary
  SolveFieldSummary fb;
  fb.name = "Filmback";
  fb.value_string = format_float(state_.filmback_width_mm) + " x " +
                    format_float(state_.filmback_height_mm) + " mm";
  fb.preset = state_.filmback_preset;
  fb.is_known = (state_.filmback_source_state == FilmbackState::kKnown ||
                 state_.filmback_preset == ParamPreset::kFixed);
  if (fb.is_known) {
    fb.status_description = "Known (" + state_.filmback_source + ") - Fixed for solve";
    report.known_count++;
  } else if (state_.filmback_preset == ParamPreset::kFineAdjust) {
    fb.status_description = "Estimated (" + state_.filmback_source + ") - Refined with prior";
    report.fine_adjust_count++;
  } else {
    fb.status_description = "Unknown - Free parameter, solver self-calibrates (unblocked)";
    report.unknown_count++;
  }
  report.fields.push_back(fb);

  // Focal summary
  SolveFieldSummary f;
  f.name = "Focal Length";
  f.value_string =
      format_float(state_.focal_length_mm) + " mm (" + format_float(hfov_deg_, 1) + " deg HFOV)";
  f.preset = state_.focal_preset;
  f.is_known = (!state_.focal_is_estimated && state_.focal_preset == ParamPreset::kFixed);
  if (f.is_known) {
    f.status_description = "Known (" + state_.focal_source + ") - Fixed for solve";
    report.known_count++;
  } else if (state_.focal_preset == ParamPreset::kFineAdjust) {
    f.status_description = "Estimated - Refined near entered value (2% prior)";
    report.fine_adjust_count++;
  } else {
    f.status_description = "Unknown - Free parameter, initialized from motion (unblocked)";
    report.unknown_count++;
  }
  report.fields.push_back(f);

  // Pixel aspect summary
  SolveFieldSummary pa;
  pa.name = "Pixel Aspect";
  pa.value_string = format_float(state_.pixel_aspect, 4);
  pa.preset = state_.pixel_aspect_preset;
  pa.is_known = (state_.pixel_aspect_preset == ParamPreset::kFixed);
  if (pa.is_known) {
    pa.status_description = "Known (" + state_.pixel_aspect_preset_name + ")";
    report.known_count++;
  } else {
    pa.status_description = "Refined during solve";
    report.unknown_count++;
  }
  report.fields.push_back(pa);

  // Lens centre summary
  SolveFieldSummary pp;
  pp.name = "Lens Centre";
  pp.value_string = "(" + format_float(state_.principal_point_x, 1) + ", " +
                    format_float(state_.principal_point_y, 1) + ") px";
  pp.preset = state_.principal_point_preset;
  pp.is_known = (state_.principal_point_preset == ParamPreset::kFixed);
  if (pp.is_known) {
    pp.status_description = "Known optical center";
    report.known_count++;
  } else if (state_.principal_point_preset == ParamPreset::kFineAdjust) {
    pp.status_description = "Fine adjust near center";
    report.fine_adjust_count++;
  } else {
    pp.status_description = "Unknown - Free principal point (unblocked)";
    report.unknown_count++;
  }
  report.fields.push_back(pp);

  // Lens model summary
  SolveFieldSummary lm;
  lm.name = "Lens Distortion";
  lm.value_string = state_.lens_model;
  lm.preset = state_.lens_model_preset;
  lm.is_known =
      (!state_.lens_model_is_estimated && state_.lens_model_preset == ParamPreset::kFixed);
  if (lm.is_known) {
    lm.status_description = "Known (" + state_.lens_model + ") - Parameters fixed";
    report.known_count++;
  } else if (state_.lens_model_preset == ParamPreset::kFineAdjust) {
    lm.status_description = "Estimated (" + state_.lens_model + ") - Refined with prior";
    report.fine_adjust_count++;
  } else {
    lm.status_description = "Unknown - Self-calibrated by solver (unblocked)";
    report.unknown_count++;
  }
  report.fields.push_back(lm);

  // Headline and prominent summary
  if (!report.can_solve) {
    report.prominent_summary = "BLOCKING: Invalid image dimensions (cannot solve 0x0 image).";
  } else {
    std::string s;
    if (report.known_count > 0) {
      s += "Known parameters entered before solve: ";
      bool first = true;
      for (const auto& item : report.fields) {
        if (item.is_known) {
          if (!first) s += ", ";
          s += item.name;
          first = false;
        }
      }
      s += ". ";
    }
    if (report.unknown_count > 0) {
      s += "Unknown parameters (" + std::to_string(report.unknown_count) +
           ") will be estimated by solver; unknown state never blocks solve. ";
    }
    s += "Ready to solve.";
    report.prominent_summary = std::move(s);
  }

  return report;
}

bool CameraPanel::can_solve() const noexcept {
  return solve_preflight().can_solve;
}

bool CameraPanel::is_blocked() const noexcept {
  return solve_preflight().is_blocked;
}

std::string CameraPanel::prominent_summary() const {
  return solve_preflight().prominent_summary;
}

// ---- Project / ParamBlock / Prior Serialization ----

void CameraPanel::load_from_project(const Project& project) {
  const CameraSetupState before = state_;
  if (project.camera.image_width > 0 && project.camera.image_height > 0) {
    state_.image_width = project.camera.image_width;
    state_.image_height = project.camera.image_height;
  }
  if (project.camera.cx > 0.0 && project.camera.cy > 0.0) {
    state_.principal_point_x = project.camera.cx;
    state_.principal_point_y = project.camera.cy;
  }
  if (project.camera.fx > 0.0 && project.camera.fy > 0.0) {
    state_.pixel_aspect = project.camera.fy / project.camera.fx;
    if (state_.filmback_width_mm > 0.0 && state_.image_width > 0) {
      state_.focal_length_mm =
          project.camera.fx * (state_.filmback_width_mm / static_cast<double>(state_.image_width));
    }
  }

  // Extra camera properties if stored
  if (project.camera.extra.contains("filmback_w")) {
    state_.filmback_width_mm = project.camera.extra["filmback_w"].get<double>();
  }
  if (project.camera.extra.contains("filmback_h")) {
    state_.filmback_height_mm = project.camera.extra["filmback_h"].get<double>();
  }
  if (project.camera.extra.contains("lens_model")) {
    const std::string m = project.camera.extra["lens_model"].get<std::string>();
    set_lens_model(m);
  }

  recompute_derived();
  push_undo(before, state_);
  notify_changed("all");
}

void CameraPanel::apply_to_project(Project& project) const {
  project.camera.image_width = state_.image_width;
  project.camera.image_height = state_.image_height;
  project.camera.fx = fx_pixels_;
  project.camera.fy = fy_pixels_;
  project.camera.cx = state_.principal_point_x;
  project.camera.cy = state_.principal_point_y;
  project.camera.source =
      (state_.filmback_source_state == FilmbackState::kKnown && !state_.focal_is_estimated)
          ? ParamSource::kKnown
          : ParamSource::kEstimated;

  project.camera.extra["filmback_w"] = state_.filmback_width_mm;
  project.camera.extra["filmback_h"] = state_.filmback_height_mm;
  project.camera.extra["pixel_aspect"] = state_.pixel_aspect;
  project.camera.extra["lens_model"] = state_.lens_model;

  // Priors
  const PriorMap priors = export_priors();
  for (const auto& [k, v] : priors) {
    project.priors[k] = v;
  }
}

PriorMap CameraPanel::export_priors() const {
  PriorMap priors;

  // Focal prior
  if (fx_pixels_ > 0.0) {
    Prior focal_prior;
    focal_prior.value = Eigen::VectorXd(1);
    focal_prior.value(0) = fx_pixels_;
    focal_prior.covariance = Eigen::MatrixXd(1, 1);
    const double sigma = preset_sigma(state_.focal_preset, fx_pixels_);
    focal_prior.covariance(0, 0) = sigma > 0.0 ? (sigma * sigma) : 1e-8;
    focal_prior.provenance = state_.focal_is_estimated                    ? Provenance::kEstimated
                             : state_.focal_preset == ParamPreset::kFixed ? Provenance::kMeasured
                                                                          : Provenance::kCommunity;
    priors["focal_length_px"] = std::move(focal_prior);
  }

  // Filmback width prior
  if (state_.filmback_width_mm > 0.0) {
    Filmback fb = (state_.filmback_source_state == FilmbackState::kKnown)
                      ? Filmback::known(state_.filmback_width_mm, state_.filmback_height_mm,
                                        state_.filmback_source)
                      : Filmback::estimated(state_.filmback_width_mm, state_.filmback_height_mm,
                                            state_.filmback_source);
    auto p_res = filmback_width_prior(fb);
    if (p_res.ok()) {
      priors["filmback_width_mm"] = std::move(p_res.value());
    }
  }

  return priors;
}

void CameraPanel::apply_to_param_block(ParamBlock& block) const {
  if (block.values.size() >= 4) {
    apply_preset(block, 0, state_.focal_preset, fx_pixels_, fx_pixels_);
    apply_preset(block, 1, state_.focal_preset, fy_pixels_, fy_pixels_);
    apply_preset(block, 2, state_.principal_point_preset, state_.principal_point_x,
                 static_cast<double>(state_.image_width));
    apply_preset(block, 3, state_.principal_point_preset, state_.principal_point_y,
                 static_cast<double>(state_.image_height));
  }
}

// ---- Undo / Redo Snapshot State ----

void CameraPanel::set_state(const CameraSetupState& state) {
  state_ = state;
  recompute_derived();
  notify_changed("all");
}

void CameraPanel::push_undo(const CameraSetupState& before, const CameraSetupState& after) {
  if (before == after) return;
  if (edit_stack_) {
    Project& proj = project_ ? *project_ : fallback_project_;
    edit_stack_->record(proj,
                        std::make_unique<CameraSetupCommand>(
                            before, after, [this](const CameraSetupState& s) { set_state(s); }));
  }
}

// ---- Observers ----

void CameraPanel::observe(Observer cb) {
  observers_.push_back(std::move(cb));
}

void CameraPanel::notify_changed(std::string_view field_id) {
  for (const auto& obs : observers_) {
    if (obs) {
      obs(field_id);
    }
  }
}

}  // namespace librecam
