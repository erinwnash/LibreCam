// Schema-driven property editing for camera, tracker, lens and solve settings (chunk S08 08K).

#include "props/properties_panel.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <string>
#include <string_view>
#include <utility>

namespace librecam {

namespace {

constexpr double kRadToDeg = 180.0 / std::numbers::pi;

}  // namespace

const char* to_string(PropertyTarget target) {
  switch (target) {
    case PropertyTarget::kCamera:
      return "camera";
    case PropertyTarget::kTracker:
      return "tracker";
    case PropertyTarget::kLens:
      return "lens";
    case PropertyTarget::kSolve:
      return "solve";
  }
  return "camera";
}

Result<PropertyTarget> parse_property_target(std::string_view text) {
  if (text == "camera") return PropertyTarget::kCamera;
  if (text == "tracker") return PropertyTarget::kTracker;
  if (text == "lens") return PropertyTarget::kLens;
  if (text == "solve") return PropertyTarget::kSolve;
  return Error{"Unknown property target: " + std::string(text)};
}

const char* to_string(PropertyState state) {
  switch (state) {
    case PropertyState::kFixed:
      return "fixed";
    case PropertyState::kFineAdjust:
      return "fine adjust";
    case PropertyState::kUnknown:
      return "unknown";
  }
  return "fixed";
}

Result<PropertyState> parse_property_state(std::string_view text) {
  if (text == "fixed") return PropertyState::kFixed;
  if (text == "fine adjust" || text == "fine_adjust" || text == "fine-adjust") {
    return PropertyState::kFineAdjust;
  }
  if (text == "unknown") return PropertyState::kUnknown;
  return Error{"Unknown property state: " + std::string(text)};
}

PropertyState from_param_preset(ParamPreset preset) {
  switch (preset) {
    case ParamPreset::kFixed:
      return PropertyState::kFixed;
    case ParamPreset::kFineAdjust:
      return PropertyState::kFineAdjust;
    case ParamPreset::kUnknown:
      return PropertyState::kUnknown;
  }
  return PropertyState::kFixed;
}

ParamPreset to_param_preset(PropertyState state) {
  switch (state) {
    case PropertyState::kFixed:
      return ParamPreset::kFixed;
    case PropertyState::kFineAdjust:
      return ParamPreset::kFineAdjust;
    case PropertyState::kUnknown:
      return ParamPreset::kUnknown;
  }
  return ParamPreset::kFixed;
}

const char* to_string(PropertyType type) {
  switch (type) {
    case PropertyType::kNumber:
      return "number";
    case PropertyType::kInteger:
      return "integer";
    case PropertyType::kBoolean:
      return "boolean";
    case PropertyType::kString:
      return "string";
    case PropertyType::kChoice:
      return "choice";
  }
  return "number";
}

double value_as_double(const PropertyValue& val) {
  if (const auto* d = std::get_if<double>(&val)) return *d;
  if (const auto* i = std::get_if<int>(&val)) return static_cast<double>(*i);
  return 0.0;
}

int value_as_int(const PropertyValue& val) {
  if (const auto* i = std::get_if<int>(&val)) return *i;
  if (const auto* d = std::get_if<double>(&val)) return static_cast<int>(*d);
  return 0;
}

bool value_as_bool(const PropertyValue& val) {
  if (const auto* b = std::get_if<bool>(&val)) return *b;
  return false;
}

const std::string& value_as_string(const PropertyValue& val) {
  static const std::string k_empty;
  if (const auto* s = std::get_if<std::string>(&val)) return *s;
  return k_empty;
}

// ---------------------------------------------------------------------------
// PropertySchema
// ---------------------------------------------------------------------------

PropertySchema::PropertySchema(PropertyTarget target) : target_(target) {
  switch (target_) {
    case PropertyTarget::kCamera:
      init_camera_schema();
      break;
    case PropertyTarget::kTracker:
      init_tracker_schema();
      break;
    case PropertyTarget::kLens:
      init_lens_schema();
      break;
    case PropertyTarget::kSolve:
      init_solve_schema();
      break;
  }
  recompute_derived();
}

const Property* PropertySchema::find_property(std::string_view id) const noexcept {
  const auto it = index_.find(std::string(id));
  if (it == index_.end()) return nullptr;
  return &properties_[it->second];
}

Property* PropertySchema::find_property(std::string_view id) noexcept {
  const auto it = index_.find(std::string(id));
  if (it == index_.end()) return nullptr;
  return &properties_[it->second];
}

bool PropertySchema::has_property(std::string_view id) const noexcept {
  return index_.find(std::string(id)) != index_.end();
}

Status PropertySchema::set_value(std::string_view id, PropertyValue val) {
  Property* prop = find_property(id);
  if (!prop) {
    return Status(Error{"Property '" + std::string(id) + "' not found"});
  }
  if (prop->is_derived) {
    return Status(
        Error{"Property '" + std::string(id) + "' is derived and cannot be set directly"});
  }

  Status type_status = validate_value(*prop, val);
  if (!type_status.ok()) return type_status;

  Status domain_status = validate_domain_constraints(id, val);
  if (!domain_status.ok()) return domain_status;

  prop->value = std::move(val);
  recompute_derived();
  return ok_status();
}

Status PropertySchema::set_state(std::string_view id, PropertyState state) {
  Property* prop = find_property(id);
  if (!prop) {
    return Status(Error{"Property '" + std::string(id) + "' not found"});
  }
  if (!prop->supports_state) {
    return Status(
        Error{"Property '" + std::string(id) + "' does not support parameter state selection"});
  }
  prop->state = state;
  return ok_status();
}

void PropertySchema::set_estimated(std::string_view id, bool estimated, std::string tooltip) {
  Property* prop = find_property(id);
  if (!prop) return;

  prop->is_estimated = estimated;
  if (estimated) {
    prop->badge = PropertyBadge::estimated(tooltip.empty() ? "Value is estimated or unverified"
                                                           : std::move(tooltip));
  } else if (prop->is_derived) {
    prop->badge = PropertyBadge::derived();
  } else {
    prop->badge.reset();
  }
}

void PropertySchema::recompute_derived() {
  switch (target_) {
    case PropertyTarget::kCamera:
      update_camera_derived();
      break;
    case PropertyTarget::kTracker:
      update_tracker_derived();
      break;
    case PropertyTarget::kLens:
      update_lens_derived();
      break;
    case PropertyTarget::kSolve:
      update_solve_derived();
      break;
  }
}

Status PropertySchema::validate_value(const Property& prop, const PropertyValue& val) const {
  switch (prop.type) {
    case PropertyType::kNumber:
      if (!std::holds_alternative<double>(val) && !std::holds_alternative<int>(val)) {
        return Status(Error{"Property '" + prop.id + "' expects numeric value"});
      }
      break;
    case PropertyType::kInteger:
      if (!std::holds_alternative<int>(val) && !std::holds_alternative<double>(val)) {
        return Status(Error{"Property '" + prop.id + "' expects integer value"});
      }
      break;
    case PropertyType::kBoolean:
      if (!std::holds_alternative<bool>(val)) {
        return Status(Error{"Property '" + prop.id + "' expects boolean value"});
      }
      break;
    case PropertyType::kString:
      if (!std::holds_alternative<std::string>(val)) {
        return Status(Error{"Property '" + prop.id + "' expects string value"});
      }
      break;
    case PropertyType::kChoice: {
      if (!std::holds_alternative<std::string>(val)) {
        return Status(Error{"Property '" + prop.id + "' expects choice string"});
      }
      const auto& str = std::get<std::string>(val);
      if (std::ranges::find(prop.choices, str) == prop.choices.end()) {
        return Status(
            Error{"Value '" + str + "' is not a valid choice for property '" + prop.id + "'"});
      }
      break;
    }
  }

  if (prop.min_value) {
    const double num = value_as_double(val);
    if (num < *prop.min_value) {
      return Status(Error{"Value for '" + prop.id + "' is below minimum (" +
                          std::to_string(*prop.min_value) + ")"});
    }
  }
  if (prop.max_value) {
    const double num = value_as_double(val);
    if (num > *prop.max_value) {
      return Status(Error{"Value for '" + prop.id + "' exceeds maximum (" +
                          std::to_string(*prop.max_value) + ")"});
    }
  }
  return ok_status();
}

Status PropertySchema::validate_domain_constraints(std::string_view id,
                                                   const PropertyValue& val) const {
  if (target_ == PropertyTarget::kCamera) {
    if (id == "filmback_width_mm" || id == "filmback_height_mm") {
      if (value_as_double(val) <= 0.0) {
        return Status(Error{"Filmback dimensions must be positive"});
      }
    } else if (id == "focal_length_mm") {
      if (value_as_double(val) <= 0.0) {
        return Status(Error{"Focal length must be positive"});
      }
    } else if (id == "pixel_aspect") {
      if (value_as_double(val) <= 0.0) {
        return Status(Error{"Pixel aspect must be positive"});
      }
    } else if (id == "image_width" || id == "image_height") {
      if (value_as_int(val) <= 0) {
        return Status(Error{"Image dimensions must be positive"});
      }
    }
  } else if (target_ == PropertyTarget::kTracker) {
    if (id == "pattern_width") {
      const int w = value_as_int(val);
      const int sw = find_property("search_width")->as_int();
      if (w <= 0) return Status(Error{"Window dimensions must be positive"});
      if (w > sw) return Status(Error{"Pattern window cannot exceed search window"});
    } else if (id == "pattern_height") {
      const int h = value_as_int(val);
      const int sh = find_property("search_height")->as_int();
      if (h <= 0) return Status(Error{"Window dimensions must be positive"});
      if (h > sh) return Status(Error{"Pattern window cannot exceed search window"});
    } else if (id == "search_width") {
      const int sw = value_as_int(val);
      const int pw = find_property("pattern_width")->as_int();
      if (sw <= 0) return Status(Error{"Window dimensions must be positive"});
      if (sw < pw) return Status(Error{"Search window cannot be smaller than pattern window"});
    } else if (id == "search_height") {
      const int sh = value_as_int(val);
      const int ph = find_property("pattern_height")->as_int();
      if (sh <= 0) return Status(Error{"Window dimensions must be positive"});
      if (sh < ph) return Status(Error{"Search window cannot be smaller than pattern window"});
    } else if (id == "start_frame") {
      const int start = value_as_int(val);
      const int end = find_property("end_frame")->as_int();
      if (start > end) return Status(Error{"Start frame cannot succeed end frame"});
    } else if (id == "end_frame") {
      const int end = value_as_int(val);
      const int start = find_property("start_frame")->as_int();
      if (end < start) return Status(Error{"End frame cannot precede start frame"});
    } else if (id == "warp_model") {
      const std::string mode = find_property("mode")->as_string();
      const std::string warp = value_as_string(val);
      if ((mode == "marker" || mode == "corner") && warp != "translation") {
        return Status(Error{"Warp model not applicable for point tracker modes"});
      }
    }
  } else if (target_ == PropertyTarget::kLens) {
    const std::string model = find_property("lens_model")->as_string();
    if (model == "pinhole") {
      if (id == "k1" || id == "k2" || id == "p1" || id == "p2" || id == "k3") {
        return Status(Error{"Distortion parameters are disabled for pinhole lens model"});
      }
    }
    if (id == "squeeze" && value_as_double(val) <= 0.0) {
      return Status(Error{"Squeeze factor must be positive"});
    }
    if (id == "k1" || id == "k2" || id == "k3") {
      const double v = value_as_double(val);
      if (std::abs(v) > 5.0) {
        return Status(Error{"Lens parameter out of valid range"});
      }
    }
  } else if (target_ == PropertyTarget::kSolve) {
    const std::string prof = find_property("profile")->as_string();
    if (prof != "custom") {
      if (id == "max_iterations" || id == "reweighting_rounds" || id == "lens_model_selection" ||
          id == "covariance" || id == "identifiability") {
        return Status(
            Error{"Field '" + std::string(id) +
                  "' is derived from solve profile preset; switch to custom profile to edit"});
      }
    }
    if (id == "max_iterations" && value_as_int(val) <= 0) {
      return Status(Error{"Maximum iterations must be positive"});
    }
    if (id == "loss_scale" && value_as_double(val) <= 0.0) {
      return Status(Error{"Loss scale must be positive"});
    }
    if (id == "restarts" && value_as_int(val) <= 0) {
      return Status(Error{"Restart count must be positive"});
    }
    if (id == "reweighting_rounds" && value_as_int(val) < 0) {
      return Status(Error{"Reweighting rounds cannot be negative"});
    }
  }
  return ok_status();
}

void PropertySchema::init_camera_schema() {
  properties_ = {
      Property{.id = "filmback_width_mm",
               .label = "Filmback Width",
               .category = "Filmback",
               .unit = "mm",
               .type = PropertyType::kNumber,
               .value = 36.0,
               .supports_state = true,
               .state = PropertyState::kFixed,
               .min_value = 0.1,
               .max_value = 500.0},
      Property{.id = "filmback_height_mm",
               .label = "Filmback Height",
               .category = "Filmback",
               .unit = "mm",
               .type = PropertyType::kNumber,
               .value = 24.0,
               .supports_state = true,
               .state = PropertyState::kFixed,
               .min_value = 0.1,
               .max_value = 500.0},
      Property{.id = "film_aspect",
               .label = "Film Aspect",
               .category = "Filmback",
               .unit = "ratio",
               .type = PropertyType::kNumber,
               .value = 1.5,
               .is_derived = true,
               .derived_expression = "filmback_width_mm / filmback_height_mm",
               .depends_on = {"filmback_width_mm", "filmback_height_mm"},
               .badge = PropertyBadge::derived()},
      Property{.id = "focal_length_mm",
               .label = "Focal Length",
               .category = "Optics",
               .unit = "mm",
               .type = PropertyType::kNumber,
               .value = 50.0,
               .supports_state = true,
               .state = PropertyState::kFixed,
               .min_value = 0.1,
               .max_value = 5000.0},
      Property{.id = "hfov_deg",
               .label = "Horizontal FOV",
               .category = "Optics",
               .unit = "deg",
               .type = PropertyType::kNumber,
               .value = 0.0,
               .is_derived = true,
               .derived_expression = "2 * atan(filmback_width / (2 * focal))",
               .depends_on = {"filmback_width_mm", "focal_length_mm"},
               .badge = PropertyBadge::derived()},
      Property{.id = "vfov_deg",
               .label = "Vertical FOV",
               .category = "Optics",
               .unit = "deg",
               .type = PropertyType::kNumber,
               .value = 0.0,
               .is_derived = true,
               .derived_expression = "2 * atan(filmback_height / (2 * focal))",
               .depends_on = {"filmback_height_mm", "focal_length_mm"},
               .badge = PropertyBadge::derived()},
      Property{.id = "pixel_aspect",
               .label = "Pixel Aspect",
               .category = "Geometry",
               .unit = "ratio",
               .type = PropertyType::kNumber,
               .value = 1.0,
               .min_value = 0.01,
               .max_value = 10.0},
      Property{.id = "image_width",
               .label = "Image Width",
               .category = "Geometry",
               .unit = "px",
               .type = PropertyType::kInteger,
               .value = 1920,
               .min_value = 1.0,
               .max_value = 65536.0},
      Property{.id = "image_height",
               .label = "Image Height",
               .category = "Geometry",
               .unit = "px",
               .type = PropertyType::kInteger,
               .value = 1080,
               .min_value = 1.0,
               .max_value = 65536.0},
      Property{.id = "principal_point_x",
               .label = "Principal Point X",
               .category = "Geometry",
               .unit = "px",
               .type = PropertyType::kNumber,
               .value = 960.0,
               .supports_state = true,
               .state = PropertyState::kFixed},
      Property{.id = "principal_point_y",
               .label = "Principal Point Y",
               .category = "Geometry",
               .unit = "px",
               .type = PropertyType::kNumber,
               .value = 540.0,
               .supports_state = true,
               .state = PropertyState::kFixed},
      Property{.id = "lens_centre_offset_x_mm",
               .label = "Lens Centre Offset X",
               .category = "Geometry",
               .unit = "mm",
               .type = PropertyType::kNumber,
               .value = 0.0,
               .is_derived = true,
               .derived_expression = "(cx - img_w / 2) * (w / img_w)",
               .depends_on = {"principal_point_x", "image_width", "filmback_width_mm"},
               .badge = PropertyBadge::derived()},
      Property{.id = "lens_centre_offset_y_mm",
               .label = "Lens Centre Offset Y",
               .category = "Geometry",
               .unit = "mm",
               .type = PropertyType::kNumber,
               .value = 0.0,
               .is_derived = true,
               .derived_expression = "(cy - img_h / 2) * (h / img_h)",
               .depends_on = {"principal_point_y", "image_height", "filmback_height_mm"},
               .badge = PropertyBadge::derived()},
  };

  for (std::size_t i = 0; i < properties_.size(); ++i) {
    index_[properties_[i].id] = i;
  }
}

void PropertySchema::init_tracker_schema() {
  properties_ = {
      Property{.id = "track_id",
               .label = "Tracker ID",
               .category = "Tracker",
               .unit = "",
               .type = PropertyType::kInteger,
               .value = 1,
               .min_value = 0.0},
      Property{.id = "mode",
               .label = "Tracking Mode",
               .category = "Algorithm",
               .unit = "",
               .type = PropertyType::kChoice,
               .value = std::string("pattern"),
               .choices = {"pattern", "marker", "corner"}},
      Property{.id = "warp_model",
               .label = "Warp Model",
               .category = "Algorithm",
               .unit = "",
               .type = PropertyType::kChoice,
               .value = std::string("affine"),
               .choices = {"translation", "affine", "perspective"}},
      Property{.id = "quality",
               .label = "Quality",
               .category = "Status",
               .unit = "ratio",
               .type = PropertyType::kNumber,
               .value = 1.0,
               .min_value = 0.0,
               .max_value = 1.0},
      Property{.id = "pattern_width",
               .label = "Pattern Width",
               .category = "Window",
               .unit = "px",
               .type = PropertyType::kInteger,
               .value = 21,
               .min_value = 1.0,
               .max_value = 1024.0},
      Property{.id = "pattern_height",
               .label = "Pattern Height",
               .category = "Window",
               .unit = "px",
               .type = PropertyType::kInteger,
               .value = 21,
               .min_value = 1.0,
               .max_value = 1024.0},
      Property{.id = "search_width",
               .label = "Search Width",
               .category = "Window",
               .unit = "px",
               .type = PropertyType::kInteger,
               .value = 61,
               .min_value = 1.0,
               .max_value = 2048.0},
      Property{.id = "search_height",
               .label = "Search Height",
               .category = "Window",
               .unit = "px",
               .type = PropertyType::kInteger,
               .value = 61,
               .min_value = 1.0,
               .max_value = 2048.0},
      Property{.id = "search_margin_x",
               .label = "Search Margin X",
               .category = "Window",
               .unit = "px",
               .type = PropertyType::kInteger,
               .value = 20,
               .is_derived = true,
               .derived_expression = "(search_width - pattern_width) / 2",
               .depends_on = {"pattern_width", "search_width"},
               .badge = PropertyBadge::derived()},
      Property{.id = "search_margin_y",
               .label = "Search Margin Y",
               .category = "Window",
               .unit = "px",
               .type = PropertyType::kInteger,
               .value = 20,
               .is_derived = true,
               .derived_expression = "(search_height - pattern_height) / 2",
               .depends_on = {"pattern_height", "search_height"},
               .badge = PropertyBadge::derived()},
      Property{.id = "start_frame",
               .label = "Start Frame",
               .category = "Lifespan",
               .unit = "frame",
               .type = PropertyType::kInteger,
               .value = 1},
      Property{.id = "end_frame",
               .label = "End Frame",
               .category = "Lifespan",
               .unit = "frame",
               .type = PropertyType::kInteger,
               .value = 100},
      Property{.id = "track_length",
               .label = "Track Length",
               .category = "Lifespan",
               .unit = "frames",
               .type = PropertyType::kInteger,
               .value = 100,
               .is_derived = true,
               .derived_expression = "end_frame - start_frame + 1",
               .depends_on = {"start_frame", "end_frame"},
               .badge = PropertyBadge::derived()},
  };

  for (std::size_t i = 0; i < properties_.size(); ++i) {
    index_[properties_[i].id] = i;
  }
}

void PropertySchema::init_lens_schema() {
  properties_ = {
      Property{.id = "lens_model",
               .label = "Lens Model",
               .category = "Model",
               .unit = "",
               .type = PropertyType::kChoice,
               .value = std::string("brown"),
               .choices = {"pinhole", "brown", "fisheye", "division"}},
      Property{.id = "provenance",
               .label = "Provenance",
               .category = "Provenance",
               .unit = "",
               .type = PropertyType::kChoice,
               .value = std::string("generic"),
               .choices = {"measured", "community", "family", "generic", "solved", "estimated"}},
      Property{.id = "squeeze",
               .label = "Anamorphic Squeeze",
               .category = "Geometry",
               .unit = "ratio",
               .type = PropertyType::kNumber,
               .value = 1.0,
               .min_value = 0.1,
               .max_value = 10.0},
      Property{.id = "k1",
               .label = "Radial k1",
               .category = "Distortion",
               .unit = "",
               .type = PropertyType::kNumber,
               .value = 0.0,
               .supports_state = true,
               .state = PropertyState::kFixed,
               .min_value = -5.0,
               .max_value = 5.0},
      Property{.id = "k2",
               .label = "Radial k2",
               .category = "Distortion",
               .unit = "",
               .type = PropertyType::kNumber,
               .value = 0.0,
               .supports_state = true,
               .state = PropertyState::kFixed,
               .min_value = -5.0,
               .max_value = 5.0},
      Property{.id = "p1",
               .label = "Tangential p1",
               .category = "Distortion",
               .unit = "",
               .type = PropertyType::kNumber,
               .value = 0.0,
               .supports_state = true,
               .state = PropertyState::kFixed,
               .min_value = -2.0,
               .max_value = 2.0},
      Property{.id = "p2",
               .label = "Tangential p2",
               .category = "Distortion",
               .unit = "",
               .type = PropertyType::kNumber,
               .value = 0.0,
               .supports_state = true,
               .state = PropertyState::kFixed,
               .min_value = -2.0,
               .max_value = 2.0},
      Property{.id = "k3",
               .label = "Radial k3",
               .category = "Distortion",
               .unit = "",
               .type = PropertyType::kNumber,
               .value = 0.0,
               .supports_state = true,
               .state = PropertyState::kFixed,
               .min_value = -5.0,
               .max_value = 5.0},
      Property{.id = "max_undistorted_radius",
               .label = "Max Valid Radius",
               .category = "Distortion",
               .unit = "ratio",
               .type = PropertyType::kNumber,
               .value = 2.0,
               .is_derived = true,
               .derived_expression = "domain inversion limit",
               .depends_on = {"lens_model", "k1", "k2"},
               .badge = PropertyBadge::derived()},
      Property{.id = "is_invertible",
               .label = "Invertible in Domain",
               .category = "Distortion",
               .unit = "",
               .type = PropertyType::kBoolean,
               .value = true,
               .is_derived = true,
               .derived_expression = "monotonic radial derivative check",
               .depends_on = {"lens_model", "k1", "k2"},
               .badge = PropertyBadge::derived()},
  };

  for (std::size_t i = 0; i < properties_.size(); ++i) {
    index_[properties_[i].id] = i;
  }
}

void PropertySchema::init_solve_schema() {
  properties_ = {
      Property{.id = "profile",
               .label = "Solve Profile",
               .category = "Profile",
               .unit = "",
               .type = PropertyType::kChoice,
               .value = std::string("standard"),
               .choices = {"fast", "standard", "thorough", "custom"}},
      Property{.id = "loss_kind",
               .label = "Robust Loss",
               .category = "Optimization",
               .unit = "",
               .type = PropertyType::kChoice,
               .value = std::string("cauchy"),
               .choices = {"cauchy", "huber", "trivial"}},
      Property{.id = "loss_scale",
               .label = "Loss Scale",
               .category = "Optimization",
               .unit = "px",
               .type = PropertyType::kNumber,
               .value = 2.0,
               .min_value = 0.01,
               .max_value = 100.0},
      Property{.id = "max_iterations",
               .label = "Max Iterations",
               .category = "Optimization",
               .unit = "",
               .type = PropertyType::kInteger,
               .value = 60,
               .min_value = 1.0,
               .max_value = 1000.0},
      Property{.id = "restarts",
               .label = "Restarts",
               .category = "Optimization",
               .unit = "",
               .type = PropertyType::kInteger,
               .value = 1,
               .min_value = 1.0,
               .max_value = 100.0},
      Property{.id = "reweighting_rounds",
               .label = "Reweighting Rounds",
               .category = "Optimization",
               .unit = "",
               .type = PropertyType::kInteger,
               .value = 0,
               .min_value = 0.0,
               .max_value = 10.0},
      Property{.id = "lens_model_selection",
               .label = "Lens Selection",
               .category = "Stages",
               .unit = "",
               .type = PropertyType::kBoolean,
               .value = true},
      Property{.id = "covariance",
               .label = "Compute Covariance",
               .category = "Stages",
               .unit = "",
               .type = PropertyType::kBoolean,
               .value = false},
      Property{.id = "identifiability",
               .label = "Check Identifiability",
               .category = "Stages",
               .unit = "",
               .type = PropertyType::kBoolean,
               .value = true},
      Property{.id = "staged_release",
               .label = "Staged Release",
               .category = "Stages",
               .unit = "",
               .type = PropertyType::kBoolean,
               .value = true},
  };

  for (std::size_t i = 0; i < properties_.size(); ++i) {
    index_[properties_[i].id] = i;
  }
}

void PropertySchema::update_camera_derived() {
  const double w = find_property("filmback_width_mm")->as_double();
  const double h = find_property("filmback_height_mm")->as_double();
  const double f = find_property("focal_length_mm")->as_double();
  const double cx = find_property("principal_point_x")->as_double();
  const double cy = find_property("principal_point_y")->as_double();
  const double img_w = find_property("image_width")->as_double();
  const double img_h = find_property("image_height")->as_double();

  if (h > 0.0) {
    auto* fa = find_property("film_aspect");
    fa->value = w / h;
    fa->badge = PropertyBadge::derived();
  }
  if (f > 0.0) {
    auto* hfov = find_property("hfov_deg");
    hfov->value = 2.0 * std::atan(w / (2.0 * f)) * kRadToDeg;
    hfov->badge = PropertyBadge::derived();

    auto* vfov = find_property("vfov_deg");
    vfov->value = 2.0 * std::atan(h / (2.0 * f)) * kRadToDeg;
    vfov->badge = PropertyBadge::derived();
  }
  if (img_w > 0.0) {
    auto* ox = find_property("lens_centre_offset_x_mm");
    ox->value = (cx - img_w / 2.0) * (w / img_w);
    ox->badge = PropertyBadge::derived();
  }
  if (img_h > 0.0) {
    auto* oy = find_property("lens_centre_offset_y_mm");
    oy->value = (cy - img_h / 2.0) * (h / img_h);
    oy->badge = PropertyBadge::derived();
  }
}

void PropertySchema::update_tracker_derived() {
  const int pat_w = find_property("pattern_width")->as_int();
  const int pat_h = find_property("pattern_height")->as_int();
  const int srch_w = find_property("search_width")->as_int();
  const int srch_h = find_property("search_height")->as_int();
  const int start_f = find_property("start_frame")->as_int();
  const int end_f = find_property("end_frame")->as_int();

  auto* len = find_property("track_length");
  len->value = end_f - start_f + 1;
  len->badge = PropertyBadge::derived();

  auto* mx = find_property("search_margin_x");
  mx->value = (srch_w - pat_w) / 2;
  mx->badge = PropertyBadge::derived();

  auto* my = find_property("search_margin_y");
  my->value = (srch_h - pat_h) / 2;
  my->badge = PropertyBadge::derived();
}

void PropertySchema::update_lens_derived() {
  const auto* model = find_property("lens_model");
  const bool is_pinhole = (model->as_string() == "pinhole");
  static constexpr std::array<const char*, 5> kDistortParams = {"k1", "k2", "p1", "p2", "k3"};

  for (const char* p_name : kDistortParams) {
    auto* p = find_property(p_name);
    if (p) {
      if (is_pinhole) {
        p->value = 0.0;
        p->is_derived = true;
        p->badge = PropertyBadge::derived("Disabled for pinhole lens");
      } else {
        p->is_derived = false;
        if (!p->is_estimated) {
          p->badge.reset();
        }
      }
    }
  }

  auto* r_prop = find_property("max_undistorted_radius");
  auto* inv_prop = find_property("is_invertible");
  if (is_pinhole) {
    r_prop->value = 100.0;
    r_prop->badge = PropertyBadge::derived();
    inv_prop->value = true;
    inv_prop->badge = PropertyBadge::derived();
  } else {
    const double k1 = find_property("k1")->as_double();
    const double k2 = find_property("k2")->as_double();
    bool invertible = true;
    double max_r = 2.0;
    for (int step = 2; step <= 60; ++step) {
      const double r = static_cast<double>(step) * 0.05;
      const double r2 = r * r;
      const double r4 = r2 * r2;
      const double deriv = 1.0 + 3.0 * k1 * r2 + 5.0 * k2 * r4;
      if (deriv <= 0.0) {
        invertible = false;
        max_r = r;
        break;
      }
    }
    r_prop->value = max_r;
    r_prop->badge = PropertyBadge::derived();
    inv_prop->value = invertible;
    inv_prop->badge = PropertyBadge::derived();
  }
}

void PropertySchema::update_solve_derived() {
  const auto* prof_prop = find_property("profile");
  const std::string prof = prof_prop->as_string();
  const bool is_preset = (prof != "custom");

  auto* iter = find_property("max_iterations");
  auto* rounds = find_property("reweighting_rounds");
  auto* lms = find_property("lens_model_selection");
  auto* cov = find_property("covariance");
  auto* ident = find_property("identifiability");

  if (prof == "fast") {
    iter->value = 40;
    rounds->value = 0;
    lms->value = false;
    cov->value = false;
    ident->value = false;
  } else if (prof == "standard") {
    iter->value = 60;
    rounds->value = 0;
    lms->value = true;
    cov->value = false;
    ident->value = true;
  } else if (prof == "thorough") {
    iter->value = 100;
    rounds->value = 2;
    lms->value = true;
    cov->value = true;
    ident->value = true;
  }

  for (Property* p : {iter, rounds, lms, cov, ident}) {
    p->is_derived = is_preset;
    if (is_preset) {
      p->badge = PropertyBadge::derived("Controlled by solve profile preset");
    } else if (!p->is_estimated) {
      p->badge.reset();
    }
  }
}

// ---------------------------------------------------------------------------
// PropertiesPanel
// ---------------------------------------------------------------------------

PropertiesPanel::PropertiesPanel() = default;

PropertiesPanel::PropertiesPanel(SelectionModel& selection) : selection_(&selection) {
  selection_->observe([this] { on_selection_changed(); });
}

void PropertiesPanel::set_target(PropertyTarget target) {
  if (target_ == target) return;
  target_ = target;
  notify_changed(target_, "");
}

const PropertySchema& PropertiesPanel::current_schema() const noexcept {
  return schema(target_);
}

PropertySchema& PropertiesPanel::current_schema() noexcept {
  return schema(target_);
}

const PropertySchema& PropertiesPanel::schema(PropertyTarget target) const noexcept {
  switch (target) {
    case PropertyTarget::kCamera:
      return camera_schema_;
    case PropertyTarget::kTracker:
      return tracker_schema_;
    case PropertyTarget::kLens:
      return lens_schema_;
    case PropertyTarget::kSolve:
      return solve_schema_;
  }
  return camera_schema_;
}

PropertySchema& PropertiesPanel::schema(PropertyTarget target) noexcept {
  switch (target) {
    case PropertyTarget::kCamera:
      return camera_schema_;
    case PropertyTarget::kTracker:
      return tracker_schema_;
    case PropertyTarget::kLens:
      return lens_schema_;
    case PropertyTarget::kSolve:
      return solve_schema_;
  }
  return camera_schema_;
}

Status PropertiesPanel::set_value(std::string_view id, PropertyValue val) {
  const Status s = current_schema().set_value(id, std::move(val));
  if (s.ok()) {
    notify_changed(target_, id);
  }
  return s;
}

Status PropertiesPanel::set_state(std::string_view id, PropertyState state) {
  const Status s = current_schema().set_state(id, state);
  if (s.ok()) {
    notify_changed(target_, id);
  }
  return s;
}

void PropertiesPanel::load_camera(double filmback_w, double filmback_h, double focal, double cx,
                                  double cy, int img_w, int img_h, bool estimated_filmback,
                                  bool estimated_focal) {
  auto& s = schema(PropertyTarget::kCamera);
  (void)s.set_value("filmback_width_mm", filmback_w);
  (void)s.set_value("filmback_height_mm", filmback_h);
  (void)s.set_value("focal_length_mm", focal);
  (void)s.set_value("principal_point_x", cx);
  (void)s.set_value("principal_point_y", cy);
  (void)s.set_value("image_width", img_w);
  (void)s.set_value("image_height", img_h);

  s.set_estimated("filmback_width_mm", estimated_filmback);
  s.set_estimated("filmback_height_mm", estimated_filmback);
  s.set_estimated("focal_length_mm", estimated_focal);

  notify_changed(PropertyTarget::kCamera, "");
}

void PropertiesPanel::load_tracker(int track_id, std::string_view mode, int pat_w, int pat_h,
                                   int srch_w, int srch_h, int start_frame, int end_frame,
                                   double quality, bool is_estimated) {
  auto& s = schema(PropertyTarget::kTracker);
  (void)s.set_value("track_id", track_id);
  (void)s.set_value("mode", std::string(mode));
  (void)s.set_value("search_width", srch_w);
  (void)s.set_value("search_height", srch_h);
  (void)s.set_value("pattern_width", pat_w);
  (void)s.set_value("pattern_height", pat_h);
  (void)s.set_value("start_frame", start_frame);
  (void)s.set_value("end_frame", end_frame);
  (void)s.set_value("quality", quality);

  s.set_estimated("quality", is_estimated);

  notify_changed(PropertyTarget::kTracker, "");
}

void PropertiesPanel::load_lens(std::string_view model, std::span<const double> params,
                                double squeeze, bool is_estimated) {
  auto& s = schema(PropertyTarget::kLens);
  (void)s.set_value("lens_model", std::string(model));
  (void)s.set_value("squeeze", squeeze);
  if (is_estimated) {
    (void)s.set_value("provenance", std::string("estimated"));
  }

  static constexpr std::array<const char*, 5> kParams = {"k1", "k2", "p1", "p2", "k3"};
  for (std::size_t i = 0; i < params.size() && i < 5; ++i) {
    (void)s.set_value(kParams[i], params[i]);
    s.set_estimated(kParams[i], is_estimated);
  }

  notify_changed(PropertyTarget::kLens, "");
}

void PropertiesPanel::load_solve(std::string_view profile, int max_iter, std::string_view loss,
                                 double loss_scale) {
  auto& s = schema(PropertyTarget::kSolve);
  (void)s.set_value("profile", std::string(profile));
  (void)s.set_value("loss_kind", std::string(loss));
  (void)s.set_value("loss_scale", loss_scale);
  if (profile == "custom") {
    (void)s.set_value("max_iterations", max_iter);
  }

  notify_changed(PropertyTarget::kSolve, "");
}

void PropertiesPanel::observe(Observer observer) {
  observers_.push_back(std::move(observer));
}

void PropertiesPanel::on_selection_changed() {
  if (!selection_) return;
  if (const auto track = selection_->selected_track()) {
    set_target(PropertyTarget::kTracker);
    auto& s = schema(PropertyTarget::kTracker);
    (void)s.set_value("track_id", *track);
  } else {
    set_target(PropertyTarget::kCamera);
  }
}

void PropertiesPanel::notify_changed(PropertyTarget target, std::string_view id) {
  for (const auto& obs : observers_) {
    obs(target, id);
  }
}

}  // namespace librecam
