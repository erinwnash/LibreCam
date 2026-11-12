// Schema-driven property editing for camera, tracker, lens and solve settings (chunk S08 08K).
// Plain C++ model with no Qt so it is tested headless.

#pragma once

#include <cmath>
#include <cstdint>
#include <functional>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include "librecam/param_state.hpp"
#include "librecam/result.hpp"
#include "model/selection.hpp"
#include "theme/tokens.hpp"

namespace librecam {

/// The domain target being inspected or edited in the properties panel.
enum class PropertyTarget : std::uint8_t {
  kCamera = 0,
  kTracker = 1,
  kLens = 2,
  kSolve = 3,
};

[[nodiscard]] const char* to_string(PropertyTarget target);
[[nodiscard]] Result<PropertyTarget> parse_property_target(std::string_view text);

/// State selector for a parameter (fixed / fine adjust / unknown).
enum class PropertyState : std::uint8_t {
  kFixed = 0,
  kFineAdjust = 1,
  kUnknown = 2,
};

[[nodiscard]] const char* to_string(PropertyState state);
[[nodiscard]] Result<PropertyState> parse_property_state(std::string_view text);
[[nodiscard]] PropertyState from_param_preset(ParamPreset preset);
[[nodiscard]] ParamPreset to_param_preset(PropertyState state);

/// Data type of a property.
enum class PropertyType : std::uint8_t {
  kNumber = 0,
  kInteger = 1,
  kBoolean = 2,
  kString = 3,
  kChoice = 4,
};

[[nodiscard]] const char* to_string(PropertyType type);

/// Badge specification displayed beside property fields in the UI.
/// Requirement 2: Badges for estimated values are consistent app-wide.
struct PropertyBadge {
  enum class Kind : std::uint8_t {
    kEstimated = 0,
    kDerived = 1,
    kFixed = 2,
    kCustom = 3,
  };

  Kind kind = Kind::kEstimated;
  std::string text = "Estimated";
  std::string tooltip = "Value is estimated or unverified";
  const char* color_hex = LibreCam::Theme::kStateWarning;

  [[nodiscard]] bool operator==(const PropertyBadge& other) const noexcept {
    return kind == other.kind && text == other.text &&
           std::string_view(color_hex) == std::string_view(other.color_hex);
  }

  [[nodiscard]] static PropertyBadge estimated(
      std::string tooltip = "Value is estimated or unverified") {
    PropertyBadge badge;
    badge.kind = Kind::kEstimated;
    badge.text = "Estimated";
    badge.tooltip = std::move(tooltip);
    badge.color_hex = LibreCam::Theme::kStateWarning;
    return badge;
  }

  [[nodiscard]] static PropertyBadge derived(
      std::string tooltip = "Value is derived from dependent properties") {
    PropertyBadge badge;
    badge.kind = Kind::kDerived;
    badge.text = "Derived";
    badge.tooltip = std::move(tooltip);
    badge.color_hex = LibreCam::Theme::kTextMuted;
    return badge;
  }
};

using PropertyValue = std::variant<double, int, bool, std::string>;

[[nodiscard]] double value_as_double(const PropertyValue& val);
[[nodiscard]] int value_as_int(const PropertyValue& val);
[[nodiscard]] bool value_as_bool(const PropertyValue& val);
[[nodiscard]] const std::string& value_as_string(const PropertyValue& val);

/// A single property in a schema.
struct Property {
  std::string id;
  std::string label;
  std::string category;
  std::string unit;
  PropertyType type = PropertyType::kNumber;
  PropertyValue value{0.0};

  bool supports_state = false;
  PropertyState state = PropertyState::kFixed;

  bool is_derived = false;
  std::string derived_expression;
  std::vector<std::string> depends_on;

  bool is_estimated = false;
  std::optional<PropertyBadge> badge;

  std::optional<double> min_value;
  std::optional<double> max_value;
  std::vector<std::string> choices;

  [[nodiscard]] double as_double() const {
    return value_as_double(value);
  }
  [[nodiscard]] int as_int() const {
    return value_as_int(value);
  }
  [[nodiscard]] bool as_bool() const {
    return value_as_bool(value);
  }
  [[nodiscard]] const std::string& as_string() const {
    return value_as_string(value);
  }
};

/// Schema-driven definition and state of properties for a target domain.
class PropertySchema {
 public:
  explicit PropertySchema(PropertyTarget target);

  [[nodiscard]] PropertyTarget target() const noexcept {
    return target_;
  }
  [[nodiscard]] const std::vector<Property>& properties() const noexcept {
    return properties_;
  }
  [[nodiscard]] const Property* find_property(std::string_view id) const noexcept;
  [[nodiscard]] Property* find_property(std::string_view id) noexcept;
  [[nodiscard]] bool has_property(std::string_view id) const noexcept;

  Status set_value(std::string_view id, PropertyValue val);
  Status set_state(std::string_view id, PropertyState state);
  void set_estimated(std::string_view id, bool estimated, std::string tooltip = "");

  void recompute_derived();

 private:
  PropertyTarget target_;
  std::vector<Property> properties_;
  std::unordered_map<std::string, std::size_t> index_;

  void init_camera_schema();
  void init_tracker_schema();
  void init_lens_schema();
  void init_solve_schema();

  [[nodiscard]] Status validate_value(const Property& prop, const PropertyValue& val) const;
  [[nodiscard]] Status validate_domain_constraints(std::string_view id,
                                                   const PropertyValue& val) const;
  void update_camera_derived();
  void update_tracker_derived();
  void update_lens_derived();
  void update_solve_derived();
};

/// High-level Properties panel managing schemas across targets and selection integration.
class PropertiesPanel {
 public:
  PropertiesPanel();
  explicit PropertiesPanel(SelectionModel& selection);

  [[nodiscard]] PropertyTarget target() const noexcept {
    return target_;
  }
  void set_target(PropertyTarget target);

  [[nodiscard]] const PropertySchema& current_schema() const noexcept;
  [[nodiscard]] PropertySchema& current_schema() noexcept;

  [[nodiscard]] const PropertySchema& schema(PropertyTarget target) const noexcept;
  [[nodiscard]] PropertySchema& schema(PropertyTarget target) noexcept;

  Status set_value(std::string_view id, PropertyValue val);
  Status set_state(std::string_view id, PropertyState state);

  void load_camera(double filmback_w, double filmback_h, double focal, double cx, double cy,
                   int img_w, int img_h, bool estimated_filmback = false,
                   bool estimated_focal = false);
  void load_tracker(int track_id, std::string_view mode, int pat_w, int pat_h, int srch_w,
                    int srch_h, int start_frame, int end_frame, double quality = 1.0,
                    bool is_estimated = false);
  void load_lens(std::string_view model, std::span<const double> params, double squeeze = 1.0,
                 bool is_estimated = false);
  void load_solve(std::string_view profile, int max_iter = 60, std::string_view loss = "cauchy",
                  double loss_scale = 2.0);

  using Observer = std::function<void(PropertyTarget target, std::string_view id)>;
  void observe(Observer observer);

 private:
  PropertyTarget target_ = PropertyTarget::kCamera;
  PropertySchema camera_schema_{PropertyTarget::kCamera};
  PropertySchema tracker_schema_{PropertyTarget::kTracker};
  PropertySchema lens_schema_{PropertyTarget::kLens};
  PropertySchema solve_schema_{PropertyTarget::kSolve};

  SelectionModel* selection_ = nullptr;
  std::vector<Observer> observers_;

  void on_selection_changed();
  void notify_changed(PropertyTarget target, std::string_view id);
};

}  // namespace librecam
