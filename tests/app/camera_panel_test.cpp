#include "camera/camera_panel.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <numbers>
#include <string>
#include <vector>

#include "librecam/param_state.hpp"
#include "librecam/project.hpp"
#include "model/undo.hpp"
#include "props/properties_panel.hpp"
#include "theme/tokens.hpp"

using Catch::Matchers::WithinAbs;
using namespace librecam;

TEST_CASE("camera_panel: panel registration and descriptor", "[camera_panel][panes]") {
  const auto desc = CameraPanel::descriptor();
  CHECK(desc.id == CameraPanel::kPanelId);
  CHECK(desc.id == "camera");
  CHECK_FALSE(desc.name.empty());
}

TEST_CASE("camera_panel: filmback dimensions, presets, and candidate estimation",
          "[camera_panel][filmback]") {
  CameraPanel panel;

  SECTION("default filmback is Full Frame 35mm") {
    CHECK_THAT(panel.filmback_width_mm(), WithinAbs(36.0, 1e-3));
    CHECK_THAT(panel.filmback_height_mm(), WithinAbs(24.0, 1e-3));
    CHECK_THAT(panel.film_aspect(), WithinAbs(1.5, 1e-3));
    CHECK(panel.format_preset_name() == "Full Frame 35mm");
  }

  SECTION("setting filmback dimensions derives aspect ratio") {
    REQUIRE(panel.set_filmback_dimensions(24.89, 18.66).ok());
    CHECK_THAT(panel.filmback_width_mm(), WithinAbs(24.89, 1e-3));
    CHECK_THAT(panel.filmback_height_mm(), WithinAbs(18.66, 1e-3));
    CHECK_THAT(panel.film_aspect(), WithinAbs(24.89 / 18.66, 1e-3));
    CHECK(panel.format_preset_name() == "Super 35");

    // Negative or zero dimensions are rejected
    CHECK_FALSE(panel.set_filmback_dimensions(-10.0, 20.0).ok());
    CHECK_FALSE(panel.set_filmback_dimensions(30.0, 0.0).ok());
  }

  SECTION("applying built-in format presets") {
    const auto presets = CameraPanel::built_in_format_presets();
    REQUIRE(presets.size() >= 8);

    REQUIRE(panel.apply_format_preset("Super 35").ok());
    CHECK_THAT(panel.filmback_width_mm(), WithinAbs(24.89, 1e-3));
    CHECK_THAT(panel.filmback_height_mm(), WithinAbs(18.66, 1e-3));
    CHECK(panel.format_preset_name() == "Super 35");

    REQUIRE(panel.apply_format_preset("APS-C").ok());
    CHECK_THAT(panel.filmback_width_mm(), WithinAbs(23.6, 1e-3));
    CHECK_THAT(panel.filmback_height_mm(), WithinAbs(15.7, 1e-3));
    CHECK(panel.format_preset_name() == "APS-C");

    REQUIRE(panel.apply_format_preset("Four Thirds").ok());
    CHECK_THAT(panel.filmback_width_mm(), WithinAbs(17.3, 1e-3));
    CHECK_THAT(panel.filmback_height_mm(), WithinAbs(13.0, 1e-3));
    CHECK(panel.format_preset_name() == "Four Thirds");

    REQUIRE(panel.apply_format_preset("70mm IMAX").ok());
    CHECK_THAT(panel.filmback_width_mm(), WithinAbs(70.41, 1e-3));
    CHECK(panel.format_preset_name() == "70mm IMAX");

    // Invalid preset name returns error
    CHECK_FALSE(panel.apply_format_preset("NonExistentFormat").ok());
  }

  SECTION("candidate filmback estimation integration") {
    REQUIRE(panel.set_image_dimensions(3840, 2160).ok());
    const auto candidates = panel.candidate_filmbacks();
    REQUIRE_FALSE(candidates.empty());
    CHECK(candidates.front().score > 0.0);

    // Apply the top candidate
    REQUIRE(panel.apply_candidate_filmback(0).ok());
    CHECK(panel.filmback_width_mm() > 0.0);
    CHECK(panel.filmback_height_mm() > 0.0);

    // Out of range candidate index fails cleanly
    CHECK_FALSE(panel.apply_candidate_filmback(9999).ok());
  }

  SECTION("filmback state selectors and confirmation") {
    panel.set_filmback_preset(ParamPreset::kFineAdjust);
    CHECK(panel.filmback_preset() == ParamPreset::kFineAdjust);

    panel.set_filmback_preset(ParamPreset::kUnknown);
    CHECK(panel.filmback_preset() == ParamPreset::kUnknown);

    panel.set_filmback_known(36.0, 24.0, "Verified camera sheet");
    CHECK(panel.filmback_preset() == ParamPreset::kFixed);
    CHECK(panel.filmback_source_state() == FilmbackState::kKnown);
    CHECK(panel.filmback_source() == "Verified camera sheet");

    // Confirmation transitions estimated to known
    panel.set_filmback_unknown();
    REQUIRE(panel.confirm_filmback_known("Production notes").ok());
    CHECK(panel.filmback_source_state() == FilmbackState::kKnown);
    CHECK_FALSE(panel.confirm_filmback_known("").ok());
  }

  SECTION("filmback badges reflect certainty") {
    panel.set_filmback_unknown();
    CHECK(panel.filmback_badge().kind == PropertyBadge::Kind::kEstimated);

    panel.set_filmback_known(36.0, 24.0, "EXIF tag");
    CHECK(panel.filmback_badge().kind == PropertyBadge::Kind::kFixed);

    REQUIRE(panel.set_filmback_dimensions(20.0, 15.0).ok());
    CHECK(panel.filmback_badge().kind == PropertyBadge::Kind::kCustom);
  }
}

TEST_CASE("camera_panel: focal length, angles, and derived optics", "[camera_panel][focal]") {
  CameraPanel panel;
  REQUIRE(panel.set_image_dimensions(1920, 1080).ok());
  REQUIRE(panel.set_filmback_dimensions(36.0, 24.0).ok());

  SECTION("focal length derives FOV angles and pixel focal") {
    REQUIRE(panel.set_focal_length_mm(50.0).ok());
    CHECK_THAT(panel.focal_length_mm(), WithinAbs(50.0, 1e-3));

    // HFOV = 2 * atan(36 / (2 * 50)) = 2 * atan(0.36) rad = 39.5977 deg
    constexpr double kExpectedHfov = 39.597755;
    CHECK_THAT(panel.hfov_deg(), WithinAbs(kExpectedHfov, 1e-2));

    // VFOV = 2 * atan(24 / (2 * 50)) = 2 * atan(0.24) rad = 26.9914 deg
    constexpr double kExpectedVfov = 26.991468;
    CHECK_THAT(panel.vfov_deg(), WithinAbs(kExpectedVfov, 1e-2));

    // fx in pixels = 50 * (1920 / 36) = 2666.6667 px
    CHECK_THAT(panel.fx_pixels(), WithinAbs(50.0 * (1920.0 / 36.0), 1e-2));
    CHECK_THAT(panel.fy_pixels(), WithinAbs(panel.fx_pixels(), 1e-2));

    // Non-positive focal length is rejected
    CHECK_FALSE(panel.set_focal_length_mm(-5.0).ok());
    CHECK_FALSE(panel.set_focal_length_mm(0.0).ok());
  }

  SECTION("setting focal length from horizontal angle of view") {
    // 60 degrees HFOV on 36mm filmback:
    // f = 36 / (2 * tan(30 deg)) = 18 / (1 / sqrt(3)) = 18 * sqrt(3) ~= 31.1769 mm
    REQUIRE(panel.set_focal_from_hfov_deg(60.0).ok());
    const double expected_f = 18.0 * std::numbers::sqrt3;
    CHECK_THAT(panel.focal_length_mm(), WithinAbs(expected_f, 1e-2));
    CHECK_THAT(panel.hfov_deg(), WithinAbs(60.0, 1e-3));

    // Out of range angles rejected
    CHECK_FALSE(panel.set_focal_from_hfov_deg(-10.0).ok());
    CHECK_FALSE(panel.set_focal_from_hfov_deg(190.0).ok());
  }

  SECTION("setting focal length from vertical angle of view") {
    REQUIRE(panel.set_focal_from_vfov_deg(45.0).ok());
    CHECK_THAT(panel.vfov_deg(), WithinAbs(45.0, 1e-3));
  }

  SECTION("focal state selectors and badges") {
    panel.set_focal_preset(ParamPreset::kFineAdjust);
    CHECK(panel.focal_preset() == ParamPreset::kFineAdjust);

    panel.set_focal_known(85.0, "Prime lens 85mm");
    CHECK_THAT(panel.focal_length_mm(), WithinAbs(85.0, 1e-3));
    CHECK(panel.focal_preset() == ParamPreset::kFixed);
    CHECK_FALSE(panel.focal_is_estimated());
    CHECK(panel.focal_badge().kind == PropertyBadge::Kind::kFixed);

    panel.set_focal_unknown();
    CHECK(panel.focal_preset() == ParamPreset::kUnknown);
    CHECK(panel.focal_is_estimated());
    CHECK(panel.focal_badge().kind == PropertyBadge::Kind::kEstimated);
  }
}

TEST_CASE("camera_panel: pixel aspect and anamorphic presets", "[camera_panel][pixel_aspect]") {
  CameraPanel panel;
  REQUIRE(panel.set_image_dimensions(1920, 1080).ok());
  REQUIRE(panel.set_filmback_dimensions(36.0, 24.0).ok());
  REQUIRE(panel.set_focal_length_mm(50.0).ok());

  SECTION("square pixel aspect default") {
    CHECK_THAT(panel.pixel_aspect(), WithinAbs(1.0, 1e-4));
    CHECK_THAT(panel.fy_pixels(), WithinAbs(panel.fx_pixels(), 1e-3));
    CHECK(panel.pixel_aspect_preset_name() == "Square (1.0)");
  }

  SECTION("anamorphic 2x doubles fy relative to fx") {
    REQUIRE(panel.apply_pixel_aspect_preset("Anamorphic 2x").ok());
    CHECK_THAT(panel.pixel_aspect(), WithinAbs(2.0, 1e-4));
    CHECK_THAT(panel.fy_pixels(), WithinAbs(2.0 * panel.fx_pixels(), 1e-3));

    REQUIRE(panel.apply_pixel_aspect_preset("Anamorphic 1.33x").ok());
    CHECK_THAT(panel.pixel_aspect(), WithinAbs(4.0 / 3.0, 1e-4));

    // Custom ratio
    REQUIRE(panel.set_pixel_aspect(1.5).ok());
    CHECK_THAT(panel.pixel_aspect(), WithinAbs(1.5, 1e-4));
    CHECK(panel.pixel_aspect_preset_name() == "Anamorphic 1.5x");

    // Invalid values
    CHECK_FALSE(panel.set_pixel_aspect(0.0).ok());
    CHECK_FALSE(panel.set_pixel_aspect(-1.0).ok());
    CHECK_FALSE(panel.apply_pixel_aspect_preset("UnknownPreset").ok());
  }

  SECTION("pixel aspect state selectors and badges") {
    panel.set_pixel_aspect_preset(ParamPreset::kFixed);
    CHECK(panel.pixel_aspect_preset() == ParamPreset::kFixed);
    CHECK(panel.pixel_aspect_badge().kind == PropertyBadge::Kind::kFixed);

    panel.set_pixel_aspect_preset(ParamPreset::kFineAdjust);
    CHECK(panel.pixel_aspect_preset() == ParamPreset::kFineAdjust);
  }
}

TEST_CASE("camera_panel: lens centre (principal point) and offset derivation",
          "[camera_panel][lens_centre]") {
  CameraPanel panel;
  REQUIRE(panel.set_image_dimensions(1920, 1080).ok());
  REQUIRE(panel.set_filmback_dimensions(36.0, 24.0).ok());

  SECTION("centered by default with zero mm offset") {
    CHECK_THAT(panel.principal_point_x(), WithinAbs(960.0, 1e-3));
    CHECK_THAT(panel.principal_point_y(), WithinAbs(540.0, 1e-3));
    CHECK_THAT(panel.lens_centre_offset_x_mm(), WithinAbs(0.0, 1e-4));
    CHECK_THAT(panel.lens_centre_offset_y_mm(), WithinAbs(0.0, 1e-4));
    CHECK_THAT(panel.principal_point_norm_x(), WithinAbs(0.5, 1e-4));
    CHECK_THAT(panel.principal_point_norm_y(), WithinAbs(0.5, 1e-4));
  }

  SECTION("shifted principal point derives correct physical offset in mm") {
    // Shift cx by +96 pixels = +10% of half-width = +1.8 mm on 36mm sensor
    REQUIRE(panel.set_principal_point(960.0 + 96.0, 540.0).ok());
    CHECK_THAT(panel.principal_point_x(), WithinAbs(1056.0, 1e-3));
    CHECK_THAT(panel.lens_centre_offset_x_mm(), WithinAbs(96.0 * (36.0 / 1920.0), 1e-3));
    CHECK_THAT(panel.lens_centre_offset_x_mm(), WithinAbs(1.8, 1e-3));
    CHECK_THAT(panel.principal_point_norm_x(), WithinAbs(1056.0 / 1920.0, 1e-4));

    // Resetting center restores zero offset
    panel.center_principal_point();
    CHECK_THAT(panel.principal_point_x(), WithinAbs(960.0, 1e-3));
    CHECK_THAT(panel.lens_centre_offset_x_mm(), WithinAbs(0.0, 1e-4));
  }

  SECTION("principal point state selectors and known/unknown") {
    panel.set_principal_point_known(965.0, 538.0);
    CHECK(panel.principal_point_preset() == ParamPreset::kFixed);
    CHECK_FALSE(panel.principal_point_is_estimated());
    CHECK(panel.principal_point_badge().kind == PropertyBadge::Kind::kFixed);

    panel.set_principal_point_unknown();
    CHECK(panel.principal_point_preset() == ParamPreset::kUnknown);
    CHECK(panel.principal_point_is_estimated());
    CHECK(panel.principal_point_badge().kind == PropertyBadge::Kind::kEstimated);
  }
}

TEST_CASE("camera_panel: lens model and distortion parameters", "[camera_panel][lens_model]") {
  CameraPanel panel;

  SECTION("pinhole default has no parameters and is invertible") {
    CHECK(panel.lens_model() == "pinhole");
    CHECK(panel.lens_parameters().empty());
    CHECK(panel.is_invertible());
    CHECK(panel.max_undistorted_radius() >= 2.0);
  }

  SECTION("switching to Brown-Conrady initializes parameters") {
    REQUIRE(panel.set_lens_model("brown_conrady").ok());
    CHECK(panel.lens_model() == "brown_conrady");
    const auto& params = panel.lens_parameters();
    REQUIRE(params.size() == 5);
    CHECK(params[0].name == "k1");
    CHECK(params[1].name == "k2");
    CHECK(params[2].name == "p1");
    CHECK(params[3].name == "p2");
    CHECK(params[4].name == "k3");

    // Setting valid parameter value
    REQUIRE(panel.set_lens_param_value("k1", 0.05).ok());
    CHECK_THAT(panel.find_lens_parameter("k1")->value, WithinAbs(0.05, 1e-4));
    CHECK(panel.is_invertible());

    // Setting out-of-range value fails
    CHECK_FALSE(panel.set_lens_param_value("k1", 10.0).ok());

    // Parameter presets
    REQUIRE(panel.set_lens_param_preset("k1", ParamPreset::kFineAdjust).ok());
    CHECK(panel.find_lens_parameter("k1")->preset == ParamPreset::kFineAdjust);
  }

  SECTION("switching to other models") {
    REQUIRE(panel.set_lens_model("division").ok());
    CHECK(panel.lens_parameters().size() == 1);
    CHECK(panel.lens_parameters()[0].name == "k1");

    REQUIRE(panel.set_lens_model("fisheye_equidistant").ok());
    CHECK(panel.lens_parameters().size() == 4);

    REQUIRE(panel.set_lens_model("rational").ok());
    CHECK(panel.lens_parameters().size() == 8);

    // Unknown model fails
    CHECK_FALSE(panel.set_lens_model("hyperbolic_warp").ok());
  }

  SECTION("setting lens known vs unknown") {
    const std::vector<double> known_vals = {0.02, -0.005, 0.001, 0.0, 0.0};
    panel.set_lens_known("brown_conrady", known_vals);
    CHECK(panel.lens_model() == "brown_conrady");
    CHECK(panel.lens_model_preset() == ParamPreset::kFixed);
    CHECK_FALSE(panel.lens_model_is_estimated());
    CHECK_THAT(panel.find_lens_parameter("k1")->value, WithinAbs(0.02, 1e-4));
    CHECK(panel.find_lens_parameter("k1")->preset == ParamPreset::kFixed);

    panel.set_lens_unknown();
    CHECK(panel.lens_model_preset() == ParamPreset::kUnknown);
    CHECK(panel.lens_model_is_estimated());
    CHECK(panel.find_lens_parameter("k1")->preset == ParamPreset::kUnknown);
  }
}

TEST_CASE(
    "camera_panel: Requirement 1 - Filmback and lens entered before solve when known, "
    "prominently; unknown never blocks",
    "[camera_panel][requirement1][solve_preflight]") {
  CameraPanel panel;
  REQUIRE(panel.set_image_dimensions(1920, 1080).ok());

  SECTION("entering known filmback and lens prominently prepares preflight") {
    panel.set_filmback_known(36.0, 24.0, "ARRI ALEXA Mini LF");
    panel.set_focal_known(35.0, "Cooke S4/i 35mm");
    panel.set_principal_point_known(960.0, 540.0);
    const std::vector<double> distortion = {-0.012, 0.003, 0.0, 0.0, 0.0};
    panel.set_lens_known("brown_conrady", distortion);

    const auto report = panel.solve_preflight();
    CHECK(report.can_solve);
    CHECK_FALSE(report.is_blocked);
    CHECK(panel.can_solve());
    CHECK_FALSE(panel.is_blocked());
    CHECK(report.known_count >= 3);

    // Prominent preflight summary shows known items clearly
    const std::string summary = panel.prominent_summary();
    CHECK(summary.find("Known parameters entered before solve") != std::string::npos);
    CHECK(summary.find("Filmback") != std::string::npos);
    CHECK(summary.find("Focal Length") != std::string::npos);
    CHECK(summary.find("Ready to solve") != std::string::npos);
  }

  SECTION("unknown parameters NEVER block solve") {
    // Mark everything as completely unknown
    panel.set_filmback_unknown();
    panel.set_focal_unknown();
    panel.set_principal_point_unknown();
    panel.set_lens_unknown();

    const auto report = panel.solve_preflight();
    // CRITICAL: Unknown never blocks!
    CHECK(report.can_solve);
    CHECK_FALSE(report.is_blocked);
    CHECK(panel.can_solve());
    CHECK_FALSE(panel.is_blocked());
    CHECK(report.unknown_count >= 4);

    // Summary explicitly confirms unknown parameters do not block
    const std::string summary = panel.prominent_summary();
    CHECK(summary.find("unknown state never blocks solve") != std::string::npos);
    CHECK(summary.find("Ready to solve") != std::string::npos);
  }

  SECTION("fine adjust parameters participate smoothly in preflight") {
    panel.set_filmback_preset(ParamPreset::kFineAdjust);
    panel.set_focal_preset(ParamPreset::kFineAdjust);
    panel.set_lens_model_preset(ParamPreset::kFineAdjust);

    const auto report = panel.solve_preflight();
    CHECK(report.can_solve);
    CHECK_FALSE(report.is_blocked);
    CHECK(report.fine_adjust_count >= 3);
  }
}

TEST_CASE("camera_panel: Requirement 2 - Dependent fields derived and locked",
          "[camera_panel][requirement2][derived_locked]") {
  CameraPanel panel;
  REQUIRE(panel.set_image_dimensions(1920, 1080).ok());
  REQUIRE(panel.set_filmback_dimensions(36.0, 24.0).ok());
  REQUIRE(panel.set_focal_length_mm(50.0).ok());

  const std::vector<std::string> derived_fields = {
      "film_aspect",
      "hfov_deg",
      "vfov_deg",
      "dfov_deg",
      "fx_pixels",
      "fy_pixels",
      "lens_centre_offset_x_mm",
      "lens_centre_offset_y_mm",
      "principal_point_norm_x",
      "principal_point_norm_y",
      "max_undistorted_radius",
      "is_invertible",
  };

  SECTION("all dependent fields are identified and reported as locked") {
    for (const auto& field : derived_fields) {
      CHECK(CameraPanel::is_dependent_field(field));
      CHECK(panel.is_locked(field));
      CHECK(panel.get_field_badge(field).kind == PropertyBadge::Kind::kDerived);
    }
  }

  SECTION("attempting to set a value on any locked dependent field is rejected") {
    for (const auto& field : derived_fields) {
      const auto status = panel.set_field_value(field, 42.0);
      CHECK_FALSE(status.ok());
      CHECK(status.error().message.find("locked") != std::string::npos);
    }
  }

  SECTION("modifying independent properties recomputes derived fields automatically") {
    // Initial aspect = 36 / 24 = 1.5
    CHECK_THAT(panel.film_aspect(), WithinAbs(1.5, 1e-4));

    // Change filmback width to 48 -> aspect must become 2.0
    REQUIRE(panel.set_field_value("filmback_width_mm", 48.0).ok());
    CHECK_THAT(panel.film_aspect(), WithinAbs(2.0, 1e-4));

    // Change focal length -> HFOV must update
    const double old_hfov = panel.hfov_deg();
    REQUIRE(panel.set_field_value("focal_length_mm", 24.0).ok());
    CHECK(panel.hfov_deg() > old_hfov);

    // Change pixel aspect -> fy must update
    REQUIRE(panel.set_field_value("pixel_aspect", 2.0).ok());
    CHECK_THAT(panel.fy_pixels(), WithinAbs(2.0 * panel.fx_pixels(), 1e-3));
  }
}

TEST_CASE("camera_panel: undo and redo with EditStack", "[camera_panel][undo]") {
  EditStack stack;
  CameraPanel panel(stack);

  REQUIRE(panel.set_image_dimensions(1920, 1080).ok());
  REQUIRE(panel.set_filmback_dimensions(36.0, 24.0).ok());
  REQUIRE(panel.set_focal_length_mm(50.0).ok());

  Project project;
  panel.apply_to_project(project);

  // Apply format preset
  REQUIRE(panel.apply_format_preset("Super 35").ok());
  CHECK_THAT(panel.filmback_width_mm(), WithinAbs(24.89, 1e-3));

  // Undo reverts to Full Frame 35mm
  stack.undo(project);
  CHECK_THAT(panel.filmback_width_mm(), WithinAbs(36.0, 1e-3));
  CHECK(panel.format_preset_name() == "Full Frame 35mm");

  // Redo re-applies Super 35
  stack.redo(project);
  CHECK_THAT(panel.filmback_width_mm(), WithinAbs(24.89, 1e-3));
  CHECK(panel.format_preset_name() == "Super 35");
}

TEST_CASE("camera_panel: project load and apply round trip and prior export",
          "[camera_panel][project][priors]") {
  CameraPanel panel;
  REQUIRE(panel.set_image_dimensions(3840, 2160).ok());
  REQUIRE(panel.set_filmback_dimensions(36.0, 24.0).ok());
  REQUIRE(panel.set_focal_length_mm(85.0).ok());
  panel.set_focal_preset(ParamPreset::kFineAdjust);
  REQUIRE(panel.set_lens_model("brown_conrady").ok());

  Project project;
  panel.apply_to_project(project);

  CHECK(project.camera.image_width == 3840);
  CHECK(project.camera.image_height == 2160);
  CHECK(project.camera.fx > 0.0);
  CHECK(project.camera.extra["filmback_w"] == 36.0);
  CHECK(project.camera.extra["lens_model"] == "brown_conrady");

  // Priors exported
  CHECK(project.priors.contains("focal_length_px"));
  CHECK(project.priors.contains("filmback_width_mm"));

  // ParamBlock assignment
  ParamBlock block;
  block.values = {0.0, 0.0, 0.0, 0.0};
  block.states.resize(4);
  panel.apply_to_param_block(block);
  CHECK(block.values[0] == panel.fx_pixels());
  CHECK(block.values[2] == panel.principal_point_x());

  // Round trip back into a fresh panel
  CameraPanel panel2;
  panel2.load_from_project(project);
  CHECK(panel2.image_width() == 3840);
  CHECK(panel2.image_height() == 2160);
  CHECK_THAT(panel2.filmback_width_mm(), WithinAbs(36.0, 1e-3));
  CHECK(panel2.lens_model() == "brown_conrady");
}

TEST_CASE("camera_panel: observer notifications", "[camera_panel][observers]") {
  CameraPanel panel;
  std::vector<std::string> changed;
  panel.observe([&changed](std::string_view field_id) { changed.emplace_back(field_id); });

  REQUIRE(panel.set_focal_length_mm(75.0).ok());
  CHECK_FALSE(changed.empty());
  CHECK(std::ranges::find(changed, "focal_length_mm") != changed.end());
  CHECK(std::ranges::find(changed, "hfov_deg") != changed.end());
}
