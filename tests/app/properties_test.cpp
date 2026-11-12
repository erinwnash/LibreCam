// Schema-driven property editing tests (chunk S08 08K).
// Plain C++ test suite running headless without Qt.

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <string>
#include <string_view>

#include "model/selection.hpp"
#include "props/properties_panel.hpp"
#include "theme/tokens.hpp"

using Catch::Matchers::WithinAbs;
using namespace librecam;

TEST_CASE("properties: schemas exist for camera, tracker, lens, and solve", "[props][schema]") {
  PropertiesPanel panel;

  SECTION("target switching and current schema") {
    CHECK(panel.target() == PropertyTarget::kCamera);
    CHECK(panel.current_schema().target() == PropertyTarget::kCamera);

    panel.set_target(PropertyTarget::kTracker);
    CHECK(panel.target() == PropertyTarget::kTracker);
    CHECK(panel.current_schema().target() == PropertyTarget::kTracker);

    panel.set_target(PropertyTarget::kLens);
    CHECK(panel.target() == PropertyTarget::kLens);

    panel.set_target(PropertyTarget::kSolve);
    CHECK(panel.target() == PropertyTarget::kSolve);
  }

  SECTION("camera schema properties") {
    const auto& s = panel.schema(PropertyTarget::kCamera);
    CHECK(s.has_property("filmback_width_mm"));
    CHECK(s.has_property("filmback_height_mm"));
    CHECK(s.has_property("film_aspect"));
    CHECK(s.has_property("focal_length_mm"));
    CHECK(s.has_property("hfov_deg"));
    CHECK(s.has_property("vfov_deg"));
    CHECK(s.has_property("pixel_aspect"));
    CHECK(s.has_property("image_width"));
    CHECK(s.has_property("image_height"));
    CHECK(s.has_property("principal_point_x"));
    CHECK(s.has_property("principal_point_y"));
    CHECK(s.has_property("lens_centre_offset_x_mm"));
    CHECK(s.has_property("lens_centre_offset_y_mm"));
  }

  SECTION("tracker schema properties") {
    const auto& s = panel.schema(PropertyTarget::kTracker);
    CHECK(s.has_property("track_id"));
    CHECK(s.has_property("mode"));
    CHECK(s.has_property("pattern_width"));
    CHECK(s.has_property("pattern_height"));
    CHECK(s.has_property("search_width"));
    CHECK(s.has_property("search_height"));
    CHECK(s.has_property("search_margin_x"));
    CHECK(s.has_property("search_margin_y"));
    CHECK(s.has_property("start_frame"));
    CHECK(s.has_property("end_frame"));
    CHECK(s.has_property("track_length"));
    CHECK(s.has_property("warp_model"));
    CHECK(s.has_property("quality"));
  }

  SECTION("lens schema properties") {
    const auto& s = panel.schema(PropertyTarget::kLens);
    CHECK(s.has_property("lens_model"));
    CHECK(s.has_property("provenance"));
    CHECK(s.has_property("squeeze"));
    CHECK(s.has_property("k1"));
    CHECK(s.has_property("k2"));
    CHECK(s.has_property("p1"));
    CHECK(s.has_property("p2"));
    CHECK(s.has_property("k3"));
    CHECK(s.has_property("max_undistorted_radius"));
    CHECK(s.has_property("is_invertible"));
  }

  SECTION("solve schema properties") {
    const auto& s = panel.schema(PropertyTarget::kSolve);
    CHECK(s.has_property("profile"));
    CHECK(s.has_property("loss_kind"));
    CHECK(s.has_property("loss_scale"));
    CHECK(s.has_property("max_iterations"));
    CHECK(s.has_property("restarts"));
    CHECK(s.has_property("reweighting_rounds"));
    CHECK(s.has_property("lens_model_selection"));
    CHECK(s.has_property("covariance"));
    CHECK(s.has_property("identifiability"));
    CHECK(s.has_property("staged_release"));
  }
}

TEST_CASE("properties: state selectors support fixed, fine adjust, and unknown", "[props][state]") {
  PropertiesPanel panel;
  auto& cam = panel.schema(PropertyTarget::kCamera);

  SECTION("camera focal length supports state selectors") {
    const auto* prop = cam.find_property("focal_length_mm");
    REQUIRE(prop != nullptr);
    CHECK(prop->supports_state);
    CHECK(prop->state == PropertyState::kFixed);

    CHECK(cam.set_state("focal_length_mm", PropertyState::kFineAdjust).ok());
    const auto* p_adj = cam.find_property("focal_length_mm");
    REQUIRE(p_adj != nullptr);
    CHECK(p_adj->state == PropertyState::kFineAdjust);

    CHECK(cam.set_state("focal_length_mm", PropertyState::kUnknown).ok());
    const auto* p_unk = cam.find_property("focal_length_mm");
    REQUIRE(p_unk != nullptr);
    CHECK(p_unk->state == PropertyState::kUnknown);
  }

  SECTION("unsupported property refuses state selection") {
    CHECK_FALSE(cam.set_state("pixel_aspect", PropertyState::kUnknown).ok());
    CHECK_FALSE(cam.set_state("image_width", PropertyState::kFineAdjust).ok());
  }

  SECTION("string and preset conversions") {
    CHECK(std::string(to_string(PropertyState::kFixed)) == "fixed");
    CHECK(std::string(to_string(PropertyState::kFineAdjust)) == "fine adjust");
    CHECK(std::string(to_string(PropertyState::kUnknown)) == "unknown");

    const auto s_fix = parse_property_state("fixed");
    REQUIRE(s_fix.ok());
    CHECK(s_fix.value() == PropertyState::kFixed);

    const auto s_fine1 = parse_property_state("fine adjust");
    REQUIRE(s_fine1.ok());
    CHECK(s_fine1.value() == PropertyState::kFineAdjust);

    const auto s_fine2 = parse_property_state("fine_adjust");
    REQUIRE(s_fine2.ok());
    CHECK(s_fine2.value() == PropertyState::kFineAdjust);

    const auto s_unk = parse_property_state("unknown");
    REQUIRE(s_unk.ok());
    CHECK(s_unk.value() == PropertyState::kUnknown);

    CHECK_FALSE(parse_property_state("invalid").ok());

    CHECK(from_param_preset(ParamPreset::kFixed) == PropertyState::kFixed);
    CHECK(from_param_preset(ParamPreset::kFineAdjust) == PropertyState::kFineAdjust);
    CHECK(from_param_preset(ParamPreset::kUnknown) == PropertyState::kUnknown);

    CHECK(to_param_preset(PropertyState::kFixed) == ParamPreset::kFixed);
    CHECK(to_param_preset(PropertyState::kFineAdjust) == ParamPreset::kFineAdjust);
    CHECK(to_param_preset(PropertyState::kUnknown) == ParamPreset::kUnknown);
  }

  SECTION("lens distortion parameters support state selectors") {
    auto& lens = panel.schema(PropertyTarget::kLens);
    CHECK(lens.set_state("k1", PropertyState::kFineAdjust).ok());
    const auto* pk1 = lens.find_property("k1");
    REQUIRE(pk1 != nullptr);
    CHECK(pk1->state == PropertyState::kFineAdjust);

    CHECK(lens.set_state("k2", PropertyState::kUnknown).ok());
    const auto* pk2 = lens.find_property("k2");
    REQUIRE(pk2 != nullptr);
    CHECK(pk2->state == PropertyState::kUnknown);
  }
}

TEST_CASE("properties: estimated badges are consistent app-wide", "[props][badge]") {
  PropertiesPanel panel;

  // Set estimated flags across camera, tracker, lens, and solve
  panel.load_camera(36.0, 24.0, 35.0, 960.0, 540.0, 1920, 1080, true, true);
  panel.load_tracker(1, "pattern", 21, 21, 61, 61, 1, 100, 0.85, true);
  panel.load_lens("brown", std::vector<double>{0.1, 0.05, 0.0, 0.0, 0.0}, 1.0, true);

  auto& solve = panel.schema(PropertyTarget::kSolve);
  solve.set_estimated("loss_scale", true);

  const auto* cam_fb = panel.schema(PropertyTarget::kCamera).find_property("filmback_width_mm");
  const auto* cam_focal = panel.schema(PropertyTarget::kCamera).find_property("focal_length_mm");
  const auto* track_q = panel.schema(PropertyTarget::kTracker).find_property("quality");
  const auto* lens_k1 = panel.schema(PropertyTarget::kLens).find_property("k1");
  const auto* solve_loss = panel.schema(PropertyTarget::kSolve).find_property("loss_scale");

  REQUIRE(cam_fb != nullptr);
  REQUIRE(cam_focal != nullptr);
  REQUIRE(track_q != nullptr);
  REQUIRE(lens_k1 != nullptr);
  REQUIRE(solve_loss != nullptr);

  REQUIRE(cam_fb->badge.has_value());
  REQUIRE(cam_focal->badge.has_value());
  REQUIRE(track_q->badge.has_value());
  REQUIRE(lens_k1->badge.has_value());
  REQUIRE(solve_loss->badge.has_value());

  if (cam_fb->badge.has_value() && cam_focal->badge.has_value() && track_q->badge.has_value() &&
      lens_k1->badge.has_value() && solve_loss->badge.has_value()) {
    const auto& b_fb = *cam_fb->badge;
    const auto& b_focal = *cam_focal->badge;
    const auto& b_track = *track_q->badge;
    const auto& b_lens = *lens_k1->badge;
    const auto& b_solve = *solve_loss->badge;

    // Badges across all schemas have identical structure, text, kind and colour
    CHECK(b_fb.kind == PropertyBadge::Kind::kEstimated);
    CHECK(b_fb.text == "Estimated");
    CHECK(std::string_view(b_fb.color_hex) == LibreCam::Theme::kStateWarning);

    CHECK(b_focal.kind == PropertyBadge::Kind::kEstimated);
    CHECK(b_focal.text == "Estimated");
    CHECK(std::string_view(b_focal.color_hex) == LibreCam::Theme::kStateWarning);

    CHECK(b_track.kind == PropertyBadge::Kind::kEstimated);
    CHECK(b_track.text == "Estimated");
    CHECK(std::string_view(b_track.color_hex) == LibreCam::Theme::kStateWarning);

    CHECK(b_lens.kind == PropertyBadge::Kind::kEstimated);
    CHECK(b_lens.text == "Estimated");
    CHECK(std::string_view(b_lens.color_hex) == LibreCam::Theme::kStateWarning);

    CHECK(b_solve.kind == PropertyBadge::Kind::kEstimated);
    CHECK(b_solve.text == "Estimated");
    CHECK(std::string_view(b_solve.color_hex) == LibreCam::Theme::kStateWarning);

    // Consistency equality across domains
    CHECK(b_fb == b_focal);
    CHECK(b_fb == b_track);
    CHECK(b_fb == b_lens);
    CHECK(b_fb == b_solve);
  }
}

TEST_CASE("properties: dependent fields are marked derived and recomputed", "[props][derived]") {
  PropertiesPanel panel;

  SECTION("camera derived fields update automatically") {
    auto& cam = panel.schema(PropertyTarget::kCamera);

    const auto* fa = cam.find_property("film_aspect");
    const auto* hfov = cam.find_property("hfov_deg");
    const auto* vfov = cam.find_property("vfov_deg");
    const auto* off_x = cam.find_property("lens_centre_offset_x_mm");

    REQUIRE(fa != nullptr);
    REQUIRE(hfov != nullptr);
    REQUIRE(vfov != nullptr);
    REQUIRE(off_x != nullptr);

    CHECK(fa->is_derived);
    CHECK(hfov->is_derived);
    CHECK(vfov->is_derived);
    CHECK(off_x->is_derived);

    REQUIRE(fa->badge.has_value());
    if (fa->badge.has_value()) {
      CHECK(fa->badge->kind == PropertyBadge::Kind::kDerived);
    }

    CHECK_THAT(fa->as_double(), WithinAbs(1.5, 1e-4));
    // hfov = 2 * atan(36 / 100) rad * (180 / pi) ~= 39.5977 deg
    CHECK_THAT(hfov->as_double(), WithinAbs(39.5977, 1e-2));

    // Change focal length to 25mm -> FOV should expand
    REQUIRE(cam.set_value("focal_length_mm", 25.0).ok());
    const auto* hfov_updated = cam.find_property("hfov_deg");
    REQUIRE(hfov_updated != nullptr);
    // hfov = 2 * atan(36 / 50) rad * (180 / pi) ~= 71.505 deg
    CHECK_THAT(hfov_updated->as_double(), WithinAbs(71.505, 1e-2));

    // Shift principal point -> lens centre offset updates
    REQUIRE(cam.set_value("principal_point_x", 1000.0).ok());
    const auto* off_updated = cam.find_property("lens_centre_offset_x_mm");
    REQUIRE(off_updated != nullptr);
    // offset = (1000 - 960) * (36 / 1920) = 40 * 0.01875 = 0.75 mm
    CHECK_THAT(off_updated->as_double(), WithinAbs(0.75, 1e-3));
  }

  SECTION("tracker derived fields update automatically") {
    auto& trk = panel.schema(PropertyTarget::kTracker);

    const auto* len = trk.find_property("track_length");
    const auto* mx = trk.find_property("search_margin_x");
    const auto* my = trk.find_property("search_margin_y");

    REQUIRE(len != nullptr);
    REQUIRE(mx != nullptr);
    REQUIRE(my != nullptr);

    CHECK(len->is_derived);
    CHECK(mx->is_derived);
    CHECK(my->is_derived);

    CHECK(len->as_int() == 100);
    CHECK(mx->as_int() == 20);
    CHECK(my->as_int() == 20);

    // Change frame span
    REQUIRE(trk.set_value("start_frame", 10).ok());
    REQUIRE(trk.set_value("end_frame", 50).ok());
    const auto* len_updated = trk.find_property("track_length");
    REQUIRE(len_updated != nullptr);
    CHECK(len_updated->as_int() == 41);

    // Change window sizes
    REQUIRE(trk.set_value("search_width", 101).ok());
    REQUIRE(trk.set_value("pattern_width", 31).ok());
    const auto* mx_updated = trk.find_property("search_margin_x");
    REQUIRE(mx_updated != nullptr);
    CHECK(mx_updated->as_int() == 35);
  }

  SECTION("lens derived invertibility and radius update") {
    auto& lens = panel.schema(PropertyTarget::kLens);
    const auto* rad = lens.find_property("max_undistorted_radius");
    const auto* inv = lens.find_property("is_invertible");
    REQUIRE(rad != nullptr);
    REQUIRE(inv != nullptr);

    CHECK(rad->is_derived);
    CHECK(inv->is_derived);
    CHECK(inv->as_bool());

    // Switch to pinhole -> distortion parameters become derived 0.0
    REQUIRE(lens.set_value("lens_model", std::string("pinhole")).ok());
    const auto* k1_prop = lens.find_property("k1");
    REQUIRE(k1_prop != nullptr);
    CHECK(k1_prop->is_derived);
    CHECK_THAT(k1_prop->as_double(), WithinAbs(0.0, 1e-6));
  }

  SECTION("solve preset controls stages as derived fields") {
    auto& solve = panel.schema(PropertyTarget::kSolve);

    // Default standard profile
    const auto* iter_prop = solve.find_property("max_iterations");
    const auto* lms_prop = solve.find_property("lens_model_selection");
    const auto* cov_prop = solve.find_property("covariance");
    REQUIRE(iter_prop != nullptr);
    REQUIRE(lms_prop != nullptr);
    REQUIRE(cov_prop != nullptr);

    CHECK(iter_prop->is_derived);
    CHECK(iter_prop->as_int() == 60);
    CHECK(lms_prop->as_bool() == true);
    CHECK(cov_prop->as_bool() == false);

    // Switch to fast profile
    REQUIRE(solve.set_value("profile", std::string("fast")).ok());
    CHECK(solve.find_property("max_iterations")->as_int() == 40);
    CHECK(solve.find_property("lens_model_selection")->as_bool() == false);
    CHECK(solve.find_property("reweighting_rounds")->as_int() == 0);

    // Switch to thorough profile
    REQUIRE(solve.set_value("profile", std::string("thorough")).ok());
    CHECK(solve.find_property("max_iterations")->as_int() == 100);
    CHECK(solve.find_property("covariance")->as_bool() == true);
    CHECK(solve.find_property("reweighting_rounds")->as_int() == 2);

    // Switch to custom profile -> fields become directly editable
    REQUIRE(solve.set_value("profile", std::string("custom")).ok());
    CHECK_FALSE(solve.find_property("max_iterations")->is_derived);
    REQUIRE(solve.set_value("max_iterations", 85).ok());
    CHECK(solve.find_property("max_iterations")->as_int() == 85);
  }
}

TEST_CASE("properties: inconsistent combinations are impossible to enter", "[props][validation]") {
  PropertiesPanel panel;

  SECTION("derived fields cannot be set directly") {
    auto& cam = panel.schema(PropertyTarget::kCamera);
    const Status s1 = cam.set_value("film_aspect", 2.0);
    CHECK_FALSE(s1.ok());
    CHECK(s1.error().message.find("derived") != std::string::npos);

    const Status s2 = cam.set_value("hfov_deg", 90.0);
    CHECK_FALSE(s2.ok());

    auto& trk = panel.schema(PropertyTarget::kTracker);
    CHECK_FALSE(trk.set_value("track_length", 500).ok());
    CHECK_FALSE(trk.set_value("search_margin_x", 10).ok());
  }

  SECTION("camera rejects invalid physical dimensions") {
    auto& cam = panel.schema(PropertyTarget::kCamera);
    const double orig_w = cam.find_property("filmback_width_mm")->as_double();
    const double orig_f = cam.find_property("focal_length_mm")->as_double();

    // Refuse negative or zero filmback
    CHECK_FALSE(cam.set_value("filmback_width_mm", 0.0).ok());
    CHECK_FALSE(cam.set_value("filmback_width_mm", -10.0).ok());
    CHECK(cam.find_property("filmback_width_mm")->as_double() == orig_w);

    // Refuse non-positive focal length
    CHECK_FALSE(cam.set_value("focal_length_mm", 0.0).ok());
    CHECK_FALSE(cam.set_value("focal_length_mm", -50.0).ok());
    CHECK(cam.find_property("focal_length_mm")->as_double() == orig_f);

    // Refuse negative pixel aspect
    CHECK_FALSE(cam.set_value("pixel_aspect", -1.0).ok());
  }

  SECTION("tracker rejects pattern larger than search window") {
    auto& trk = panel.schema(PropertyTarget::kTracker);
    // Currently search_width is 61, pattern_width is 21
    CHECK_FALSE(trk.set_value("pattern_width", 75).ok());
    CHECK(trk.find_property("pattern_width")->as_int() == 21);

    // Refuse shrinking search window below pattern
    CHECK_FALSE(trk.set_value("search_width", 15).ok());
    CHECK(trk.find_property("search_width")->as_int() == 61);

    // Valid update keeps consistency
    REQUIRE(trk.set_value("search_width", 81).ok());
    REQUIRE(trk.set_value("pattern_width", 41).ok());
    CHECK(trk.find_property("search_width")->as_int() == 81);
    CHECK(trk.find_property("pattern_width")->as_int() == 41);
  }

  SECTION("tracker rejects inverted lifespan") {
    auto& trk = panel.schema(PropertyTarget::kTracker);
    // Currently start=1, end=100
    CHECK_FALSE(trk.set_value("start_frame", 150).ok());
    CHECK(trk.find_property("start_frame")->as_int() == 1);

    CHECK_FALSE(trk.set_value("end_frame", -5).ok());
    CHECK(trk.find_property("end_frame")->as_int() == 100);
  }

  SECTION("tracker rejects incompatible warp model for point modes") {
    auto& trk = panel.schema(PropertyTarget::kTracker);
    REQUIRE(trk.set_value("mode", std::string("marker")).ok());
    CHECK_FALSE(trk.set_value("warp_model", std::string("affine")).ok());
    CHECK_FALSE(trk.set_value("warp_model", std::string("perspective")).ok());
  }

  SECTION("pinhole lens model locks distortion parameters") {
    auto& lens = panel.schema(PropertyTarget::kLens);
    REQUIRE(lens.set_value("lens_model", std::string("pinhole")).ok());
    CHECK_FALSE(lens.set_value("k1", 0.2).ok());
    CHECK_FALSE(lens.set_value("p1", 0.05).ok());
    CHECK_FALSE(lens.set_value("squeeze", -1.0).ok());
  }

  SECTION("solve profile preset locks stage options") {
    auto& solve = panel.schema(PropertyTarget::kSolve);
    // Profile is 'standard' preset
    CHECK_FALSE(solve.set_value("max_iterations", 50).ok());
    CHECK_FALSE(solve.set_value("covariance", true).ok());
    CHECK_FALSE(solve.set_value("loss_scale", -1.0).ok());
  }
}

TEST_CASE("properties: panel integrates with selection model and observers", "[props][panel]") {
  SelectionModel selection;
  PropertiesPanel panel(selection);

  int observation_count = 0;
  std::string last_notified_prop;
  panel.observe([&](PropertyTarget, std::string_view id) {
    ++observation_count;
    last_notified_prop = std::string(id);
  });

  SECTION("selection change shifts target to tracker and back") {
    CHECK(panel.target() == PropertyTarget::kCamera);

    selection.select_track(42);
    CHECK(panel.target() == PropertyTarget::kTracker);
    CHECK(panel.schema(PropertyTarget::kTracker).find_property("track_id")->as_int() == 42);

    selection.clear();
    CHECK(panel.target() == PropertyTarget::kCamera);
  }

  SECTION("panel set_value fires observers") {
    REQUIRE(panel.set_value("focal_length_mm", 75.0).ok());
    CHECK(observation_count > 0);
    CHECK(last_notified_prop == "focal_length_mm");
  }

  SECTION("data loading methods populate schemas cleanly") {
    panel.load_camera(24.89, 18.66, 35.0, 960.0, 540.0, 1920, 1080, true, false);
    const auto& cam = panel.schema(PropertyTarget::kCamera);
    CHECK_THAT(cam.find_property("filmback_width_mm")->as_double(), WithinAbs(24.89, 1e-3));
    CHECK(cam.find_property("filmback_width_mm")->is_estimated);
    CHECK_FALSE(cam.find_property("focal_length_mm")->is_estimated);

    panel.load_tracker(12, "corner", 15, 15, 45, 45, 5, 80, 0.92, false);
    const auto& trk = panel.schema(PropertyTarget::kTracker);
    CHECK(trk.find_property("track_id")->as_int() == 12);
    CHECK(trk.find_property("track_length")->as_int() == 76);
  }
}
