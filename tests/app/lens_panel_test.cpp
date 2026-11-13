#include "lens/lens_panel.hpp"

#include <Eigen/Geometry>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

#include "librecam/calib_profile.hpp"
#include "librecam/lens_model.hpp"

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;

namespace {

constexpr int kWidth = 960;
constexpr int kHeight = 720;
constexpr double kTrueK1 = -0.10;

GridSpec spec() {
  GridSpec s;
  s.kind = GridKind::kCheckerboard;
  s.columns = 9;
  s.rows = 6;
  s.spacing = 1.0;
  return s;
}

Intrinsics true_intrinsics() {
  return Intrinsics{.fx = 900.0, .fy = 900.0, .cx = kWidth / 2.0, .cy = kHeight / 2.0};
}

GridPlacement true_placement() {
  return GridPlacement{.tx = 190.0, .ty = 150.0, .rotation_rad = 0.04, .scale = 80.0};
}

std::shared_ptr<const LensModel> brown() {
  auto made = make_lens_model("brown_conrady");
  REQUIRE(made.ok());
  return std::shared_ptr<const LensModel>(std::move(made.value()));
}

std::vector<double> true_lens(const LensModel& model) {
  std::vector<double> p = model.default_parameters();
  p[0] = kTrueK1;
  return p;
}

Vec2 distort_pixel(const LensModel& model, const std::vector<double>& p, const Intrinsics& k,
                   const Vec2& undistorted_px) {
  Vec2 d;
  REQUIRE(model.distort(p.data(), pixel_to_normalized(k, undistorted_px), d));
  return normalized_to_pixel(k, d);
}

/// What the camera sees of the grid: the placed grid pushed through the true lens.
GridDetection observe(const GridTool& tool) {
  const auto model = brown();
  const auto p = true_lens(*model);
  GridDetection det;
  det.found = true;
  const int n = grid_point_count(tool.spec());
  for (int id = 0; id < n; ++id) {
    det.ids.push_back(id);
    det.corners.push_back(distort_pixel(*model, p, true_intrinsics(), tool.undistorted_point(id)));
  }
  return det;
}

/// A tilted view of the flat target, for the full-pose calibration.
GridDetection observe_tilted(double tilt_x_deg, double tilt_y_deg, double roll_deg, double dx,
                             double dy) {
  const auto model = brown();
  const auto p = true_lens(*model);
  const double rad = std::numbers::pi / 180.0;
  const Eigen::Quaterniond q = Eigen::AngleAxisd(roll_deg * rad, Vec3::UnitZ()) *
                               Eigen::AngleAxisd(tilt_y_deg * rad, Vec3::UnitY()) *
                               Eigen::AngleAxisd(tilt_x_deg * rad, Vec3::UnitX());
  const GridSpec s = spec();
  const int last = grid_point_count(s) - 1;
  const Vec2 c = 0.5 * (grid_point(s, 0) + grid_point(s, last));
  const Vec3 t = Vec3(dx, dy, 14.0) - q * Vec3(c.x(), c.y(), 0.0);
  GridDetection det;
  det.found = true;
  for (int id = 0; id <= last; ++id) {
    const Vec2 g = grid_point(s, id);
    const Vec3 cam = q * Vec3(g.x(), g.y(), 0.0) + t;
    const Vec2 u = true_intrinsics().fx * Vec2(cam.x() / cam.z(), cam.y() / cam.z()) +
                   Vec2(true_intrinsics().cx, true_intrinsics().cy);
    det.ids.push_back(id);
    det.corners.push_back(distort_pixel(*model, p, true_intrinsics(), u));
  }
  return det;
}

LensPanelModel make_panel() {
  auto panel = LensPanelModel::create(spec(), kWidth, kHeight);
  REQUIRE(panel.ok());
  panel.value().set_focal(true_intrinsics().fx);  // the handle the user would set from the lens
  return std::move(panel.value());
}

/// A line of the scene that is straight, seen through the lens, as a polyline of 9 points.
LineConstraint distorted_line(const Vec2& a, const Vec2& b) {
  const auto model = brown();
  const auto p = true_lens(*model);
  LineConstraint line;
  for (int i = 0; i < 9; ++i) {
    const Vec2 u = a + (b - a) * (i / 8.0);
    line.points.push_back(distort_pixel(*model, p, true_intrinsics(), u));
  }
  return line;
}

}  // namespace

TEST_CASE("lens_panel: the virtual grid sits exactly on a grid seen through the true lens",
          "[lens_panel]") {
  GridTool tool(spec());
  tool.set_placement(true_placement());
  const GridDetection seen = observe(tool);
  const auto model = brown();

  const GridResidual good = tool.residual(seen, *model, true_lens(*model), true_intrinsics());
  CHECK(good.count == 54);
  CHECK(good.rms_px < 1e-6);
  CHECK(good.per_point_px.size() == 54);

  std::vector<double> wrong = true_lens(*model);
  wrong[0] = 0.0;  // no distortion
  const GridResidual bad = tool.residual(seen, *model, wrong, true_intrinsics());
  CHECK(bad.rms_px > 1.0);
  CHECK(bad.max_px >= bad.rms_px);
}

TEST_CASE("lens_panel: translate, rotate and scale are nuisance transforms", "[lens_panel]") {
  GridTool tool(spec());
  tool.set_placement(true_placement());
  const GridDetection seen = observe(tool);
  const auto model = brown();
  const auto lens = true_lens(*model);

  tool.translate(7.0, -4.0);
  tool.rotate_about(Vec2(400, 300), 0.03);
  tool.scale_about(Vec2(400, 300), 1.02);
  CHECK(tool.residual(seen, *model, lens, true_intrinsics()).rms_px > 3.0);

  const auto fitted = tool.fit_placement(seen, *model, lens, true_intrinsics());
  REQUIRE(fitted.ok());
  const GridPlacement f = fitted.value();
  const GridPlacement t = true_placement();
  CHECK(f.tx == Approx(t.tx).margin(1e-5));
  CHECK(f.ty == Approx(t.ty).margin(1e-5));
  CHECK(f.rotation_rad == Approx(t.rotation_rad).margin(1e-7));
  CHECK(f.scale == Approx(t.scale).epsilon(1e-7));

  tool.set_placement(f);
  CHECK(tool.residual(seen, *model, lens, true_intrinsics()).rms_px < 1e-5);
}

TEST_CASE("lens_panel: rotating or scaling about a pivot leaves the pivot in place",
          "[lens_panel]") {
  GridTool tool(spec());
  tool.set_placement(true_placement());
  const Vec2 pivot = tool.undistorted_point(10);
  tool.rotate_about(pivot, 0.7);
  tool.scale_about(pivot, 1.3);
  const Vec2 after = tool.undistorted_point(10);
  CHECK(after.x() == Approx(pivot.x()).margin(1e-9));
  CHECK(after.y() == Approx(pivot.y()).margin(1e-9));
  CHECK(tool.placement().rotation_rad == Approx(0.04 + 0.7));
  CHECK(tool.placement().scale == Approx(80.0 * 1.3));
}

TEST_CASE("lens_panel: fitting needs enough points", "[lens_panel]") {
  GridTool tool(spec());
  const auto model = brown();
  GridDetection few;
  few.found = true;
  few.ids = {0, 1};
  few.corners = {Vec2(10, 10), Vec2(20, 10)};
  CHECK_FALSE(tool.fit_placement(few, *model, true_lens(*model), true_intrinsics()).ok());
  CHECK_FALSE(
      tool.fit_placement(GridDetection{}, *model, true_lens(*model), true_intrinsics()).ok());
}

TEST_CASE("lens_panel: the centre and main distortion handles drive the live residual",
          "[lens_panel]") {
  LensPanelModel panel = make_panel();
  panel.grid().set_placement(true_placement());
  panel.add_view(observe(panel.grid()));

  CHECK(panel.residual().rms_px > 1.0);  // handles at their defaults: no distortion
  panel.set_main_distortion(kTrueK1);
  CHECK(panel.main_distortion() == kTrueK1);
  CHECK(panel.residual().rms_px < 1e-6);

  panel.set_centre(kWidth / 2.0 + 60.0, kHeight / 2.0);
  CHECK(panel.residual().rms_px > 1.0);
  panel.set_centre(kWidth / 2.0, kHeight / 2.0);
  CHECK(panel.residual().rms_px < 1e-6);

  CHECK_FALSE(panel.set_param(99, 0.0).ok());
}

TEST_CASE("lens_panel: fit_grid_to_view re-places the grid for the current lens", "[lens_panel]") {
  LensPanelModel panel = make_panel();
  panel.grid().set_placement(true_placement());
  panel.add_view(observe(panel.grid()));
  panel.set_main_distortion(kTrueK1);
  panel.grid().translate(15.0, 9.0);
  CHECK(panel.residual().rms_px > 3.0);
  REQUIRE(panel.fit_grid_to_view().ok());
  CHECK(panel.residual().rms_px < 1e-5);
}

TEST_CASE("lens_panel: the residual is empty without a view", "[lens_panel]") {
  LensPanelModel panel = make_panel();
  CHECK(panel.residual().count == 0);
  CHECK_FALSE(panel.fit_grid_to_view().ok());
  CHECK_FALSE(panel.set_active_view(3).ok());
}

TEST_CASE("lens_panel: automatic mode calibrates tilted views into a calibration profile",
          "[lens_panel]") {
  LensPanelModel panel = make_panel();
  panel.set_mode(LensMode::kAuto);
  panel.add_view(observe_tilted(25, 0, 0, 0.0, 0.0));
  panel.add_view(observe_tilted(-20, 15, 5, 1.0, 0.5));
  panel.add_view(observe_tilted(10, -25, -8, -1.0, -0.5));
  const auto result = panel.calibrate_grid_views();
  REQUIRE(result.ok());
  const CalibrationProfile& cal = result.value();
  CHECK(cal.profile.model_id == "brown_conrady");
  CHECK(cal.profile.provenance == Provenance::kMeasured);
  CHECK(cal.profile.parameters[0] == Approx(kTrueK1).margin(0.01));
  CHECK(cal.profile.extra["calibration"]["mode"] == "auto");
  // The handles now show the solved lens.
  CHECK(panel.main_distortion() == Approx(kTrueK1).margin(0.01));
}

TEST_CASE("lens_panel: manual and automatic modes give the same kind of profile", "[lens_panel]") {
  LensPanelModel manual = make_panel();
  manual.add_view(observe_tilted(25, 0, 0, 0.0, 0.0));
  manual.set_main_distortion(-0.05);
  const CalibrationProfile handles = manual.current_profile();
  CHECK(handles.profile.provenance == Provenance::kEstimated);  // eyeballed, not fitted
  CHECK(handles.profile.parameters[0] == -0.05);
  CHECK(handles.profile.extra["calibration"]["mode"] == "manual");

  const auto refined = manual.refine_manual();
  REQUIRE(refined.ok());
  CHECK(refined.value().profile.provenance == Provenance::kMeasured);
  CHECK(refined.value().profile.model_id == handles.profile.model_id);
  CHECK(refined.value().profile.parameters.size() == handles.profile.parameters.size());

  // Same file type either way: both survive a save and load.
  for (const CalibrationProfile& p : {handles, refined.value()}) {
    const auto back = parse_calibration_profile(serialize_calibration_profile(p));
    REQUIRE(back.ok());
    CHECK(back.value().profile.model_id == p.profile.model_id);
    CHECK(back.value().profile.parameters.size() == p.profile.parameters.size());
  }
}

TEST_CASE("lens_panel: grid detection adds a view or says why not", "[lens_panel]") {
  LensPanelModel panel = make_panel();
  const auto pattern = render_grid_pattern(spec(), 40);
  REQUIRE(pattern.ok());
  const auto idx = panel.detect_view(pattern.value().image);
  REQUIRE(idx.ok());
  CHECK(panel.views().size() == 1);
  CHECK(panel.views()[0].found);
  CHECK(static_cast<int>(panel.views()[0].ids.size()) == grid_point_count(spec()));

  GridImage blank;
  blank.width = 200;
  blank.height = 150;
  blank.pixels.assign(std::size_t{200} * 150, 128);
  const auto none = panel.detect_view(blank);
  REQUIRE_FALSE(none.ok());
  CHECK(none.error().message.find("grid") != std::string::npos);
  CHECK(panel.views().size() == 1);
}

TEST_CASE("lens_panel: lines far from the centre calibrate; a line through it is flagged",
          "[lens_panel]") {
  LensPanelModel panel = make_panel();
  panel.add_line(distorted_line(Vec2(80, 90), Vec2(880, 110)));
  panel.add_line(distorted_line(Vec2(70, 640), Vec2(890, 620)));
  panel.add_line(distorted_line(Vec2(100, 100), Vec2(120, 630)));
  panel.add_line(distorted_line(Vec2(860, 90), Vec2(840, 640)));
  panel.add_line(distorted_line(Vec2(200, 40), Vec2(760, 40)));
  panel.add_line(distorted_line(Vec2(100, 360), Vec2(860, 360)));  // through the centre

  const auto diag = panel.line_diagnostics();
  REQUIRE(diag.size() == 6);
  CHECK(diag[0].informative);
  CHECK_FALSE(diag[5].informative);
  CHECK_FALSE(diag[5].note.empty());

  const double before = panel.line_rms();
  CHECK(before > 0.5);  // undistorted lens: lines are visibly bent
  const auto result = panel.calibrate_lines();
  REQUIRE(result.ok());
  CHECK(result.value().profile.parameters[0] == Approx(kTrueK1).epsilon(0.1));
  CHECK(result.value().profile.provenance == Provenance::kMeasured);
  CHECK(result.value().profile.extra["calibration"]["mode"] == "lines");
  CHECK(panel.line_rms() < before * 0.1);

  panel.remove_line(5);
  CHECK(panel.lines().size() == 5);
  CHECK_FALSE(panel.remove_line(40).ok());
}

TEST_CASE("lens_panel: line calibration needs a useful line", "[lens_panel]") {
  LensPanelModel panel = make_panel();
  CHECK_FALSE(panel.calibrate_lines().ok());  // none
  panel.add_line(distorted_line(Vec2(100, 360), Vec2(860, 360)));
  CHECK_FALSE(panel.calibrate_lines().ok());  // only a centre line
  CHECK(panel.line_rms() == 0.0);             // no lines to measure... or only uninformative
}

TEST_CASE("lens_panel: guidance states the grid and line rules", "[lens_panel]") {
  const std::vector<std::string> guidance = LensPanelModel::guidance();
  REQUIRE(guidance.size() >= 2);
  bool perpendicular = false;
  bool far_from_centre = false;
  for (const std::string& g : guidance) {
    perpendicular = perpendicular || g.find("perpendicular") != std::string::npos;
    far_from_centre = far_from_centre || (g.find("far from") != std::string::npos &&
                                          g.find("centre") != std::string::npos);
  }
  CHECK(perpendicular);
  CHECK(far_from_centre);
}

TEST_CASE("lens_panel: unknown lens models are refused", "[lens_panel]") {
  CHECK_FALSE(LensPanelModel::create(spec(), kWidth, kHeight, "no_such_lens").ok());
  CHECK_FALSE(LensPanelModel::create(spec(), 0, kHeight).ok());
}
