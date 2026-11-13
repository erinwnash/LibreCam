#include "qa/health_panel.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/pipeline.hpp"
#include "librecam/project.hpp"
#include "model/selection.hpp"
#include "panes/panel_registry.hpp"
#include "support/synth_scene.hpp"

using Catch::Matchers::WithinAbs;
using namespace librecam;  // NOLINT(google-build-using-namespace)

namespace {

constexpr int kFirstFrame = 1;
constexpr int kLastFrame = 10;

/// Creates a synthetic solved project with 10 frames and 4 tracks.
/// Track 1: outlier at frame 7 (+25 px).
/// Track 2: small noise (+2 px at frame 4).
/// Track 3: clean track.
/// Track 4: outlier at frame 5 (+15 px).
Project make_synthetic_health_project() {
  Project project;
  project.camera.image_width = 640;
  project.camera.image_height = 480;
  project.camera.fx = 600.0;
  project.camera.fy = 600.0;
  project.camera.cx = 320.0;
  project.camera.cy = 240.0;

  // Camera moving along X-axis to create parallax baseline
  for (int f = kFirstFrame; f <= kLastFrame; ++f) {
    const double tx = static_cast<double>(f - 1) * 0.2;
    project.poses.push_back(FramePose{
        .frame = f,
        .camera_from_world = Sophus::SE3d(Sophus::SO3d(), Vec3(-tx, 0.0, 0.0)),
    });
  }

  auto add_point_and_track = [&](int id, const Vec3& pt3d,
                                 const std::map<int, double>& error_offsets) {
    project.points.push_back(PointEntry{.track_id = id, .position = pt3d});

    Track t;
    t.id = id;
    for (int f = kFirstFrame; f <= kLastFrame; ++f) {
      const FramePose& pose = project.poses[static_cast<std::size_t>(f - kFirstFrame)];
      const Vec3 p_cam = pose.camera_from_world * pt3d;
      if (p_cam.z() <= 0.0) continue;

      double off_x = 0.0;
      const auto it = error_offsets.find(f);
      if (it != error_offsets.end()) {
        off_x = it->second;
      }

      const double pred_x = project.camera.fx * p_cam.x() / p_cam.z() + project.camera.cx + off_x;
      const double pred_y = project.camera.fy * p_cam.y() / p_cam.z() + project.camera.cy;
      t.observations.push_back(Observation{.frame = f, .uv = Vec2(pred_x, pred_y)});
    }
    project.tracks.push_back(t);
  };

  add_point_and_track(1, Vec3(0.0, 0.0, 4.0), {{7, 25.0}});
  add_point_and_track(2, Vec3(0.5, -0.2, 5.0), {{4, 2.0}});
  add_point_and_track(3, Vec3(-0.4, 0.3, 3.5), {});
  add_point_and_track(4, Vec3(0.2, 0.4, 4.5), {{5, 15.0}});

  return project;
}

HealthReport make_mock_health_report() {
  HealthReport report;
  report.mode = PipelineMode::kGeneral;
  report.strategy = SolveStrategy::kIncremental;
  report.frames = 14;
  report.registered_frames = 14;
  report.points = 100;
  report.rms_px = 0.35;
  report.parallax = ParallaxDistribution{
      .minimum = 1.2,
      .median = 8.5,
      .p90 = 18.2,
      .maximum = 25.0,
  };
  report.depth_uncertainty_median = 0.0125;
  report.depth_uncertainty_p90 = 0.0450;

  IdentifiabilityWarning w1;
  w1.severity = Severity::kWarning;
  w1.code = "low_parallax";
  w1.message = "Parallax angle across tracked points is very small (median 1.20°).";
  w1.capture_improvement =
      "Move the camera laterally (dolly or truck) rather than panning in place.";
  report.warnings.push_back(w1);

  IdentifiabilityWarning w2;
  w2.severity = Severity::kInfo;
  w2.code = "near_planar";
  w2.message = "Observed 3D structure is predominantly planar.";
  w2.capture_improvement = "Add tracking features at varying scene depths.";
  report.warnings.push_back(w2);

  TrackVerdict tv;
  tv.track_id = 42;
  tv.bad = true;
  tv.rms_px = 8.5;
  tv.max_px = 22.0;
  report.bad_tracks.push_back(tv);

  report.notes.push_back("classified as general");
  report.notes.push_back("solved with incremental strategy");
  return report;
}

}  // namespace

TEST_CASE("health_panel: panel registration and descriptor", "[health_panel]") {
  const auto desc = HealthPanel::descriptor();
  CHECK(desc.id == HealthPanel::kPanelId);
  CHECK(desc.name == "Solve Health");

  LibreCam::PanelRegistry registry;
  registry.registerPanel(desc);
  CHECK(registry.isRegistered(std::string(HealthPanel::kPanelId)));
  CHECK(registry.titleOf(std::string(HealthPanel::kPanelId)) == "Solve Health");
}

TEST_CASE("health_panel: measured data first, uncertainty secondary", "[health_panel]") {
  const HealthReport mock_report = make_mock_health_report();
  HealthPanel panel(mock_report);

  // 1. Measured Data First
  CHECK(panel.registered_frames() == 14);
  CHECK(panel.total_frames() == 14);
  CHECK(panel.points_count() == 100);
  CHECK_THAT(panel.reprojection_rms(), WithinAbs(0.35, 1e-4));
  CHECK_THAT(panel.rms_px(), WithinAbs(0.35, 1e-4));

  CHECK_THAT(panel.parallax_min(), WithinAbs(1.2, 1e-4));
  CHECK_THAT(panel.parallax_median(), WithinAbs(8.5, 1e-4));
  CHECK_THAT(panel.parallax_p90(), WithinAbs(18.2, 1e-4));
  CHECK_THAT(panel.parallax_max(), WithinAbs(25.0, 1e-4));

  // 2. Uncertainty Secondary
  CHECK_THAT(panel.depth_uncertainty_median(), WithinAbs(0.0125, 1e-4));
  CHECK_THAT(panel.depth_uncertainty_p90(), WithinAbs(0.0450, 1e-4));
  CHECK(panel.depth_uncertainty_median() > 0.0);
  CHECK(panel.depth_uncertainty_p90() >= panel.depth_uncertainty_median());

  // 3. Degenerate warnings & advice
  CHECK(panel.warning_count() >= 2);
  CHECK(panel.has_warning("low_parallax"));
  CHECK(panel.has_warning("near_planar"));
  CHECK(panel.has_warning("bad_tracks"));

  const auto* low_p = panel.find_warning("low_parallax");
  REQUIRE(low_p != nullptr);
  CHECK(low_p->severity == Severity::kWarning);
  CHECK(low_p->code == "low_parallax");
  CHECK_FALSE(low_p->message.empty());
  CHECK(low_p->advice.find("laterally") != std::string::npos);

  const auto* bad_trk = panel.find_warning("bad_tracks");
  REQUIRE(bad_trk != nullptr);
  REQUIRE(bad_trk->offending_track_ids.size() == 1);
  CHECK(bad_trk->offending_track_ids.front() == 42);
}

TEST_CASE("health_panel: Requirement 1 - warnings link to offending trackers and frames",
          "[health_panel]") {
  Project project = make_synthetic_health_project();
  SelectionModel selection;
  HealthPanel panel(project, &selection);

  int last_jumped_frame = -1;
  panel.set_jump_callback([&](int frame) { last_jumped_frame = frame; });

  // Project has bad tracks (Track 1 with 25 px at frame 7, Track 4 with 15 px at frame 5)
  CHECK(panel.has_warning("bad_tracks"));
  const auto* bad_w = panel.find_warning("bad_tracks");
  REQUIRE(bad_w != nullptr);

  // Requirement 1: Warnings link to offending trackers
  CHECK(bad_w->has_track_links());
  const auto& doomed_tracks = bad_w->offending_track_ids;
  CHECK(std::ranges::find(doomed_tracks, 1) != doomed_tracks.end());
  CHECK(std::ranges::find(doomed_tracks, 4) != doomed_tracks.end());

  // Requirement 1: Warnings link to offending frames
  CHECK(bad_w->has_frame_links());
  const auto& bad_frames = bad_w->offending_frames;
  CHECK(std::ranges::find(bad_frames, 7) != bad_frames.end());
  CHECK(std::ranges::find(bad_frames, 5) != bad_frames.end());

  // Test clicking warning track link: selects the tracker and jumps to offending frame
  std::size_t bad_w_idx = 0;
  for (std::size_t i = 0; i < panel.warning_count(); ++i) {
    if (panel.warning_at(i).code == "bad_tracks") {
      bad_w_idx = i;
      break;
    }
  }

  panel.click_warning_track(bad_w_idx, 1);
  CHECK(selection.selected_track() == 1);
  CHECK(panel.current_frame() == 7);
  CHECK(last_jumped_frame == 7);

  panel.click_warning_track(bad_w_idx, 4);
  CHECK(selection.selected_track() == 4);
  CHECK(panel.current_frame() == 5);
  CHECK(last_jumped_frame == 5);

  // Test clicking warning frame link: jumps to frame and selects it
  panel.click_warning_frame(bad_w_idx, 7);
  CHECK(panel.current_frame() == 7);
  CHECK(last_jumped_frame == 7);
  CHECK(selection.selected_frame() == 7);

  // Test clicking warning directly: activates first offending frame & track
  panel.click_warning(bad_w_idx);
  CHECK(selection.selected_track().has_value());
  CHECK(panel.current_frame() > 0);
}

TEST_CASE("health_panel: Requirement 2 - copyable report text & clipboard", "[health_panel]") {
  const HealthReport mock_report = make_mock_health_report();
  HealthPanel panel(mock_report);

  // Generate copyable report text
  const std::string text = panel.report_text();
  CHECK_FALSE(text.empty());

  // Verify "Measured data first, uncertainty secondary" ordering in report text
  const std::size_t measured_pos = text.find("[MEASURED DATA]");
  const std::size_t uncertainty_pos = text.find("[UNCERTAINTY]");
  const std::size_t warnings_pos = text.find("[DEGENERATE WARNINGS & ADVICE]");

  REQUIRE(measured_pos != std::string::npos);
  REQUIRE(uncertainty_pos != std::string::npos);
  REQUIRE(warnings_pos != std::string::npos);

  CHECK(measured_pos < uncertainty_pos);
  CHECK(uncertainty_pos < warnings_pos);

  // Verify key metrics in text
  CHECK(text.find("Reprojection RMS:") != std::string::npos);
  CHECK(text.find("0.35 px") != std::string::npos);
  CHECK(text.find("Parallax Distribution:") != std::string::npos);
  CHECK(text.find("1.20°") != std::string::npos);
  CHECK(text.find("8.50°") != std::string::npos);
  CHECK(text.find("Relative Depth Uncertainty (sigma_z / z):") != std::string::npos);
  CHECK(text.find("0.0125") != std::string::npos);

  // Verify warnings and plain-language advice in text
  CHECK(text.find("low_parallax") != std::string::npos);
  CHECK(text.find("laterally") != std::string::npos);
  CHECK(text.find("Offending Trackers: #42") != std::string::npos);

  // Verify copy_to_clipboard functionality
  std::string cb_content;
  panel.set_clipboard_callback([&](std::string_view copied) { cb_content = copied; });

  panel.copy_to_clipboard();
  CHECK(panel.clipboard_text() == text);
  CHECK(cb_content == text);
  CHECK(panel.copyable_text() == text);

  // Verify markdown version
  const std::string md = panel.to_markdown();
  CHECK(md.find("## Measured Data") != std::string::npos);
  CHECK(md.find("## Uncertainty") != std::string::npos);
  CHECK(md.find("## Degenerate Warnings & Advice") != std::string::npos);
  CHECK(md.find("[Tracker 42](tracker://42)") != std::string::npos);
}

TEST_CASE("health_panel: JSON serialization and script actions", "[health_panel]") {
  const HealthReport mock_report = make_mock_health_report();
  SelectionModel selection;
  HealthPanel panel(mock_report, &selection);

  // to_json
  const std::string json_str = panel.to_json();
  const auto j = nlohmann::json::parse(json_str);
  CHECK(j.contains("measured_data"));
  CHECK(j.contains("uncertainty"));
  CHECK(j.contains("warnings"));
  CHECK(j["measured_data"]["rms_px"] == 0.35);

  // Script action: copy_report
  const std::string copy_out = panel.execute_script_action("copy_report", "{}");
  const auto copy_json = nlohmann::json::parse(copy_out);
  CHECK(copy_json["success"] == true);
  CHECK(copy_json.contains("clipboard_text"));

  // Script action: jump_to_frame
  int jumped = 0;
  panel.set_jump_callback([&](int f) { jumped = f; });
  const std::string jump_out = panel.execute_script_action("jump_to_frame", R"({"frame": 12})");
  const auto jump_json = nlohmann::json::parse(jump_out);
  CHECK(jump_json["success"] == true);
  CHECK(panel.current_frame() == 12);
  CHECK(jumped == 12);
  CHECK(selection.selected_frame() == 12);

  // Script action: click_warning_track
  const std::string trk_out =
      panel.execute_script_action("click_warning_track", R"({"warning_index": 2, "track_id": 42})");
  const auto trk_json = nlohmann::json::parse(trk_out);
  CHECK(trk_json["success"] == true);
  CHECK(selection.selected_track() == 42);
}

TEST_CASE("health_panel: compute from synth scene solved with pipeline", "[health_panel][slow]") {
  synth::SceneSpec spec;
  spec.frames = 14;
  spec.points = 60;
  spec.noise_px = 0.2;
  const synth::Scene scene = synth::make_scene(spec);

  const auto solved = solve_pipeline(scene.project);
  REQUIRE(solved.ok());

  // Construct HealthPanel with solved pipeline result
  HealthPanel panel(solved.value().health);
  CHECK(panel.registered_frames() == 14);
  CHECK(panel.points_count() > 0);
  CHECK(panel.reprojection_rms() < 0.6);
  CHECK(panel.parallax_median() > 0.5);
  CHECK(panel.depth_uncertainty_median() > 0.0);

  // Copyable report text should contain measured data first
  const std::string text = panel.report_text();
  CHECK(text.find("[MEASURED DATA]") != std::string::npos);
  CHECK(text.find("[UNCERTAINTY]") != std::string::npos);
}
