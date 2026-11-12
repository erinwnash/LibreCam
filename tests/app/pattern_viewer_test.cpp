#include "tracking/pattern_viewer.hpp"

#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include <memory>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/track/zncc.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "panes/panel_registry.hpp"
#include "viewer/overlay.hpp"
#include "viewer/viewer_panel.hpp"

using Catch::Approx;
using Catch::Matchers::WithinAbs;
using namespace LibreCam;
using librecam::CorrelationSurface;
using librecam::kPatternViewerPanelId;
using librecam::pattern_viewer_descriptor;
using librecam::PatternViewer;
using librecam::PatternViewMode;
using librecam::Project;
using librecam::SelectionModel;
using librecam::Tracker;
using librecam::TrackerRegion;
using librecam::TrackerState;
using librecam::Vec2;
using librecam::track::GrayImage;

namespace {

constexpr int kFrameWidth = 120;
constexpr int kFrameHeight = 90;

double synthetic_texture(double x, double y) {
  return 0.5 + 0.20 * std::sin(0.43 * x + 0.3) * std::cos(0.35 * y) +
         0.15 * std::sin(0.31 * x - 0.41 * y + 1.1) + 0.10 * std::cos(0.57 * x + 0.29 * y);
}

std::vector<GrayImage> make_translated_frames(int count, Vec2 shift_per_frame) {
  std::vector<GrayImage> frames;
  frames.reserve(static_cast<std::size_t>(count));
  for (int f = 0; f < count; ++f) {
    GrayImage img(kFrameWidth, kFrameHeight);
    const Vec2 offset = static_cast<double>(f) * shift_per_frame;
    for (int y = 0; y < kFrameHeight; ++y) {
      for (int x = 0; x < kFrameWidth; ++x) {
        const double sx = x - offset.x();
        const double sy = y - offset.y();
        img.at(x, y) = static_cast<float>(synthetic_texture(sx, sy));
      }
    }
    frames.push_back(std::move(img));
  }
  return frames;
}

Tracker make_tracker(int id, const std::string& name, double pw = 6.0, double ph = 6.0,
                     double sw = 14.0, double sh = 14.0) {
  Tracker t;
  t.id = id;
  t.name = name;
  t.pattern = TrackerRegion{.half_width = pw, .half_height = ph};
  t.search = TrackerRegion{.half_width = sw, .half_height = sh};
  return t;
}

}  // namespace

TEST_CASE("pattern_viewer: panel descriptor and registry integration", "[pattern_viewer]") {
  const auto desc = pattern_viewer_descriptor();
  CHECK(desc.id == kPatternViewerPanelId);
  CHECK(desc.name == "Pattern Viewer");

  PanelRegistry registry;
  registry.registerPanel(desc);
  CHECK(registry.isRegistered(kPatternViewerPanelId));
  CHECK(registry.titleOf(kPatternViewerPanelId) == "Pattern Viewer");
}

TEST_CASE("pattern_viewer: tracker selection and synchronization", "[pattern_viewer][selection]") {
  Project project;
  SelectionModel selection;
  PatternViewer viewer(project, &selection);

  CHECK_FALSE(viewer.has_selected_tracker());
  CHECK_FALSE(viewer.selected_tracker_id().has_value());
  CHECK(viewer.selected_tracker() == nullptr);

  Tracker t1 = make_tracker(1, "Track_1");
  t1.set_start(0, Vec2(40.0, 40.0));
  Tracker t2 = make_tracker(2, "Track_2");
  t2.set_start(0, Vec2(60.0, 60.0));
  project.trackers.push_back(t1);
  project.trackers.push_back(t2);

  // Sync through selection model
  selection.select_track(1);
  CHECK(viewer.has_selected_tracker());
  CHECK(viewer.selected_tracker_id().value_or(-1) == 1);
  REQUIRE(viewer.selected_tracker() != nullptr);
  CHECK(viewer.selected_tracker()->name == "Track_1");

  selection.select_track(2);
  CHECK(viewer.selected_tracker_id().value_or(-1) == 2);
  REQUIRE(viewer.selected_tracker() != nullptr);
  CHECK(viewer.selected_tracker()->name == "Track_2");

  // Setting selected tracker through viewer updates selection model
  viewer.set_selected_tracker_id(1);
  CHECK(selection.selected_track().value_or(-1) == 1);

  // Clear selection
  selection.clear();
  CHECK_FALSE(viewer.has_selected_tracker());
}

TEST_CASE("pattern_viewer: magnified pattern and search patch extraction",
          "[pattern_viewer][magnify]") {
  Project project;
  SelectionModel selection;
  PatternViewer viewer(project, &selection);

  const auto frames = make_translated_frames(3, Vec2(0.0, 0.0));
  viewer.set_frames(frames);

  Tracker t = make_tracker(1, "Feature", 5.0, 5.0, 12.0, 12.0);
  t.set_start(0, Vec2(50.0, 50.0));
  project.trackers.push_back(t);
  selection.select_track(1);

  // Pattern dimensions: 2 * 5 + 1 = 11
  // Search dimensions: 2 * 12 + 1 = 25
  CHECK(viewer.pattern_patch().width == 11);
  CHECK(viewer.pattern_patch().height == 11);
  CHECK(viewer.search_patch().width == 25);
  CHECK(viewer.search_patch().height == 25);
  CHECK(viewer.is_valid());

  // Default magnification is 4.0x
  CHECK(viewer.magnification() == Approx(4.0));
  CHECK(viewer.magnified_pattern_width() == 44);
  CHECK(viewer.magnified_pattern_height() == 44);
  CHECK(viewer.magnified_search_width() == 100);
  CHECK(viewer.magnified_search_height() == 100);

  // Magnified RGBA buffer sizes
  CHECK(viewer.magnified_pattern_rgba().size() == 44 * 44 * 4);
  CHECK(viewer.magnified_search_rgba().size() == 100 * 100 * 4);

  // Test custom magnification
  viewer.set_magnification(8.0);
  CHECK(viewer.magnification() == Approx(8.0));
  CHECK(viewer.magnified_pattern_width() == 88);
  CHECK(viewer.magnified_pattern_height() == 88);
  CHECK(viewer.magnified_search_width() == 200);
  CHECK(viewer.magnified_search_height() == 200);
}

TEST_CASE("pattern_viewer: requirement 1 - updates as frame changes", "[pattern_viewer][frame]") {
  Project project;
  SelectionModel selection;
  PatternViewer viewer(project, &selection);

  const Vec2 motion(2.0, -1.0);
  const auto frames = make_translated_frames(5, motion);
  viewer.set_frames(frames);

  Tracker t = make_tracker(1, "MovingFeature", 6.0, 6.0, 14.0, 14.0);
  t.set_start(0, Vec2(40.0, 40.0));
  t.set_tracked(1, Vec2(42.0, 39.0));
  t.set_tracked(2, Vec2(44.0, 38.0));
  project.trackers.push_back(t);
  selection.select_track(1);

  int listener_calls = 0;
  viewer.add_update_listener([&listener_calls]() { ++listener_calls; });

  // Frame 0: start keyframe
  viewer.set_current_frame(0);
  CHECK(viewer.current_frame() == 0);
  CHECK(viewer.effective_reference_frame() == 0);
  const int count_f0 = viewer.update_count();

  // Change frame to frame 1: updates search view and tracker position
  viewer.set_current_frame(1);
  CHECK(viewer.current_frame() == 1);
  CHECK(viewer.update_count() > count_f0);
  CHECK(listener_calls > 0);
  CHECK(viewer.effective_reference_frame() == 0);  // Reference pattern remains anchored at frame 0

  // Changing frame to frame 2
  const int count_f1 = viewer.update_count();
  viewer.set_current_frame(2);
  CHECK(viewer.current_frame() == 2);
  CHECK(viewer.update_count() > count_f1);

  // Setting same frame is a no-op
  const int count_f2 = viewer.update_count();
  viewer.set_current_frame(2);
  CHECK(viewer.update_count() == count_f2);
}

TEST_CASE("pattern_viewer: requirement 2 - correlation surface displayed on request",
          "[pattern_viewer][correlation]") {
  Project project;
  SelectionModel selection;
  PatternViewer viewer(project, &selection);

  const Vec2 shift(2.0, 1.0);
  const auto frames = make_translated_frames(4, shift);
  viewer.set_frames(frames);

  Tracker t = make_tracker(1, "CorrTest", 6.0, 6.0, 14.0, 14.0);
  t.set_start(0, Vec2(50.0, 50.0));
  // On frame 1, tracker predicted at (50, 50), true feature moved to (52, 51)
  t.set_tracked(1, Vec2(50.0, 50.0));
  project.trackers.push_back(t);
  selection.select_track(1);

  // Initially correlation surface is NOT requested (Requirement 2)
  CHECK_FALSE(viewer.show_correlation());
  CHECK_FALSE(viewer.has_correlation_surface());

  viewer.set_current_frame(1);
  // Without request, surface remains uncomputed / not displayed
  CHECK_FALSE(viewer.has_correlation_surface());

  // Request correlation surface display
  viewer.set_show_correlation(true);
  CHECK(viewer.show_correlation());
  CHECK(viewer.has_correlation_surface());

  const CorrelationSurface& surf = viewer.correlation_surface();
  CHECK(surf.valid);
  CHECK(surf.width == 2 * 14 + 1);
  CHECK(surf.height == 2 * 14 + 1);

  // The peak of the correlation surface should match the translation shift (+2, +1)
  CHECK(surf.peak_offset.x() == Approx(2.0));
  CHECK(surf.peak_offset.y() == Approx(1.0));
  CHECK(surf.peak_score > 0.95);

  // Check score at peak vs score at zero offset
  const float peak_val = surf.score_at_offset(2, 1);
  const float zero_val = surf.score_at_offset(0, 0);
  CHECK(peak_val > zero_val);

  // Toggle correlation surface off: reverts back to clean search display
  viewer.set_show_correlation(false);
  CHECK_FALSE(viewer.show_correlation());

  // Toggle correlation surface back on
  viewer.toggle_correlation();
  CHECK(viewer.show_correlation());
}

TEST_CASE("pattern_viewer: view modes and composite presentation", "[pattern_viewer][modes]") {
  Project project;
  SelectionModel selection;
  PatternViewer viewer(project, &selection);

  const auto frames = make_translated_frames(2, Vec2(0.0, 0.0));
  viewer.set_frames(frames);

  Tracker t = make_tracker(1, "Modes", 5.0, 5.0, 10.0, 10.0);
  t.set_start(0, Vec2(40.0, 40.0));
  project.trackers.push_back(t);
  selection.select_track(1);

  // 1. Search view mode (default)
  viewer.set_view_mode(PatternViewMode::kSearch);
  CHECK(viewer.view_mode() == PatternViewMode::kSearch);
  CHECK(viewer.composite_width() == viewer.magnified_search_width());
  CHECK(viewer.composite_height() == viewer.magnified_search_height());

  // 2. Pattern view mode
  viewer.set_view_mode(PatternViewMode::kPattern);
  CHECK(viewer.view_mode() == PatternViewMode::kPattern);
  CHECK(viewer.composite_width() == viewer.magnified_pattern_width());
  CHECK(viewer.composite_height() == viewer.magnified_pattern_height());

  // 3. Side-by-side mode
  viewer.set_view_mode(PatternViewMode::kSideBySide);
  CHECK(viewer.view_mode() == PatternViewMode::kSideBySide);
  CHECK(viewer.composite_width() ==
        viewer.magnified_pattern_width() + 4 + viewer.magnified_search_width());

  // 4. Difference mode
  viewer.set_view_mode(PatternViewMode::kDifference);
  CHECK(viewer.view_mode() == PatternViewMode::kDifference);
  CHECK(viewer.composite_width() == viewer.magnified_pattern_width());
  CHECK(viewer.composite_height() == viewer.magnified_pattern_height());
}

TEST_CASE("pattern_viewer: overlay integration and drawing commands", "[pattern_viewer][overlay]") {
  Project project;
  SelectionModel selection;
  PatternViewer viewer(project, &selection);

  const auto frames = make_translated_frames(2, Vec2(1.0, 1.0));
  viewer.set_frames(frames);

  Tracker t = make_tracker(1, "OverlayTrack", 6.0, 6.0, 12.0, 12.0);
  t.set_start(0, Vec2(50.0, 50.0));
  project.trackers.push_back(t);
  selection.select_track(1);

  // Create overlay
  auto overlay = viewer.create_overlay();
  REQUIRE(overlay != nullptr);
  CHECK(overlay->id() == "pattern_viewer");
  CHECK(overlay->title() == "Pattern & Search Boxes");

  OverlayContext ctx{
      .imageWidth = kFrameWidth, .imageHeight = kFrameHeight, .frame = 0, .zoom = 1.0};
  std::vector<DrawCommand> cmds;
  overlay->draw(ctx, cmds);
  REQUIRE_FALSE(cmds.empty());

  // Check commands include pattern and search boxes
  bool has_search_box = false;
  bool has_pattern_box = false;
  for (const auto& cmd : cmds) {
    if (cmd.kind == DrawKind::kRect && cmd.colour == "muted") {
      has_search_box = true;
    }
    if (cmd.kind == DrawKind::kRect && cmd.colour == "tracked") {
      has_pattern_box = true;
    }
  }
  CHECK(has_search_box);
  CHECK(has_pattern_box);

  // When correlation surface is requested, overlay also produces peak indicator and score
  viewer.set_show_correlation(true);
  cmds.clear();
  overlay->draw(ctx, cmds);

  bool has_peak_circle = false;
  bool has_score_label = false;
  for (const auto& cmd : cmds) {
    if (cmd.kind == DrawKind::kCircle && cmd.colour == "accent") {
      has_peak_circle = true;
    }
    if (cmd.kind == DrawKind::kLabel && cmd.colour == "accent") {
      has_score_label = true;
    }
  }
  CHECK(has_peak_circle);
  CHECK(has_score_label);

  // draw_commands() for the panel itself
  const auto panel_cmds = viewer.draw_commands();
  CHECK_FALSE(panel_cmds.empty());
}

TEST_CASE("pattern_viewer: plate support and channel filtering", "[pattern_viewer][plate]") {
  Project project;
  SelectionModel selection;
  PatternViewer viewer(project, &selection);

  Tracker t = make_tracker(1, "PlateTrack");
  t.set_start(0, Vec2(20.0, 20.0));
  t.channel.rgb_weights = {0.3, 0.59, 0.11};
  project.trackers.push_back(t);
  selection.select_track(1);

  Plate plate;
  plate.width = 60;
  plate.height = 60;
  plate.rgbaLinear.resize(static_cast<std::size_t>(60) * 60 * 4, 0.5f);
  viewer.set_plate(0, plate);

  CHECK(viewer.is_valid());
  CHECK(viewer.pattern_patch().width > 0);
  CHECK(viewer.search_patch().width > 0);
}

TEST_CASE("pattern_viewer: edge cases and boundary handling", "[pattern_viewer][edge_cases]") {
  Project project;
  SelectionModel selection;
  PatternViewer viewer(project, &selection);

  const auto frames = make_translated_frames(2, Vec2(0.0, 0.0));
  viewer.set_frames(frames);

  // Tracker positioned right on the edge of the frame
  Tracker t = make_tracker(1, "EdgeTrack", 8.0, 8.0, 20.0, 20.0);
  t.set_start(0, Vec2(1.0, 1.0));
  project.trackers.push_back(t);
  selection.select_track(1);

  // Should extract clamped without crashing
  CHECK_NOTHROW(viewer.update());
  CHECK(viewer.is_valid());

  // Negative frame query
  viewer.set_current_frame(-1);
  CHECK_FALSE(viewer.is_valid());

  // Frame with missing tracker sample
  viewer.set_current_frame(10);
  CHECK_FALSE(viewer.is_valid());

  // Surface query out of bounds
  viewer.set_current_frame(0);
  viewer.set_show_correlation(true);
  CHECK(viewer.correlation_surface().score_at_offset(999, 999) == -1.0f);
  CHECK(viewer.correlation_surface().score_at_index(-1, -1) == -1.0f);
}
