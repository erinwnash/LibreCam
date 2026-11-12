// Overlay system tests (chunk S08 08G): registry, toggling, hit testing, handles, third parties.

#include "viewer/overlay.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>

using namespace LibreCam;

namespace {

OverlayContext context() {
  OverlayContext c;
  c.imageWidth = 1920;
  c.imageHeight = 1080;
  c.zoom = 1.0;
  return c;
}

// A third party's overlay: it knows nothing of the application, only of the interface.
class CrosshairOverlay final : public Overlay {
 public:
  std::string id() const override {
    return "plugin.crosshair";
  }
  std::string title() const override {
    return "Crosshair";
  }
  void draw(const OverlayContext& ctx, std::vector<DrawCommand>& out) const override {
    DrawCommand c;
    c.kind = DrawKind::kLine;
    c.a = {0.0, ctx.imageHeight / 2.0};
    c.b = {static_cast<double>(ctx.imageWidth), ctx.imageHeight / 2.0};
    out.push_back(c);
  }
};

}  // namespace

TEST_CASE("overlay: the registry accepts third-party overlays and refuses duplicates",
          "[overlay]") {
  OverlayRegistry registry;
  REQUIRE(registry.registerOverlay(makeSafeAreasOverlay()));
  REQUIRE(registry.registerOverlay(std::make_unique<CrosshairOverlay>()));
  CHECK_FALSE(registry.registerOverlay(std::make_unique<CrosshairOverlay>()));  // Same id.
  CHECK_FALSE(registry.registerOverlay(nullptr));
  CHECK(registry.size() == 2);
  CHECK(registry.find("plugin.crosshair") != nullptr);
  CHECK(registry.find("plugin.crosshair")->title() == "Crosshair");
  CHECK(registry.ids() == std::vector<std::string>{"safe-areas", "plugin.crosshair"});
  CHECK(registry.unregisterOverlay("plugin.crosshair"));
  CHECK_FALSE(registry.unregisterOverlay("plugin.crosshair"));
  CHECK(registry.size() == 1);
}

TEST_CASE("overlay: toggling an overlay adds or removes its drawing", "[overlay]") {
  OverlayRegistry registry;
  registry.registerOverlay(makeSafeAreasOverlay());
  registry.registerOverlay(std::make_unique<CrosshairOverlay>());
  const std::size_t both = registry.drawAll(context()).size();
  CHECK(both == 3);  // Two safe-area rectangles and the crosshair line.
  REQUIRE(registry.setVisible("safe-areas", false));
  CHECK(registry.drawAll(context()).size() == 1);
  REQUIRE(registry.setVisible("safe-areas", true));
  CHECK(registry.drawAll(context()).size() == both);
  CHECK_FALSE(registry.setVisible("missing", true));
}

TEST_CASE("overlay: colours are theme token names, never hex literals", "[overlay]") {
  OverlayRegistry registry;
  registry.registerOverlay(makeTrackerOverlay({TrackerMark{"t1", {100, 100}, 8, 16, "tracked"}}));
  registry.registerOverlay(makeResidualOverlay({ResidualVector{{10, 10}, {12, 10}}}));
  registry.registerOverlay(makeSurveyOverlay({SurveyMark{"s1", {50, 50}}}));
  registry.registerOverlay(makeLensGridOverlay(4));
  registry.registerOverlay(makeHorizonOverlay(400.0, 0.02));
  for (const DrawCommand& c : registry.drawAll(context())) {
    CHECK(c.colour.find('#') == std::string::npos);
    CHECK_FALSE(c.colour.empty());
  }
}

TEST_CASE("overlay: hit testing finds the item and the handle, tolerance in screen pixels",
          "[overlay]") {
  OverlayRegistry registry;
  registry.registerOverlay(makeTrackerOverlay({TrackerMark{"t1", {200, 200}, 8, 16, "tracked"},
                                               TrackerMark{"t2", {600, 300}, 8, 16, "idle"}}));
  const OverlayContext ctx = context();

  const Hit centre = registry.hitTestAll({201, 199}, 6.0, ctx).value_or(Hit{});
  REQUIRE(!centre.itemId.empty());
  CHECK(centre.itemId == "t1");
  CHECK(centre.handleId == "centre");
  const Hit pattern = registry.hitTestAll({208, 208}, 6.0, ctx).value_or(Hit{});
  REQUIRE(!pattern.itemId.empty());
  CHECK(pattern.handleId == "pattern");
  const Hit body =
      registry.hitTestAll({195, 190}, 2.0, ctx).value_or(Hit{});  // Inside the search box only.
  REQUIRE(!body.itemId.empty());
  CHECK(body.itemId == "t1");
  CHECK(body.handleId.empty());
  CHECK_FALSE(registry.hitTestAll({1000, 900}, 6.0, ctx).has_value());

  // Zoomed in 4x, 6 screen pixels is only 1.5 image pixels: a near miss is now a miss.
  OverlayContext zoomed = ctx;
  zoomed.zoom = 4.0;
  const auto near_miss = registry.hitTestAll({205.0, 200.0}, 6.0, zoomed);
  const bool onCentre = near_miss && near_miss->handleId == "centre";
  CHECK_FALSE(onCentre);
}

TEST_CASE("overlay: handles edit the tracker and report the change", "[overlay]") {
  std::vector<TrackerMark> changes;
  OverlayRegistry registry;
  registry.registerOverlay(makeTrackerOverlay({TrackerMark{"t1", {200, 200}, 8, 16, "tracked"}},
                                              [&](const TrackerMark& m) { changes.push_back(m); }));
  Overlay* trackers = registry.find("trackers");
  REQUIRE(trackers != nullptr);
  CHECK(trackers->handlesOf("t1").size() == 3);
  CHECK(trackers->handlesOf("nope").empty());

  REQUIRE(trackers->dragHandle("t1", "centre", {250, 260}));
  REQUIRE(trackers->dragHandle("t1", "search", {250 + 30, 260 + 30}));
  REQUIRE(trackers->dragHandle("t1", "pattern", {250 + 10, 260 + 10}));
  REQUIRE(changes.size() == 3);
  CHECK(changes.back().position.x == 250.0);
  CHECK(changes.back().searchHalf == 30.0);
  CHECK(changes.back().patternHalf == 10.0);
  // The pattern box can never outgrow the search box, and handles move with the item.
  REQUIRE(trackers->dragHandle("t1", "pattern", {250 + 200, 260}));
  CHECK(changes.back().patternHalf == 30.0);
  CHECK(trackers->handlesOf("t1")[0].position.x == 250.0);
  CHECK_FALSE(trackers->dragHandle("t1", "bogus", {0, 0}));
  CHECK_FALSE(trackers->dragHandle("missing", "centre", {0, 0}));
}

TEST_CASE("overlay: read-only overlays refuse edits; the top overlay wins a hit", "[overlay]") {
  OverlayRegistry registry;
  registry.registerOverlay(makeSurveyOverlay({SurveyMark{"s1", {300, 300}}}));
  Overlay* survey = registry.find("survey");
  REQUIRE(survey != nullptr);
  CHECK_FALSE(survey->dragHandle("s1", "centre", {1, 1}));
  CHECK(survey->handlesOf("s1").empty());
  registry.registerOverlay(makeTrackerOverlay({TrackerMark{"t1", {300, 300}, 8, 16, "tracked"}}));
  const Hit hit = registry.hitTestAll({300, 300}, 6.0, context()).value_or(Hit{});
  REQUIRE(!hit.itemId.empty());
  CHECK(hit.overlayId == "trackers");  // The tracker's handle beats the survey point's body.
}

TEST_CASE("overlay: the lens grid bends with the distortion it is given", "[overlay]") {
  const OverlayContext ctx = context();
  OverlayRegistry flat;
  flat.registerOverlay(makeLensGridOverlay(2));
  OverlayRegistry bent;
  bent.registerOverlay(makeLensGridOverlay(2, [&](const Point2& p) {
    // Barrel: pull points towards the centre by an amount growing with radius.
    const double dx = p.x - ctx.imageWidth / 2.0;
    const double dy = p.y - ctx.imageHeight / 2.0;
    const double scale = 1.0 - 1e-7 * (dx * dx + dy * dy);
    return Point2{ctx.imageWidth / 2.0 + dx * scale, ctx.imageHeight / 2.0 + dy * scale};
  }));
  const auto a = flat.drawAll(ctx);
  const auto b = bent.drawAll(ctx);
  REQUIRE(a.size() == b.size());
  double worst = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    worst = std::max(worst, std::hypot(a[i].a.x - b[i].a.x, a[i].a.y - b[i].a.y));
  }
  CHECK(worst > 5.0);
}
