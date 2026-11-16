#include "librecam/track/autotrack.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

using librecam::FrameRange;
using librecam::Tracker;
using librecam::Vec2;
using librecam::track::autotrack;
using librecam::track::AutotrackOptions;
using librecam::track::AutotrackRegion;
using librecam::track::AutotrackReport;
using librecam::track::detect_features;
using librecam::track::Feature;
using librecam::track::GrayImage;
using librecam::track::region_contains;
using librecam::track::RegionKind;
using librecam::track::spline_outline;

namespace {

constexpr int kWidth = 112;
constexpr int kHeight = 80;

double texture(double x, double y) {
  return 0.5 + 0.18 * std::sin(0.41 * x + 0.5) * std::cos(0.37 * y) +
         0.14 * std::sin(0.29 * x - 0.47 * y + 1.3) + 0.10 * std::cos(0.53 * x + 0.33 * y) +
         0.06 * std::sin(0.71 * y - 0.2);
}

Vec2 step() {
  return {0.6, -0.35};
}

// A textured surface sliding by `step` per frame. From frame `flat_from` on, columns right of
// `flat_x` are featureless.
std::vector<GrayImage> render(int count, int flat_from = 1000, int flat_x = kWidth) {
  std::vector<GrayImage> frames;
  for (int f = 0; f < count; ++f) {
    GrayImage image(kWidth, kHeight);
    for (int y = 0; y < kHeight; ++y) {
      for (int x = 0; x < kWidth; ++x) {
        const Vec2 source = Vec2(x, y) - f * step();
        image.at(x, y) = f >= flat_from && x >= flat_x
                             ? 0.5F
                             : static_cast<float>(texture(source.x(), source.y()));
      }
    }
    frames.push_back(std::move(image));
  }
  return frames;
}

AutotrackRegion whole_frame(int min_active, int max_active) {
  AutotrackRegion region;
  region.settings.min_active = min_active;
  region.settings.max_active = max_active;
  region.settings.pattern_half = 6.0;
  region.settings.search_half = 4.0;
  region.settings.min_distance_px = 14.0;
  region.settings.min_track_length = 4;
  return region;
}

int length_of(const Tracker& tracker) {
  return static_cast<int>(
      std::count_if(tracker.samples().begin(), tracker.samples().end(),
                    [&](const auto& entry) { return tracker.usable(entry.first); }));
}

std::string dump(const AutotrackReport& report) {
  std::string out;
  for (const Tracker& tracker : report.trackers) {
    out += tracker.to_json().dump();
  }
  return out;
}

}  // namespace

TEST_CASE("autotrack: a target point count sets the stocking and the sizes scale with the image",
          "[track][autotrack]") {
  using librecam::track::autotrack_settings_for;
  using librecam::track::AutotrackSettings;

  // The target is what is kept alive: topped up as soon as it falls a little short.
  const AutotrackSettings hd = autotrack_settings_for(1920, 1080, 100);
  CHECK(hd.max_active == 100);
  CHECK(hd.min_active == 85);
  CHECK(hd.min_active < hd.max_active);
  // At 1920 wide the sizes are the ones the defaults were chosen for.
  CHECK(hd.min_distance_px == 12.0);
  CHECK(hd.pattern_half == 8.0);
  CHECK(hd.search_half == 12.0);
  CHECK(hd.image_scale == 1);
  CHECK(hd.min_track_length == 8);

  // The same shot at 4096 wide: everything measured in pixels grows with the image.
  const AutotrackSettings k4 = autotrack_settings_for(4096, 3112, 100);
  CHECK(k4.max_active == 100);
  CHECK(k4.min_distance_px > hd.min_distance_px * 2.0);
  CHECK(k4.pattern_half > hd.pattern_half * 2.0);
  CHECK(k4.search_half > hd.search_half * 2.0);
  CHECK(k4.min_distance_px == 12.0 * 4096.0 / 1920.0);

  // A small image does not shrink the sizes below what a tracker can work with.
  const AutotrackSettings tiny = autotrack_settings_for(320, 240, 20);
  CHECK(tiny.min_distance_px == 12.0);
  CHECK(tiny.pattern_half == 8.0);

  // Nonsense is clamped to something usable, and a small target still leaves room to top up.
  const AutotrackSettings few = autotrack_settings_for(1920, 1080, 3);
  CHECK(few.max_active == 3);
  CHECK(few.min_active >= 1);
  CHECK(few.min_active < few.max_active);
  const AutotrackSettings zero = autotrack_settings_for(1920, 1080, 0);
  CHECK(zero.max_active >= 1);
  CHECK(zero.min_active >= 0);
  CHECK(zero.min_active <= zero.max_active);
}

TEST_CASE("autotrack: detection is thinned, ordered and deterministic", "[track][autotrack]") {
  const std::vector<GrayImage> frames = render(1);
  AutotrackRegion region = whole_frame(4, 8);
  const std::vector<Feature> features = detect_features(frames.front(), region.settings, 3);
  REQUIRE(features.size() >= 8);
  for (std::size_t i = 0; i < features.size(); ++i) {
    if (i > 0) {
      CHECK(features[i].strength <= features[i - 1].strength);
    }
    for (std::size_t j = 0; j < i; ++j) {
      CHECK((features[i].position - features[j].position).norm() >= 14.0);
    }
  }
  const std::vector<Feature> again = detect_features(frames.front(), region.settings, 3);
  REQUIRE(again.size() == features.size());
  for (std::size_t i = 0; i < features.size(); ++i) {
    CHECK(again[i].position == features[i].position);
  }

  // Less sensitive finds no more; a flat frame gives nothing.
  region.settings.sensitivity = 0.05;
  CHECK(detect_features(frames.front(), region.settings, 3).size() <= features.size());
  CHECK(detect_features(GrayImage(kWidth, kHeight, 0.5F), region.settings, 3).empty());

  // Detection on the half-size frame lands near full-size corners.
  region.settings.sensitivity = 0.5;
  region.settings.image_scale = 2;
  const std::vector<Feature> coarse = detect_features(frames.front(), region.settings, 3);
  REQUIRE_FALSE(coarse.empty());
  const Vec2 strongest = coarse.front().position;
  CHECK(strongest.x() > 0.0);
  CHECK(strongest.x() < kWidth);
  CHECK(strongest.y() < kHeight);
}

TEST_CASE("autotrack: regions by matte, spline and disabled range", "[track][autotrack]") {
  const std::vector<Vec2> control = {{20.0, 20.0}, {60.0, 20.0}, {60.0, 60.0}, {20.0, 60.0}};
  CHECK(spline_outline(control, 8).size() == 32);
  CHECK(spline_outline(std::vector<Vec2>{{0.0, 0.0}, {1.0, 1.0}}).empty());

  AutotrackRegion spline;
  spline.kind = RegionKind::kSplineMatte;
  spline.spline_keys[0] = control;
  std::vector<Vec2> moved = control;
  for (Vec2& p : moved) {
    p.x() += 40.0;
  }
  spline.spline_keys[10] = moved;
  CHECK(region_contains(spline, 0, Vec2(40.0, 40.0)));
  CHECK_FALSE(region_contains(spline, 0, Vec2(90.0, 40.0)));
  CHECK(region_contains(spline, 10, Vec2(90.0, 40.0)));
  CHECK_FALSE(region_contains(spline, 10, Vec2(25.0, 40.0)));
  CHECK(region_contains(spline, 5, Vec2(60.0, 40.0)));   // Halfway between the keys.
  CHECK(region_contains(spline, 50, Vec2(90.0, 40.0)));  // Held after the last key.
  spline.disabled.push_back(FrameRange{.first = 3, .last = 4});
  CHECK_FALSE(region_contains(spline, 3, Vec2(50.0, 40.0)));

  AutotrackRegion matte;
  matte.kind = RegionKind::kMatteSequence;
  GrayImage left(kWidth, kHeight, 0.0F);
  for (int y = 0; y < kHeight; ++y) {
    for (int x = 0; x < kWidth / 2; ++x) {
      left.at(x, y) = 1.0F;
    }
  }
  matte.mattes.push_back(left);
  CHECK(region_contains(matte, 0, Vec2(10.0, 10.0)));
  CHECK_FALSE(region_contains(matte, 0, Vec2(100.0, 10.0)));
  CHECK(region_contains(matte, 7, Vec2(10.0, 10.0)));  // The last matte is held.
  CHECK_FALSE(region_contains(matte, 0, Vec2(-5.0, 10.0)));
}

TEST_CASE("autotrack: keeps a region stocked and follows the surface", "[track][autotrack]") {
  const std::vector<GrayImage> frames = render(8);
  AutotrackOptions options;
  options.regions.push_back(whole_frame(5, 8));
  options.regions.front().point_group = 2;
  options.seed = 11;
  const auto result = autotrack(frames, options);
  REQUIRE(result.ok());
  const AutotrackReport& report = result.value();
  REQUIRE(report.created >= 5);
  CHECK(report.manual == 0);
  CHECK(static_cast<int>(report.trackers.size()) == report.created);

  double worst = 0.0;
  for (const Tracker& tracker : report.trackers) {
    CHECK(tracker.point_group == 2);
    CHECK(length_of(tracker) >= 4);
    const int first = tracker.samples().begin()->first;
    const Vec2 start = tracker.samples().begin()->second.position;
    for (const auto& [frame, sample] : tracker.samples()) {
      if (tracker.usable(frame)) {
        const double error = (sample.position - start - (frame - first) * step()).norm();
        CAPTURE(tracker.id, first, frame, start.x(), start.y(), error);
        CHECK(error < 0.1);
        worst = std::max(worst, error);
      }
    }
  }
  CAPTURE(worst);
  CHECK(worst < 0.1);

  // Stocked on every frame that leaves room for a minimum-length track, never over the maximum.
  for (int frame = 0; frame + 4 <= 8; ++frame) {
    const auto active = std::count_if(report.trackers.begin(), report.trackers.end(),
                                      [&](const Tracker& t) { return t.usable(frame); });
    CAPTURE(frame);
    CHECK(active >= 5);
    CHECK(active <= 8);
  }

  // The same seed gives the same trackers.
  const auto again = autotrack(frames, options);
  REQUIRE(again.ok());
  CHECK(dump(again.value()) == dump(report));
}

TEST_CASE("autotrack: short tracks are dropped and lost ones replaced", "[track][autotrack]") {
  // The right half goes flat from frame 2: tracks there die too young to keep.
  const std::vector<GrayImage> frames = render(8, 2, kWidth / 2);
  AutotrackOptions options;
  options.regions.push_back(whole_frame(4, 10));
  const auto result = autotrack(frames, options);
  REQUIRE(result.ok());
  const AutotrackReport& report = result.value();
  CHECK(report.discarded_short > 0);
  for (const Tracker& tracker : report.trackers) {
    CHECK(length_of(tracker) >= 4);
  }
  const auto active_late = std::count_if(report.trackers.begin(), report.trackers.end(),
                                         [](const Tracker& t) { return t.usable(4); });
  CHECK(active_late >= 4);
}

TEST_CASE("autotrack: manual trackers are kept, counted and never doubled", "[track][autotrack]") {
  const std::vector<GrayImage> frames = render(8);
  AutotrackOptions options;
  options.regions.push_back(whole_frame(5, 8));
  const auto alone = autotrack(frames, options);
  REQUIRE(alone.ok());
  REQUIRE(alone.value().created >= 5);

  // A manual tracker beside a spot the autotracker chose, using its id too.
  const auto whole_shot = std::find_if(alone.value().trackers.begin(), alone.value().trackers.end(),
                                       [](const Tracker& t) { return length_of(t) == 8; });
  REQUIRE(whole_shot != alone.value().trackers.end());
  const Tracker& first_auto = *whole_shot;
  Tracker manual;
  manual.id = first_auto.id;
  manual.name = "hand";
  manual.pattern = first_auto.pattern;
  manual.search = first_auto.search;
  manual.set_start(0, first_auto.samples().begin()->second.position + Vec2(1.0, 0.0));
  const std::vector<Tracker> given = {manual};
  const auto mixed = autotrack(frames, options, given);
  REQUIRE(mixed.ok());
  const AutotrackReport& report = mixed.value();
  REQUIRE(report.manual == 1);
  const Tracker& kept = report.trackers.front();
  CHECK(kept.name == "hand");
  CHECK(length_of(kept) == 8);
  for (std::size_t i = 1; i < report.trackers.size(); ++i) {
    const Tracker& other = report.trackers[i];
    CHECK(other.id != kept.id);
    const int first = other.samples().begin()->first;
    const Vec2 here = kept.sample(first).value_or(librecam::TrackerSample{}).position;
    CHECK((other.samples().begin()->second.position - here).norm() >= 14.0);
  }
  // It counts towards the region's stock.
  CHECK(report.created <= alone.value().created);

  AutotrackOptions bad = options;
  bad.regions.front().settings.max_active = 1;
  CHECK_FALSE(autotrack(frames, bad).ok());
  CHECK_FALSE(autotrack({}, options).ok());
}

namespace {

// The sliding surface with a flat band (an occluder) over columns lo..hi on frames from..to.
std::vector<GrayImage> render_with_occluder(int count, int from, int to, int lo, int hi) {
  std::vector<GrayImage> frames = render(count);
  for (int f = from; f <= to; ++f) {
    for (int y = 0; y < kHeight; ++y) {
      for (int x = lo; x <= hi; ++x) {
        frames[static_cast<std::size_t>(f)].at(x, y) = 0.5F;
      }
    }
  }
  return frames;
}

}  // namespace

TEST_CASE("autotrack: a feature crossed by an occluder is picked up on the far side, nothing made up",
          "[track][autotrack][occlusion]") {
  const std::vector<GrayImage> frames = render_with_occluder(14, 5, 7, 34, 76);
  AutotrackOptions options;
  options.regions.push_back(whole_frame(5, 8));
  options.tracking.reacquire = true;
  const auto result = autotrack(frames, options);
  REQUIRE(result.ok());

  int bridged = 0;
  for (const Tracker& tracker : result.value().trackers) {
    const int first = tracker.samples().begin()->first;
    const Vec2 start = tracker.samples().begin()->second.position;
    bool before = false;
    bool after = false;
    bool during = false;
    for (const auto& [frame, sample] : tracker.samples()) {
      if (!tracker.usable(frame)) {
        continue;
      }
      before = before || frame < 5;
      after = after || frame > 7;
      during = during || (frame >= 5 && frame <= 7);
      // Wherever it has a result it is where the surface is: before and after the gap alike.
      // A pattern half under the band is pulled by its edge; that is judged elsewhere, not here.
      const bool at_band = frame >= 4 && frame <= 8 && sample.position.x() > 34 - 14 && sample.position.x() < 76 + 14;
      // Nor one seeded on the band itself (first inside the gap), nor one at the image edge.
      if (!at_band && first < 5 && sample.position.x() < 100.0) {
        CHECK((sample.position - start - (frame - first) * step()).norm() < 0.15);
      }
    }
    if (before && after && !during) {
      ++bridged;  // seen, hidden, seen again: nothing was put in the hidden frames
    }
  }
  CHECK(bridged >= 1);
}

TEST_CASE("autotrack: features that begin late are followed back, and checked against themselves",
          "[track][autotrack][backward]") {
  const std::vector<GrayImage> frames = render(10);
  AutotrackOptions options;
  options.regions.push_back(whole_frame(5, 8));
  options.regions.front().disabled.push_back(FrameRange{0, 3});  // nothing starts before frame 4
  options.backward_pass = true;
  options.vet_px = 2.0;
  const auto result = autotrack(frames, options);
  REQUIRE(result.ok());
  const AutotrackReport& report = result.value();
  REQUIRE(report.created >= 3);
  CHECK(report.extended_back > 0);
  for (const Tracker& tracker : report.trackers) {
    CHECK(tracker.samples().begin()->first == 0);  // every one now covers the early frames too
  }
  CHECK(report.rejected.empty());  // clean motion: forward and backward agree
}

TEST_CASE("autotrack: without the backward pass new features start where they were found",
          "[track][autotrack][backward]") {
  const std::vector<GrayImage> frames = render(10);
  AutotrackOptions options;
  options.regions.push_back(whole_frame(5, 8));
  options.regions.front().disabled.push_back(FrameRange{0, 3});
  const auto result = autotrack(frames, options);
  REQUIRE(result.ok());
  CHECK(result.value().extended_back == 0);
  for (const Tracker& tracker : result.value().trackers) {
    CHECK(tracker.samples().begin()->first >= 4);
  }
}

TEST_CASE("autotrack: an occluding matte keeps features out from under it", "[track][autotrack][occlusion]") {
  const std::vector<GrayImage> frames = render(8);
  AutotrackOptions options;
  options.regions.push_back(whole_frame(5, 8));
  GrayImage matte(kWidth / 2, kHeight / 2, 0.0F);  // half the resolution; white over the left half
  for (int y = 0; y < matte.height; ++y) {
    for (int x = 0; x < matte.width / 2; ++x) {
      matte.at(x, y) = 1.0F;
    }
  }
  options.regions.front().exclusion.push_back(matte);
  const auto result = autotrack(frames, options);
  REQUIRE(result.ok());
  REQUIRE(result.value().created >= 3);
  for (const Tracker& tracker : result.value().trackers) {
    for (const auto& [frame, sample] : tracker.samples()) {
      if (tracker.usable(frame)) {
        CHECK(sample.position.x() >= kWidth / 2.0 - 1.0);
      }
    }
  }
}
