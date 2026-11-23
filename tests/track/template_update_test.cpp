#include "librecam/track/template_update.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <random>
#include <vector>

using librecam::Vec2;
using librecam::track::extract_pattern;
using librecam::track::GrayImage;
using librecam::track::SequenceFrame;
using librecam::track::SequenceOptions;
using librecam::track::TemplateUpdate;
using librecam::track::track_sequence;
using librecam::track::WarpModel;

namespace {

std::mt19937 make_rng(unsigned seed) {
  return std::mt19937(seed);
}

double texture(double x, double y) {
  return 0.5 + 0.18 * std::sin(0.31 * x + 0.5) * std::cos(0.23 * y) +
         0.14 * std::sin(0.17 * x - 0.41 * y + 1.3) + 0.10 * std::cos(0.45 * x + 0.29 * y) +
         0.06 * std::sin(0.61 * y - 0.2);
}

struct Shot {
  std::vector<GrayImage> frames;
  std::vector<Vec2> truth;  // Feature position per frame.
};

Vec2 start() {
  return {40.0, 36.0};
}

// A feature wandering on a smooth path while the surface slowly scales about it, brightens and
// loses contrast. `blur` is the box blur extent along x in pixels (the feature's own motion is
// rendered separately, so the truth stays exact).
Shot render_shot(int count, double end_scale, double noise_sigma, unsigned seed,
                 double step_x = 0.0, double blur = 0.0, double wander = 1.0) {
  Shot shot;
  std::mt19937 rng = make_rng(seed);
  std::normal_distribution<double> noise(0.0, 1.0);
  for (int f = 0; f < count; ++f) {
    const double s = count > 1 ? static_cast<double>(f) / (count - 1) : 0.0;
    const Vec2 position =
        start() + Vec2(step_x * f + wander * (14.0 * std::sin(2.2 * s) + 0.37 * s),
                       wander * 9.0 * (1.0 - std::cos(2.9 * s)));
    const double scale = 1.0 + (end_scale - 1.0) * s;
    const double gain = 1.0 - 0.3 * s;
    const double offset = 0.15 * s;
    const int taps = blur > 0.0 && f > 0 ? 17 : 1;
    GrayImage image(112, 88);
    for (int y = 0; y < image.height; ++y) {
      for (int x = 0; x < image.width; ++x) {
        double sum = 0.0;
        for (int k = 0; k < taps; ++k) {
          const double t = taps == 1 ? 0.0 : (static_cast<double>(k) / (taps - 1) - 0.5) * blur;
          const Vec2 source = start() + (Vec2(x + t, y) - position) / scale;
          sum += texture(source.x(), source.y());
        }
        image.at(x, y) = static_cast<float>(gain * sum / taps + offset + noise_sigma * noise(rng));
      }
    }
    shot.frames.push_back(std::move(image));
    shot.truth.push_back(position);
  }
  return shot;
}

SequenceOptions options_for(TemplateUpdate update, WarpModel warp = WarpModel::kAffine) {
  SequenceOptions options;
  options.update = update;
  options.warp = warp;
  options.matcher.search_half_width = 4;
  options.matcher.search_half_height = 4;
  return options;
}

double worst_error(const Shot& shot, const std::vector<SequenceFrame>& track) {
  double worst = 0.0;
  for (const SequenceFrame& frame : track) {
    REQUIRE(frame.found);
    worst = std::max(
        worst, (frame.position - shot.truth.at(static_cast<std::size_t>(frame.frame))).norm());
  }
  return worst;
}

// The worst error over the frames a track reached (a track that gave up early is judged on what it did).
double worst_error_until_lost(const Shot& shot, const std::vector<SequenceFrame>& track) {
  double worst = 0.0;
  for (const SequenceFrame& frame : track) {
    if (frame.found) {
      worst = std::max(worst, (frame.position - shot.truth.at(static_cast<std::size_t>(frame.frame))).norm());
    }
  }
  return worst;
}

}  // namespace

TEST_CASE("template_update: pattern extraction is centred and blurs along the motion",
          "[track][template_update]") {
  const Shot shot = render_shot(1, 1.0, 0.0, 1);
  const GrayImage sharp = extract_pattern(shot.frames.front(), start(), 8, 6);
  REQUIRE(sharp.width == 17);
  REQUIRE(sharp.height == 13);
  CHECK(sharp.at(8, 6) == shot.frames.front().at(40, 36));
  const GrayImage blurred = extract_pattern(shot.frames.front(), start(), 8, 6, Vec2(6.0, 0.0));
  REQUIRE(blurred.width == 17);
  const auto [lo_s, hi_s] = std::minmax_element(sharp.pixels.begin(), sharp.pixels.end());
  const auto [lo_b, hi_b] = std::minmax_element(blurred.pixels.begin(), blurred.pixels.end());
  CHECK(*hi_b - *lo_b < *hi_s - *lo_s);
  CHECK(extract_pattern(shot.frames.front(), Vec2(3.0, 3.0), 8, 6).width == 0);
}

TEST_CASE("template_update: drift stays under 0.1 px over 200 frames of 25% scale change",
          "[track][template_update]") {
  const Shot shot = render_shot(200, 1.25, 0.005, 17);
  const auto last = static_cast<int>(shot.frames.size()) - 1;

  const auto bounded =
      track_sequence(shot.frames, 0, last, start(), options_for(TemplateUpdate::kDriftBounded));
  REQUIRE(bounded.size() == 200);
  const double bounded_worst = worst_error(shot, bounded);
  CAPTURE(bounded_worst);
  CHECK(bounded_worst < 0.1);
  const auto updates = std::count_if(bounded.begin(), bounded.end(),
                                     [](const SequenceFrame& f) { return f.template_updated; });
  CHECK(updates > 150);

  const auto fixed =
      track_sequence(shot.frames, 0, last, start(), options_for(TemplateUpdate::kNone));
  REQUIRE(fixed.size() == 200);
  const double fixed_worst = worst_error(shot, fixed);
  CAPTURE(fixed_worst);
  CHECK(fixed_worst < 0.1);
  CHECK(std::none_of(fixed.begin(), fixed.end(),
                     [](const SequenceFrame& f) { return f.template_updated; }));

  SequenceOptions periodic = options_for(TemplateUpdate::kPeriodic);
  periodic.update_period = 10;
  const auto stepped = track_sequence(shot.frames, 0, last, start(), periodic);
  REQUIRE(stepped.size() == 200);
  const double stepped_worst = worst_error(shot, stepped);
  CAPTURE(stepped_worst);
  // Periodic updates are unconfirmed, so their error accumulates from pattern to pattern.
  CHECK(stepped_worst < 0.2);
  CHECK(std::count_if(stepped.begin(), stepped.end(),
                      [](const SequenceFrame& f) { return f.template_updated; }) == 19);
}

TEST_CASE("template_update: forward-backward error is reported per frame and flags a bad match",
          "[track][template_update]") {
  Shot shot = render_shot(12, 1.0, 0.005, 5);
  const auto last = static_cast<int>(shot.frames.size()) - 1;
  const auto clean =
      track_sequence(shot.frames, 0, last, start(), options_for(TemplateUpdate::kNone));
  REQUIRE(clean.size() == 12);
  for (const SequenceFrame& frame : clean) {
    CHECK(frame.forward_backward_px >= 0.0);
    CHECK(frame.forward_backward_px < 0.1);
  }

  SequenceOptions off = options_for(TemplateUpdate::kNone);
  off.forward_backward = false;
  const auto unchecked = track_sequence(shot.frames, 0, last, start(), off);
  REQUIRE(unchecked.size() == 12);
  CHECK(unchecked.back().forward_backward_px == -1.0);

  // Backwards over the same frames ends where the forward pass began.
  const auto reverse = track_sequence(shot.frames, last, 0, shot.truth.back(),
                                      options_for(TemplateUpdate::kDriftBounded));
  REQUIRE(reverse.size() == 12);
  CHECK(reverse.back().frame == 0);
  CHECK((reverse.back().position - start()).norm() < 0.1);

  // Frame 6 goes flat: the track stops there and says so.
  shot.frames.at(6) = GrayImage(112, 88, 0.5F);
  const auto lost =
      track_sequence(shot.frames, 0, last, start(), options_for(TemplateUpdate::kDriftBounded));
  REQUIRE(lost.size() == 7);
  CHECK_FALSE(lost.back().found);
  CHECK(lost.back().frame == 6);
}

TEST_CASE("template_update: motion-blur-aware matching scores a blurred frame higher",
          "[track][template_update]") {
  const double step = 8.0;
  const Shot shot = render_shot(3, 1.0, 0.0, 9, step, 0.5 * step, 0.0);
  SequenceOptions plain = options_for(TemplateUpdate::kNone);
  plain.initial_velocity = shot.truth.at(1) - shot.truth.at(0);
  // The feature moves 8 px a frame, so the search box has to be at least that wide: a track never
  // leaves its search box.
  plain.matcher.search_half_width = 10;
  plain.matcher.search_half_height = 10;
  SequenceOptions aware = plain;
  aware.motion_blur = true;
  aware.shutter = 0.5;
  const auto a = track_sequence(shot.frames, 0, 2, start(), plain);
  const auto b = track_sequence(shot.frames, 0, 2, start(), aware);
  REQUIRE(a.size() == 3);
  REQUIRE(b.size() == 3);
  for (std::size_t i = 1; i < 3; ++i) {
    REQUIRE(a.at(i).found);
    REQUIRE(b.at(i).found);
    CHECK(b.at(i).score > a.at(i).score);
    CHECK((b.at(i).position - shot.truth.at(i)).norm() < 0.1);
  }
}

TEST_CASE("template_update: a new pattern is taken where the match weakens, and only there",
          "[track][template_update][regrab]") {
  const Shot shot = render_shot(200, 1.25, 0.005, 17);
  const auto last = static_cast<int>(shot.frames.size()) - 1;

  // Translation-only matching: a surface that scales and fades weakens the match as it goes.
  SequenceOptions weak = options_for(TemplateUpdate::kOnWeakMatch, WarpModel::kTranslation);
  weak.regrab_below = 0.97;
  const auto regrabbed = track_sequence(shot.frames, 0, last, start(), weak);
  REQUIRE(regrabbed.size() == 200);
  int updates = 0;
  for (const SequenceFrame& f : regrabbed) {
    if (f.template_updated) {
      ++updates;
      CHECK(f.score < 0.97);  // a grab happens only on a frame whose match was weak
    }
  }
  CHECK(updates >= 1);
  CHECK(updates < 150);  // not every frame: far fewer than the default grabs

  // A limit nothing falls under never grabs: the first frame's pattern is kept throughout.
  weak.regrab_below = 0.0;
  const auto kept = track_sequence(shot.frames, 0, last, start(), weak);
  REQUIRE(kept.size() == 200);
  CHECK(std::none_of(kept.begin(), kept.end(), [](const SequenceFrame& f) { return f.template_updated; }));

  // Grabbing where the match weakens follows a changing surface better than holding the first pattern.
  const double with_regrab = worst_error_until_lost(shot, regrabbed);
  const double without = worst_error_until_lost(shot, kept);
  CAPTURE(with_regrab, without, regrabbed.size(), kept.size());
  CHECK(regrabbed.size() >= kept.size());
  CHECK(with_regrab <= without + 1e-9);
}

TEST_CASE("template_update: a match is never accepted outside the search box around the previous position",
          "[track][template_update][search_box]") {
  // The feature moves 6 px a frame and the tracker is told so (initial velocity): the prediction is
  // exact and the feature sits well inside the window the matcher scans, but it is 6 px from the
  // last position, outside the 4 px search box drawn on the point. It must be reported lost.
  const Shot shot = render_shot(8, 1.0, 0.005, 3, 6.0, 0.0, 0.0);
  SequenceOptions options = options_for(TemplateUpdate::kNone);
  options.matcher.search_half_width = 4;
  options.matcher.search_half_height = 4;
  options.initial_velocity = Vec2(6.0, 0.0);
  const auto result = track_sequence(shot.frames, 0, 7, start(), options);
  REQUIRE(result.size() >= 2);
  CHECK_FALSE(result[1].found);
  for (std::size_t i = 1; i < result.size(); ++i) {
    if (result[i].found) {
      CHECK(std::abs(result[i].position.x() - result[i - 1].position.x()) <= 4.0);
    }
  }
  // Inside the box it still tracks: same motion, box wide enough.
  options.matcher.search_half_width = 8;
  options.matcher.search_half_height = 8;
  const auto wide = track_sequence(shot.frames, 0, 7, start(), options);
  REQUIRE(wide.size() == 8);
  CHECK(wide.back().found);
}

TEST_CASE("template_update: only extreme motion, when asked to follow motion, may take a track beyond its box",
          "[track][template_update][search_box]") {
  // A steady 6 px a frame against a 4 px box. Held to the box (the default, and every manual track) it is lost; an
  // auto-track following motion keeps it, because the move is more than half the box and the match sits where the
  // motion says.
  const Shot shot = render_shot(8, 1.0, 0.005, 3, 6.0, 0.0, 0.0);
  SequenceOptions options = options_for(TemplateUpdate::kNone);
  options.matcher.search_half_width = 4;
  options.matcher.search_half_height = 4;
  options.initial_velocity = Vec2(6.0, 0.0);
  const auto held = track_sequence(shot.frames, 0, 7, start(), options);
  REQUIRE(held.size() >= 2);
  CHECK_FALSE(held[1].found);
  options.follow_motion = true;
  const auto followed = track_sequence(shot.frames, 0, 7, start(), options);
  REQUIRE(followed.size() == 8);
  CHECK(followed.back().found);
  for (std::size_t i = 1; i < followed.size(); ++i) {
    CHECK(std::abs(followed[i].position.x() - followed[i - 1].position.x() - 6.0) < 0.5);
  }
}

TEST_CASE("template_update: an offset pattern follows its feature and reports the point it is offset from",
          "[track][template_update][offset]") {
  const Shot shot = render_shot(30, 1.0, 0.005, 21);
  SequenceOptions options = options_for(TemplateUpdate::kNone);
  options.pattern_offset = Vec2(6.0, -4.0);
  const Vec2 point = start() - options.pattern_offset;  // the pattern, offset from here, sits on the feature
  std::size_t seen = 0;
  options.on_frame = [&](const SequenceFrame& f) {
    ++seen;
    CHECK((f.position - (shot.truth.at(static_cast<std::size_t>(f.frame)) - Vec2(6.0, -4.0))).norm() < 0.2);
  };
  const auto result = track_sequence(shot.frames, 0, 29, point, options);
  REQUIRE(result.size() == 30);
  CHECK(seen == 29);
  CHECK((result.front().position - point).norm() < 1e-9);  // the point, not the pattern, is what is reported
  for (const SequenceFrame& f : result) {
    REQUIRE(f.found);
    CHECK((f.position - (shot.truth.at(static_cast<std::size_t>(f.frame)) - Vec2(6.0, -4.0))).norm() < 0.1);
  }
}
