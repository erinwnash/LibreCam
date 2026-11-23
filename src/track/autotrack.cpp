#include "librecam/track/autotrack.hpp"

#include "librecam/image_source.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstddef>
#include <cstdint>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace librecam::track {

namespace {

// The frame reduced by a whole factor, each pixel the mean of a factor x factor block.
GrayImage reduce(const GrayImage& image, int factor) {
  GrayImage out(image.width / factor, image.height / factor);
  for (int y = 0; y < out.height; ++y) {
    for (int x = 0; x < out.width; ++x) {
      double sum = 0.0;
      for (int j = 0; j < factor; ++j) {
        for (int i = 0; i < factor; ++i) {
          sum += image.at(x * factor + i, y * factor + j);
        }
      }
      out.at(x, y) = static_cast<float>(sum / (factor * factor));
    }
  }
  return out;
}

// Runs `body(y_begin, y_end)` over bands of rows [first, last) on several threads.
template <typename Body>
void parallel_rows(int first, int last, const Body& body) {
  const int rows = last - first;
  if (rows <= 0) {
    return;
  }
  const int hardware = static_cast<int>(std::max(1U, std::thread::hardware_concurrency()));
  const int bands = std::max(1, std::min({hardware, 32, rows / 16}));
  if (bands == 1) {
    body(first, last);
    return;
  }
  std::vector<std::thread> pool;
  for (int k = 1; k < bands; ++k) {
    pool.emplace_back([&, k] { body(first + rows * k / bands, first + rows * (k + 1) / bands); });
  }
  body(first, first + rows / bands);
  for (std::thread& t : pool) {
    t.join();
  }
}

// Smaller eigenvalue of the structure tensor summed over a 5 x 5 window, per pixel. The window sums
// are made in two passes of 5 (along the rows, then down the columns), bands of rows on separate threads.
GrayImage corner_strength(const GrayImage& image) {
  const int w = image.width;
  const int h = image.height;
  const std::size_t n = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);
  // Products of the gradient, summed along each row over 5 pixels.
  std::vector<float> row_a(n, 0.0F);
  std::vector<float> row_b(n, 0.0F);
  std::vector<float> row_c(n, 0.0F);
  parallel_rows(1, h - 1, [&](int y0, int y1) {
    std::vector<float> ia(static_cast<std::size_t>(w), 0.0F);
    std::vector<float> ib(static_cast<std::size_t>(w), 0.0F);
    std::vector<float> ic(static_cast<std::size_t>(w), 0.0F);
    for (int y = y0; y < y1; ++y) {
      for (int x = 1; x + 1 < w; ++x) {
        const float dx = 0.5F * (image.at(x + 1, y) - image.at(x - 1, y));
        const float dy = 0.5F * (image.at(x, y + 1) - image.at(x, y - 1));
        ia[static_cast<std::size_t>(x)] = dx * dx;
        ib[static_cast<std::size_t>(x)] = dx * dy;
        ic[static_cast<std::size_t>(x)] = dy * dy;
      }
      const std::size_t base = static_cast<std::size_t>(y) * static_cast<std::size_t>(w);
      for (int x = 3; x + 3 < w; ++x) {
        const std::size_t i = static_cast<std::size_t>(x);
        row_a[base + i] = ia[i - 2] + ia[i - 1] + ia[i] + ia[i + 1] + ia[i + 2];
        row_b[base + i] = ib[i - 2] + ib[i - 1] + ib[i] + ib[i + 1] + ib[i + 2];
        row_c[base + i] = ic[i - 2] + ic[i - 1] + ic[i] + ic[i + 1] + ic[i + 2];
      }
    }
  });
  GrayImage strength(w, h);
  parallel_rows(3, h - 3, [&](int y0, int y1) {
    const std::size_t stride = static_cast<std::size_t>(w);
    for (int y = y0; y < y1; ++y) {
      for (int x = 3; x + 3 < w; ++x) {
        const std::size_t i = static_cast<std::size_t>(y) * stride + static_cast<std::size_t>(x);
        const double a = static_cast<double>(row_a[i - 2 * stride]) + row_a[i - stride] + row_a[i] +
                         row_a[i + stride] + row_a[i + 2 * stride];
        const double b = static_cast<double>(row_b[i - 2 * stride]) + row_b[i - stride] + row_b[i] +
                         row_b[i + stride] + row_b[i + 2 * stride];
        const double c = static_cast<double>(row_c[i - 2 * stride]) + row_c[i - stride] + row_c[i] +
                         row_c[i + stride] + row_c[i + 2 * stride];
        strength.at(x, y) =
            static_cast<float>(0.5 * (a + c) - std::sqrt(0.25 * (a - c) * (a - c) + b * b));
      }
    }
  });
  return strength;
}

// Order for equally strong candidates: a hash of the seed and the pixel.
std::uint64_t tie_break(unsigned seed, int x, int y) {
  std::uint64_t v = (static_cast<std::uint64_t>(seed) << 40U) ^
                    (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 20U) ^
                    static_cast<std::uint64_t>(static_cast<std::uint32_t>(y));
  v ^= v >> 33U;
  v *= 0xff51afd7ed558ccdULL;
  v ^= v >> 33U;
  v *= 0xc4ceb9fe1a85ec53ULL;
  v ^= v >> 33U;
  return v;
}

bool in_ranges(const std::vector<FrameRange>& ranges, int frame) {
  return std::any_of(ranges.begin(), ranges.end(),
                     [&](const FrameRange& r) { return frame >= r.first && frame <= r.last; });
}

std::vector<Vec2> spline_control_at(const AutotrackRegion& region, int frame) {
  if (region.spline_keys.empty()) {
    return {};
  }
  const auto after = region.spline_keys.lower_bound(frame);
  if (after == region.spline_keys.begin()) {
    return after->second;
  }
  const auto before = std::prev(after);
  if (after == region.spline_keys.end() || after->second.size() != before->second.size()) {
    return before->second;
  }
  const double t = static_cast<double>(frame - before->first) / (after->first - before->first);
  std::vector<Vec2> out(before->second.size());
  for (std::size_t i = 0; i < out.size(); ++i) {
    out[i] = (1.0 - t) * before->second[i] + t * after->second[i];
  }
  return out;
}

bool inside_polygon(const std::vector<Vec2>& polygon, const Vec2& p) {
  bool inside = false;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const Vec2& a = polygon[i];
    const Vec2& b = polygon[j];
    if ((a.y() > p.y()) != (b.y() > p.y()) &&
        p.x() < (b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y()) + a.x()) {
      inside = !inside;
    }
  }
  return inside;
}

Status validate(const AutotrackRegion& region, std::size_t index) {
  const std::string where = "autotrack region " + std::to_string(index);
  const AutotrackSettings& s = region.settings;
  if (s.min_active < 0 || s.max_active < s.min_active) {
    return Error{where + ": needs 0 <= min_active <= max_active"};
  }
  if (s.min_distance_px < 0.0 || s.min_track_length < 1 || s.search_interval < 1 ||
      s.image_scale < 1 || s.sensitivity < 0.0 || s.sensitivity > 1.0 || s.pattern_half < 2.0 ||
      s.search_half < 1.0) {
    return Error{where + ": a setting is out of range"};
  }
  if (region.kind == RegionKind::kMatteSequence && region.mattes.empty()) {
    return Error{where + ": a matte sequence region needs at least one matte image"};
  }
  if (region.kind == RegionKind::kSplineMatte) {
    if (region.spline_keys.empty()) {
      return Error{where + ": a spline matte region needs control points"};
    }
    for (const auto& [frame, control] : region.spline_keys) {
      if (control.size() < 3) {
        return Error{where + ": a spline matte needs at least three control points"};
      }
    }
  }
  return ok_status();
}

// The first frame after `frame` at which the region is switched off, or `limit`.
int next_disabled(const AutotrackRegion& region, int frame, int limit) {
  int stop = limit;
  for (const FrameRange& r : region.disabled) {
    if (r.last > frame) {
      stop = std::min(stop, std::max(r.first, frame + 1));
    }
  }
  return stop;
}

// Whether an occluding matte covers `position` (full-frame pixels) on `frame`.
bool excluded(const AutotrackRegion& region, int frame, const Vec2& position, int width, int height) {
  if (region.exclusion.empty() || frame < 0) {
    return false;
  }
  const GrayImage& matte = region.exclusion[std::min(static_cast<std::size_t>(frame), region.exclusion.size() - 1)];
  if (matte.width <= 0 || matte.height <= 0 || width <= 0 || height <= 0) {
    return false;
  }
  const int x = static_cast<int>(std::floor(position.x() * matte.width / width));
  const int y = static_cast<int>(std::floor(position.y() * matte.height / height));
  return x >= 0 && y >= 0 && x < matte.width && y < matte.height && matte.at(x, y) > 0.5F;
}

// Usable positions of a tracker on a frame.
bool active_at(const Tracker& tracker, int frame, Vec2& position) {
  if (!tracker.usable(frame)) {
    return false;
  }
  position = tracker.sample(frame).value_or(TrackerSample{}).position;
  return true;
}

}  // namespace

std::vector<Vec2> spline_outline(std::span<const Vec2> control, int segments_per_span) {
  std::vector<Vec2> outline;
  const std::size_t n = control.size();
  if (n < 3 || segments_per_span < 1) {
    return outline;
  }
  for (std::size_t i = 0; i < n; ++i) {
    const Vec2& p0 = control[(i + n - 1) % n];
    const Vec2& p1 = control[i];
    const Vec2& p2 = control[(i + 1) % n];
    const Vec2& p3 = control[(i + 2) % n];
    for (int k = 0; k < segments_per_span; ++k) {
      const double t = static_cast<double>(k) / segments_per_span;
      const double t2 = t * t;
      const double t3 = t2 * t;
      outline.emplace_back(0.5 * ((2.0 * p1) + (-p0 + p2) * t +
                                  (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2 +
                                  (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3));
    }
  }
  return outline;
}

bool region_contains(const AutotrackRegion& region, int frame, const Vec2& position) {
  if (in_ranges(region.disabled, frame)) {
    return false;
  }
  switch (region.kind) {
    case RegionKind::kWholeFrame:
      return true;
    case RegionKind::kMatteSequence: {
      if (region.mattes.empty() || frame < 0) {
        return false;
      }
      const GrayImage& matte =
          region.mattes[std::min(static_cast<std::size_t>(frame), region.mattes.size() - 1)];
      const int x = static_cast<int>(std::lround(position.x()));
      const int y = static_cast<int>(std::lround(position.y()));
      return x >= 0 && y >= 0 && x < matte.width && y < matte.height && matte.at(x, y) > 0.5F;
    }
    case RegionKind::kSplineMatte: {
      const std::vector<Vec2> control = spline_control_at(region, frame);
      const std::vector<Vec2> outline = spline_outline(control);
      return !outline.empty() && inside_polygon(outline, position);
    }
  }
  return false;
}

AutotrackSettings autotrack_settings_for(int image_width, int image_height, int target_points) {
  static_cast<void>(image_height);  // the width sets the scale; the height is for callers that want it
  AutotrackSettings s;
  const int target = std::max(1, target_points);
  s.max_active = target;
  // 85 % of the target, in integers so there is no rounding to argue about; always below the target
  // so a top-up is possible, and 0 for a target of one.
  s.min_active = target >= 2 ? std::clamp((target * 85 + 99) / 100, 1, target - 1) : 0;
  const double width = static_cast<double>(std::max(image_width, 1));
  s.min_distance_px = std::max(12.0, 12.0 * width / 1920.0);
  s.pattern_half = std::max(8.0, std::round(8.0 * width / 1920.0));
  s.search_half = std::max(12.0, std::round(12.0 * width / 1920.0));
  s.min_track_length = 8;
  return s;
}

namespace {

// Mean of a small window, as a share of the frame's overall brightness: the number that stays put for
// a mark on a surface and swings for a reflection sliding over it.
double local_ratio(const GrayImage& image, const Vec2& p, double frame_mean) {
  const int cx = static_cast<int>(std::lround(p.x()));
  const int cy = static_cast<int>(std::lround(p.y()));
  if (cx < 2 || cy < 2 || cx + 2 >= image.width || cy + 2 >= image.height || !(frame_mean > 1e-6)) {
    return -1.0;
  }
  double sum = 0.0;
  for (int j = -2; j <= 2; ++j) {
    for (int i = -2; i <= 2; ++i) {
      sum += image.at(cx + i, cy + j);
    }
  }
  return sum / 25.0 / frame_mean;
}

double frame_brightness(const GrayImage& image) {
  double sum = 0.0;
  std::size_t n = 0;
  for (std::size_t i = 0; i < image.pixels.size(); i += 97) {
    sum += image.pixels[i];
    ++n;
  }
  return n > 0 ? sum / static_cast<double>(n) : 0.0;
}

// What a short trial of a feature on one picture saw: how many frames held, their mean score, and how
// much the feature's brightness (against its frame) wandered.
struct Trial {
  int held = 0;
  double mean_score = 0.0;
  double brightness_swing = 0.0;
};

Trial run_trial(const Tracker& probe, std::span<const GrayImage> frames, int frame, int length,
                const DriverOptions& tracking) {
  Trial out;
  Tracker t = probe;
  DriverOptions options = tracking;
  options.on_frame = nullptr;
  options.on_sample = nullptr;  // trials are not shown live
  options.direction = TrackDirection::kForward;
  const auto run = run_tracker(t, frames.first(static_cast<std::size_t>(frame + length + 1)), options);
  if (!run.ok()) {
    return out;
  }
  double score = 0.0;
  int scored = 0;
  std::vector<double> ratios;
  for (int f = frame + 1; f <= frame + length; ++f) {
    const auto sample = t.sample(f);
    if (!sample.has_value() || sample->state != TrackerState::kTracked || !t.usable(f)) {
      continue;
    }
    ++out.held;
    const auto q = t.quality.find(f);
    if (q != t.quality.end()) {  // a frame picked up again after a gap has no score of its own: not a failure
      score += q->second;
      ++scored;
    }
    const double r = local_ratio(frames[static_cast<std::size_t>(f)], sample->position,
                                 frame_brightness(frames[static_cast<std::size_t>(f)]));
    if (r > 0.0) {
      ratios.push_back(r);
    }
  }
  out.mean_score = scored > 0 ? score / scored : (out.held > 0 ? 1.0 : 0.0);
  if (ratios.size() >= 3) {
    double mean = 0.0;
    for (const double r : ratios) {
      mean += r;
    }
    mean /= static_cast<double>(ratios.size());
    double variance = 0.0;
    for (const double r : ratios) {
      variance += (r - mean) * (r - mean);
    }
    out.brightness_swing = mean > 1e-6 ? std::sqrt(variance / static_cast<double>(ratios.size())) / mean : 0.0;
  }
  return out;
}

bool outer_cancelled(const DriverOptions& options) {
  return options.cancel != nullptr && options.cancel->load();
}

// A feature is trackable when its texture runs in both directions (the weaker eigenvalue of the
// structure tensor is a fair share of the stronger one) and it is not mostly blown out.
bool trackable(const GrayImage& image, const GrayImage& strength, int x, int y) {
  double a = 0.0;
  double b = 0.0;
  double c = 0.0;
  int clipped = 0;
  int total = 0;
  for (int j = -2; j <= 2; ++j) {
    for (int i = -2; i <= 2; ++i) {
      const double dx = 0.5 * (image.at(x + i + 1, y + j) - image.at(x + i - 1, y + j));
      const double dy = 0.5 * (image.at(x + i, y + j + 1) - image.at(x + i, y + j - 1));
      a += dx * dx;
      b += dx * dy;
      c += dy * dy;
      const float v = image.at(x + i, y + j);
      clipped += v >= 0.995F ? 1 : 0;
      ++total;
    }
  }
  const double mean = 0.5 * (a + c);
  const double spread = std::sqrt(0.25 * (a - c) * (a - c) + b * b);
  const double weak = mean - spread;
  const double strong = mean + spread;
  static_cast<void>(strength);
  // Blown highlights only: a spot half lost to clipping has no detail left to follow. (Dark pixels are
  // no sign of it: a band-pass or edge picture is mostly at or below zero.)
  return strong > 0.0 && weak / strong >= 0.08 && clipped * 2 < total;
}

}  // namespace

std::vector<Feature> detect_features(const GrayImage& image, const AutotrackSettings& settings,
                                     unsigned seed) {
  const int factor = std::max(1, settings.image_scale);
  const GrayImage reduced = factor > 1 ? reduce(image, factor) : GrayImage();
  const GrayImage& source = factor > 1 ? reduced : image;
  if (source.width < 8 || source.height < 8) {
    return {};
  }
  const GrayImage strength = corner_strength(source);
  struct Candidate {
    int x = 0;
    int y = 0;
    float strength = 0.0F;
    std::uint64_t order = 0;
  };
  std::vector<Candidate> candidates;
  float best = 0.0F;
  for (int y = 3; y + 3 < source.height; ++y) {
    for (int x = 3; x + 3 < source.width; ++x) {
      const float s = strength.at(x, y);
      if (s <= 0.0F) {
        continue;
      }
      // Local maximum of its 3 x 3 neighbourhood (ties allowed; thinning settles them).
      bool peak = true;
      for (int j = -1; j <= 1 && peak; ++j) {
        for (int i = -1; i <= 1 && peak; ++i) {
          peak = strength.at(x + i, y + j) <= s;
        }
      }
      // Edge-like (one direction of texture only: the aperture problem) and clipped (a blown
      // highlight or reflection, which moves over the surface) spots are not worth following.
      if (peak && (!trackable(source, strength, x, y))) {
        peak = false;
      }
      if (peak) {
        candidates.push_back(
            Candidate{.x = x, .y = y, .strength = s, .order = tie_break(seed, x, y)});
        best = std::max(best, s);
      }
    }
  }
  const double floor = best * std::pow(10.0, -4.0 * std::clamp(settings.sensitivity, 0.0, 1.0));
  std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
    return a.strength != b.strength ? a.strength > b.strength : a.order < b.order;
  });
  std::vector<Feature> features;
  const double min_distance2 = settings.min_distance_px * settings.min_distance_px;
  for (const Candidate& c : candidates) {
    if (c.strength < floor) {
      break;
    }
    // Centre of the reduced pixel in full-frame coordinates.
    const Vec2 position((c.x + 0.5) * factor - 0.5, (c.y + 0.5) * factor - 0.5);
    const bool crowded = std::any_of(features.begin(), features.end(), [&](const Feature& f) {
      return (f.position - position).squaredNorm() < min_distance2;
    });
    if (!crowded) {
      features.push_back(Feature{.position = position, .strength = c.strength});
    }
  }
  return features;
}

Result<std::vector<GrayImage>> load_exclusion_matte(const std::filesystem::path& spec, int first, int last) {
  auto opened = open_image_source(spec);
  if (!opened.ok()) {
    return opened.error();
  }
  const int lo = opened.value()->first_frame();
  const int hi = opened.value()->last_frame();
  std::vector<GrayImage> made(static_cast<std::size_t>(std::max(last, 0)) + 1);
  int read = 0;
  for (int f = std::max(first, 0); f <= last; ++f) {
    const int m = std::clamp(f, lo, hi);  // a shorter matte holds its first and last frames
    if (!opened.value()->has_frame(m)) {
      continue;
    }
    const auto image = opened.value()->frame(m);
    if (!image.ok()) {
      return image.error();
    }
    const int factor = std::max(1, (std::max(image.value()->width, image.value()->height) + 639) / 640);
    GrayImage reduced(image.value()->width / factor, image.value()->height / factor);
    for (int y = 0; y < reduced.height; ++y) {
      for (int x = 0; x < reduced.width; ++x) {
        double sum = 0.0;
        for (int j = 0; j < factor; ++j) {
          for (int i = 0; i < factor; ++i) {
            const float* p = image.value()->pixel(x * factor + i, y * factor + j);
            sum += std::max({p[0], p[1], p[2]});
          }
        }
        reduced.at(x, y) = static_cast<float>(sum / (factor * factor));
      }
    }
    made[static_cast<std::size_t>(f)] = std::move(reduced);
    ++read;
  }
  if (read == 0) {
    return Error{"the matte sequence holds no frames"};
  }
  return made;
}

Result<AutotrackReport> autotrack(std::span<const GrayImage> frames,
                                  const AutotrackOptions& options,
                                  std::span<const Tracker> manual) {
  if (frames.empty()) {
    return Error{"no frames to autotrack"};
  }
  for (std::size_t r = 0; r < options.regions.size(); ++r) {
    if (const Status status = validate(options.regions[r], r); !status.ok()) {
      return Error{status.error().message};
    }
  }
  const int frame_count = static_cast<int>(frames.size());
  DriverOptions tracking = options.tracking;
  tracking.direction = TrackDirection::kForward;
  // The auto-tracker's own features may follow extreme motion beyond their search box (see DriverOptions);
  // trackers placed by hand never leave theirs.
  tracking.follow_motion = true;

  AutotrackReport report;
  std::set<int> used_ids;
  // Manual trackers are followed from their own anchors, both ways, and then simply occupy
  // their places: the autotracker takes over wherever they are not usable.
  DriverOptions manual_tracking = options.tracking;
  manual_tracking.direction = TrackDirection::kBoth;
  manual_tracking.follow_motion = false;
  for (const Tracker& given : manual) {
    Tracker tracker = given;
    // A tracker that already holds results keeps them as they are: running auto-track again adds features, it does
    // not redo the work already done. Redone from its keys alone, on the plain picture, a feature first followed on
    // another picture or with other settings can be lost at once, and its good results with it. Only trackers that
    // have nothing but keys (placed by hand, not yet followed) are tracked here.
    bool has_results = false;
    for (const auto& [frame, sample] : tracker.samples()) {
      if (sample.state == TrackerState::kTracked || sample.state == TrackerState::kInterpolated) {
        has_results = true;
        break;
      }
    }
    if (!has_results) {
      if (const auto run = run_tracker(tracker, frames, manual_tracking); !run.ok()) {
        return Error{"manual " + run.error().message};
      }
    }
    used_ids.insert(tracker.id);
    report.trackers.push_back(std::move(tracker));
  }
  report.manual = static_cast<int>(report.trackers.size());
  // Region each tracker counts towards: -1 for manual trackers (counted by position).
  std::vector<int> owner(report.trackers.size(), -1);
  int next_id = options.first_id;
  int next_probe_serial = 1000000;  // live-view numbers of features being followed (not track ids)

  for (int frame = 0; frame < frame_count; ++frame) {
    if (options.cancel != nullptr && options.cancel->load()) {
      report.cancelled = true;  // what is finished stays
      break;
    }
    if (options.progress) {
      options.progress(frame, frame_count, static_cast<int>(report.trackers.size()));
    }
    for (std::size_t r = 0; r < options.regions.size(); ++r) {
      const AutotrackRegion& region = options.regions[r];
      const AutotrackSettings& settings = region.settings;
      if (frame % settings.search_interval != 0 || in_ranges(region.disabled, frame) ||
          frame_count - frame < settings.min_track_length) {
        continue;
      }
      // Who is active here: everything blocks new features, the region's own count.
      std::vector<Vec2> occupied;
      int active = 0;
      for (std::size_t t = 0; t < report.trackers.size(); ++t) {
        Vec2 position = Vec2::Zero();
        if (!active_at(report.trackers[t], frame, position)) {
          continue;
        }
        occupied.push_back(position);
        const bool counts = owner[t] == static_cast<int>(r) ||
                            (owner[t] < 0 && region_contains(region, frame, position) &&
                             report.trackers[t].point_group == region.point_group);
        active += counts ? 1 : 0;
      }
      if (active >= settings.min_active) {
        continue;
      }
      const std::span<const GrayImage> reach =
          frames.first(static_cast<std::size_t>(next_disabled(region, frame, frame_count)));
      const double min_distance2 = settings.min_distance_px * settings.min_distance_px;
      const double margin = settings.pattern_half + 1.0;
      // The features to start here are chosen first (each blocks its neighbours), then followed
      // through the shot side by side: following one is independent of the others and is where the
      // time goes. A feature that turns out too short leaves a gap the next search frame fills.
      const GrayImage& image = frames[static_cast<std::size_t>(frame)];
      std::vector<Vec2> chosen;
      const std::vector<Feature> detected = detect_features(image, settings, options.seed);
      for (const Feature& feature : detected) {
        if (active + static_cast<int>(chosen.size()) >= settings.max_active) {
          break;
        }
        const Vec2& p = feature.position;
        if (p.x() < margin || p.y() < margin || p.x() > image.width - 1.0 - margin ||
            p.y() > image.height - 1.0 - margin || !region_contains(region, frame, p) ||
            excluded(region, frame, p, image.width, image.height) ||
            std::any_of(region.blocked.begin(), region.blocked.end(),
                        [&](const Vec2& b) { return (b - p).norm() < region.blocked_radius_px; }) ||
            std::any_of(occupied.begin(), occupied.end(),
                        [&](const Vec2& o) { return (o - p).squaredNorm() < min_distance2; })) {
          continue;
        }
        occupied.push_back(p);
        chosen.push_back(p);
      }
      std::vector<Tracker> probes(chosen.size());
      std::vector<char> dropped(chosen.size(), 0);   // did not hold up in the short trial
      std::vector<int> picture_of(chosen.size(), 0);  // 0 the main picture, then the others
      const int probe_serial = next_probe_serial;
      next_probe_serial += static_cast<int>(chosen.size());
      std::vector<std::string> failures(chosen.size());
      std::atomic<std::size_t> next_probe{0};
      const auto follow = [&] {
        for (;;) {
          const std::size_t i = next_probe.fetch_add(1);
          if (i >= chosen.size() || (options.cancel != nullptr && options.cancel->load())) {
            return;
          }
          Tracker& probe = probes[i];
          probe.pattern = TrackerRegion{.half_width = settings.pattern_half,
                                        .half_height = settings.pattern_half};
          probe.search = TrackerRegion{.half_width = settings.search_half,
                                       .half_height = settings.search_half};
          probe.id = probe_serial + static_cast<int>(i);  // its own number, so each shows live
          probe.set_start(frame, chosen[i]);
          // The picture it is followed on: the main one, or (with other pictures given) the one it holds best
          // on over the short trial.
          std::vector<std::span<const GrayImage>> stacks{reach};
          for (const auto& alternative : options.pictures) {
            if (alternative.size() >= reach.size()) {
              stacks.push_back(alternative.first(reach.size()));
            }
          }
          std::size_t best = 0;
          const int length = settings.trial_frames;
          const bool trial_wanted = length > 0 && static_cast<int>(reach.size()) - frame > length + 1;
          if (trial_wanted && stacks.size() > 1) {
            // Several pictures: each is tried for a few frames and the one that holds best is followed.
            double best_value = -1.0;
            bool reflection = false;
            for (std::size_t s = 0; s < stacks.size(); ++s) {
              const Trial trial = run_trial(probe, stacks[s], frame, length, tracking);
              const double value = trial.held * 2 >= length ? trial.mean_score : 0.0;
              if (s == 0) {
                reflection = trial.brightness_swing > 0.35;
              }
              if (value > best_value + 1e-9) {
                best_value = value;
                best = s;
              }
            }
            if (best_value < settings.trial_min_score || reflection) {
              dropped[i] = 1;
              continue;
            }
          }
          picture_of[i] = static_cast<int>(best);
          // One picture: the real run is its own trial. It is judged on its first frames as it goes and
          // stopped there when it does not hold, so a good feature never repeats those frames.
          DriverOptions mine = tracking;
          std::atomic<bool> stop_probe{false};
          struct Watch {
            int held = 0;
            double score = 0.0;
            std::vector<double> ratios;
            bool judged = false;
            bool drop = false;
          } watch;
          const auto judge = [&] {
            watch.judged = true;
            double swing = 0.0;
            if (watch.ratios.size() >= 3) {
              double mean = 0.0;
              for (const double r : watch.ratios) {
                mean += r;
              }
              mean /= static_cast<double>(watch.ratios.size());
              double variance = 0.0;
              for (const double r : watch.ratios) {
                variance += (r - mean) * (r - mean);
              }
              swing = mean > 1e-6 ? std::sqrt(variance / static_cast<double>(watch.ratios.size())) / mean : 0.0;
            }
            const double mean_score = watch.held > 0 ? watch.score / watch.held : 0.0;
            watch.drop = watch.held * 2 < length || mean_score < settings.trial_min_score || swing > 0.35;
            if (watch.drop) {
              stop_probe = true;
            }
          };
          if (trial_wanted && stacks.size() == 1) {
            mine.cancel = &stop_probe;
            const auto live = tracking.on_sample;
            const std::atomic<bool>* outer = tracking.cancel;
            mine.on_sample = [&, live, outer](int id, int f, const Vec2& position, double score, double back) {
              if (live) {
                live(id, f, position, score, back);
              }
              if (outer != nullptr && outer->load()) {
                stop_probe = true;
                return;
              }
              if (watch.judged || f <= frame) {
                return;
              }
              if (score > 0.0) {
                ++watch.held;
                watch.score += score;
                const double r = local_ratio(reach[static_cast<std::size_t>(f)], position,
                                             frame_brightness(reach[static_cast<std::size_t>(f)]));
                if (r > 0.0) {
                  watch.ratios.push_back(r);
                }
              }
              if (f >= frame + length) {
                judge();
              }
            };
          }
          if (const auto run = run_tracker(probe, stacks[best], mine); !run.ok()) {
            failures[i] = run.error().message;
          }
          if (trial_wanted && stacks.size() == 1) {
            if (!watch.judged && !(outer_cancelled(tracking))) {
              judge();  // it ended before the trial length: judged on what it did
            }
            if (watch.drop) {
              dropped[i] = 1;
            }
          }
        }
      };
      {
        const std::size_t hardware = std::max(1U, std::thread::hardware_concurrency());
        const std::size_t workers = std::min(
            chosen.size(), options.threads > 0 ? static_cast<std::size_t>(options.threads) : hardware);
        std::vector<std::thread> pool;
        for (std::size_t w = 1; w < workers; ++w) {
          pool.emplace_back(follow);
        }
        follow();
        for (std::thread& t : pool) {
          t.join();
        }
      }
      if (options.cancel != nullptr && options.cancel->load()) {
        report.cancelled = true;  // the features being followed right now were cut short: left out
        break;
      }
      for (std::size_t i = 0; i < chosen.size(); ++i) {
        if (!failures[i].empty()) {
          return Error{failures[i]};
        }
        const Vec2& p = chosen[i];
        const Tracker& probe = probes[i];
        if (dropped[i] != 0) {
          ++report.discarded_trial;
          continue;
        }
        report.on_other_picture += picture_of[i] != 0 ? 1 : 0;
        // Keep the stretch that was tracked and stayed inside the region.
        Tracker tracker;
        tracker.pattern = probe.pattern;
        tracker.search = probe.search;
        tracker.point_group = region.point_group;
        tracker.set_start(frame, p);
        // A frame the feature was hidden on (an occluder crossing it) has no result and none is made
        // up; the run goes on from where it is picked up again. Leaving the region still ends it.
        int length = 1;
        for (int f = frame + 1; f < static_cast<int>(reach.size()); ++f) {
          Vec2 position = Vec2::Zero();
          if (!active_at(probe, f, position)) {
            continue;
          }
          if (!region_contains(region, f, position)) {
            break;
          }
          if (excluded(region, f, position, image.width, image.height)) {
            continue;  // behind an occluding matte
          }
          tracker.set_tracked(f, position);
          if (const auto q = probe.quality.find(f); q != probe.quality.end()) {
            tracker.quality[f] = q->second;
          }
          if (const auto s = probe.sigma_px.find(f); s != probe.sigma_px.end()) {
            tracker.sigma_px[f] = s->second;
          }
          ++length;
        }
        if (length < settings.min_track_length) {
          ++report.discarded_short;
          continue;
        }
        while (used_ids.contains(next_id)) {
          ++next_id;
        }
        tracker.id = next_id;
        used_ids.insert(next_id);
        tracker.name = "auto" + std::to_string(next_id);
        ++active;
        ++report.created;
        owner.push_back(static_cast<int>(r));
        report.trackers.push_back(std::move(tracker));
      }
    }
  }

  // The run went forward and features were started as it went. Now every new feature is followed
  // back from where it began (so one that appeared late still covers the early frames), and then
  // tracked both ways between its ends and compared with itself: a feature whose two directions
  // disagree is not to be trusted. Each feature is independent, so this runs on several cores.
  const std::size_t first_new = static_cast<std::size_t>(report.manual);
  const std::size_t total = report.trackers.size() - first_new;
  if ((options.backward_pass || options.vet_px > 0.0) && total > 0 && !report.cancelled) {
    struct Outcome {
      int added = 0;
      bool rejected = false;
      std::string failure;
    };
    std::vector<Outcome> outcomes(total);
    std::atomic<std::size_t> next{0};
    std::atomic<int> done{0};
    std::atomic<bool> stop{false};
    DriverOptions backward_options = options.tracking;
    backward_options.follow_motion = true;  // the auto-tracker's own features, as in the forward run
    DriverOptions both = options.tracking;
    both.direction = TrackDirection::kBoth;
    both.follow_motion = true;
    const auto work = [&] {
      for (;;) {
        const std::size_t i = next.fetch_add(1);
        if (i >= total || stop.load()) {
          return;
        }
        Tracker& tracker = report.trackers[first_new + i];
        Outcome& out = outcomes[i];
        if (options.backward_pass) {
          const auto added = extend_tracker_backward(tracker, frames, backward_options);
          if (added.ok()) {
            out.added = added.value();
          } else {
            out.failure = added.error().message;
          }
        }
        if (options.vet_px > 0.0 && out.failure.empty() && !tracker.samples().empty()) {
          int last = -1;
          for (auto it = tracker.samples().rbegin(); it != tracker.samples().rend(); ++it) {
            if (tracker.usable(it->first)) {
              last = it->first;
              break;
            }
          }
          const int first = tracker.samples().begin()->first;
          if (last - first >= 2) {
            Tracker check = tracker;  // the comparison is made on a copy; the result is not adopted
            check.set_end(last, check.sample(last)->position);
            const auto run = run_tracker(check, frames, both);
            out.rejected = run.ok() && run.value().max_pass_disagreement_px > options.vet_px;
            if (run.ok() && !out.rejected && options.correct_drift) {
              // The two directions agree: the blend of them is the better track (the closure error is
              // spread along it instead of piling up at one end).
              for (const auto& [frame, sample] : check.samples()) {
                const auto mine = tracker.sample(frame);
                if (sample.state == TrackerState::kTracked && mine.has_value() &&
                    mine->state == TrackerState::kTracked) {
                  tracker.set_tracked(frame, sample.position);
                }
              }
              for (const auto& [frame, q] : check.quality) {
                tracker.quality[frame] = q;
              }
              for (const auto& [frame, s] : check.sigma_px) {
                tracker.sigma_px[frame] = s;
              }
            }
          }
        }
        done.fetch_add(1);
      }
    };
    const std::size_t hardware = std::max(1U, std::thread::hardware_concurrency());
    const std::size_t workers =
        std::min(total, options.threads > 0 ? static_cast<std::size_t>(options.threads) : hardware);
    std::vector<std::thread> pool;
    for (std::size_t w = 0; w < workers; ++w) {
      pool.emplace_back(work);
    }
    while (static_cast<std::size_t>(done.load()) < total) {
      if (options.cancel != nullptr && options.cancel->load()) {
        stop = true;
        report.cancelled = true;  // features already checked keep their result; the rest are left as tracked
        break;
      }
      if (options.vet_progress) {
        options.vet_progress(done.load(), static_cast<int>(total));
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(40));
    }
    for (std::thread& t : pool) {
      t.join();
    }
    if (options.vet_progress && !report.cancelled) {
      options.vet_progress(static_cast<int>(total), static_cast<int>(total));
    }
    for (std::size_t i = 0; i < total; ++i) {
      if (!outcomes[i].failure.empty()) {
        return Error{outcomes[i].failure};
      }
      report.extended_back += outcomes[i].added;
      if (outcomes[i].rejected) {
        report.rejected.push_back(report.trackers[first_new + i].id);
      }
    }
  }
  return report;
}

}  // namespace librecam::track
