#include "librecam/track/autotrack.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <set>
#include <string>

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

// Smaller eigenvalue of the structure tensor summed over a 5 x 5 window, per pixel.
GrayImage corner_strength(const GrayImage& image) {
  const int w = image.width;
  const int h = image.height;
  GrayImage gx(w, h);
  GrayImage gy(w, h);
  for (int y = 1; y + 1 < h; ++y) {
    for (int x = 1; x + 1 < w; ++x) {
      gx.at(x, y) = 0.5F * (image.at(x + 1, y) - image.at(x - 1, y));
      gy.at(x, y) = 0.5F * (image.at(x, y + 1) - image.at(x, y - 1));
    }
  }
  GrayImage strength(w, h);
  for (int y = 3; y + 3 < h; ++y) {
    for (int x = 3; x + 3 < w; ++x) {
      double a = 0.0;
      double b = 0.0;
      double c = 0.0;
      for (int j = -2; j <= 2; ++j) {
        for (int i = -2; i <= 2; ++i) {
          const double dx = gx.at(x + i, y + j);
          const double dy = gy.at(x + i, y + j);
          a += dx * dx;
          b += dx * dy;
          c += dy * dy;
        }
      }
      strength.at(x, y) =
          static_cast<float>(0.5 * (a + c) - std::sqrt(0.25 * (a - c) * (a - c) + b * b));
    }
  }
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

  AutotrackReport report;
  std::set<int> used_ids;
  // Manual trackers are followed from their own anchors, both ways, and then simply occupy
  // their places: the autotracker takes over wherever they are not usable.
  DriverOptions manual_tracking = options.tracking;
  manual_tracking.direction = TrackDirection::kBoth;
  for (const Tracker& given : manual) {
    Tracker tracker = given;
    if (const auto run = run_tracker(tracker, frames, manual_tracking); !run.ok()) {
      return Error{"manual " + run.error().message};
    }
    used_ids.insert(tracker.id);
    report.trackers.push_back(std::move(tracker));
  }
  report.manual = static_cast<int>(report.trackers.size());
  // Region each tracker counts towards: -1 for manual trackers (counted by position).
  std::vector<int> owner(report.trackers.size(), -1);
  int next_id = options.first_id;

  for (int frame = 0; frame < frame_count; ++frame) {
    if (options.cancel != nullptr && options.cancel->load()) {
      return cancelled_error();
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
      for (const Feature& feature :
           detect_features(frames[static_cast<std::size_t>(frame)], settings, options.seed)) {
        if (active >= settings.max_active) {
          break;
        }
        const Vec2& p = feature.position;
        const GrayImage& image = frames[static_cast<std::size_t>(frame)];
        if (p.x() < margin || p.y() < margin || p.x() > image.width - 1.0 - margin ||
            p.y() > image.height - 1.0 - margin || !region_contains(region, frame, p) ||
            std::any_of(occupied.begin(), occupied.end(),
                        [&](const Vec2& o) { return (o - p).squaredNorm() < min_distance2; })) {
          continue;
        }
        Tracker probe;
        probe.pattern = TrackerRegion{.half_width = settings.pattern_half,
                                      .half_height = settings.pattern_half};
        probe.search =
            TrackerRegion{.half_width = settings.search_half, .half_height = settings.search_half};
        probe.set_start(frame, p);
        if (const auto run = run_tracker(probe, reach, tracking); !run.ok()) {
          return Error{run.error().message};
        }
        // Keep the stretch that was tracked and stayed inside the region.
        Tracker tracker;
        tracker.pattern = probe.pattern;
        tracker.search = probe.search;
        tracker.point_group = region.point_group;
        tracker.set_start(frame, p);
        int length = 1;
        for (int f = frame + 1; f < static_cast<int>(reach.size()); ++f) {
          Vec2 position = Vec2::Zero();
          if (!active_at(probe, f, position) || !region_contains(region, f, position)) {
            break;
          }
          tracker.set_tracked(f, position);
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
        occupied.push_back(p);
        ++active;
        ++report.created;
        owner.push_back(static_cast<int>(r));
        report.trackers.push_back(std::move(tracker));
      }
    }
  }
  return report;
}

}  // namespace librecam::track
