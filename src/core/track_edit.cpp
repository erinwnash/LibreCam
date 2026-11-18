#include "librecam/track_edit.hpp"

#include <algorithm>
#include <iterator>
#include <map>
#include <string>
#include <utility>

namespace librecam {

namespace {

bool is_anchor(TrackerState s) {
  return s == TrackerState::kStart || s == TrackerState::kUserKey || s == TrackerState::kEnd;
}

int rank(TrackerState s) {
  if (is_anchor(s)) {
    return 3;
  }
  return s == TrackerState::kInvalid ? 1 : 2;
}

/// Runs of consecutive frames (in the sorted list) for which `test` holds.
template <typename Test>
std::vector<FrameRange> runs(const std::vector<int>& frames, Test test) {
  std::vector<FrameRange> out;
  for (const int f : frames) {
    if (!test(f)) {
      continue;
    }
    if (!out.empty() && out.back().last + 1 == f) {
      out.back().last = f;
    } else {
      out.push_back(FrameRange{f, f});
    }
  }
  return out;
}

/// Settings of `like` with no samples, scores or ranges.
Tracker blank_like(const Tracker& like, int id) {
  Tracker t;
  t.id = id;
  t.name = like.name;
  t.pattern = like.pattern;
  t.search = like.search;
  t.channel = like.channel;
  t.mode = like.mode;
  t.point_group = like.point_group;
  return t;
}

/// Gives `out` the sample each frame of `from` names, with the score, uncertainty and switched-off
/// decisions that belong to it.
void take_frames(Tracker& out, const std::map<int, const Tracker*>& from) {
  std::map<int, TrackerSample> samples;
  std::vector<int> frames;
  for (const auto& [f, src] : from) {
    if (const auto s = src->sample(f)) {
      samples[f] = *s;
      frames.push_back(f);
    }
    if (const auto q = src->quality.find(f); q != src->quality.end()) {
      out.quality[f] = q->second;
    }
    if (const auto s = src->sigma_px.find(f); s != src->sigma_px.end()) {
      out.sigma_px[f] = s->second;
    }
  }
  out.assign_samples(std::move(samples));
  out.assign_ranges(runs(frames, [&](int f) { return !from.at(f)->is_enabled(f); }),
                    runs(frames, [&](int f) { return from.at(f)->is_forced_disabled(f); }),
                    runs(frames, [&](int f) { return from.at(f)->is_forced_enabled(f); }));
}

std::vector<FrameRange> shifted(const std::vector<FrameRange>& ranges, int delta) {
  std::vector<FrameRange> out;
  out.reserve(ranges.size());
  for (const FrameRange& r : ranges) {
    out.push_back(FrameRange{r.first + delta, r.last + delta});
  }
  return out;
}

/// Makes the sample on `frame` a key unless it is an anchor already or lost.
void key_at(std::map<int, TrackerSample>& samples, int frame) {
  const auto it = samples.find(frame);
  if (it != samples.end() && it->second.state != TrackerState::kInvalid && !is_anchor(it->second.state)) {
    it->second.state = TrackerState::kUserKey;
  }
}

}  // namespace

Result<Tracker> merge_trackers(const std::vector<Tracker>& sources, int id) {
  if (sources.size() < 2) {
    return Error{"merging needs at least two points"};
  }
  std::map<int, const Tracker*> chosen;
  for (const Tracker& src : sources) {
    for (const auto& [f, s] : src.samples()) {
      const auto it = chosen.find(f);
      if (it == chosen.end()) {
        chosen[f] = &src;
        continue;
      }
      const auto held = it->second->sample(f);
      if (!held || rank(s.state) > rank(held->state)) {
        it->second = &src;
      }
    }
  }
  if (chosen.empty()) {
    return Error{"the points have no positions to merge"};
  }
  Tracker out = blank_like(sources.front(), id);
  take_frames(out, chosen);
  return out;
}

Result<SplitResult> split_tracker(const Tracker& source, FrameRange range, int new_id) {
  std::map<int, const Tracker*> kept;
  std::map<int, const Tracker*> taken;
  for (const auto& [f, s] : source.samples()) {
    (f >= range.first && f <= range.last ? taken : kept)[f] = &source;
  }
  if (taken.empty()) {
    return Error{"the point has no positions in frames " + std::to_string(range.first) + " to " +
                 std::to_string(range.last)};
  }
  if (kept.empty()) {
    return Error{"that is the whole point; nothing would be left to keep"};
  }
  SplitResult out{blank_like(source, source.id), blank_like(source, new_id)};
  out.taken.name = source.name + " (split)";
  take_frames(out.kept, kept);
  take_frames(out.taken, taken);
  // Each part is a curve of its own. The kept frames either side of the cut become keys, and the
  // taken part starts and ends where it was cut, so tracking either again starts from what was there.
  std::map<int, TrackerSample> kept_samples = out.kept.samples();
  if (const auto before = kept.lower_bound(range.first); before != kept.begin()) {
    key_at(kept_samples, std::prev(before)->first);
  }
  if (const auto after = kept.upper_bound(range.last); after != kept.end()) {
    key_at(kept_samples, after->first);
  }
  out.kept.assign_samples(std::move(kept_samples));
  std::map<int, TrackerSample> taken_samples = out.taken.samples();
  if (taken_samples.size() >= 2) {
    taken_samples.begin()->second.state = TrackerState::kStart;
    taken_samples.rbegin()->second.state = TrackerState::kEnd;
  } else {
    taken_samples.begin()->second.state = TrackerState::kUserKey;
  }
  out.taken.assign_samples(std::move(taken_samples));
  return out;
}

Tracker shift_tracker(const Tracker& source, int delta) {
  Tracker out = blank_like(source, source.id);
  std::map<int, TrackerSample> samples;
  for (const auto& [f, s] : source.samples()) {
    samples[f + delta] = s;
  }
  for (const auto& [f, q] : source.quality) {
    out.quality[f + delta] = q;
  }
  for (const auto& [f, s] : source.sigma_px) {
    out.sigma_px[f + delta] = s;
  }
  out.assign_samples(std::move(samples));
  out.assign_ranges(shifted(source.disabled(), delta), shifted(source.forced_disabled(), delta),
                    shifted(source.forced_enabled(), delta));
  return out;
}

void swap_curves(Tracker& a, Tracker& b) {
  const Tracker curve_a = shift_tracker(a, 0);
  const Tracker curve_b = shift_tracker(b, 0);
  a.assign_samples(curve_b.samples());
  b.assign_samples(curve_a.samples());
  a.assign_ranges(curve_b.disabled(), curve_b.forced_disabled(), curve_b.forced_enabled());
  b.assign_ranges(curve_a.disabled(), curve_a.forced_disabled(), curve_a.forced_enabled());
  std::swap(a.quality, b.quality);
  std::swap(a.sigma_px, b.sigma_px);
}

int fill_between_keys(Tracker& tracker, FrameRange range) {
  std::vector<std::pair<int, Vec2>> keys;
  for (const auto& [f, s] : tracker.samples()) {
    if (is_anchor(s.state)) {
      keys.emplace_back(f, s.position);
    }
  }
  if (keys.size() < 2) {
    return 0;
  }
  // The slope at a key: from its neighbouring keys (one-sided at the ends).
  const auto slope = [&](std::size_t i) -> Vec2 {
    const std::size_t lo = i == 0 ? 0 : i - 1;
    const std::size_t hi = std::min(i + 1, keys.size() - 1);
    return (keys[hi].second - keys[lo].second) / static_cast<double>(keys[hi].first - keys[lo].first);
  };
  int filled = 0;
  for (std::size_t i = 0; i + 1 < keys.size(); ++i) {
    const int t0 = keys[i].first;
    const int t1 = keys[i + 1].first;
    const double h = t1 - t0;
    const Vec2 p0 = keys[i].second;
    const Vec2 p1 = keys[i + 1].second;
    const Vec2 m0 = slope(i);
    const Vec2 m1 = slope(i + 1);
    for (int f = std::max(t0 + 1, range.first); f <= std::min(t1 - 1, range.last); ++f) {
      const double s = (f - t0) / h;
      const double s2 = s * s;
      const double s3 = s2 * s;
      const Vec2 p = (2 * s3 - 3 * s2 + 1) * p0 + (s3 - 2 * s2 + s) * h * m0 + (-2 * s3 + 3 * s2) * p1 +
                     (s3 - s2) * h * m1;
      if (tracker.set_interpolated(f, p)) {
        ++filled;
      }
    }
  }
  return filled;
}

}  // namespace librecam
