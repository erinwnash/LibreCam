#include "librecam/report/flags.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

namespace librecam::report {

const char* to_string(FlagReason reason) {
  switch (reason) {
    case FlagReason::kOutsideBox:
      return "outside_box";
    case FlagReason::kSpike:
      return "spike";
    case FlagReason::kHighError:
      return "high_error";
    case FlagReason::kLost:
      return "lost";
    case FlagReason::kReacquired:
      return "reacquired";
    case FlagReason::kRepaired:
      return "repaired";
    case FlagReason::kLowScore:
      return "low_score";
  }
  return "unknown";
}

namespace {

double median(std::vector<double> v) {
  if (v.empty()) {
    return 0.0;
  }
  const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
  std::nth_element(v.begin(), mid, v.end());
  return *mid;
}

bool is_anchor(TrackerState s) {
  return s == TrackerState::kStart || s == TrackerState::kUserKey || s == TrackerState::kEnd;
}

}  // namespace

bool holds_position(const Tracker& tracker, int frame) {
  const auto s = tracker.sample(frame);
  return s.has_value() && s->state != TrackerState::kInvalid;
}

std::vector<Flag> find_flags(const Tracker& tracker, const std::map<int, double>& errors, const FlagOptions& options) {
  std::map<int, Flag> flagged;
  const auto flag = [&](int frame, FlagReason reason) {
    Flag& f = flagged[frame];
    f.tracker = tracker.id;
    f.frame = frame;
    if (std::find(f.reasons.begin(), f.reasons.end(), reason) == f.reasons.end()) {
      f.reasons.push_back(reason);
    }
  };

  // Held positions in frame order, and the median step between neighbouring frames.
  std::vector<std::pair<int, Vec2>> good;
  for (const auto& [frame, sample] : tracker.samples()) {
    if (sample.state != TrackerState::kInvalid) {
      good.emplace_back(frame, sample.position);
    }
  }
  std::vector<double> steps;
  for (std::size_t i = 1; i < good.size(); ++i) {
    if (good[i].first == good[i - 1].first + 1) {
      steps.push_back((good[i].second - good[i - 1].second).norm());
    }
  }
  const double motion = median(steps);

  for (std::size_t i = 0; i < good.size(); ++i) {
    const auto& [frame, pos] = good[i];
    const auto state = tracker.sample(frame)->state;
    const bool has_prev = i > 0;
    const bool next_adjacent = i + 1 < good.size() && good[i + 1].first == frame + 1;
    const bool prev_adjacent = has_prev && good[i - 1].first == frame - 1;
    if (has_prev && !prev_adjacent && !is_anchor(state)) {
      flag(frame, FlagReason::kReacquired);
    }
    // Something follows (a later good frame, or samples the track could not use): the track stopped here.
    if (!next_adjacent && (i + 1 < good.size() || tracker.samples().upper_bound(frame) != tracker.samples().end())) {
      flag(frame, FlagReason::kLost);
    }
    if (prev_adjacent && !is_anchor(state)) {
      const TrackerRegion box = tracker.search_at(good[i - 1].first);
      const Vec2 step = pos - good[i - 1].second;
      if (box.half_width > 0.0 && box.half_height > 0.0 &&
          (std::abs(step.x()) > box.half_width || std::abs(step.y()) > box.half_height)) {
        flag(frame, FlagReason::kOutsideBox);
      }
    }
    if (prev_adjacent && next_adjacent && !is_anchor(state)) {
      const Vec2 mid = 0.5 * (good[i - 1].second + good[i + 1].second);
      const double off = (pos - mid).norm();
      if (off > options.spike_px && off > options.spike_over_motion * motion) {
        flag(frame, FlagReason::kSpike);
      }
    }
    if (state == TrackerState::kUserKey && prev_adjacent && next_adjacent) {
      const auto before = tracker.sample(good[i - 1].first)->state;
      const auto after = tracker.sample(good[i + 1].first)->state;
      if (before == TrackerState::kTracked || after == TrackerState::kTracked) {
        flag(frame, FlagReason::kRepaired);
      }
    }
    if (const auto q = tracker.quality.find(frame); q != tracker.quality.end() && q->second < options.low_score &&
                                                    !is_anchor(state)) {
      flag(frame, FlagReason::kLowScore);
    }
  }
  if (!errors.empty()) {
    std::vector<double> all;
    for (const auto& [frame, px] : errors) {
      all.push_back(px);
    }
    const double typical = median(all);
    for (const auto& [frame, px] : errors) {
      if (px > options.high_error_px && px > options.high_error_over_median * typical) {
        flag(frame, FlagReason::kHighError);
      }
    }
  }

  std::vector<Flag> out;
  for (auto& [frame, f] : flagged) {
    std::sort(f.reasons.begin(), f.reasons.end());
    if (const auto q = tracker.quality.find(frame); q != tracker.quality.end()) {
      f.score = q->second;
    }
    if (const auto e = errors.find(frame); e != errors.end()) {
      f.error_px = e->second;
    }
    out.push_back(std::move(f));
  }
  std::stable_sort(out.begin(), out.end(), [](const Flag& a, const Flag& b) {
    if (a.reasons.front() != b.reasons.front()) {
      return a.reasons.front() < b.reasons.front();
    }
    return a.reasons.size() > b.reasons.size();
  });
  if (out.size() > static_cast<std::size_t>(std::max(0, options.max_per_tracker))) {
    out.resize(static_cast<std::size_t>(std::max(0, options.max_per_tracker)));
  }
  std::sort(out.begin(), out.end(), [](const Flag& a, const Flag& b) { return a.frame < b.frame; });
  return out;
}

}  // namespace librecam::report
