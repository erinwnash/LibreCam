#include "librecam/report/probes.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <optional>

#include "librecam/track/driver.hpp"

namespace librecam::report {

namespace {

using nlohmann::json;

struct Variant {
  std::string name;
  std::function<void(Tracker&, track::DriverOptions&)> apply;
};

const std::vector<Variant>& variants() {
  static const std::vector<Variant> list = {
      {"default", [](Tracker&, track::DriverOptions&) {}},
      {"exhaustive_scan", [](Tracker&, track::DriverOptions& o) { o.sequence.matcher.exhaustive = true; }},
      {"translation_only", [](Tracker&, track::DriverOptions& o) { o.sequence.warp = track::WarpModel::kTranslation; }},
      {"pattern_x1.5",
       [](Tracker& t, track::DriverOptions&) {
         t.pattern.half_width *= 1.5;
         t.pattern.half_height *= 1.5;
         t.search.half_width = std::max(t.search.half_width, t.pattern.half_width + 4.0);
         t.search.half_height = std::max(t.search.half_height, t.pattern.half_height + 4.0);
       }},
      {"pattern_x0.75",
       [](Tracker& t, track::DriverOptions&) {
         t.pattern.half_width = std::max(3.0, t.pattern.half_width * 0.75);
         t.pattern.half_height = std::max(3.0, t.pattern.half_height * 0.75);
       }},
      {"search_x1.8",
       [](Tracker& t, track::DriverOptions&) {
         t.search.half_width *= 1.8;
         t.search.half_height *= 1.8;
       }},
      {"follow_motion", [](Tracker&, track::DriverOptions& o) { o.follow_motion = true; }},
  };
  return list;
}

// Per-key boxes win over the tracker's own; a variant that changes the boxes changes the tracker's, so the keys'
// boxes are dropped from the copy it runs on.
// The boxes in force where the step starts become the tracker's own, so a variant scales the boxes that were used.
Tracker with_boxes_of(const Tracker& t, int frame) {
  Tracker copy = t;
  copy.pattern = t.pattern_at(frame);
  copy.search = t.search_at(frame);
  std::vector<int> keyed;
  for (const auto& [f, boxes] : copy.all_key_boxes()) {
    keyed.push_back(f);
  }
  for (int f : keyed) {
    copy.clear_key_boxes(f);
  }
  return copy;
}

}  // namespace

std::vector<std::string> retrack_variants() {
  std::vector<std::string> names;
  for (const Variant& v : variants()) {
    names.push_back(v.name);
  }
  return names;
}

json run_retrack_probe(const Project& project, const FrameSource& frames,
                       const std::map<int, std::map<int, double>>& errors, const ProbeOptions& options) {
  json out = {{"probe", "retrack"}, {"version", kRetrackProbeVersion}, {"variants", retrack_variants()}};
  json probed = json::array();
  if (!frames) {
    out["frames"] = probed;
    out["error"] = "no_frames";
    return out;
  }

  // Flagged frames reached by one step from a good neighbour: the step can be tried again.
  struct Job {
    const Tracker* tracker;
    Flag flag;
    int from;
    int to;
  };
  std::vector<Job> jobs;
  for (const Tracker& t : project.trackers) {
    if (t.mode != TrackerMode::kPattern) {
      continue;
    }
    const auto it = errors.find(t.id);
    for (const Flag& f : find_flags(t, it == errors.end() ? std::map<int, double>{} : it->second, options.flags)) {
      const FlagReason why = f.reasons.front();
      if (why == FlagReason::kReacquired) {
        continue;
      }
      if (why == FlagReason::kLost) {
        jobs.push_back({&t, f, f.frame, f.frame + 1});
      } else if (holds_position(t, f.frame - 1)) {
        jobs.push_back({&t, f, f.frame - 1, f.frame});
      }
    }
  }
  std::stable_sort(jobs.begin(), jobs.end(),
                   [](const Job& a, const Job& b) { return a.flag.reasons.front() < b.flag.reasons.front(); });
  if (jobs.size() > static_cast<std::size_t>(std::max(0, options.max_frames))) {
    jobs.resize(static_cast<std::size_t>(std::max(0, options.max_frames)));
  }
  // In frame order, so the frames read for one job serve the next.
  std::stable_sort(jobs.begin(), jobs.end(), [](const Job& a, const Job& b) { return a.from < b.from; });

  int last = 0;
  for (const Job& j : jobs) {
    last = std::max(last, j.to + 61);
  }
  std::vector<track::GrayImage> images(static_cast<std::size_t>(std::max(0, last + 1)));
  std::map<int, bool> loaded;
  const auto need = [&](int frame) {
    if (frame < 0 || frame >= static_cast<int>(images.size())) {
      return false;
    }
    if (const auto it = loaded.find(frame); it != loaded.end() && it->second) {
      return true;
    }
    auto read = frames(frame);
    loaded[frame] = read.ok();
    if (read.ok()) {
      images[static_cast<std::size_t>(frame)] = std::move(read.value());
    }
    return loaded[frame];
  };

  for (const Job& j : jobs) {
    if (options.cancel != nullptr && options.cancel->load()) {
      out["cancelled"] = true;
      break;
    }
    const bool forward = j.to > j.from;
    if (!need(j.from) || !need(j.to)) {
      continue;
    }
    if (const auto v = track::validation_frame(*j.tracker, j.to, forward)) {
      need(*v);
    }
    json entry = {{"tracker", j.tracker->id}, {"frame", j.to}, {"from", j.from}};
    json reasons = json::array();
    for (FlagReason r : j.flag.reasons) {
      reasons.push_back(to_string(r));
    }
    entry["reasons"] = reasons;
    const auto held = j.tracker->sample(j.to);
    const bool has_held = held.has_value() && holds_position(*j.tracker, j.to);
    if (has_held) {
      entry["held"] = {std::round(held->position.x() * 1e4) / 1e4, std::round(held->position.y() * 1e4) / 1e4};
    }
    json results = json::array();
    for (const Variant& variant : variants()) {
      Tracker t = with_boxes_of(*j.tracker, j.from);
      track::DriverOptions o;
      variant.apply(t, o);
      const auto step = track::step_tracker(t, j.from, forward, images, o);
      json r = {{"variant", variant.name}};
      if (!step.ok()) {
        r["error"] = "step_failed";
      } else {
        const track::StepResult& s = step.value();
        r["found"] = s.found;
        r["validated"] = s.validated;
        r["score"] = std::round(s.score * 1e4) / 1e4;
        if (s.validated_against >= 0) {
          r["disagreement_px"] = std::round(s.disagreement_px * 1e4) / 1e4;
        }
        if (has_held) {
          r["dx"] = std::round((s.position.x() - held->position.x()) * 1e4) / 1e4;
          r["dy"] = std::round((s.position.y() - held->position.y()) * 1e4) / 1e4;
        }
      }
      results.push_back(std::move(r));
    }
    entry["results"] = std::move(results);
    probed.push_back(std::move(entry));
    // Keep memory flat on long shots: frames are dropped once the jobs near them are done.
    for (auto& [frame, ok] : loaded) {
      if (ok && frame < j.from - 2) {
        images[static_cast<std::size_t>(frame)] = track::GrayImage();
        ok = false;
      }
    }
  }
  out["frames"] = probed;
  return out;
}

}  // namespace librecam::report
