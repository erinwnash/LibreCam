#include "librecam/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <utility>

namespace librecam {

namespace {

using nlohmann::json;

constexpr std::array<TrackerState, 6> kStates = {
    TrackerState::kStart,        TrackerState::kUserKey, TrackerState::kTracked,
    TrackerState::kInterpolated, TrackerState::kInvalid, TrackerState::kEnd};

bool is_anchor(TrackerState state) {
  return state == TrackerState::kStart || state == TrackerState::kUserKey ||
         state == TrackerState::kEnd;
}

Error fail(const std::string& message) {
  return Error{"tracker: " + message};
}

json region_to_json(const TrackerRegion& region) {
  json out = {{"half_width", region.half_width}, {"half_height", region.half_height}};
  if (!region.offset_is_zero()) {
    out["offset_x"] = region.offset_x;
    out["offset_y"] = region.offset_y;
  }
  return out;
}

bool region_from_json(const json& j, TrackerRegion& out) {
  if (!j.is_object() || !j.contains("half_width") || !j.contains("half_height") ||
      !j["half_width"].is_number() || !j["half_height"].is_number()) {
    return false;
  }
  out.half_width = j["half_width"].get<double>();
  out.half_height = j["half_height"].get<double>();
  out.offset_x = j.value("offset_x", 0.0);
  out.offset_y = j.value("offset_y", 0.0);
  if (!std::isfinite(out.offset_x) || !std::isfinite(out.offset_y)) {
    return false;
  }
  return out.half_width > 0.0 && out.half_height > 0.0;
}

}  // namespace

const char* to_string(TrackerMode mode) {
  switch (mode) {
    case TrackerMode::kPattern:
      return "pattern";
    case TrackerMode::kMarker:
      return "marker";
    case TrackerMode::kCorner:
      return "corner";
  }
  return "pattern";
}

const char* to_string(TrackerState state) {
  switch (state) {
    case TrackerState::kStart:
      return "start";
    case TrackerState::kUserKey:
      return "key";
    case TrackerState::kTracked:
      return "tracked";
    case TrackerState::kInterpolated:
      return "interpolated";
    case TrackerState::kInvalid:
      return "invalid";
    case TrackerState::kEnd:
      return "end";
  }
  return "invalid";
}

void Tracker::invalidate_around(int frame) {
  // Backwards to the previous anchor, forwards to the next one.
  for (auto it = std::make_reverse_iterator(samples_.lower_bound(frame));
       it != samples_.rend() && !is_anchor(it->second.state); ++it) {
    if (it->second.state != TrackerState::kInvalid) {
      outdated_.insert(it->first);
    }
    it->second.state = TrackerState::kInvalid;
  }
  for (auto it = samples_.upper_bound(frame); it != samples_.end() && !is_anchor(it->second.state);
       ++it) {
    if (it->second.state != TrackerState::kInvalid) {
      outdated_.insert(it->first);
    }
    it->second.state = TrackerState::kInvalid;
  }
}

bool Tracker::is_outdated(int frame) const {
  const auto it = samples_.find(frame);
  return it != samples_.end() && it->second.state == TrackerState::kInvalid && outdated_.count(frame) > 0;
}

bool Tracker::holds_result_at(int frame, const Vec2& position) const {
  const auto it = samples_.find(frame);
  return it != samples_.end() && it->second.state != TrackerState::kInvalid &&
         (it->second.position - position).norm() < 1e-9;
}

void Tracker::set_start(int frame, const Vec2& position) {
  const bool unchanged = holds_result_at(frame, position);
  samples_.erase(samples_.begin(), samples_.lower_bound(frame));
  for (auto& [f, s] : samples_) {
    if (s.state == TrackerState::kStart) {
      s.state = TrackerState::kUserKey;  // Only one start.
    }
  }
  samples_[frame] = TrackerSample{.position = position, .state = TrackerState::kStart};
  if (!unchanged) {
    invalidate_around(frame);  // a start where the track already was changes nothing beside it
  }
}

void Tracker::set_end(int frame, const Vec2& position) {
  const bool unchanged = holds_result_at(frame, position);
  samples_.erase(samples_.upper_bound(frame), samples_.end());
  for (auto& [f, s] : samples_) {
    if (s.state == TrackerState::kEnd) {
      s.state = TrackerState::kUserKey;  // Only one end.
    }
  }
  samples_[frame] = TrackerSample{.position = position, .state = TrackerState::kEnd};
  if (!unchanged) {
    invalidate_around(frame);  // an end where the track already was: what was tracked up to it stays good
  }
}

void Tracker::set_key(int frame, const Vec2& position) {
  const auto it = samples_.find(frame);
  const bool boundary = it != samples_.end() && (it->second.state == TrackerState::kStart ||
                                                 it->second.state == TrackerState::kEnd);
  const TrackerState state = boundary ? it->second.state : TrackerState::kUserKey;
  samples_[frame] = TrackerSample{.position = position, .state = state};
  invalidate_around(frame);
}

bool Tracker::remove_key(int frame) {
  const auto it = samples_.find(frame);
  if (it == samples_.end() || it->second.state != TrackerState::kUserKey) {
    return false;
  }
  samples_.erase(it);
  key_boxes_.erase(frame);
  invalidate_around(frame);
  return true;
}

bool Tracker::set_key_boxes(int frame, const TrackerRegion& pattern_box, const TrackerRegion& search_box) {
  const auto it = samples_.find(frame);
  if (it == samples_.end() || !is_anchor(it->second.state) || !(pattern_box.half_width > 0.0) ||
      !(pattern_box.half_height > 0.0) || !(search_box.half_width > 0.0) || !(search_box.half_height > 0.0)) {
    return false;
  }
  key_boxes_[frame] = KeyBoxes{pattern_box, search_box};
  return true;
}

bool Tracker::clear_key_boxes(int frame) {
  return key_boxes_.erase(frame) > 0;
}

void Tracker::apply_boxes_to_all_keys(const TrackerRegion& pattern_box, const TrackerRegion& search_box) {
  for (const auto& [frame, sample] : samples_) {
    if (is_anchor(sample.state)) {
      set_key_boxes(frame, pattern_box, search_box);
    }
  }
}

std::optional<KeyBoxes> Tracker::key_boxes(int frame) const {
  const auto it = key_boxes_.find(frame);
  if (it == key_boxes_.end()) {
    return std::nullopt;
  }
  return it->second;
}

const KeyBoxes* Tracker::boxes_in_force(int frame) const {
  // A box belongs to its key: one whose key has since been dropped no longer counts.
  for (auto it = key_boxes_.upper_bound(frame); it != key_boxes_.begin();) {
    --it;
    const auto sample = samples_.find(it->first);
    if (sample != samples_.end() && is_anchor(sample->second.state)) {
      return &it->second;
    }
  }
  return nullptr;
}

std::optional<int> Tracker::boxes_frame_at(int frame) const {
  const auto key = [&](int f) { return f; };
  for (auto it = key_boxes_.upper_bound(frame); it != key_boxes_.begin();) {
    --it;
    const auto sample = samples_.find(it->first);
    if (sample != samples_.end() && is_anchor(sample->second.state)) {
      return key(it->first);
    }
  }
  return std::nullopt;
}

TrackerRegion Tracker::pattern_at(int frame) const {
  const KeyBoxes* kb = boxes_in_force(frame);
  return kb != nullptr ? kb->pattern : pattern;
}

TrackerRegion Tracker::search_at(int frame) const {
  const KeyBoxes* kb = boxes_in_force(frame);
  return kb != nullptr ? kb->search : search;
}

bool Tracker::clear_after(int frame) {
  const auto it = samples_.find(frame);
  if (it == samples_.end()) {
    return false;
  }
  samples_.erase(samples_.upper_bound(frame), samples_.end());
  if (it->second.state == TrackerState::kEnd || !is_anchor(it->second.state)) {
    it->second.state = TrackerState::kUserKey;
  }
  return true;
}

bool Tracker::clear_before(int frame) {
  const auto it = samples_.find(frame);
  if (it == samples_.end()) {
    return false;
  }
  samples_.erase(samples_.begin(), it);
  if (it->second.state == TrackerState::kStart || !is_anchor(it->second.state)) {
    it->second.state = TrackerState::kUserKey;
  }
  return true;
}

bool Tracker::clear_end() {
  for (auto& [f, s] : samples_) {
    if (s.state == TrackerState::kEnd) {
      s.state = TrackerState::kUserKey;
      return true;
    }
  }
  return false;
}

bool Tracker::clear_start() {
  for (auto& [f, s] : samples_) {
    if (s.state == TrackerState::kStart) {
      s.state = TrackerState::kUserKey;
      return true;
    }
  }
  return false;
}

void Tracker::assign_samples(std::map<int, TrackerSample> samples) {
  samples_ = std::move(samples);
  outdated_.clear();
  key_boxes_.clear();
  if (samples_.empty()) {
    return;
  }
  const int first = samples_.begin()->first;
  const int last = samples_.rbegin()->first;
  for (auto& [f, s] : samples_) {
    if ((s.state == TrackerState::kStart && f != first) || (s.state == TrackerState::kEnd && f != last)) {
      s.state = TrackerState::kUserKey;
    }
  }
}

void Tracker::assign_ranges(const std::vector<FrameRange>& disabled,
                            const std::vector<FrameRange>& forced_disabled,
                            const std::vector<FrameRange>& forced_enabled) {
  disabled_.clear();
  forced_disabled_.clear();
  forced_enabled_.clear();
  for (const FrameRange& r : disabled) {
    disable(r);
  }
  for (const FrameRange& r : forced_disabled) {
    force_disable(r);
  }
  for (const FrameRange& r : forced_enabled) {
    force_enable(r);
  }
}

bool Tracker::set_result(int frame, const Vec2& position, TrackerState state) {
  if (!samples_.empty()) {
    const auto& [first_frame, first] = *samples_.begin();
    const auto& [last_frame, last] = *samples_.rbegin();
    if ((first.state == TrackerState::kStart && frame < first_frame) ||
        (last.state == TrackerState::kEnd && frame > last_frame)) {
      return false;
    }
  }
  const auto it = samples_.find(frame);
  if (it != samples_.end() && is_anchor(it->second.state)) {
    return false;
  }
  samples_[frame] = TrackerSample{.position = position, .state = state};
  outdated_.erase(frame);
  return true;
}

bool Tracker::set_tracked(int frame, const Vec2& position) {
  return set_result(frame, position, TrackerState::kTracked);
}

bool Tracker::set_interpolated(int frame, const Vec2& position) {
  return set_result(frame, position, TrackerState::kInterpolated);
}

bool Tracker::invalidate(int frame) {
  const auto it = samples_.find(frame);
  if (it == samples_.end() || is_anchor(it->second.state)) {
    return false;
  }
  it->second.state = TrackerState::kInvalid;
  outdated_.erase(frame);  // Lost or marked by hand, not made stale by an edit.
  return true;
}

void Tracker::disable(FrameRange range) {
  if (range.last < range.first) {
    return;
  }
  disabled_.push_back(range);
  std::sort(disabled_.begin(), disabled_.end(),
            [](const FrameRange& a, const FrameRange& b) { return a.first < b.first; });
  std::vector<FrameRange> merged;
  for (const FrameRange& r : disabled_) {
    if (!merged.empty() && r.first <= merged.back().last + 1) {
      merged.back().last = std::max(merged.back().last, r.last);
    } else {
      merged.push_back(r);
    }
  }
  disabled_ = std::move(merged);
}

// A decision kept by a human: the range stays off even though a proposal suggests leaving it open.
void Tracker::force_disable(FrameRange range) {
  if (range.last < range.first) {
    return;
  }
  forced_disabled_.push_back(range);
  std::sort(forced_disabled_.begin(), forced_disabled_.end(),
            [](const FrameRange& a, const FrameRange& b) { return a.first < b.first; });
  std::vector<FrameRange> merged;
  for (const FrameRange& r : forced_disabled_) {
    if (!merged.empty() && r.first <= merged.back().last + 1) {
      merged.back().last = std::max(merged.back().last, r.last);
    } else {
      merged.push_back(r);
    }
  }
  forced_disabled_ = std::move(merged);
}

// The mirror image of a force off: the range goes back to be proposed about normally.

void Tracker::force_enable(FrameRange range) {
  if (range.last < range.first) {
    return;
  }
  std::vector<FrameRange> kept;
  for (const FrameRange& r : forced_disabled_) {
    if (r.last < range.first || r.first > range.last) {
      kept.push_back(r);
      continue;
    }
    if (r.first < range.first) {
      kept.push_back(FrameRange{.first = r.first, .last = range.first - 1});
    }
    if (r.last > range.last) {
      kept.push_back(FrameRange{.first = range.last + 1, .last = r.last});
    }
  }
  forced_disabled_ = std::move(kept);
  forced_enabled_.push_back(range);
  std::sort(forced_enabled_.begin(), forced_enabled_.end(),
            [](const FrameRange& a, const FrameRange& b) { return a.first < b.first; });
  std::vector<FrameRange> merged;
  for (const FrameRange& r : forced_enabled_) {
    if (!merged.empty() && r.first <= merged.back().last + 1) {
      merged.back().last = std::max(merged.back().last, r.last);
    } else {
      merged.push_back(r);
    }
  }
  forced_enabled_ = std::move(merged);
}

void Tracker::clear_overrides() {
  forced_disabled_.clear();
  forced_enabled_.clear();
}

bool Tracker::is_forced_disabled(int frame) const {
  return std::any_of(forced_disabled_.begin(), forced_disabled_.end(),
                     [frame](const FrameRange& r) { return frame >= r.first && frame <= r.last; });
}

bool Tracker::is_forced_enabled(int frame) const {
  return std::any_of(forced_enabled_.begin(), forced_enabled_.end(),
                     [frame](const FrameRange& r) { return frame >= r.first && frame <= r.last; });
}

void Tracker::enable(FrameRange range) {
  if (range.last < range.first) {
    return;
  }
  std::vector<FrameRange> kept;
  for (const FrameRange& r : disabled_) {
    if (r.last < range.first || r.first > range.last) {
      kept.push_back(r);
      continue;
    }
    if (r.first < range.first) {
      kept.push_back(FrameRange{.first = r.first, .last = range.first - 1});
    }
    if (r.last > range.last) {
      kept.push_back(FrameRange{.first = range.last + 1, .last = r.last});
    }
  }
  disabled_ = std::move(kept);
}

bool Tracker::is_enabled(int frame) const {
  return std::none_of(disabled_.begin(), disabled_.end(),
                      [frame](const FrameRange& r) { return frame >= r.first && frame <= r.last; });
}

std::optional<TrackerSample> Tracker::sample(int frame) const {
  const auto it = samples_.find(frame);
  if (it == samples_.end()) {
    return std::nullopt;
  }
  return it->second;
}

std::optional<Vec2> Tracker::between_results(int frame) const {
  const auto valid = [](const TrackerSample& s) { return s.state != TrackerState::kInvalid; };
  const std::pair<const int, TrackerSample>* before = nullptr;
  const std::pair<const int, TrackerSample>* after = nullptr;
  for (auto it = samples_.lower_bound(frame); it != samples_.begin();) {
    --it;
    if (valid(it->second)) {
      before = &*it;
      break;
    }
  }
  for (auto it = samples_.upper_bound(frame); it != samples_.end(); ++it) {
    if (valid(it->second)) {
      after = &*it;
      break;
    }
  }
  if (before != nullptr && after != nullptr) {
    const double t = static_cast<double>(frame - before->first) / (after->first - before->first);
    return Vec2((1.0 - t) * before->second.position + t * after->second.position);
  }
  if (before != nullptr) {
    return before->second.position;
  }
  if (after != nullptr) {
    return after->second.position;
  }
  return std::nullopt;
}

std::optional<Vec2> Tracker::shown_position(int frame) const {
  const auto it = samples_.find(frame);
  if (it == samples_.end()) {
    return std::nullopt;
  }
  if (it->second.state != TrackerState::kInvalid || outdated_.contains(frame)) {
    return it->second.position;
  }
  return between_results(frame).value_or(it->second.position);
}

bool Tracker::usable(int frame) const {
  const auto it = samples_.find(frame);
  return it != samples_.end() && it->second.state != TrackerState::kInvalid && is_enabled(frame);
}

json Tracker::to_json() const {
  json samples = json::array();
  for (const auto& [frame, s] : samples_) {
    samples.push_back({frame, s.position.x(), s.position.y(), to_string(s.state)});
  }
  json disabled = json::array();
  for (const FrameRange& r : disabled_) {
    disabled.push_back({r.first, r.last});
  }
  json forcedDisabled = json::array();
  for (const FrameRange& r : forced_disabled_) {
    forcedDisabled.push_back({r.first, r.last});
  }
  json forcedEnabled = json::array();
  for (const FrameRange& r : forced_enabled_) {
    forcedEnabled.push_back({r.first, r.last});
  }
  json scores = json::array();
  for (const auto& [frame, score] : quality) {
    scores.push_back({frame, score});
  }
  json sigmas = json::array();
  for (const auto& [frame, sigma] : sigma_px) {
    sigmas.push_back({frame, sigma});
  }
  json key_boxes_json = json::array();
  for (const auto& [frame, kb] : key_boxes_) {
    key_boxes_json.push_back({{"frame", frame},
                              {"pattern", region_to_json(kb.pattern)},
                              {"search", region_to_json(kb.search)}});
  }
  return {{"id", id},
          {"name", name},
          {"quality", std::move(scores)},
          {"sigma_px", std::move(sigmas)},
          {"pattern", region_to_json(pattern)},
          {"search", region_to_json(search)},
          {"channel", {{"rgb_weights", channel.rgb_weights}}},
          {"mode", to_string(mode)},
          {"point_group", point_group},
          {"disabled", std::move(disabled)},
          {"forced_disabled", std::move(forcedDisabled)},
          {"forced_enabled", std::move(forcedEnabled)},
          {"samples", std::move(samples)},
          {"key_boxes", std::move(key_boxes_json)}};
}

Result<Tracker> Tracker::from_json(const json& j) {
  if (!j.is_object() || !j.contains("id") || !j["id"].is_number_integer()) {
    return fail("needs an integer id");
  }
  Tracker out;
  out.id = j["id"].get<int>();
  if (j.contains("name")) {
    if (!j["name"].is_string()) {
      return fail("name must be a string");
    }
    out.name = j["name"].get<std::string>();
  }
  if ((j.contains("pattern") && !region_from_json(j["pattern"], out.pattern)) ||
      (j.contains("search") && !region_from_json(j["search"], out.search))) {
    return fail("pattern and search need positive half_width and half_height");
  }
  if (j.contains("channel")) {
    const json& channel = j["channel"];
    if (!channel.is_object() || !channel.contains("rgb_weights") ||
        !channel["rgb_weights"].is_array() || channel["rgb_weights"].size() != 3) {
      return fail("channel needs rgb_weights of three numbers");
    }
    for (std::size_t i = 0; i < 3; ++i) {
      if (!channel["rgb_weights"][i].is_number()) {
        return fail("channel needs rgb_weights of three numbers");
      }
      out.channel.rgb_weights.at(i) = channel["rgb_weights"][i].get<double>();
    }
  }
  if (j.contains("mode")) {
    bool known = false;
    for (const TrackerMode m :
         {TrackerMode::kPattern, TrackerMode::kMarker, TrackerMode::kCorner}) {
      if (j["mode"].is_string() && j["mode"].get<std::string>() == to_string(m)) {
        out.mode = m;
        known = true;
      }
    }
    if (!known) {
      return fail("mode must be pattern, marker or corner");
    }
  }
  if (j.contains("point_group")) {
    if (!j["point_group"].is_number_integer()) {
      return fail("point_group must be an integer");
    }
    out.point_group = j["point_group"].get<int>();
  }
  for (const json& q : j.value("quality", json::array())) {
    if (!q.is_array() || q.size() != 2 || !q[0].is_number_integer() || !q[1].is_number()) {
      return fail("quality entries must be [frame, score]");
    }
    out.quality[q[0].get<int>()] = q[1].get<double>();
  }
  for (const json& q : j.value("sigma_px", json::array())) {
    if (!q.is_array() || q.size() != 2 || !q[0].is_number_integer() || !q[1].is_number()) {
      return fail("sigma_px entries must be [frame, sigma]");
    }
    out.sigma_px[q[0].get<int>()] = q[1].get<double>();
  }
  for (const json& r : j.value("disabled", json::array())) {
    if (!r.is_array() || r.size() != 2 || !r[0].is_number_integer() || !r[1].is_number_integer()) {
      return fail("disabled ranges must be [first, last]");
    }
    out.disable(FrameRange{.first = r[0].get<int>(), .last = r[1].get<int>()});
  }
  for (const json& r : j.value("forced_disabled", json::array())) {
    if (!r.is_array() || r.size() != 2 || !r[0].is_number_integer() || !r[1].is_number_integer()) {
      return fail("forced disabled ranges must be [first, last]");
    }
    out.force_disable(FrameRange{.first = r[0].get<int>(), .last = r[1].get<int>()});
  }
  for (const json& r : j.value("forced_enabled", json::array())) {
    if (!r.is_array() || r.size() != 2 || !r[0].is_number_integer() || !r[1].is_number_integer()) {
      return fail("forced enabled ranges must be [first, last]");
    }
    out.force_enable(FrameRange{.first = r[0].get<int>(), .last = r[1].get<int>()});
  }
  for (const json& kb : j.value("key_boxes", json::array())) {
    KeyBoxes boxes;
    if (!kb.is_object() || !kb.contains("frame") || !kb["frame"].is_number_integer() || !kb.contains("pattern") ||
        !kb.contains("search") || !region_from_json(kb["pattern"], boxes.pattern) ||
        !region_from_json(kb["search"], boxes.search)) {
      return fail("key_boxes entries need a frame and positive pattern and search boxes");
    }
    out.key_boxes_[kb["frame"].get<int>()] = boxes;
  }
  for (const json& s : j.value("samples", json::array())) {
    if (!s.is_array() || s.size() != 4 || !s[0].is_number_integer() || !s[1].is_number() ||
        !s[2].is_number() || !s[3].is_string()) {
      return fail("samples must be [frame, u, v, state]");
    }
    const std::string text = s[3].get<std::string>();
    // An iterator, not a pointer: std::array's iterators are class types on MSVC.
    const auto state =
        std::find_if(kStates.begin(), kStates.end(),
                     [&](TrackerState candidate) { return text == to_string(candidate); });
    if (state == kStates.end()) {
      return fail("unknown sample state \"" + text + "\"");
    }
    const Vec2 position(s[1].get<double>(), s[2].get<double>());
    if (!std::isfinite(position.x()) || !std::isfinite(position.y())) {
      return fail("sample positions must be finite");
    }
    // Stored as written: loading must not replay edits and invalidate anything.
    out.samples_[s[0].get<int>()] = TrackerSample{.position = position, .state = *state};
  }
  return out;
}

}  // namespace librecam
