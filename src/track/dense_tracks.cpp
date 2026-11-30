#include "librecam/track/dense_tracks.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <nlohmann/json.hpp>
#include <string>

namespace librecam::track {

std::string dense_request(const DenseRequest& request) {
  const nlohmann::json j = {
      {"version", kDenseProtocolVersion},
      {"width", request.width},
      {"height", request.height},
      {"frames", request.frames},
      {"target", request.target},
      {"min_distance_px", request.min_distance_px},
      {"min_certainty", request.min_certainty},
      {"fb_px", request.fb_px},
      {"setting", request.setting},
      {"min_track_length", request.min_track_length},
  };
  return j.dump() + "\n";
}

std::pair<float, float> matcher_levels(const GrayImage& reference) {
  std::vector<float> values;
  values.reserve(reference.pixels.size());
  for (const float v : reference.pixels) {
    if (std::isfinite(v)) {
      values.push_back(v);
    }
  }
  if (values.empty()) {
    return {0.0F, 1.0F};
  }
  const auto at = [&](double q) {
    const auto k = static_cast<std::size_t>(q * static_cast<double>(values.size() - 1));
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(k), values.end());
    return values[k];
  };
  const float lo = at(0.005);
  float hi = at(0.995);
  if (!(hi > lo)) {
    hi = lo + 1.0F;
  }
  return {lo, hi};
}

std::vector<unsigned char> matcher_bytes(const GrayImage& image, float lo, float hi) {
  std::vector<unsigned char> out(image.pixels.size());
  const float scale = 255.0F / std::max(hi - lo, 1e-12F);
  for (std::size_t i = 0; i < image.pixels.size(); ++i) {
    const float v = image.pixels[i];
    const float s = std::isfinite(v) ? std::clamp((v - lo) * scale, 0.0F, 255.0F) : 0.0F;
    out[i] = static_cast<unsigned char>(std::lround(s));
  }
  return out;
}

namespace {

Result<DenseTrack> parse_track(const nlohmann::json& j) {
  if (!j.is_array()) {
    return Error{"dense matcher: a track is not a list"};
  }
  DenseTrack track;
  track.points.reserve(j.size());
  for (const nlohmann::json& p : j) {
    if (!p.is_array() || p.size() != 4 || !p[0].is_number_integer() || !p[1].is_number() || !p[2].is_number() ||
        !p[3].is_number()) {
      return Error{"dense matcher: a point is not [frame, x, y, certainty]"};
    }
    DensePoint point{p[0].get<int>(), Vec2(p[1].get<double>(), p[2].get<double>()), p[3].get<double>()};
    if (!std::isfinite(point.position.x()) || !std::isfinite(point.position.y())) {
      return Error{"dense matcher: a point is not finite"};
    }
    if (!track.points.empty() && point.frame <= track.points.back().frame) {
      return Error{"dense matcher: a track's frames do not increase"};
    }
    track.points.push_back(point);
  }
  return track;
}

}  // namespace

Result<DenseEvent> parse_dense_event(std::string_view line) {
  const nlohmann::json j = nlohmann::json::parse(line, nullptr, false);
  if (j.is_discarded() || !j.is_object() || !j.contains("event") || !j["event"].is_string()) {
    return Error{"dense matcher: unreadable line: " + std::string(line.substr(0, 200))};
  }
  const std::string kind = j["event"].get<std::string>();
  DenseEvent event;
  const auto text = [&](const char* key) {
    return j.contains(key) && j[key].is_string() ? j[key].get<std::string>() : std::string();
  };
  const auto number = [&](const char* key) {
    return j.contains(key) && j[key].is_number_integer() ? j[key].get<int>() : 0;
  };
  if (kind == "ready") {
    event.kind = DenseEvent::Kind::kReady;
    event.message = text("device");
  } else if (kind == "progress") {
    event.kind = DenseEvent::Kind::kProgress;
    event.done = number("done");
    event.total = number("total");
    event.live = number("live");
  } else if (kind == "error") {
    event.kind = DenseEvent::Kind::kError;
    event.message = text("message");
  } else if (kind == "tracks") {
    event.kind = DenseEvent::Kind::kTracks;
    if (!j.contains("tracks") || !j["tracks"].is_array()) {
      return Error{"dense matcher: tracks missing"};
    }
    for (const nlohmann::json& t : j["tracks"]) {
      auto track = parse_track(t);
      if (!track.ok()) {
        return track.error();
      }
      event.tracks.push_back(std::move(track.value()));
    }
  } else {
    return Error{"dense matcher: unknown event '" + kind + "'"};
  }
  return event;
}

std::vector<Tracker> dense_trackers(std::span<const DenseTrack> tracks, int first_id, int min_track_length,
                                    int point_group) {
  std::vector<Tracker> out;
  int id = first_id;
  const auto shortest = static_cast<std::size_t>(std::max(2, min_track_length));
  for (const DenseTrack& track : tracks) {
    if (track.points.size() < shortest) {
      continue;
    }
    Tracker t;
    t.id = id++;
    t.name = "RoMaV2 " + std::to_string(t.id);
    t.point_group = point_group;
    t.set_start(track.points.front().frame, track.points.front().position);
    t.set_end(track.points.back().frame, track.points.back().position);
    for (std::size_t i = 1; i + 1 < track.points.size(); ++i) {
      (void)t.set_tracked(track.points[i].frame, track.points[i].position);
    }
    for (const DensePoint& p : track.points) {
      t.quality[p.frame] = std::clamp(p.certainty, 0.0, 1.0);
    }
    out.push_back(std::move(t));
  }
  return out;
}

}  // namespace librecam::track
