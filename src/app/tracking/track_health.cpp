#include "tracking/track_health.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <numeric>

namespace librecam {

namespace {

int hex_digit_val(char c) noexcept {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

int read_hex_byte(const char* p, int offset) noexcept {
  const int a = hex_digit_val(p[offset]);
  const int b = hex_digit_val(p[offset + 1]);
  if (a < 0 || b < 0) return -1;
  return a * 16 + b;
}

double srgb_to_linear(double c) noexcept {
  return c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4);
}

double linear_to_srgb(double c) noexcept {
  const double clamped = std::clamp(c, 0.0, 1.0);
  return clamped <= 0.0031308 ? clamped * 12.92 : 1.055 * std::pow(clamped, 1.0 / 2.4) - 0.055;
}

}  // namespace

HealthState health_state_from_token(std::string_view token) noexcept {
  if (token == "tracked") return HealthState::kTracked;
  if (token == "warning") return HealthState::kWarning;
  if (token == "error" || token == "failed") return HealthState::kFailed;
  return HealthState::kIdle;
}

HealthState health_state_from_score(double score, const HealthThresholds& thresholds) noexcept {
  if (score >= thresholds.good_threshold) return HealthState::kTracked;
  if (score >= thresholds.warning_threshold) return HealthState::kWarning;
  return HealthState::kFailed;
}

FrameHealthInfo get_frame_health(const Tracker& tracker, int frame,
                                 const HealthThresholds& thresholds) {
  FrameHealthInfo info;
  info.frame = frame;

  const auto sample_opt = tracker.sample(frame);
  if (!sample_opt.has_value()) {
    info.state = HealthState::kIdle;
    info.color_hex = health_color_hex(info.state);
    info.token = health_token_name(info.state);
    info.is_usable = false;
    info.is_key = false;
    return info;
  }

  const auto& sample = *sample_opt;
  info.is_usable = tracker.usable(frame);
  info.is_key = (sample.state == TrackerState::kUserKey || sample.state == TrackerState::kStart ||
                 sample.state == TrackerState::kEnd);

  if (tracker.is_forced_disabled(frame) || !tracker.is_enabled(frame)) {
    info.state = HealthState::kIdle;
  } else if (sample.state == TrackerState::kInvalid) {
    info.state = HealthState::kFailed;
  } else {
    const auto it = tracker.quality.find(frame);
    if (it != tracker.quality.end()) {
      info.score = it->second;
      info.state = health_state_from_score(it->second, thresholds);
    } else {
      if (sample.state == TrackerState::kInterpolated) {
        info.state = HealthState::kWarning;
      } else {
        info.state = HealthState::kTracked;
      }
    }
  }

  info.color_hex = health_color_hex(info.state);
  info.token = health_token_name(info.state);
  return info;
}

HealthState evaluate_frame_health(const Tracker& tracker, int frame,
                                  const HealthThresholds& thresholds) {
  return get_frame_health(tracker, frame, thresholds).state;
}

TrackerHealthSummary evaluate_tracker_health(const Tracker& tracker,
                                             const HealthThresholds& thresholds) {
  TrackerHealthSummary summary;
  summary.tracker_id = tracker.id;
  summary.name = tracker.name;

  if (tracker.samples().empty()) {
    summary.overall_state = HealthState::kIdle;
    summary.color_hex = health_color_hex(summary.overall_state);
    summary.token = health_token_name(summary.overall_state);
    return summary;
  }

  summary.total_frames = tracker.samples().size();
  double quality_sum = 0.0;

  for (const auto& [frame, sample] : tracker.samples()) {
    const auto it = tracker.quality.find(frame);
    if (it != tracker.quality.end()) {
      const double q = it->second;
      quality_sum += q;
      summary.min_quality = std::min(summary.min_quality, q);
      summary.max_quality = std::max(summary.max_quality, q);
      ++summary.scored_frames;
      if (q >= thresholds.good_threshold) {
        ++summary.good_frames;
      } else if (q >= thresholds.warning_threshold) {
        ++summary.warning_frames;
      } else {
        ++summary.failed_frames;
      }
    } else {
      ++summary.unscored_frames;
    }
  }

  if (summary.scored_frames > 0) {
    summary.average_quality = quality_sum / static_cast<double>(summary.scored_frames);
    if (summary.failed_frames > 0 || summary.average_quality < thresholds.warning_threshold) {
      summary.overall_state = HealthState::kFailed;
    } else if (summary.warning_frames > 0 || summary.average_quality < thresholds.good_threshold) {
      summary.overall_state = HealthState::kWarning;
    } else {
      summary.overall_state = HealthState::kTracked;
    }
  } else {
    summary.min_quality = 0.0;
    summary.max_quality = 0.0;
    summary.overall_state = HealthState::kIdle;
  }

  summary.color_hex = health_color_hex(summary.overall_state);
  summary.token = health_token_name(summary.overall_state);
  return summary;
}

std::vector<LibreCam::TrackerMark> build_health_tracker_marks(const std::vector<Tracker>& trackers,
                                                              int frame,
                                                              const HealthThresholds& thresholds) {
  std::vector<LibreCam::TrackerMark> out;
  out.reserve(trackers.size());

  for (const auto& t : trackers) {
    const auto sample = t.sample(frame);
    if (sample.has_value()) {
      const FrameHealthInfo health = get_frame_health(t, frame, thresholds);
      LibreCam::TrackerMark mark{
          .id = std::to_string(t.id),
          .position = LibreCam::Point2{.x = sample->position.x(), .y = sample->position.y()},
          .patternHalf = t.pattern.half_width,
          .searchHalf = t.search.half_width,
          .state = health.token};
      out.push_back(std::move(mark));
    }
  }
  return out;
}

std::unique_ptr<LibreCam::Overlay> create_track_health_overlay(const std::vector<Tracker>& trackers,
                                                               int frame,
                                                               const HealthThresholds& thresholds) {
  return LibreCam::makeTrackerOverlay(build_health_tracker_marks(trackers, frame, thresholds));
}

std::vector<TimelineHealthInterval> compute_timeline_health_intervals(
    const Tracker& tracker, int first_frame, int last_frame, const HealthThresholds& thresholds) {
  std::vector<TimelineHealthInterval> intervals;
  if (first_frame > last_frame) return intervals;

  TimelineHealthInterval current;
  bool active = false;
  double score_sum = 0.0;
  int score_count = 0;

  for (int f = first_frame; f <= last_frame; ++f) {
    const FrameHealthInfo info = get_frame_health(tracker, f, thresholds);
    if (!active) {
      current.first = f;
      current.last = f;
      current.state = info.state;
      current.color_hex = info.color_hex;
      score_sum = info.score.value_or(0.0);
      score_count = info.score.has_value() ? 1 : 0;
      active = true;
    } else if (info.state == current.state) {
      current.last = f;
      if (info.score.has_value()) {
        score_sum += *info.score;
        ++score_count;
      }
    } else {
      current.average_score =
          score_count > 0 ? (score_sum / static_cast<double>(score_count)) : 0.0;
      intervals.push_back(current);
      current.first = f;
      current.last = f;
      current.state = info.state;
      current.color_hex = info.color_hex;
      score_sum = info.score.value_or(0.0);
      score_count = info.score.has_value() ? 1 : 0;
    }
  }

  if (active) {
    current.average_score = score_count > 0 ? (score_sum / static_cast<double>(score_count)) : 0.0;
    intervals.push_back(current);
  }

  return intervals;
}

RgbColor parse_hex_color(const char* hex) noexcept {
  if (!hex) return RgbColor{0.0, 0.0, 0.0};
  const char* p = hex;
  while (*p == '#') ++p;
  if (std::strlen(p) != 6) return RgbColor{0.0, 0.0, 0.0};

  const int r = read_hex_byte(p, 0);
  const int g = read_hex_byte(p, 2);
  const int b = read_hex_byte(p, 4);
  if (r < 0 || g < 0 || b < 0) return RgbColor{0.0, 0.0, 0.0};

  return RgbColor{static_cast<double>(r) / 255.0, static_cast<double>(g) / 255.0,
                  static_cast<double>(b) / 255.0};
}

RgbColor simulate_cvd(RgbColor rgb, CvdType type) noexcept {
  if (type == CvdType::kMonochrome) {
    const double lum = 0.2126 * srgb_to_linear(rgb.r) + 0.7152 * srgb_to_linear(rgb.g) +
                       0.0722 * srgb_to_linear(rgb.b);
    const double s = linear_to_srgb(lum);
    return RgbColor{s, s, s};
  }

  // Linear RGB
  const double r_lin = srgb_to_linear(rgb.r);
  const double g_lin = srgb_to_linear(rgb.g);
  const double b_lin = srgb_to_linear(rgb.b);

  // Linear RGB to LMS (Vienot et al. 1999)
  double l_val = 17.8824 * r_lin + 43.5161 * g_lin + 4.11935 * b_lin;
  double m_val = 3.45565 * r_lin + 27.1554 * g_lin + 3.86714 * b_lin;
  double s_val = 0.0299566 * r_lin + 0.184309 * g_lin + 1.46709 * b_lin;

  switch (type) {
    case CvdType::kProtanopia:
      l_val = 2.02344 * m_val - 2.52581 * s_val;
      break;
    case CvdType::kDeuteranopia:
      m_val = 0.494207 * l_val + 1.24827 * s_val;
      break;
    case CvdType::kTritanopia:
      s_val = -0.395913 * l_val + 0.801109 * m_val;
      break;
    case CvdType::kMonochrome:
      break;
  }

  // Inverse LMS to Linear RGB
  const double r_sim = 0.0809444479 * l_val - 0.130504409 * m_val + 0.116721066 * s_val;
  const double g_sim = -0.0102485335 * l_val + 0.0540193266 * m_val - 0.113614708 * s_val;
  const double b_sim = -0.000365296938 * l_val - 0.00412161469 * m_val + 0.693511405 * s_val;

  return RgbColor{linear_to_srgb(r_sim), linear_to_srgb(g_sim), linear_to_srgb(b_sim)};
}

double color_distance(RgbColor c1, RgbColor c2) noexcept {
  const double dr = c1.r - c2.r;
  const double dg = c1.g - c2.g;
  const double db = c1.b - c2.b;
  return std::sqrt(dr * dr + dg * dg + db * db);
}

bool check_color_blind_safety(const char* hex1, const char* hex2, CvdType type,
                              double min_distance) noexcept {
  const RgbColor c1 = parse_hex_color(hex1);
  const RgbColor c2 = parse_hex_color(hex2);
  const RgbColor sim1 = simulate_cvd(c1, type);
  const RgbColor sim2 = simulate_cvd(c2, type);
  return color_distance(sim1, sim2) >= min_distance;
}

}  // namespace librecam
