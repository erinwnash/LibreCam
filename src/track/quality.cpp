#include "librecam/track/quality.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace librecam::track {

namespace {

double half_at(double value, double scale) {
  if (scale <= 0.0) {
    return value > 0.0 ? 0.0 : 1.0;
  }
  const double ratio = value / scale;
  return 1.0 / (1.0 + ratio * ratio);
}

double median(std::vector<double> values) {
  if (values.empty()) {
    return 0.0;
  }
  const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

}  // namespace

std::vector<FrameQuality> score_track(std::span<const FrameMeasure> measures,
                                      const QualityOptions& options) {
  const std::size_t n = measures.size();
  // Distance of each position from the midpoint of its neighbours; -1 where a neighbour is
  // missing.
  std::vector<double> off_line(n, -1.0);
  std::vector<double> known;
  for (std::size_t i = 1; i + 1 < n; ++i) {
    if (measures[i - 1].frame + 1 == measures[i].frame &&
        measures[i].frame + 1 == measures[i + 1].frame) {
      off_line[i] =
          (measures[i].position - 0.5 * (measures[i - 1].position + measures[i + 1].position))
              .norm();
      known.push_back(off_line[i]);
    }
  }
  const double allowance =
      std::max(options.jump_sigmas * 1.4826 * median(std::move(known)), options.min_jump_px);

  std::vector<FrameQuality> out;
  out.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    const FrameMeasure& m = measures[i];
    FrameQuality q;
    q.frame = m.frame;
    if (m.correlation) {
      const double span = 1.0 - options.correlation_floor;
      q.correlation =
          span > 0.0 ? std::clamp((*m.correlation - options.correlation_floor) / span, 0.0, 1.0)
                     : (*m.correlation >= 1.0 ? 1.0 : 0.0);
    }
    if (m.forward_backward_px) {
      q.forward_backward = half_at(*m.forward_backward_px, options.forward_backward_scale_px);
    }
    if (m.residual_px) {
      q.residual = half_at(*m.residual_px, options.residual_scale_px);
    }
    if (off_line[i] >= 0.0) {
      q.motion = half_at(off_line[i], allowance);
    }
    q.score = q.correlation * q.forward_backward * q.residual * q.motion;
    q.flagged = q.score < options.flag_below;
    out.push_back(q);
  }
  return out;
}

std::map<int, double> solved_residuals(const Project& project, int track_id) {
  std::map<int, double> out;
  const auto point = std::find_if(project.points.begin(), project.points.end(),
                                  [&](const PointEntry& p) { return p.track_id == track_id; });
  const auto track = std::find_if(project.tracks.begin(), project.tracks.end(),
                                  [&](const Track& t) { return t.id == track_id; });
  if (point == project.points.end() || track == project.tracks.end()) {
    return out;
  }
  for (const Observation& observation : track->observations) {
    const auto pose =
        std::find_if(project.poses.begin(), project.poses.end(),
                     [&](const FramePose& p) { return p.frame == observation.frame; });
    if (pose == project.poses.end()) {
      continue;
    }
    const Vec3 p = pose->camera_from_world * point->position;
    if (p.z() <= 0.0) {
      continue;
    }
    const Vec2 projected(project.camera.fx * p.x() / p.z() + project.camera.cx,
                         project.camera.fy * p.y() / p.z() + project.camera.cy);
    out[observation.frame] = (projected - observation.uv).norm();
  }
  return out;
}

void store_quality(Tracker& tracker, std::span<const FrameQuality> quality) {
  tracker.quality.clear();
  for (const FrameQuality& q : quality) {
    tracker.quality[q.frame] = q.score;
  }
}

}  // namespace librecam::track
