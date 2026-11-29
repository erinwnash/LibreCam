#include "librecam/untrackable.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>

namespace librecam {

std::vector<FrameSpan> normalised_spans(std::vector<FrameSpan> spans) {
  std::erase_if(spans, [](const FrameSpan& s) { return s.last < s.first; });
  std::sort(spans.begin(), spans.end(), [](const FrameSpan& a, const FrameSpan& b) { return a.first < b.first; });
  std::vector<FrameSpan> out;
  for (const FrameSpan& s : spans) {
    if (!out.empty() && s.first <= out.back().last + 1) {
      out.back().last = std::max(out.back().last, s.last);
    } else {
      out.push_back(s);
    }
  }
  return out;
}

bool in_spans(const std::vector<FrameSpan>& spans, int frame) {
  return std::any_of(spans.begin(), spans.end(), [frame](const FrameSpan& s) { return s.contains(frame); });
}

Project without_spans(const Project& project, const std::vector<FrameSpan>& spans) {
  Project out = project;
  if (spans.empty()) {
    return out;
  }
  for (Track& t : out.tracks) {
    std::erase_if(t.observations, [&](const Observation& o) { return in_spans(spans, o.frame); });
  }
  std::erase_if(out.poses, [&](const FramePose& p) { return in_spans(spans, p.frame); });
  return out;
}

void restore_span_observations(Project& solved, const Project& original, const std::vector<FrameSpan>& spans) {
  if (spans.empty()) {
    return;
  }
  std::map<int, const Track*> by_id;
  for (const Track& t : original.tracks) {
    by_id[t.id] = &t;
  }
  for (Track& t : solved.tracks) {
    const auto it = by_id.find(t.id);
    if (it == by_id.end()) {
      continue;
    }
    bool added = false;
    for (const Observation& o : it->second->observations) {
      if (in_spans(spans, o.frame)) {
        t.observations.push_back(o);
        added = true;
      }
    }
    if (added) {
      std::sort(t.observations.begin(), t.observations.end(),
                [](const Observation& a, const Observation& b) { return a.frame < b.frame; });
    }
  }
}

namespace {

struct WorldCamera {
  Vec3 centre;
  Sophus::SO3d rotation;  ///< world_from_camera
};

WorldCamera world_of(const Sophus::SE3d& camera_from_world) {
  const Sophus::SE3d w = camera_from_world.inverse();
  return {w.translation(), w.so3()};
}

Sophus::SE3d camera_from(const Vec3& centre, const Sophus::SO3d& rotation) {
  return Sophus::SE3d(rotation, centre).inverse();
}

/// The motion per frame at a solved frame `at`, from the nearest solved frame on the far side of it (away from the
/// span), within a few frames: centre speed and the rotation's speed in its own frame. Nothing when there is no such
/// frame.
struct Motion {
  Vec3 velocity = Vec3::Zero();
  Vec3 spin = Vec3::Zero();  ///< so(3) per frame, in the camera's own frame
};

std::optional<Motion> motion_at(const std::map<int, WorldCamera>& solved, int at, int direction) {
  constexpr int kReach = 5;
  const WorldCamera& here = solved.at(at);
  for (int step = 1; step <= kReach; ++step) {
    const auto other = solved.find(at - direction * step);
    if (other == solved.end()) {
      continue;
    }
    // From the earlier frame to the later one, per frame.
    const int from_frame = direction > 0 ? other->first : at;
    const int to_frame = direction > 0 ? at : other->first;
    const WorldCamera& a = direction > 0 ? other->second : here;
    const WorldCamera& b = direction > 0 ? here : other->second;
    const double frames = static_cast<double>(to_frame - from_frame);
    Motion m;
    m.velocity = (b.centre - a.centre) / frames;
    m.spin = (a.rotation.inverse() * b.rotation).log() / frames;
    return m;
  }
  return std::nullopt;
}

}  // namespace

std::vector<int> interpolate_span_poses(std::vector<FramePose>& poses, const std::vector<FrameSpan>& raw_spans) {
  const std::vector<FrameSpan> spans = normalised_spans(raw_spans);
  std::erase_if(poses, [&](const FramePose& p) { return in_spans(spans, p.frame); });
  std::map<int, WorldCamera> solved;
  for (const FramePose& p : poses) {
    solved[p.frame] = world_of(p.camera_from_world);
  }
  std::vector<int> filled;
  if (solved.empty()) {
    return filled;
  }
  for (const FrameSpan& span : spans) {
    // The nearest solved frames either side.
    const auto after = solved.upper_bound(span.last);
    const auto before_it = solved.lower_bound(span.first);
    std::optional<int> a;
    std::optional<int> b;
    if (before_it != solved.begin()) {
      a = std::prev(before_it)->first;
    }
    if (after != solved.end()) {
      b = after->first;
    }
    if (!a && !b) {
      continue;
    }
    for (int f = span.first; f <= span.last; ++f) {
      Vec3 centre;
      Sophus::SO3d rotation;
      if (a && b) {
        const WorldCamera& ca = solved.at(*a);
        const WorldCamera& cb = solved.at(*b);
        const double length = static_cast<double>(*b - *a);
        const double t = static_cast<double>(f - *a) / length;
        // Speeds either side; where a side has only the one frame, the straight line across the span instead.
        const Vec3 straight = (cb.centre - ca.centre) / length;
        const Vec3 turn = (ca.rotation.inverse() * cb.rotation).log();
        const auto ma = motion_at(solved, *a, +1);
        const auto mb = motion_at(solved, *b, -1);
        const Vec3 va = ma ? ma->velocity : straight;
        const Vec3 vb = mb ? mb->velocity : straight;
        const Vec3 wa = ma ? ma->spin : turn / length;
        const Vec3 wb = mb ? mb->spin : turn / length;
        // Cubic Hermite: leaves a with its speed, arrives at b with its speed.
        const double t2 = t * t;
        const double t3 = t2 * t;
        const double h10 = t3 - 2 * t2 + t;
        const double h01 = -2 * t3 + 3 * t2;
        const double h11 = t3 - t2;
        const double h00 = 1.0 - h01;
        centre = h00 * ca.centre + h10 * length * va + h01 * cb.centre + h11 * length * vb;
        // The rotation the same way, as a turn away from a's (the spins are small, so in a's frame is close enough).
        const Vec3 r = h10 * length * wa + h01 * turn + h11 * length * wb;
        rotation = ca.rotation * Sophus::SO3d::exp(r);
      } else {
        // At the start or the end of the shot: the nearest solved motion, held at constant speed.
        const int at = a ? *a : *b;
        const WorldCamera& c = solved.at(at);
        const auto m = motion_at(solved, at, a ? +1 : -1);
        const double frames = static_cast<double>(f - at);
        centre = c.centre + (m ? m->velocity : Vec3::Zero()) * frames;
        rotation = c.rotation * Sophus::SO3d::exp((m ? m->spin : Vec3::Zero()) * frames);
      }
      poses.push_back(FramePose{f, camera_from(centre, rotation)});
      filled.push_back(f);
    }
  }
  std::sort(poses.begin(), poses.end(), [](const FramePose& x, const FramePose& y) { return x.frame < y.frame; });
  return filled;
}

}  // namespace librecam
