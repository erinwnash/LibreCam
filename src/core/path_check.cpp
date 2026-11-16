#include "librecam/path_check.hpp"

#include <algorithm>
#include <cmath>

namespace librecam {

namespace {

constexpr double kDegrees = 57.29577951308232;

double median_of(std::vector<double> v) {
  if (v.empty()) {
    return 0.0;
  }
  const std::size_t mid = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(mid), v.end());
  return v[mid];
}

double percentile_of(std::vector<double> v, double p) {
  if (v.empty()) {
    return 0.0;
  }
  std::sort(v.begin(), v.end());
  return v[static_cast<std::size_t>(p * static_cast<double>(v.size() - 1))];
}

double rotation_step_degrees(const Sophus::SE3d& a, const Sophus::SE3d& b) {
  return (a.so3().inverse() * b.so3()).log().norm() * kDegrees;
}

}  // namespace

std::set<int> PathFaults::frames() const {
  std::set<int> out(bumps.begin(), bumps.end());
  out.insert(flips.begin(), flips.end());
  return out;
}

PathFaults check_camera_path(const Project& project, const PathCheckOptions& options) {
  PathFaults out;
  std::vector<const FramePose*> poses;
  for (const FramePose& p : project.poses) {
    poses.push_back(&p);
  }
  std::sort(poses.begin(), poses.end(),
            [](const FramePose* a, const FramePose* b) { return a->frame < b->frame; });
  const int n = static_cast<int>(poses.size());
  if (n < 5) {
    return out;
  }
  std::vector<Vec3> centres;
  for (const FramePose* p : poses) {
    centres.push_back(p->camera_from_world.inverse().translation());
  }

  // ---- Flips: rotation. The path is cut where the rotation jumps; the longest stretch is taken as
  // right and the others are faulty. (A single odd frame is a stretch of one.)
  std::vector<double> turns;
  for (int i = 1; i < n; ++i) {
    turns.push_back(rotation_step_degrees(poses[static_cast<std::size_t>(i - 1)]->camera_from_world,
                                          poses[static_cast<std::size_t>(i)]->camera_from_world));
  }
  const double flip_limit = std::max(options.flip_degrees, options.flip_factor * median_of(turns));
  std::vector<std::pair<int, int>> stretches;  // [first, last] index, inclusive
  int start = 0;
  for (int i = 1; i < n; ++i) {
    if (turns[static_cast<std::size_t>(i - 1)] > flip_limit) {
      stretches.emplace_back(start, i - 1);
      start = i;
    }
  }
  stretches.emplace_back(start, n - 1);
  std::vector<bool> flipped(static_cast<std::size_t>(n), false);
  if (stretches.size() > 1) {
    std::size_t longest = 0;
    for (std::size_t s = 1; s < stretches.size(); ++s) {
      if (stretches[s].second - stretches[s].first > stretches[longest].second - stretches[longest].first) {
        longest = s;
      }
    }
    // From the longest stretch outwards, a stretch is right when it rejoins the nearest trusted frame
    // smoothly (a lone flipped frame between two good stretches does not spoil the far one).
    const auto joins = [&](int good_index, int index) {
      return rotation_step_degrees(poses[static_cast<std::size_t>(good_index)]->camera_from_world,
                                   poses[static_cast<std::size_t>(index)]->camera_from_world) <=
             flip_limit * static_cast<double>(std::abs(index - good_index));
    };
    int trusted = stretches[longest].first;  // the trusted frame nearest on the left
    for (std::size_t s = longest; s-- > 0;) {
      const int edge = stretches[s].second;
      if (joins(trusted, edge)) {
        trusted = stretches[s].first;
      } else {
        for (int i = stretches[s].first; i <= stretches[s].second; ++i) {
          flipped[static_cast<std::size_t>(i)] = true;
        }
      }
    }
    trusted = stretches[longest].second;  // and on the right
    for (std::size_t s = longest + 1; s < stretches.size(); ++s) {
      const int edge = stretches[s].first;
      if (joins(trusted, edge)) {
        trusted = stretches[s].second;
      } else {
        for (int i = stretches[s].first; i <= stretches[s].second; ++i) {
          flipped[static_cast<std::size_t>(i)] = true;
        }
      }
    }
  }

  // ---- Bumps: position, measured against the frames that are not flipped.
  Vec3 middle = Vec3::Zero();
  for (int axis = 0; axis < 3; ++axis) {
    std::vector<double> v;
    for (const Vec3& c : centres) {
      v.push_back(c[axis]);
    }
    middle[axis] = median_of(v);
  }
  std::vector<double> distances;
  for (const Vec3& c : centres) {
    distances.push_back((c - middle).norm());
  }
  out.extent = percentile_of(distances, 0.9);

  std::vector<double> deviation(static_cast<std::size_t>(n), 0.0);
  for (int i = 0; i < n; ++i) {
    std::vector<double> near[3];
    for (int j = std::max(0, i - options.window); j <= std::min(n - 1, i + options.window); ++j) {
      if (j == i || flipped[static_cast<std::size_t>(j)]) {
        continue;
      }
      for (int axis = 0; axis < 3; ++axis) {
        near[axis].push_back(centres[static_cast<std::size_t>(j)][axis]);
      }
    }
    if (near[0].size() < 2) {
      continue;
    }
    const Vec3 expected(median_of(near[0]), median_of(near[1]), median_of(near[2]));
    deviation[static_cast<std::size_t>(i)] = (centres[static_cast<std::size_t>(i)] - expected).norm();
  }
  const double bump_limit = std::max(
      {options.bump_factor * median_of(deviation), options.bump_extent_fraction * out.extent, 1e-12});

  for (int i = 0; i < n; ++i) {
    const int frame = poses[static_cast<std::size_t>(i)]->frame;
    if (flipped[static_cast<std::size_t>(i)]) {
      out.flips.push_back(frame);
    } else if (deviation[static_cast<std::size_t>(i)] > bump_limit) {
      out.bumps.push_back(frame);
    }
  }
  return out;
}

}  // namespace librecam
