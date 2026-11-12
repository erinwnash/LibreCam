#include "librecam/path_filter.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <map>

namespace librecam {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Low-pass one channel: odd-reflection padding, DFT, Gaussian response, inverse DFT.
std::vector<double> lowpass(const std::vector<double>& x, double strength) {
  const std::size_t n = x.size();
  if (strength <= 0.0 || n < 4) {
    return x;
  }
  const std::size_t total = 3 * n;
  std::vector<double> padded(total);
  for (std::size_t i = 0; i < n; ++i) {
    padded[n + i] = x[i];
    padded[n - 1 - i] = 2.0 * x.front() - x[std::min(i + 1, n - 1)];
    padded[2 * n + i] = 2.0 * x.back() - x[n - 1 - std::min(i + 1, n - 1)];
  }
  // Cut-off in cycles per frame: Nyquist at strength 0, one cycle over the shot at strength 1.
  const double cutoff =
      std::max((1.0 - std::min(strength, 1.0)) * 0.5, 1.0 / static_cast<double>(n));
  std::vector<std::complex<double>> spectrum(total);
  for (std::size_t k = 0; k < total; ++k) {
    std::complex<double> sum = 0.0;
    for (std::size_t t = 0; t < total; ++t) {
      sum += padded[t] * std::polar(1.0, -2.0 * kPi * static_cast<double>(k * t % total) /
                                             static_cast<double>(total));
    }
    const double frequency =
        static_cast<double>(std::min(k, total - k)) / static_cast<double>(total);
    spectrum[k] = sum * std::exp(-std::pow(frequency / cutoff, 2) * std::log(2.0));
  }
  std::vector<double> out(n);
  for (std::size_t t = 0; t < n; ++t) {
    std::complex<double> sum = 0.0;
    const std::size_t index = n + t;
    for (std::size_t k = 0; k < total; ++k) {
      sum += spectrum[k] * std::polar(1.0, 2.0 * kPi * static_cast<double>(k * index % total) /
                                               static_cast<double>(total));
    }
    out[t] = sum.real() / static_cast<double>(total);
  }
  return out;
}

}  // namespace

FilteredPath filter_path(const std::vector<int>& frames, const std::vector<Sophus::SE3d>& cameras,
                         const ZoomCurve& zoom, const PathFilterStrengths& strengths,
                         const DeviationBudget& budget) {
  FilteredPath out;
  out.cameras = cameras;
  out.zoom = zoom;
  const std::size_t n = cameras.size();
  if (n == 0 || frames.size() != n) {
    return out;
  }
  if (strengths.position > 0.0) {
    std::vector<std::vector<double>> channel(3, std::vector<double>(n));
    for (std::size_t i = 0; i < n; ++i) {
      const Vec3 c = cameras[i].inverse().translation();
      for (int a = 0; a < 3; ++a) {
        channel[static_cast<std::size_t>(a)][i] = c(a);
      }
    }
    for (auto& c : channel) {
      c = lowpass(c, strengths.position);
    }
    for (std::size_t i = 0; i < n; ++i) {
      const Vec3 centre(channel[0][i], channel[1][i], channel[2][i]);
      out.cameras[i] = Sophus::SE3d(cameras[i].so3(), -(cameras[i].so3() * centre));
    }
  }
  if (strengths.orientation > 0.0) {
    // Filter the rotation vectors about the middle orientation, then rotate back.
    const Sophus::SO3d reference = cameras[n / 2].so3();
    std::vector<std::vector<double>> channel(3, std::vector<double>(n));
    for (std::size_t i = 0; i < n; ++i) {
      const Vec3 v = (reference.inverse() * cameras[i].so3()).log();
      for (int a = 0; a < 3; ++a) {
        channel[static_cast<std::size_t>(a)][i] = v(a);
      }
    }
    for (auto& c : channel) {
      c = lowpass(c, strengths.orientation);
    }
    for (std::size_t i = 0; i < n; ++i) {
      const Vec3 centre = out.cameras[i].inverse().translation();
      const Sophus::SO3d rotation =
          reference * Sophus::SO3d::exp(Vec3(channel[0][i], channel[1][i], channel[2][i]));
      out.cameras[i] = Sophus::SE3d(rotation, -(rotation * centre));
    }
  }
  if (strengths.zoom > 0.0 && !zoom.focal.empty()) {
    out.zoom.focal = lowpass(zoom.focal, strengths.zoom);
  }

  out.deviation = path_deviation(cameras, out.cameras);
  Vec3 low = cameras.front().inverse().translation();
  Vec3 high = low;
  for (const Sophus::SE3d& c : cameras) {
    low = low.cwiseMin(c.inverse().translation());
    high = high.cwiseMax(c.inverse().translation());
  }
  const double extent = (high - low).maxCoeff();
  out.oversmoothed = out.deviation.position_max > budget.position_fraction_of_extent * extent ||
                     out.deviation.rotation_max_degrees > budget.rotation_degrees;
  return out;
}

std::vector<int> select_stabilising_points(const Project& shot, int count) {
  std::map<int, Sophus::SE3d> camera;
  for (const FramePose& p : shot.poses) {
    camera[p.frame] = p.camera_from_world;
  }
  std::map<int, Vec3> point;
  for (const PointEntry& p : shot.points) {
    point[p.track_id] = p.position;
  }
  if (camera.empty()) {
    return {};
  }
  const Intrinsics k{shot.camera.fx, shot.camera.fy, shot.camera.cx, shot.camera.cy};
  const int middle =
      std::next(camera.begin(), static_cast<std::ptrdiff_t>(camera.size() / 2))->first;

  struct Candidate {
    int id;
    double score;
    Vec2 where;
  };
  std::vector<Candidate> candidates;
  for (const Track& t : shot.tracks) {
    const auto x = point.find(t.id);
    if (x == point.end() || t.observations.size() < 3) {
      continue;
    }
    double sum = 0.0;
    int used = 0;
    std::optional<Vec2> at_middle;
    for (const Observation& o : t.observations) {
      const auto c = camera.find(o.frame);
      if (c == camera.end()) {
        continue;
      }
      const auto uv = project(Pose{c->second}, k, x->second);
      if (uv) {
        sum += (*uv - o.uv).squaredNorm();
        ++used;
      }
      if (o.frame == middle) {
        at_middle = o.uv;
      }
    }
    if (used < 3 || !at_middle) {
      continue;
    }
    const double rms = std::sqrt(sum / used);
    candidates.push_back({t.id, static_cast<double>(used) / (1.0 + rms), *at_middle});
  }
  std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
    return a.score != b.score ? a.score > b.score : a.id < b.id;
  });
  // The best half by quality, then farthest-point sampling in the image for spread.
  candidates.resize(std::max<std::size_t>(
      candidates.size() / 2, std::min(candidates.size(), static_cast<std::size_t>(count))));
  std::vector<int> chosen;
  std::vector<Vec2> where;
  while (static_cast<int>(chosen.size()) < count && chosen.size() < candidates.size()) {
    std::size_t best = candidates.size();
    double best_distance = -1.0;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
      if (std::find(chosen.begin(), chosen.end(), candidates[i].id) != chosen.end()) {
        continue;
      }
      double nearest = 1e30;
      for (const Vec2& w : where) {
        nearest = std::min(nearest, (candidates[i].where - w).norm());
      }
      if (where.empty()) {
        nearest = candidates[i].score;  // First pick: the best-fitted track.
      }
      if (nearest > best_distance) {
        best_distance = nearest;
        best = i;
      }
    }
    if (best == candidates.size()) {
      break;
    }
    chosen.push_back(candidates[best].id);
    where.push_back(candidates[best].where);
  }
  return chosen;
}

}  // namespace librecam
