#pragma once

// Small deterministic synthetic scene for solver tests (not the file-based generator).

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>

#include "librecam/metrics.hpp"
#include "librecam/project.hpp"

namespace librecam::testing {

struct Scene {
  Truth truth;
  Project project;  ///< Observations and (perturbed) initial poses and points.
};

// Portable normal sampler (see src/validate/solvers.cpp for the reasoning).
class TestRng {
 public:
  explicit TestRng(std::uint64_t seed) : engine_(seed) {}
  double uniform01() {
    return (static_cast<double>(engine_() >> 11U) + 0.5) * (1.0 / 9007199254740992.0);
  }
  double uniform(double lo, double hi) {
    return lo + (hi - lo) * uniform01();
  }
  double normal() {
    const double u1 = uniform01();
    const double u2 = uniform01();
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * 3.14159265358979323846 * u2);
  }

 private:
  std::mt19937_64 engine_;
};

/// A dolly shot: `frames` cameras translating along x with slight yaw, `points` random points.
/// Observations carry Gaussian noise `noise_px`. Initial poses / points are the truth perturbed by
/// `pose_noise` (metres; rotation uses a tenth of it in radians) and `point_noise` (metres).
inline Scene make_scene(int frames, int points, double noise_px, double pose_noise,
                        double point_noise, std::uint64_t seed = 1, std::uint64_t noise_seed = 0,
                        double path_length = 3.0) {
  TestRng rng(seed);
  // Observation noise has its own stream so geometry can stay fixed while noise varies.
  TestRng noise_rng(noise_seed == 0 ? seed + 1000 : noise_seed);
  Scene s;
  s.truth.intrinsics = Intrinsics{1200.0, 1200.0, 960.0, 540.0};

  for (int i = 0; i < points; ++i) {
    s.truth.points[i] = Vec3(rng.uniform(-path_length / 2 - 1.5, path_length / 2 + 1.5),
                             rng.uniform(-2.0, 2.0), rng.uniform(5.0, 10.0));
  }
  for (int f = 0; f < frames; ++f) {
    const double u = static_cast<double>(f) / std::max(frames - 1, 1);
    const Vec3 center(-0.5 * path_length + path_length * u, 0.2 * std::sin(6.0 * u), 0.4 * u);
    const Sophus::SO3d rot = Sophus::SO3d::exp(
        Vec3(0.02 * std::sin(5.0 * u), 0.1 * std::sin(3.0 * u), 0.01 * std::cos(2.0 * u)));
    s.truth.poses[f] = Sophus::SE3d(rot, -(rot * center));
  }

  Project& p = s.project;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  p.camera.fx = s.truth.intrinsics.fx;
  p.camera.fy = s.truth.intrinsics.fy;
  p.camera.cx = s.truth.intrinsics.cx;
  p.camera.cy = s.truth.intrinsics.cy;
  p.camera.source = ParamSource::kEstimated;

  for (const auto& [frame, pose] : s.truth.poses) {
    const Vec3 dt(rng.normal(), rng.normal(), rng.normal());
    const Vec3 dr(rng.normal(), rng.normal(), rng.normal());
    const Sophus::SE3d perturbed(Sophus::SO3d::exp(0.1 * pose_noise * dr) * pose.so3(),
                                 pose.translation() + pose_noise * dt);
    p.poses.push_back(FramePose{frame, perturbed});
  }
  for (const auto& [id, x] : s.truth.points) {
    Track t;
    t.id = id;
    for (const auto& [frame, pose] : s.truth.poses) {
      const auto uv = project(Pose{pose}, s.truth.intrinsics, x);
      if (!uv || uv->x() < 0 || uv->x() >= 1920 || uv->y() < 0 || uv->y() >= 1080) {
        continue;
      }
      t.observations.push_back(
          Observation{frame, *uv + noise_px * Vec2(noise_rng.normal(), noise_rng.normal())});
    }
    if (t.observations.size() >= 2) {
      p.tracks.push_back(t);
      p.points.push_back(
          PointEntry{id, x + point_noise * Vec3(rng.normal(), rng.normal(), rng.normal())});
    }
  }
  return s;
}

}  // namespace librecam::testing
