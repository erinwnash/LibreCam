// Synthetic shots for the solver tests: known camera path and points, tracks with noise and
// gross outliers, and the truth to score against. Header only; deterministic for a seed.
#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <map>
#include <random>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/metrics.hpp"
#include "librecam/project.hpp"

namespace librecam::synth {

enum class PathKind { kDolly, kOrbit, kPan, kHandheld };

struct SceneSpec {
  PathKind path = PathKind::kDolly;
  int frames = 24;
  int points = 160;
  double noise_px = 0.2;
  double outlier_fraction = 0.0;  ///< Fraction of observations replaced by gross outliers.
  int width = 1920;
  int height = 1080;
  double focal_px = 1500.0;
  double focal_end_px = 0.0;  ///< Zoom: focal at the last frame (0 = no zoom, constant focal).
  double depth_min = 5.0;
  double depth_max = 12.0;
  bool partial_visibility =
      false;  ///< Points may leave the frame; tracks hold only the frames they are in.
  double rolling_readout =
      0.0;              ///< Frame periods from the top row to the bottom row (0 = global shutter).
  bool planar = false;  ///< All points on the plane z = (depth_min + depth_max) / 2.
  double baseline = 3.0;  ///< Total camera travel (dolly) in scene units.
  double orbit_degrees = 40.0;
  double pan_degrees = 30.0;
  unsigned seed = 1;
};

struct Scene {
  Project project;  ///< Camera (true focal), tracks; no poses or points.
  Truth truth;
  SceneSpec spec;
  Intrinsics k;
  std::vector<double> focal_per_frame;  ///< True focal of every frame, in frame order.
};

inline std::mt19937 scene_rng(unsigned seed) {
  return std::mt19937(seed);
}

// Camera pose at frame time f + s, interpolated (and extrapolated past the last frame) the way
// the solver's rolling-shutter residual does.
inline Sophus::SE3d pose_at_time(const std::map<int, Sophus::SE3d>& poses, int frame, double s) {
  const auto it = poses.find(frame);
  const auto next = poses.find(frame + 1);
  const bool forward = next != poses.end();
  const Sophus::SE3d& a = it->second;
  const Sophus::SE3d& b = forward ? next->second : poses.at(frame - 1);
  const double t = forward ? s : -s;
  const Vec3 centre =
      a.inverse().translation() + t * (b.inverse().translation() - a.inverse().translation());
  const Sophus::SO3d rotation =
      a.so3() * Sophus::SO3d::exp(t * (a.so3().inverse() * b.so3()).log());
  return Sophus::SE3d(rotation, -(rotation * centre));
}

inline Scene make_scene(const SceneSpec& spec) {
  std::mt19937 rng = scene_rng(spec.seed);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  std::normal_distribution<double> noise(0.0, std::max(spec.noise_px, 1e-12));
  Scene scene;
  scene.spec = spec;
  scene.k = Intrinsics{spec.focal_px, spec.focal_px, 0.5 * spec.width, 0.5 * spec.height};
  scene.truth.intrinsics = scene.k;
  const auto focal_at = [&](int f) {
    if (spec.focal_end_px <= 0.0 || spec.frames < 2) {
      return spec.focal_px;
    }
    return spec.focal_px + (spec.focal_end_px - spec.focal_px) * f / (spec.frames - 1);
  };
  for (int f = 0; f < spec.frames; ++f) {
    scene.focal_per_frame.push_back(focal_at(f));
  }
  const double mid_depth = 0.5 * (spec.depth_min + spec.depth_max);

  // Camera path, camera_from_world per frame.
  for (int f = 0; f < spec.frames; ++f) {
    const double s = spec.frames > 1 ? static_cast<double>(f) / (spec.frames - 1) - 0.5 : 0.0;
    Sophus::SE3d pose;
    switch (spec.path) {
      case PathKind::kDolly: {
        const Vec3 centre(s * spec.baseline, 0.15 * std::sin(6.0 * s), 0.1 * s);
        pose = Sophus::SE3d(Sophus::SO3d(), -centre);
        break;
      }
      case PathKind::kOrbit: {
        const double angle = s * spec.orbit_degrees * 3.14159265358979 / 180.0;
        const Eigen::Matrix3d rotation = Eigen::AngleAxisd(angle, Vec3::UnitY()).toRotationMatrix();
        const Vec3 target(0.0, 0.0, mid_depth);
        pose = Sophus::SE3d(Sophus::SO3d(rotation), target - rotation * target);
        break;
      }
      case PathKind::kPan: {
        const double angle = s * spec.pan_degrees * 3.14159265358979 / 180.0;
        pose = Sophus::SE3d(
            Sophus::SO3d(Eigen::AngleAxisd(angle, Vec3::UnitY()).toRotationMatrix()), Vec3::Zero());
        break;
      }
      case PathKind::kHandheld: {
        const Vec3 centre(s * spec.baseline + 0.05 * std::sin(17.0 * s), 0.08 * std::sin(11.0 * s),
                          0.05 * std::cos(13.0 * s));
        const Eigen::Matrix3d rotation =
            (Eigen::AngleAxisd(0.03 * std::sin(9.0 * s), Vec3::UnitY()) *
             Eigen::AngleAxisd(0.02 * std::sin(7.0 * s), Vec3::UnitX()))
                .toRotationMatrix();
        pose = Sophus::SE3d(Sophus::SO3d(rotation), -(rotation * centre));
        break;
      }
    }
    scene.truth.poses[f] = pose;
  }

  // Points visible in every frame (keeps tracks long and the bookkeeping simple).
  int id = 1;
  int attempts = 0;
  while (static_cast<int>(scene.truth.points.size()) < spec.points && attempts++ < 200000) {
    const double z =
        spec.planar ? mid_depth : spec.depth_min + unit(rng) * (spec.depth_max - spec.depth_min);
    const Vec3 world((unit(rng) - 0.5) * 8.0, (unit(rng) - 0.5) * 4.5, z);
    Track track;
    track.id = id;
    bool visible = true;
    for (const auto& [frame, pose] : scene.truth.poses) {
      const Intrinsics kf{focal_at(frame), focal_at(frame), scene.k.cx, scene.k.cy};
      auto uv = project(Pose{pose}, kf, world);
      if (uv && spec.rolling_readout > 0.0) {
        // The row that sees the point is exposed later by readout * row / height: iterate to it.
        for (int iteration = 0; iteration < 6 && uv; ++iteration) {
          const double s = spec.rolling_readout * std::clamp(uv->y() / spec.height, 0.0, 1.0);
          uv = project(Pose{pose_at_time(scene.truth.poses, frame, s)}, kf, world);
        }
      }
      const bool inside = uv && uv->x() >= 10 && uv->y() >= 10 && uv->x() <= spec.width - 10 &&
                          uv->y() <= spec.height - 10;
      if (!inside) {
        if (!spec.partial_visibility) {
          visible = false;
          break;
        }
        continue;
      }
      track.observations.push_back(Observation{frame, *uv + Vec2(noise(rng), noise(rng))});
    }
    if (!visible || (spec.partial_visibility && track.observations.size() < 6)) {
      continue;
    }
    for (Observation& o : track.observations) {
      if (unit(rng) < spec.outlier_fraction) {
        o.uv = Vec2(unit(rng) * spec.width, unit(rng) * spec.height);
      }
    }
    scene.truth.points[id] = world;
    scene.project.tracks.push_back(std::move(track));
    ++id;
  }
  scene.project.camera.image_width = spec.width;
  scene.project.camera.image_height = spec.height;
  scene.project.camera.fx = scene.project.camera.fy = spec.focal_px;
  scene.project.camera.cx = 0.5 * spec.width;
  scene.project.camera.cy = 0.5 * spec.height;
  scene.project.camera.source = ParamSource::kEstimated;
  return scene;
}

}  // namespace librecam::synth
