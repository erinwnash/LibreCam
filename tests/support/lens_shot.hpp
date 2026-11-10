#pragma once

// Synthetic shot seen through a lens, for self-calibration tests: a dolly with slight rotation,
// observations of the truth distorted by `truth_lens` plus Gaussian pixel noise.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "librecam/lens_block.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/problem.hpp"
#include "support/scene.hpp"

namespace librecam::testing {

inline const Intrinsics kLensShotIntrinsics{1200.0, 1200.0, 960.0, 540.0};

/// Problem whose cameras and points start `start_offset` away from the truth (metres; rotation
/// uses a tenth of it in radians), with true intrinsics and true lens values, everything free.
/// Returns an empty problem if a point cannot be distorted.
inline SolveProblem make_lens_shot(const std::shared_ptr<const LensModel>& model,
                                   const std::vector<double>& truth_lens, int frames, int points,
                                   double noise_px, std::uint64_t noise_seed,
                                   double start_offset = 0.01) {
  SolveProblem sp;
  std::vector<Sophus::SE3d> poses;
  for (int f = 0; f < frames; ++f) {
    const double u = static_cast<double>(f) / std::max(frames - 1, 1);
    const Sophus::SO3d rot = Sophus::SO3d::exp(
        Vec3(0.05 * std::sin(5.0 * u), 0.15 * std::sin(3.0 * u), 0.03 * std::cos(2.0 * u)));
    const Vec3 center(-2.5 + (5.0 * u), 0.3 * std::sin(6.0 * u), 0.6 * u);
    poses.emplace_back(rot, -(rot * center));
    sp.frames.push_back(f);
    sp.cameras.push_back(
        f == 0 ? poses.back()
               : Sophus::SE3d(rot * Sophus::SO3d::exp(Vec3(1, -1, 0.5) * start_offset * 0.1),
                              poses.back().translation() + (Vec3(0.5, 0.3, -0.2) * start_offset)));
  }
  TestRng rng(13);
  std::vector<Vec3> world;
  for (int p = 0; p < points; ++p) {
    world.emplace_back(rng.uniform(-3.0, 3.0), rng.uniform(-1.5, 1.5), rng.uniform(5.0, 10.0));
    sp.track_ids.push_back(p);
    sp.points.push_back(world.back() + (Vec3(1, -1, 1) * start_offset));
  }
  sp.intrinsics = ParamBlock::from_intrinsics(kLensShotIntrinsics);
  sp.lens = make_lens_block(model);
  sp.lens.parameters.values = truth_lens;

  TestRng noise(noise_seed);
  for (std::size_t p = 0; p < world.size(); ++p) {
    for (std::size_t f = 0; f < poses.size(); ++f) {
      const Vec3 cam = poses[f] * world[p];
      Vec2 d = Vec2::Zero();
      if (!model->distort(truth_lens.data(), Vec2(cam.x() / cam.z(), cam.y() / cam.z()), d)) {
        return SolveProblem{};
      }
      ProblemObservation o;
      o.camera_index = static_cast<int>(f);
      o.point_index = static_cast<int>(p);
      o.uv = normalized_to_pixel(kLensShotIntrinsics, d) +
             (noise_px * Vec2(noise.normal(), noise.normal()));
      sp.observations.push_back(o);
    }
  }
  return sp;
}

inline int lens_param_index(const LensModel& model, std::string_view name) {
  for (int i = 0; i < model.parameter_count(); ++i) {
    if (model.parameter_name(i) == name) {
      return i;
    }
  }
  return -1;
}

}  // namespace librecam::testing
