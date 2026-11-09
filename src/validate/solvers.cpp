#include "solvers.hpp"

#include <cmath>
#include <cstdint>
#include <random>

namespace librecam::validate {

namespace {

// Portable normal sampler: raw mt19937_64 output is specified by the C++ standard, whereas
// std::normal_distribution differs between standard libraries. Box-Muller keeps results
// reproducible across compilers and platforms.
class Rng {
 public:
  explicit Rng(std::uint64_t seed) : engine_(seed) {}

  double uniform01() {
    // 53 random bits mapped to (0, 1).
    return (static_cast<double>(engine_() >> 11) + 0.5) * (1.0 / 9007199254740992.0);
  }

  double normal() {
    const double u1 = uniform01();
    const double u2 = uniform01();
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * 3.14159265358979323846 * u2);
  }

  Vec3 normal3() {
    const double x = normal();
    const double y = normal();
    const double z = normal();
    return Vec3(x, y, z);
  }

 private:
  std::mt19937_64 engine_;
};

Project truth_as_project(const Project& input, const Truth& truth) {
  Project out = input;
  out.camera.fx = truth.intrinsics.fx;
  out.camera.fy = truth.intrinsics.fy;
  out.camera.cx = truth.intrinsics.cx;
  out.camera.cy = truth.intrinsics.cy;
  out.camera.source = ParamSource::kSolved;
  out.poses.clear();
  for (const auto& [frame, pose] : truth.poses) {
    out.poses.push_back(FramePose{frame, pose});
  }
  out.points.clear();
  for (const auto& [id, x] : truth.points) {
    out.points.push_back(PointEntry{id, x});
  }
  return out;
}

}  // namespace

std::vector<std::string> solver_names() {
  return {"identity-truth", "perturbed-truth"};
}

Result<Project> run_solver(const SolverOptions& options, const Project& input, const Truth& truth) {
  Project out = truth_as_project(input, truth);
  if (options.name == "identity-truth") {
    return out;
  }
  if (options.name == "perturbed-truth") {
    Rng rng(options.seed);
    for (FramePose& fp : out.poses) {
      const Vec3 center = fp.camera_from_world.inverse().translation();
      const Vec3 new_center = center + options.noise * rng.normal3();
      const Sophus::SO3d dr = Sophus::SO3d::exp(0.1 * options.noise * rng.normal3());
      const Sophus::SO3d r = dr * fp.camera_from_world.so3();
      fp.camera_from_world = Sophus::SE3d(r, -(r * new_center));
    }
    for (PointEntry& p : out.points) {
      p.position += 2.0 * options.noise * rng.normal3();
    }
    return out;
  }
  std::string known;
  for (const std::string& n : solver_names()) {
    known += (known.empty() ? "" : ", ") + n;
  }
  return Error{"unknown solver \"" + options.name + "\" (available: " + known + ")"};
}

}  // namespace librecam::validate
