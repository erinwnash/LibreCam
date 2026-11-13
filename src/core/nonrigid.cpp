#include "librecam/nonrigid.hpp"

#include <ceres/ceres.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <numbers>
#include <set>
#include <utility>

namespace librecam {

namespace {

constexpr double kRadToDeg = 180.0 / std::numbers::pi;
constexpr double kBehindPenalty = 1e3;
constexpr double kOnGrid = 1e-9;

/// A point seen at fractional grid time: the position is interpolated between two grid frames.
struct InterpolatedReprojection {
  InterpolatedReprojection(const NonRigidCamera& camera, Vec2 uv, double alpha)
      : pose_(camera.camera_from_world), k_(camera.intrinsics), uv_(std::move(uv)), alpha_(alpha) {}

  template <typename T>
  bool operator()(const T* x0, const T* x1, T* residual) const {
    Eigen::Matrix<T, 3, 1> x;
    for (int i = 0; i < 3; ++i) {
      x[i] = T(1.0 - alpha_) * x0[i] + T(alpha_) * x1[i];
    }
    const Eigen::Matrix<T, 3, 1> c =
        pose_.rotationMatrix().template cast<T>() * x + pose_.translation().template cast<T>();
    if (c.z() <= T(1e-9)) {
      residual[0] = residual[1] = T(kBehindPenalty);
      return true;
    }
    residual[0] = T(k_.fx) * c.x() / c.z() + T(k_.cx) - T(uv_.x());
    residual[1] = T(k_.fy) * c.y() / c.z() + T(k_.cy) - T(uv_.y());
    return true;
  }

 private:
  Sophus::SE3d pose_;
  Intrinsics k_;
  Vec2 uv_;
  double alpha_;
};

/// Second difference of three consecutive positions, weighted.
struct Acceleration {
  explicit Acceleration(double weight) : weight_(weight) {}
  template <typename T>
  bool operator()(const T* a, const T* b, const T* c, T* residual) const {
    for (int i = 0; i < 3; ++i) {
      residual[i] = T(weight_) * (a[i] - T(2.0) * b[i] + c[i]);
    }
    return true;
  }

 private:
  double weight_;
};

Vec3 ray_of(const NonRigidCamera& cam, const Vec2& uv) {
  const Vec3 dir_cam((uv.x() - cam.intrinsics.cx) / cam.intrinsics.fx,
                     (uv.y() - cam.intrinsics.cy) / cam.intrinsics.fy, 1.0);
  return (cam.camera_from_world.so3().inverse() * dir_cam).normalized();
}

Vec3 centre_of(const NonRigidCamera& cam) {
  return cam.camera_from_world.inverse().translation();
}

struct Seen {
  int camera = 0;
  Vec2 uv = Vec2::Zero();
  int k0 = 0;  ///< Grid index of the earlier interpolation frame.
  double alpha = 0.0;
};

/// Closest point to a bundle of rays, or the first ray at `fallback_depth` when they do not cross.
Vec3 initial_position(const std::vector<NonRigidCamera>& cameras,
                      const std::vector<const Seen*>& seen, double fallback_depth) {
  Eigen::Matrix3d a = Eigen::Matrix3d::Zero();
  Vec3 b = Vec3::Zero();
  for (const Seen* s : seen) {
    const NonRigidCamera& cam = cameras[static_cast<std::size_t>(s->camera)];
    const Vec3 d = ray_of(cam, s->uv);
    const Eigen::Matrix3d m = Eigen::Matrix3d::Identity() - d * d.transpose();
    a += m;
    b += m * centre_of(cam);
  }
  Eigen::FullPivLU<Eigen::Matrix3d> lu(a);
  lu.setThreshold(1e-6);
  if (lu.isInvertible()) {
    return lu.solve(b);
  }
  const NonRigidCamera& cam = cameras[static_cast<std::size_t>(seen.front()->camera)];
  return centre_of(cam) + fallback_depth * ray_of(cam, seen.front()->uv);
}

}  // namespace

Result<NonRigidSolution> solve_nonrigid(const std::vector<NonRigidCamera>& cameras,
                                        const std::vector<NonRigidObservation>& observations,
                                        const NonRigidOptions& options) {
  if (!options.enabled) {
    return Error{
        "Non-rigid tracking is experimental and off by default; set NonRigidOptions::enabled to "
        "use it."};
  }
  if (cameras.empty() || observations.empty()) {
    return Error{"Non-rigid tracking needs cameras and observations."};
  }
  if (!(options.smoothness >= 0.0) || !std::isfinite(options.smoothness) ||
      !(options.initial_depth > 0.0) || !(options.min_ray_angle_deg >= 0.0)) {
    return Error{"The smoothness, depth and angle options must be finite and not negative."};
  }
  for (const NonRigidCamera& c : cameras) {
    if (!std::isfinite(c.time) || !(c.intrinsics.fx > 0.0) || !(c.intrinsics.fy > 0.0)) {
      return Error{"Every camera needs a finite time and positive focal lengths."};
    }
  }
  std::map<int, std::vector<NonRigidObservation>> by_point;
  for (const NonRigidObservation& o : observations) {
    if (o.camera < 0 || static_cast<std::size_t>(o.camera) >= cameras.size() || !o.uv.allFinite()) {
      return Error{"An observation names a camera that does not exist or is not finite."};
    }
    by_point[o.point].push_back(o);
  }

  NonRigidSolution solution;
  double sum_sq = 0.0;
  std::size_t residual_count = 0;
  for (const auto& [point, obs] : by_point) {
    // The grid: consecutive frames from the first to the last that any observation touches.
    int first = std::numeric_limits<int>::max();
    int last = std::numeric_limits<int>::min();
    for (const NonRigidObservation& o : obs) {
      const double t = cameras[static_cast<std::size_t>(o.camera)].time;
      first = std::min(first, static_cast<int>(std::floor(t)));
      last = std::max(last, static_cast<int>(std::ceil(t)));
    }
    if (last == first) {
      last = first + 1;  // an interpolation always has two grid frames
    }
    const std::size_t n = static_cast<std::size_t>(last) - static_cast<std::size_t>(first) + 1;

    std::vector<Seen> seen_all;
    seen_all.reserve(obs.size());
    for (const NonRigidObservation& o : obs) {
      const double t = cameras[static_cast<std::size_t>(o.camera)].time - first;
      const int k0 = std::min(static_cast<int>(std::floor(t)), static_cast<int>(n) - 2);
      seen_all.push_back(Seen{.camera = o.camera, .uv = o.uv, .k0 = k0, .alpha = t - k0});
    }

    // Initial positions: the closest point to the rays that touch each frame.
    std::vector<std::array<double, 3>> x(n);
    std::vector<std::vector<const Seen*>> touching(n);
    for (const Seen& s : seen_all) {
      // An observation constrains the grid frames it is interpolated from, weighted by how much of
      // each it uses: one landing exactly on a frame does not constrain the next.
      if (s.alpha < 1.0 - kOnGrid) {
        touching[static_cast<std::size_t>(s.k0)].push_back(&s);
      }
      if (s.alpha > kOnGrid) {
        touching[static_cast<std::size_t>(s.k0) + 1].push_back(&s);
      }
    }
    Vec3 previous(0.0, 0.0, options.initial_depth);
    bool have_previous = false;
    for (std::size_t k = 0; k < n; ++k) {
      Vec3 p = previous;
      if (!touching[k].empty()) {
        p = initial_position(cameras, touching[k], options.initial_depth);
        have_previous = true;
      } else if (!have_previous) {
        p = Vec3(0.0, 0.0, options.initial_depth);
      }
      previous = p;
      x[k] = {p.x(), p.y(), p.z()};
    }

    ceres::Problem problem;
    std::vector<ceres::ResidualBlockId> blocks;
    for (const Seen& s : seen_all) {
      const NonRigidCamera& cam = cameras[static_cast<std::size_t>(s.camera)];
      blocks.push_back(problem.AddResidualBlock(
          new ceres::AutoDiffCostFunction<InterpolatedReprojection, 2, 3, 3>(
              new InterpolatedReprojection(cam, s.uv, s.alpha)),
          nullptr, x[static_cast<std::size_t>(s.k0)].data(),
          x[static_cast<std::size_t>(s.k0) + 1].data()));
    }
    if (options.smoothness > 0.0) {
      for (std::size_t k = 1; k + 1 < n; ++k) {
        problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Acceleration, 3, 3, 3, 3>(
                                     new Acceleration(options.smoothness)),
                                 nullptr, x[k - 1].data(), x[k].data(), x[k + 1].data());
      }
    }
    ceres::Solver::Options solver;
    solver.linear_solver_type = ceres::DENSE_QR;
    solver.max_num_iterations = options.max_iterations;
    solver.num_threads = 1;
    solver.function_tolerance = 1e-14;
    solver.parameter_tolerance = 1e-14;
    ceres::Solver::Summary summary;
    ceres::Solve(solver, &problem, &summary);
    if (!summary.IsSolutionUsable()) {
      return Error{"The non-rigid solve of marker " + std::to_string(point) +
                   " failed: " + summary.message};
    }

    NonRigidTrajectory traj;
    traj.point = point;
    for (std::size_t k = 0; k < n; ++k) {
      traj.frames.push_back(first + static_cast<int>(k));
      traj.positions.emplace_back(x[k][0], x[k][1], x[k][2]);
      double widest = 0.0;
      const auto& t = touching[k];
      for (std::size_t i = 0; i < t.size(); ++i) {
        for (std::size_t j = i + 1; j < t.size(); ++j) {
          const Vec3 a = ray_of(cameras[static_cast<std::size_t>(t[i]->camera)], t[i]->uv);
          const Vec3 b = ray_of(cameras[static_cast<std::size_t>(t[j]->camera)], t[j]->uv);
          const bool same_place = (centre_of(cameras[static_cast<std::size_t>(t[i]->camera)]) -
                                   centre_of(cameras[static_cast<std::size_t>(t[j]->camera)]))
                                      .norm() < 1e-9;
          if (!same_place) {
            widest = std::max(widest, std::acos(std::clamp(a.dot(b), -1.0, 1.0)) * kRadToDeg);
          }
        }
      }
      traj.ray_angle_deg.push_back(widest);
      traj.well_determined.push_back(widest >= options.min_ray_angle_deg && widest > 0.0);
    }
    for (const ceres::ResidualBlockId id : blocks) {
      double cost = 0.0;
      std::array<double, 2> r{};
      problem.EvaluateResidualBlock(id, false, &cost, r.data(), nullptr);
      sum_sq += r[0] * r[0] + r[1] * r[1];
      residual_count += 2;
    }
    solution.trajectories.push_back(std::move(traj));
  }
  solution.rms_px =
      std::sqrt(sum_sq / static_cast<double>(std::max<std::size_t>(residual_count, 1)));
  return solution;
}

}  // namespace librecam
