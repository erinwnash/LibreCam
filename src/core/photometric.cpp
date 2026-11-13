#include "librecam/photometric.hpp"

#include <ceres/ceres.h>
#include <ceres/cubic_interpolation.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

namespace librecam {

namespace {

constexpr int kPoseSize = 6;
constexpr double kGainPriorSigma = 0.5;
constexpr double kBiasPriorSigma = 0.2;

using Grid = ceres::Grid2D<float, 1>;
using Sampler = ceres::BiCubicInterpolator<Grid>;

/// A frame's image as a smooth, differentiable-looking sampler with clamp-to-edge borders.
struct SampledImage {
  explicit SampledImage(const ProxyImage& image)
      : width(image.width),
        height(image.height),
        grid(image.pixels.data(), 0, image.height, 0, image.width),
        sampler(grid) {}

  /// Intensity at a continuous pixel position (centre of pixel (0, 0) at 0, 0).
  [[nodiscard]] double at(double x, double y) const {
    x = std::clamp(x, 0.0, static_cast<double>(width - 1));
    y = std::clamp(y, 0.0, static_cast<double>(height - 1));
    double v = 0.0;
    sampler.Evaluate(y, x, &v);
    return v;
  }

  int width;
  int height;
  Grid grid;
  Sampler sampler;
};

Vec2 project_pixel(const PhotometricOptions& options, const Intrinsics& k, const Sophus::SE3d& pose,
                   const Vec3& x, bool& ok) {
  const Vec3 c = pose * x;
  ok = c.z() > 1e-6;
  if (!ok) {
    return Vec2::Zero();
  }
  Vec2 n(c.x() / c.z(), c.y() / c.z());
  if (options.lens) {
    Vec2 d;
    if (!options.lens->distort(options.lens_params.data(), n, d)) {
      ok = false;
      return Vec2::Zero();
    }
    n = d;
  }
  return {k.fx * n.x() + k.cx, k.fy * n.y() + k.cy};
}

/// One sample's residual: the pose is `exp(xi) * base`; gain and bias are scalars.
class PatchCost final : public ceres::SizedCostFunction<1, kPoseSize, 1, 1> {
 public:
  // NOLINTBEGIN(modernize-pass-by-value): fixed-size Eigen types are copied either way.
  PatchCost(const SampledImage* image, const PhotometricOptions* options, const Intrinsics& k,
            const Sophus::SE3d& base, const Vec3& point, const Vec2& offset, double reference_value)
      : image_(image),
        options_(options),
        k_(k),
        base_(base),
        point_(point),
        offset_(offset),
        reference_(reference_value) {}
  // NOLINTEND(modernize-pass-by-value)

  bool Evaluate(const double* const* x, double* residuals, double** jacobians) const override {
    residuals[0] = value(x[0], x[1][0], x[2][0]);
    if (jacobians == nullptr) {
      return true;
    }
    constexpr double kStep = 1e-6;
    std::array<double, kPoseSize> xi{};
    std::copy(x[0], x[0] + kPoseSize, xi.begin());
    if (jacobians[0] != nullptr) {
      for (int i = 0; i < kPoseSize; ++i) {
        std::array<double, kPoseSize> hi = xi;
        std::array<double, kPoseSize> lo = xi;
        hi[static_cast<std::size_t>(i)] += kStep;
        lo[static_cast<std::size_t>(i)] -= kStep;
        jacobians[0][i] =
            (value(hi.data(), x[1][0], x[2][0]) - value(lo.data(), x[1][0], x[2][0])) /
            (2.0 * kStep);
      }
    }
    if (jacobians[1] != nullptr) {
      jacobians[1][0] = -reference_;
    }
    if (jacobians[2] != nullptr) {
      jacobians[2][0] = -1.0;
    }
    return true;
  }

 private:
  [[nodiscard]] double value(const double* xi, double gain, double bias) const {
    const Eigen::Map<const Eigen::Matrix<double, 6, 1>> twist(xi);
    const Sophus::SE3d pose = Sophus::SE3d::exp(twist) * base_;
    bool ok = false;
    const Vec2 uv = project_pixel(*options_, k_, pose, point_, ok);
    if (!ok) {
      return 1.0;  // behind the camera: a fixed penalty
    }
    return image_->at(uv.x() + offset_.x(), uv.y() + offset_.y()) - (gain * reference_ + bias);
  }

  const SampledImage* image_;
  const PhotometricOptions* options_;
  Intrinsics k_;
  Sophus::SE3d base_;
  Vec3 point_;
  Vec2 offset_;
  double reference_;
};

/// Residual of a scalar parameter against a prior.
class PriorCost final : public ceres::SizedCostFunction<1, 1> {
 public:
  PriorCost(double value, double sigma) : value_(value), inv_sigma_(1.0 / sigma) {}
  bool Evaluate(const double* const* x, double* r, double** j) const override {
    r[0] = (x[0][0] - value_) * inv_sigma_;
    if (j != nullptr && j[0] != nullptr) {
      j[0][0] = inv_sigma_;
    }
    return true;
  }

 private:
  double value_;
  double inv_sigma_;
};

}  // namespace

Result<PhotometricResult> refine_photometric(const std::vector<PhotometricFrame>& frames,
                                             const std::vector<Vec3>& points,
                                             const Intrinsics& intrinsics,
                                             const PhotometricOptions& options) {
  if (frames.size() < 2) {
    return Error{"Photometric refinement needs a reference frame and at least one more."};
  }
  if (options.reference < 0 || static_cast<std::size_t>(options.reference) >= frames.size()) {
    return Error{"The reference frame does not exist."};
  }
  if (points.empty()) {
    return Error{"Photometric refinement needs 3D points."};
  }
  if (options.patch_radius < 0 || options.patch_radius > 8 || !(options.patch_spacing_px > 0.0) ||
      !(options.huber_delta > 0.0)) {
    return Error{"The patch radius, spacing and Huber delta must be sensible positive numbers."};
  }
  if (options.lens &&
      options.lens_params.size() != static_cast<std::size_t>(options.lens->parameter_count())) {
    return Error{"The lens parameters do not match the lens model."};
  }
  if (!(intrinsics.fx > 0.0) || !(intrinsics.fy > 0.0)) {
    return Error{"The intrinsics need positive focal lengths."};
  }
  for (const PhotometricFrame& f : frames) {
    if (f.image.width < 8 || f.image.height < 8 ||
        f.image.pixels.size() !=
            static_cast<std::size_t>(f.image.width) * static_cast<std::size_t>(f.image.height)) {
      return Error{"Every frame needs an image of at least 8 x 8 pixels with matching pixels."};
    }
  }

  const auto ref = static_cast<std::size_t>(options.reference);
  std::vector<SampledImage> images;
  images.reserve(frames.size());
  for (const PhotometricFrame& f : frames) {
    images.emplace_back(f.image);
  }

  // Reference patches: the intensities every other frame has to reproduce.
  struct Sample {
    Vec3 point;
    Vec2 offset;
    double value;
  };
  std::vector<Sample> samples;
  int points_used = 0;
  const int r = options.patch_radius;
  for (const Vec3& x : points) {
    bool ok = false;
    const Vec2 centre = project_pixel(options, intrinsics, frames[ref].camera_from_world, x, ok);
    const double reach = r * options.patch_spacing_px + 1.0;
    if (!ok || centre.x() < reach || centre.y() < reach ||
        centre.x() > frames[ref].image.width - 1 - reach ||
        centre.y() > frames[ref].image.height - 1 - reach) {
      continue;
    }
    ++points_used;
    for (int j = -r; j <= r; ++j) {
      for (int i = -r; i <= r; ++i) {
        const Vec2 offset(i * options.patch_spacing_px, j * options.patch_spacing_px);
        samples.push_back(
            Sample{.point = x,
                   .offset = offset,
                   .value = images[ref].at(centre.x() + offset.x(), centre.y() + offset.y())});
      }
    }
  }
  if (points_used == 0) {
    return Error{"No point projects inside the reference image with room for its patch."};
  }

  std::vector<std::array<double, kPoseSize>> twist(frames.size());
  std::vector<double> gain(frames.size(), 1.0);
  std::vector<double> bias(frames.size(), 0.0);
  for (auto& t : twist) {
    t.fill(0.0);
  }

  ceres::Problem problem;
  for (std::size_t f = 0; f < frames.size(); ++f) {
    if (f == ref) {
      continue;
    }
    for (const Sample& s : samples) {
      problem.AddResidualBlock(
          new PatchCost(&images[f], &options, intrinsics, frames[f].camera_from_world, s.point,
                        s.offset, s.value),
          new ceres::HuberLoss(options.huber_delta), twist[f].data(), &gain[f], &bias[f]);
    }
    if (options.exposure) {
      problem.AddResidualBlock(new PriorCost(1.0, kGainPriorSigma), nullptr, &gain[f]);
      problem.AddResidualBlock(new PriorCost(0.0, kBiasPriorSigma), nullptr, &bias[f]);
    } else {
      problem.SetParameterBlockConstant(&gain[f]);
      problem.SetParameterBlockConstant(&bias[f]);
    }
  }

  const auto rms = [&]() {
    double sum = 0.0;
    std::size_t n = 0;
    for (std::size_t f = 0; f < frames.size(); ++f) {
      if (f == ref) {
        continue;
      }
      const Sophus::SE3d pose =
          Sophus::SE3d::exp(Eigen::Map<const Eigen::Matrix<double, 6, 1>>(twist[f].data())) *
          frames[f].camera_from_world;
      for (const Sample& s : samples) {
        bool ok = false;
        const Vec2 uv = project_pixel(options, intrinsics, pose, s.point, ok);
        const double v = ok ? images[f].at(uv.x() + s.offset.x(), uv.y() + s.offset.y()) : 0.0;
        const double d = v - (gain[f] * s.value + bias[f]);
        sum += d * d;
        ++n;
      }
    }
    return std::sqrt(sum / static_cast<double>(std::max<std::size_t>(n, 1)));
  };

  PhotometricResult out;
  out.initial_rms = rms();
  ceres::Solver::Options solver;
  solver.linear_solver_type = ceres::DENSE_NORMAL_CHOLESKY;
  solver.max_num_iterations = options.max_iterations;
  solver.num_threads = 1;
  ceres::Solver::Summary summary;
  ceres::Solve(solver, &problem, &summary);
  if (!summary.IsSolutionUsable()) {
    return Error{"The photometric refinement failed: " + summary.message};
  }
  out.final_rms = rms();
  out.converged = summary.termination_type == ceres::CONVERGENCE;
  out.points_used = points_used;
  out.gain = gain;
  out.bias = bias;
  for (std::size_t f = 0; f < frames.size(); ++f) {
    out.poses.push_back(
        Sophus::SE3d::exp(Eigen::Map<const Eigen::Matrix<double, 6, 1>>(twist[f].data())) *
        frames[f].camera_from_world);
  }
  return out;
}

}  // namespace librecam
