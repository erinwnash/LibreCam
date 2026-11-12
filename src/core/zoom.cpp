#include "librecam/zoom.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>

#include "librecam/solve_terms.hpp"

namespace librecam {

namespace {

struct FocalSecondDifference {
  explicit FocalSecondDifference(double sigma) : w_(1.0 / sigma) {}
  template <typename T>
  bool operator()(const T* a, const T* b, const T* c, T* r) const {
    r[0] = T(w_) * (a[0] - T(2.0) * b[0] + c[0]);
    return true;
  }
  double w_;
};

class FocalSmoothnessTerm final : public SolveTerm {
 public:
  explicit FocalSmoothnessTerm(double sigma) : sigma_(sigma) {}
  std::string name() const override {
    return "focal smoothness";
  }
  std::vector<ceres::ResidualBlockId> add_to(TermContext& c) const override {
    std::vector<std::size_t> order(c.frames.size());
    for (std::size_t i = 0; i < order.size(); ++i) {
      order[i] = i;
    }
    std::sort(order.begin(), order.end(),
              [&](std::size_t a, std::size_t b) { return c.frames[a] < c.frames[b]; });
    std::vector<ceres::ResidualBlockId> ids;
    for (std::size_t k = 1; k + 1 < order.size(); ++k) {
      double* a = c.intrinsics_of(static_cast<int>(order[k - 1]));
      double* b = c.intrinsics_of(static_cast<int>(order[k]));
      double* d = c.intrinsics_of(static_cast<int>(order[k + 1]));
      if (a == b || b == d) {
        continue;  // Cameras sharing a set cannot differ.
      }
      ids.push_back(c.problem.AddResidualBlock(
          new ceres::AutoDiffCostFunction<FocalSecondDifference, 1, 4, 4, 4>(
              new FocalSecondDifference(sigma_)),
          nullptr, a, b, d));
    }
    return ids;
  }

 private:
  double sigma_;
};

// The x of FocalSecondDifference above reads element 0 (fx) of each 4-block.

}  // namespace

double ZoomCurve::at(int frame) const {
  if (frames.empty()) {
    return 0.0;
  }
  if (frame <= frames.front()) {
    return focal.front();
  }
  if (frame >= frames.back()) {
    return focal.back();
  }
  const auto it = std::upper_bound(frames.begin(), frames.end(), frame);
  const auto hi = static_cast<std::size_t>(it - frames.begin());
  const double t = static_cast<double>(frame - frames[hi - 1]) /
                   static_cast<double>(frames[hi] - frames[hi - 1]);
  return focal[hi - 1] + t * (focal[hi] - focal[hi - 1]);
}

ZoomCurve ZoomCurve::filtered(double strength) const {
  ZoomCurve out = *this;
  const std::size_t n = focal.size();
  if (strength <= 0.0 || n < 3) {
    return out;
  }
  const double sigma = std::max(1e-6, strength * static_cast<double>(n) / 4.0);
  const int reach = static_cast<int>(std::ceil(3.0 * sigma));
  const auto count = static_cast<long>(n);
  const auto sample = [&](long j) {
    // Odd reflection about the end values keeps a trend through the ends.
    if (j < 0) {
      return 2.0 * focal.front() - focal[static_cast<std::size_t>(std::min(-j, count - 1))];
    }
    if (j >= count) {
      return 2.0 * focal.back() - focal[static_cast<std::size_t>(std::max(2 * count - 2 - j, 0L))];
    }
    return focal[static_cast<std::size_t>(j)];
  };
  for (long i = 0; i < count; ++i) {
    double sum = 0.0;
    double weight = 0.0;
    for (int d = -reach; d <= reach; ++d) {
      const double w = std::exp(-0.5 * d * d / (sigma * sigma));
      sum += w * sample(i + d);
      weight += w;
    }
    out.focal[static_cast<std::size_t>(i)] = sum / weight;
  }
  return out;
}

ZoomCurve ZoomCurve::edited(int frame, double value, int falloff_frames) const {
  ZoomCurve out = *this;
  const double current = at(frame);
  for (std::size_t i = 0; i < frames.size(); ++i) {
    const int distance = std::abs(frames[i] - frame);
    if (distance <= falloff_frames) {
      // Smooth bump: full change at the frame, none at the edge of the falloff.
      const double t = falloff_frames > 0 ? static_cast<double>(distance) / falloff_frames : 0.0;
      out.focal[i] += (value - current) * 0.5 * (1.0 + std::cos(3.14159265358979 * t));
    }
  }
  return out;
}

void give_each_camera_own_focal(SolveProblem& problem) {
  const std::size_t n = problem.cameras.size();
  problem.camera_intrinsics.assign(n, 0);
  problem.extra_intrinsics.clear();
  problem.intrinsics.fix(2);
  problem.intrinsics.fix(3);
  for (std::size_t i = 1; i < n; ++i) {
    ParamBlock block = problem.intrinsics;
    block.states = problem.intrinsics.states;
    problem.extra_intrinsics.push_back(block);
    problem.camera_intrinsics[i] = static_cast<int>(problem.extra_intrinsics.size());
  }
  if (problem.pixel_aspect_sigma <= 0.0) {
    problem.pixel_aspect_sigma = 1e-3;
  }
}

void add_focal_smoothness(SolveProblem& problem, double sigma_px) {
  problem.terms.push_back(std::make_shared<FocalSmoothnessTerm>(sigma_px));
}

ZoomCurve zoom_curve_of(const SolveProblem& problem) {
  ZoomCurve curve;
  std::vector<std::size_t> order(problem.cameras.size());
  for (std::size_t i = 0; i < order.size(); ++i) {
    order[i] = i;
  }
  std::sort(order.begin(), order.end(),
            [&](std::size_t a, std::size_t b) { return problem.frames[a] < problem.frames[b]; });
  for (const std::size_t i : order) {
    const std::size_t set = problem.camera_intrinsics.empty()
                                ? 0
                                : static_cast<std::size_t>(problem.camera_intrinsics[i]);
    const std::vector<double>& v =
        set == 0 ? problem.intrinsics.values : problem.extra_intrinsics[set - 1].values;
    curve.frames.push_back(problem.frames[i]);
    curve.focal.push_back(v[0]);
  }
  return curve;
}

FocusBreathing fit_focus_breathing(const ZoomCurve& curve,
                                   const std::vector<double>& focus_distance_m) {
  FocusBreathing fit;
  const std::size_t n = std::min(curve.focal.size(), focus_distance_m.size());
  if (n < 3) {
    return fit;
  }
  const double far = *std::max_element(focus_distance_m.begin(),
                                       focus_distance_m.begin() + static_cast<std::ptrdiff_t>(n));
  // f = f_ref + (f_ref c) * (1/d - 1/d_far): linear in (f_ref, f_ref c).
  Eigen::MatrixXd a(static_cast<Eigen::Index>(n), 2);
  Eigen::VectorXd y(static_cast<Eigen::Index>(n));
  for (std::size_t i = 0; i < n; ++i) {
    a(static_cast<Eigen::Index>(i), 0) = 1.0;
    a(static_cast<Eigen::Index>(i), 1) = 1.0 / focus_distance_m[i] - 1.0 / far;
    y(static_cast<Eigen::Index>(i)) = curve.focal[i];
  }
  const Eigen::Vector2d x = a.colPivHouseholderQr().solve(y);
  fit.reference_focal = x(0);
  fit.coefficient = std::abs(x(0)) > 0.0 ? x(1) / x(0) : 0.0;
  fit.rms_px = std::sqrt((a * x - y).squaredNorm() / static_cast<double>(n));
  return fit;
}

}  // namespace librecam
