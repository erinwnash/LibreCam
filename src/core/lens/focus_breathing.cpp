#include "lens/focus_breathing.hpp"

#include <ceres/ceres.h>

#include <algorithm>
#include <cmath>
#include <set>
#include <utility>

#include "lens/brown_conrady.hpp"

namespace librecam {

namespace {

constexpr std::size_t kParamCount = static_cast<std::size_t>(FocusBreathingParam::kCount);
constexpr std::size_t kBcParamCount = 4;                    // k1, k2, p1, p2
constexpr int kSolved = static_cast<int>(kParamCount) - 1;  // all but inv_focus
constexpr double kMinMagnification = 0.2;
constexpr std::size_t kMinSamples = 8;
constexpr double kSameFocusTolerance = 1e-9;

constexpr std::size_t idx(FocusBreathingParam p) {
  return static_cast<std::size_t>(p);
}

class FocusBreathingLensModel final : public LensModel {
 public:
  FocusBreathingLensModel() {
    auto bc = make_brown_conrady_lens_model(2);
    bc_ = std::move(bc.value());
    metas_ = {
        LensParamMeta{.name = "inv_focus",
                      .unit = "1/m",
                      .default_value = 0.0,
                      .min_value = -0.1,  // slightly below 0 so a step from infinity stays valid
                      .max_value = 10.0,
                      .default_prior_sigma = 1e-3},
        LensParamMeta{.name = "breathing",
                      .unit = "m",
                      .default_value = 0.0,
                      .min_value = -0.1,
                      .max_value = 0.5,
                      .default_prior_sigma = 0.02},
        LensParamMeta{.name = "k1_inf",
                      .unit = "dimensionless",
                      .default_value = 0.0,
                      .min_value = -1.0,
                      .max_value = 1.0,
                      .default_prior_sigma = 0.1},
        LensParamMeta{.name = "k1_slope",
                      .unit = "m",
                      .default_value = 0.0,
                      .min_value = -0.5,
                      .max_value = 0.5,
                      .default_prior_sigma = 0.05},
        LensParamMeta{.name = "k2",
                      .unit = "dimensionless",
                      .default_value = 0.0,
                      .min_value = -1.0,
                      .max_value = 1.0,
                      .default_prior_sigma = 0.05},
        LensParamMeta{.name = "p1",
                      .unit = "dimensionless",
                      .default_value = 0.0,
                      .min_value = -0.1,
                      .max_value = 0.1,
                      .default_prior_sigma = 0.005},
        LensParamMeta{.name = "p2",
                      .unit = "dimensionless",
                      .default_value = 0.0,
                      .min_value = -0.1,
                      .max_value = 0.1,
                      .default_prior_sigma = 0.005},
    };
  }

  [[nodiscard]] std::string_view id() const override {
    return "focus_breathing";
  }
  [[nodiscard]] int version() const override {
    return 1;
  }
  [[nodiscard]] int parameter_count() const override {
    return static_cast<int>(kParamCount);
  }
  [[nodiscard]] std::span<const LensParamMeta> parameters() const override {
    return metas_;
  }

  ValidityDomain validity_domain(const double* params) const override {
    if (params == nullptr) {
      return ValidityDomain{};
    }
    const double m = magnification(params);
    if (!(m > kMinMagnification)) {
      return ValidityDomain{};
    }
    const std::array<double, kBcParamCount> q = bc_params(params);
    ValidityDomain d = bc_->validity_domain(q.data());
    d.max_distorted_radius *= m;
    return d;
  }

  bool distort(const double* params, const Vec2& undistorted, Vec2& distorted,
               double* d_params = nullptr, double* d_point = nullptr) const override {
    if (!is_valid_undistorted(params, undistorted)) {
      return false;
    }
    const double inv = params[idx(FocusBreathingParam::kInvFocus)];
    const double beta = params[idx(FocusBreathingParam::kBreathing)];
    const double slope = params[idx(FocusBreathingParam::kK1Slope)];
    const double m = magnification(params);
    const std::array<double, kBcParamCount> q = bc_params(params);

    std::array<double, 2 * kBcParamCount> jp{};
    std::array<double, 4> jx{};
    Vec2 base;
    if (!bc_->distort(q.data(), undistorted, base, jp.data(), jx.data())) {
      return false;
    }
    distorted = m * base;
    if (d_point != nullptr) {
      for (std::size_t i = 0; i < 4; ++i) {
        d_point[i] = m * jx[i];
      }
    }
    if (d_params != nullptr) {
      for (std::size_t row = 0; row < 2; ++row) {
        const double* b = &jp[row * kBcParamCount];  // d(base_row)/d(k1,k2,p1,p2)
        double* out = &d_params[row * kParamCount];
        out[idx(FocusBreathingParam::kInvFocus)] =
            beta * base[static_cast<Eigen::Index>(row)] + m * b[0] * slope;
        out[idx(FocusBreathingParam::kBreathing)] = inv * base[static_cast<Eigen::Index>(row)];
        out[idx(FocusBreathingParam::kK1Inf)] = m * b[0];
        out[idx(FocusBreathingParam::kK1Slope)] = m * b[0] * inv;
        out[idx(FocusBreathingParam::kK2)] = m * b[1];
        out[idx(FocusBreathingParam::kP1)] = m * b[2];
        out[idx(FocusBreathingParam::kP2)] = m * b[3];
      }
    }
    return true;
  }

  bool undistort(const double* params, const Vec2& distorted, Vec2& undistorted) const override {
    if (!is_valid_distorted(params, distorted)) {
      return false;
    }
    const double m = magnification(params);
    const std::array<double, kBcParamCount> q = bc_params(params);
    return bc_->undistort(q.data(), distorted / m, undistorted);
  }

 private:
  static double magnification(const double* p) {
    return 1.0 + p[idx(FocusBreathingParam::kBreathing)] * p[idx(FocusBreathingParam::kInvFocus)];
  }
  static std::array<double, kBcParamCount> bc_params(const double* p) {
    return {p[idx(FocusBreathingParam::kK1Inf)] +
                p[idx(FocusBreathingParam::kK1Slope)] * p[idx(FocusBreathingParam::kInvFocus)],
            p[idx(FocusBreathingParam::kK2)], p[idx(FocusBreathingParam::kP1)],
            p[idx(FocusBreathingParam::kP2)]};
  }

  std::unique_ptr<LensModel> bc_;
  std::array<LensParamMeta, kParamCount> metas_;
};

/// One sample's residual in the six solved parameters; inv_focus is data.
class SampleCost final : public ceres::SizedCostFunction<2, kSolved> {
 public:
  SampleCost(const LensModel& model, BreathingSample s) : model_(&model), s_(std::move(s)) {}

  bool Evaluate(const double* const* x, double* residuals, double** jacobians) const override {
    std::array<double, kParamCount> p{};
    p[0] = s_.inv_focus;
    std::copy(x[0], x[0] + kSolved, p.begin() + 1);
    Vec2 d;
    std::array<double, 2 * kParamCount> dp{};
    if (!model_->distort(p.data(), s_.undistorted, d, dp.data(), nullptr)) {
      return false;
    }
    residuals[0] = d.x() - s_.distorted.x();
    residuals[1] = d.y() - s_.distorted.y();
    if (jacobians != nullptr && jacobians[0] != nullptr) {
      for (std::size_t row = 0; row < 2; ++row) {
        for (std::size_t col = 0; col < kParamCount - 1; ++col) {
          jacobians[0][row * (kParamCount - 1) + col] = dp[row * kParamCount + col + 1];
        }
      }
    }
    return true;
  }

 private:
  const LensModel* model_;
  BreathingSample s_;
};

}  // namespace

std::unique_ptr<LensModel> make_focus_breathing_lens_model() {
  return std::make_unique<FocusBreathingLensModel>();
}

Result<BreathingFit> fit_focus_breathing(const std::vector<BreathingSample>& samples,
                                         std::vector<double> start) {
  const auto model = make_focus_breathing_lens_model();
  if (start.empty()) {
    start = model->default_parameters();
  }
  if (start.size() != kParamCount) {
    return Error{"The starting parameters must have " + std::to_string(kParamCount) + " values."};
  }
  if (samples.size() < kMinSamples) {
    return Error{"At least " + std::to_string(kMinSamples) + " samples are needed."};
  }
  std::set<long long> focus_values;
  for (const BreathingSample& s : samples) {
    if (!std::isfinite(s.inv_focus) || s.inv_focus < 0.0 || !s.undistorted.allFinite() ||
        !s.distorted.allFinite()) {
      return Error{"A sample has a negative focus inverse or a non-finite point."};
    }
    focus_values.insert(std::llround(s.inv_focus / kSameFocusTolerance));
  }
  if (focus_values.size() < 2) {
    return Error{"The samples must come from at least two different focus distances."};
  }

  std::array<double, kParamCount - 1> x{};
  std::copy(start.begin() + 1, start.end(), x.begin());
  ceres::Problem problem;
  for (const BreathingSample& s : samples) {
    problem.AddResidualBlock(new SampleCost(*model, s), nullptr, x.data());
  }
  ceres::Solver::Options options;
  options.linear_solver_type = ceres::DENSE_QR;
  options.max_num_iterations = 200;
  options.num_threads = 1;
  options.function_tolerance = 1e-16;
  options.gradient_tolerance = 1e-14;
  options.parameter_tolerance = 1e-14;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  if (!summary.IsSolutionUsable()) {
    return Error{"The focus breathing fit failed: " + summary.message};
  }

  BreathingFit fit;
  fit.parameters.assign(kParamCount, 0.0);
  std::ranges::copy(x, fit.parameters.begin() + 1);
  fit.converged = summary.termination_type == ceres::CONVERGENCE;
  fit.rms = std::sqrt(2.0 * summary.final_cost / (2.0 * static_cast<double>(samples.size())));
  return fit;
}

Sophus::SE3d shift_to_entrance_pupil(const Sophus::SE3d& camera_from_world, double offset) {
  const Eigen::Matrix3d r = camera_from_world.rotationMatrix();
  const Vec3 centre = -(r.transpose() * camera_from_world.translation());
  const Vec3 axis = r.transpose() * Vec3::UnitZ();
  const Vec3 moved = centre + offset * axis;
  return {camera_from_world.so3(), -(r * moved)};
}

}  // namespace librecam
