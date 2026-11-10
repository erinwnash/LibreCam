#include "librecam/line_constraint.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <utility>

#include "librecam/lens_model.hpp"
#include "librecam/lens_residual.hpp"

namespace librecam {

namespace {

// Signed perpendicular distances of `points` from their total-least-squares line. The normal's
// sign follows the first-to-last direction so it does not flip under small parameter changes.
// Also reports the line (centroid and unit normal).
void straightness(const std::vector<Vec2>& points, std::vector<double>& distances, Vec2& centroid,
                  Vec2& normal) {
  centroid = Vec2::Zero();
  for (const Vec2& p : points) {
    centroid += p;
  }
  centroid /= static_cast<double>(points.size());
  Eigen::Matrix2d scatter = Eigen::Matrix2d::Zero();
  for (const Vec2& p : points) {
    const Vec2 d = p - centroid;
    scatter += d * d.transpose();
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eigen(scatter);
  normal = eigen.eigenvectors().col(0);  // Smallest eigenvalue: across the line.
  const Vec2 along = points.back() - points.front();
  if ((along.x() * normal.y()) - (along.y() * normal.x()) < 0.0) {
    normal = -normal;
  }
  distances.resize(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    distances[i] = normal.dot(points[i] - centroid);
  }
}

class LineStraightnessCost final : public ceres::CostFunction {
 public:
  LineStraightnessCost(std::shared_ptr<const LensModel> model, const LineConstraint& line)
      : model_(std::move(model)), points_(line.points), weight_(1.0 / line.sigma_px) {
    set_num_residuals(static_cast<int>(points_.size()));
    mutable_parameter_block_sizes()->push_back(4);
    mutable_parameter_block_sizes()->push_back(model_->parameter_count());
  }

  bool Evaluate(double const* const* parameters, double* residuals,
                double** jacobians) const override {
    const std::size_t count = points_.size();
    std::vector<double> base(count);
    if (!residuals_at(parameters[0], parameters[1], base)) {
      return false;
    }
    std::copy(base.begin(), base.end(), residuals);
    if (jacobians == nullptr) {
      return true;
    }
    const std::array<int, 2> sizes = {4, model_->parameter_count()};
    // Relative steps: large enough to sit above the accuracy of the iterative undistortion.
    const std::array<double, 2> steps = {1e-4, 1e-5};
    std::vector<double> plus(count);
    std::vector<double> minus(count);
    for (std::size_t block = 0; block < 2; ++block) {
      if (jacobians[block] == nullptr) {
        continue;
      }
      const int size = sizes.at(block);
      std::vector<double> x(parameters[block], parameters[block] + size);
      for (int j = 0; j < size; ++j) {
        const auto column = static_cast<std::size_t>(j);
        const double saved = x[column];
        const double h = steps.at(block) * std::max(1.0, std::abs(saved));
        x[column] = saved + h;
        const bool ok_plus = block == 0 ? residuals_at(x.data(), parameters[1], plus)
                                        : residuals_at(parameters[0], x.data(), plus);
        x[column] = saved - h;
        const bool ok_minus = block == 0 ? residuals_at(x.data(), parameters[1], minus)
                                         : residuals_at(parameters[0], x.data(), minus);
        x[column] = saved;
        if (!ok_plus || !ok_minus) {
          return false;
        }
        for (std::size_t i = 0; i < count; ++i) {
          jacobians[block][(i * static_cast<std::size_t>(size)) + column] =
              (plus[i] - minus[i]) / (2.0 * h);
        }
      }
    }
    return true;
  }

 private:
  bool residuals_at(const double* k, const double* lens, std::vector<double>& out) const {
    const Intrinsics intrinsics{k[0], k[1], k[2], k[3]};
    std::vector<Vec2> straight(points_.size());
    for (std::size_t i = 0; i < points_.size(); ++i) {
      Vec2 undistorted = Vec2::Zero();
      if (!model_->undistort(lens, pixel_to_normalized(intrinsics, points_[i]), undistorted)) {
        return false;
      }
      straight[i] = normalized_to_pixel(intrinsics, undistorted);
    }
    Vec2 centroid = Vec2::Zero();
    Vec2 normal = Vec2::Zero();
    straightness(straight, out, centroid, normal);
    for (double& r : out) {
      r *= weight_;
    }
    return true;
  }

  std::shared_ptr<const LensModel> model_;
  std::vector<Vec2> points_;
  double weight_;
};

}  // namespace

LineDiagnostics analyse_line(const LineConstraint& line, const Vec2& principal_point,
                             double min_centre_offset) {
  LineDiagnostics out;
  if (line.points.size() < 3) {
    out.note = "a line needs at least 3 points";
    return out;
  }
  std::vector<double> distances;
  Vec2 centroid = Vec2::Zero();
  Vec2 normal = Vec2::Zero();
  straightness(line.points, distances, centroid, normal);
  const Vec2 along(-normal.y(), normal.x());
  double lo = 0.0;
  double hi = 0.0;
  for (const Vec2& p : line.points) {
    const double s = along.dot(p - centroid);
    lo = std::min(lo, s);
    hi = std::max(hi, s);
  }
  out.length_px = hi - lo;
  out.centre_distance_px = std::abs(normal.dot(principal_point - centroid));
  for (const double d : distances) {
    out.bow_px = std::max(out.bow_px, std::abs(d));
  }
  if (!(out.length_px > 0.0)) {
    out.note = "the points of this line coincide";
  } else if (out.centre_distance_px < min_centre_offset * out.length_px) {
    out.note =
        "this line passes through the image centre, where distortion leaves lines "
        "straight; draw lines nearer the edges of the frame";
  } else {
    out.informative = true;
  }
  return out;
}

Result<std::unique_ptr<ceres::CostFunction>> make_line_cost(std::shared_ptr<const LensModel> model,
                                                            const LineConstraint& line) {
  if (!model) {
    return Error{"a line constraint needs a lens model"};
  }
  if (line.points.size() < 3) {
    return Error{"a line constraint needs at least 3 points"};
  }
  if (!std::isfinite(line.sigma_px) || line.sigma_px <= 0.0) {
    return Error{"a line constraint needs a positive sigma"};
  }
  return std::unique_ptr<ceres::CostFunction>(
      std::make_unique<LineStraightnessCost>(std::move(model), line));
}

Result<LineCalibration> calibrate_lens_from_lines(const std::vector<LineConstraint>& lines,
                                                  const Intrinsics& intrinsics,
                                                  const LensBlock& start,
                                                  const LineCalibrationOptions& options) {
  if (!start.model) {
    return Error{"line calibration needs a lens model"};
  }
  const auto count = static_cast<std::size_t>(start.model->parameter_count());
  if (start.parameters.values.size() != count || start.parameters.states.size() != count) {
    return Error{"lens block does not match its model's parameter count"};
  }

  LineCalibration out;
  out.lens = start;
  const Vec2 centre(intrinsics.cx, intrinsics.cy);
  for (const LineConstraint& line : lines) {
    out.lines.push_back(analyse_line(line, centre, options.min_centre_offset));
    out.informative_lines += out.lines.back().informative ? 1 : 0;
  }
  if (out.informative_lines == 0) {
    return Error{"no line constrains the lens: draw at least one line away from the image centre"};
  }

  std::vector<double> k = {intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy};
  std::vector<double>& lens = out.lens.parameters.values;
  ceres::Problem problem;
  problem.AddParameterBlock(k.data(), 4);
  problem.SetParameterBlockConstant(k.data());
  problem.AddParameterBlock(lens.data(), static_cast<int>(count));
  int residual_count = 0;
  for (const LineConstraint& line : lines) {
    Result<std::unique_ptr<ceres::CostFunction>> cost = make_line_cost(start.model, line);
    if (!cost.ok()) {
      return cost.error();
    }
    residual_count += cost.value()->num_residuals();
    problem.AddResidualBlock(cost.value().release(), nullptr, k.data(), lens.data());
  }
  for (std::size_t i = 0; i < count; ++i) {
    const ParamBlockState& state = start.parameters.states[i];
    if (state.state == ParamState::kPrior && state.prior_sigma > 0.0) {
      problem.AddResidualBlock(LensPriorCost::create(static_cast<int>(count), static_cast<int>(i),
                                                     state.prior_value, state.prior_sigma),
                               nullptr, lens.data());
    }
  }
  apply_lens_states(problem, lens.data(), start.parameters.states);

  ceres::Solver::Options solver;
  solver.max_num_iterations = options.max_iterations;
  solver.linear_solver_type = ceres::DENSE_QR;
  solver.logging_type = ceres::SILENT;
  solver.function_tolerance = 1e-12;
  solver.parameter_tolerance = 1e-12;
  ceres::Solver::Summary summary;
  ceres::Solve(solver, &problem, &summary);
  if (summary.termination_type == ceres::FAILURE) {
    return Error{"line calibration failed: " + summary.message};
  }
  out.iterations = static_cast<int>(summary.iterations.size());
  out.converged = summary.termination_type == ceres::CONVERGENCE;

  // Unweighted straightness at the solution.
  double sum = 0.0;
  for (const LineConstraint& line : lines) {
    LineConstraint unit = line;
    unit.sigma_px = 1.0;
    const auto cost = make_line_cost(start.model, unit);
    std::vector<double> residuals(line.points.size());
    const std::array<const double*, 2> blocks = {k.data(), lens.data()};
    if (!cost.ok() || !cost.value()->Evaluate(blocks.data(), residuals.data(), nullptr)) {
      return Error{"could not evaluate the lines at the solution"};
    }
    for (const double r : residuals) {
      sum += r * r;
    }
  }
  out.rms_px = std::sqrt(sum / std::max(residual_count, 1));
  return out;
}

}  // namespace librecam
