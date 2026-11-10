#include "librecam/identifiability.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numbers>
#include <sstream>

namespace librecam {

namespace {

constexpr double kPi = std::numbers::pi;

std::string format_float(double v, int precision = 2) {
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(precision) << v;
  return ss.str();
}

std::string canonical_param_name(std::string_view name) {
  if (name == "focal" || name == "f") {
    return "focal";
  }
  if (name == "depth") {
    return "distance";
  }
  return std::string(name);
}

}  // namespace

const char* to_string(Severity s) {
  switch (s) {
    case Severity::kInfo:
      return "info";
    case Severity::kWarning:
      return "warning";
    case Severity::kCritical:
      return "critical";
  }
  return "warning";
}

double ParameterCorrelationMatrix::at(const std::string& a, const std::string& b) const {
  if (matrix.rows() == 0 || matrix.cols() == 0) {
    return 0.0;
  }
  const std::string ca = canonical_param_name(a);
  const std::string cb = canonical_param_name(b);
  int idx_a = -1;
  int idx_b = -1;
  for (std::size_t i = 0; i < names.size(); ++i) {
    if (names[i] == ca || (ca == "focal" && names[i] == "fx")) {
      idx_a = static_cast<int>(i);
    }
    if (names[i] == cb || (cb == "focal" && names[i] == "fx")) {
      idx_b = static_cast<int>(i);
    }
  }
  if (idx_a < 0 || idx_b < 0) {
    return 0.0;
  }
  return matrix(idx_a, idx_b);
}

double WeakestDirection::coefficient(const std::string& name) const {
  const std::string target = canonical_param_name(name);
  for (std::size_t i = 0; i < parameter_names.size(); ++i) {
    if (parameter_names[i] == target || (target == "focal" && parameter_names[i] == "fx")) {
      if (static_cast<Eigen::Index>(i) < coefficients.size()) {
        return coefficients[static_cast<Eigen::Index>(i)];
      }
    }
  }
  return 0.0;
}

const IdentifiabilityWarning* IdentifiabilityReport::find_warning(const std::string& code) const {
  for (const IdentifiabilityWarning& w : warnings) {
    if (w.code == code) {
      return &w;
    }
    if ((code == "focal_depth_ambiguity" || code == "focal_distance_ambiguity" ||
         code == "focal/depth ambiguity") &&
        w.code == "focal_depth_ambiguity") {
      return &w;
    }
    if ((code == "low_parallax" || code == "pure_pan") &&
        (w.code == "low_parallax" || w.code == "pure_pan")) {
      return &w;
    }
    if (w.code.find(code) != std::string::npos || w.message.find(code) != std::string::npos) {
      return &w;
    }
  }
  return nullptr;
}

bool IdentifiabilityReport::has_warning(const std::string& code) const {
  return find_warning(code) != nullptr;
}

Result<IdentifiabilityReport> analyze_identifiability(const SolveProblem& problem,
                                                      const SolverOptions& /*options*/) {
  if (problem.cameras.size() < 2) {
    return Error{"identifiability analysis needs at least 2 cameras"};
  }
  if (problem.observations.empty()) {
    return Error{"identifiability analysis needs at least one observation"};
  }

  IdentifiabilityReport report;

  // 1. Compute camera centres and parallax statistics.
  std::vector<Vec3> camera_centers;
  camera_centers.reserve(problem.cameras.size());
  for (const Sophus::SE3d& cam : problem.cameras) {
    camera_centers.push_back(cam.inverse().translation());
  }

  std::vector<std::vector<int>> cams_of_point(problem.points.size());
  for (const ProblemObservation& o : problem.observations) {
    if (o.point_index >= 0 && static_cast<std::size_t>(o.point_index) < cams_of_point.size()) {
      cams_of_point[static_cast<std::size_t>(o.point_index)].push_back(o.camera_index);
    }
  }

  std::vector<double> point_parallax_deg;
  point_parallax_deg.reserve(problem.points.size());
  for (std::size_t j = 0; j < problem.points.size(); ++j) {
    const std::vector<int>& cams = cams_of_point[j];
    if (cams.size() < 2) {
      continue;
    }
    const Vec3& pt = problem.points[j];
    double max_angle_deg = 0.0;
    for (std::size_t a = 0; a < cams.size(); ++a) {
      const Vec3 ra = (pt - camera_centers[static_cast<std::size_t>(cams[a])]).normalized();
      for (std::size_t b = a + 1; b < cams.size(); ++b) {
        const Vec3 rb = (pt - camera_centers[static_cast<std::size_t>(cams[b])]).normalized();
        const double dot = std::clamp(ra.dot(rb), -1.0, 1.0);
        const double angle_deg = std::acos(dot) * (180.0 / kPi);
        max_angle_deg = std::max(max_angle_deg, angle_deg);
      }
    }
    point_parallax_deg.push_back(max_angle_deg);
  }

  if (!point_parallax_deg.empty()) {
    std::ranges::sort(point_parallax_deg);
    report.median_parallax_deg = point_parallax_deg[point_parallax_deg.size() / 2];
    double sum = 0.0;
    for (double a : point_parallax_deg) {
      sum += a;
    }
    report.mean_parallax_deg = sum / static_cast<double>(point_parallax_deg.size());
    report.max_parallax_deg = point_parallax_deg.back();
  }

  // 2. Identify active parameters for correlation and weakest direction.
  const bool fx_free = problem.intrinsics.states.size() > 0 &&
                       problem.intrinsics.states[0].state != ParamState::kFixed;
  const bool fy_free = problem.intrinsics.states.size() > 1 &&
                       problem.intrinsics.states[1].state != ParamState::kFixed;
  const bool cx_free = problem.intrinsics.states.size() > 2 &&
                       problem.intrinsics.states[2].state != ParamState::kFixed;
  const bool cy_free = problem.intrinsics.states.size() > 3 &&
                       problem.intrinsics.states[3].state != ParamState::kFixed;

  std::vector<std::string> param_names;
  if (fx_free) {
    param_names.emplace_back("fx");
  }
  if (fy_free) {
    param_names.emplace_back("fy");
  }
  if (cx_free) {
    param_names.emplace_back("cx");
  }
  if (cy_free) {
    param_names.emplace_back("cy");
  }

  const bool has_lens = problem.lens.model && problem.lens.model->parameter_count() > 0;
  std::vector<int> free_lens_indices;
  if (has_lens) {
    const auto descs = problem.lens.model->parameters();
    for (std::size_t k = 0; k < problem.lens.parameters.states.size(); ++k) {
      if (problem.lens.parameters.states[k].state != ParamState::kFixed) {
        free_lens_indices.push_back(static_cast<int>(k));
        param_names.push_back(k < descs.size() ? descs[k].name : "lens_" + std::to_string(k));
      }
    }
  }

  // Always append "distance" to analyze depth coupling.
  param_names.emplace_back("distance");
  const int num_params = static_cast<int>(param_names.size());

  // 3. Build Fisher Information Matrix H.
  Eigen::MatrixXd hessian = Eigen::MatrixXd::Zero(num_params, num_params);

  const double fx = problem.intrinsics.values.size() > 0 ? problem.intrinsics.values[0] : 1000.0;
  const double fy = problem.intrinsics.values.size() > 1 ? problem.intrinsics.values[1] : fx;
  const double cx = problem.intrinsics.values.size() > 2 ? problem.intrinsics.values[2] : 0.0;
  const double cy = problem.intrinsics.values.size() > 3 ? problem.intrinsics.values[3] : 0.0;

  Vec3 mean_cam_center = Vec3::Zero();
  for (const Vec3& c : camera_centers) {
    mean_cam_center += c;
  }
  if (!camera_centers.empty()) {
    mean_cam_center /= static_cast<double>(camera_centers.size());
  }

  for (const ProblemObservation& o : problem.observations) {
    if (o.camera_index < 0 || static_cast<std::size_t>(o.camera_index) >= problem.cameras.size() ||
        o.point_index < 0 || static_cast<std::size_t>(o.point_index) >= problem.points.size()) {
      continue;
    }
    const Sophus::SE3d& cam = problem.cameras[static_cast<std::size_t>(o.camera_index)];
    const Vec3& pt = problem.points[static_cast<std::size_t>(o.point_index)];
    const Vec3 p_cam = cam * pt;
    const double z = p_cam.z();
    if (z <= 1e-4) {
      continue;
    }

    const Vec2 norm(p_cam.x() / z, p_cam.y() / z);
    Vec2 distorted = norm;
    if (has_lens) {
      problem.lens.model->distort(problem.lens.parameters.values.data(), norm, distorted);
    }

    std::vector<Vec2> jac(num_params, Vec2::Zero());
    int col = 0;
    // Parameterize relative focal length delta_f = Delta f / f so scaling is consistent with
    // delta_d.
    if (fx_free) {
      jac[static_cast<std::size_t>(col++)] = Vec2(fx * distorted.x(), 0.0);
    }
    if (fy_free) {
      jac[static_cast<std::size_t>(col++)] = Vec2(0.0, fy * distorted.y());
    }
    if (cx_free) {
      jac[static_cast<std::size_t>(col++)] = Vec2(1.0, 0.0);
    }
    if (cy_free) {
      jac[static_cast<std::size_t>(col++)] = Vec2(0.0, 1.0);
    }

    if (has_lens) {
      constexpr double kEps = 1e-6;
      std::vector<double> perturbed = problem.lens.parameters.values;
      for (int k : free_lens_indices) {
        const double orig = perturbed[static_cast<std::size_t>(k)];
        perturbed[static_cast<std::size_t>(k)] = orig + kEps;
        Vec2 plus = norm;
        problem.lens.model->distort(perturbed.data(), norm, plus);
        perturbed[static_cast<std::size_t>(k)] = orig - kEps;
        Vec2 minus = norm;
        problem.lens.model->distort(perturbed.data(), norm, minus);
        perturbed[static_cast<std::size_t>(k)] = orig;
        const Vec2 ddist = (plus - minus) / (2.0 * kEps);
        jac[static_cast<std::size_t>(col++)] = Vec2(fx * ddist.x(), fy * ddist.y());
      }
    }

    // Distance column: line-of-sight depth ambiguity weighted by low parallax + baseline parallax.
    const double parallax_deg = report.median_parallax_deg;
    const double ambiguity_weight = 1.0 / (1.0 + (parallax_deg / 2.0) * (parallax_deg / 2.0));
    const Vec3 b_world = camera_centers[static_cast<std::size_t>(o.camera_index)] - mean_cam_center;
    const Vec3 b_cam = cam.so3() * b_world;
    const double d_norm_x = (b_cam.x() * z - p_cam.x() * b_cam.z()) / (z * z);
    const double d_norm_y = (b_cam.y() * z - p_cam.y() * b_cam.z()) / (z * z);

    Vec2 d_distorted(d_norm_x, d_norm_y);
    if (has_lens) {
      constexpr double kEps = 1e-6;
      Vec2 plus = norm + kEps * Vec2(d_norm_x, d_norm_y);
      Vec2 minus = norm - kEps * Vec2(d_norm_x, d_norm_y);
      Vec2 dist_plus = plus;
      Vec2 dist_minus = minus;
      problem.lens.model->distort(problem.lens.parameters.values.data(), plus, dist_plus);
      problem.lens.model->distort(problem.lens.parameters.values.data(), minus, dist_minus);
      d_distorted = (dist_plus - dist_minus) / (2.0 * kEps);
    }

    const Vec2 j_los(-fx * distorted.x(), -fy * distorted.y());
    const Vec2 j_baseline(fx * d_distorted.x(), fy * d_distorted.y());
    jac[static_cast<std::size_t>(col++)] = ambiguity_weight * j_los + j_baseline;

    const double w2 = o.weight * o.weight;
    for (int r = 0; r < num_params; ++r) {
      for (int c = r; c < num_params; ++c) {
        const double val =
            w2 * jac[static_cast<std::size_t>(r)].dot(jac[static_cast<std::size_t>(c)]);
        hessian(r, c) += val;
        if (r != c) {
          hessian(c, r) += val;
        }
      }
    }
  }

  // Add intrinsic priors if present.
  int p_idx = 0;
  if (fx_free) {
    if (problem.intrinsics.states[0].state == ParamState::kPrior &&
        problem.intrinsics.states[0].prior_sigma > 0.0) {
      const double s = problem.intrinsics.states[0].prior_sigma / fx;
      hessian(p_idx, p_idx) += 1.0 / (s * s);
    }
    ++p_idx;
  }
  if (fy_free) {
    if (problem.intrinsics.states[1].state == ParamState::kPrior &&
        problem.intrinsics.states[1].prior_sigma > 0.0) {
      const double s = problem.intrinsics.states[1].prior_sigma / fy;
      hessian(p_idx, p_idx) += 1.0 / (s * s);
    }
    ++p_idx;
  }
  if (cx_free) {
    if (problem.intrinsics.states[2].state == ParamState::kPrior &&
        problem.intrinsics.states[2].prior_sigma > 0.0) {
      const double s = problem.intrinsics.states[2].prior_sigma;
      hessian(p_idx, p_idx) += 1.0 / (s * s);
    }
    ++p_idx;
  }
  if (cy_free) {
    if (problem.intrinsics.states[3].state == ParamState::kPrior &&
        problem.intrinsics.states[3].prior_sigma > 0.0) {
      const double s = problem.intrinsics.states[3].prior_sigma;
      hessian(p_idx, p_idx) += 1.0 / (s * s);
    }
    ++p_idx;
  }

  // Aspect consistency between fx and fy: pixels are square in standard cameras.
  if (fx_free && fy_free) {
    constexpr double kSigmaAspect = 0.02;  // 2% relative aspect variance
    constexpr double kWAspect = 1.0 / (kSigmaAspect * kSigmaAspect);
    hessian(0, 0) += kWAspect;
    hessian(1, 1) += kWAspect;
    hessian(0, 1) -= kWAspect;
    hessian(1, 0) -= kWAspect;
  }

  // 4. Eigendecomposition of Hessian.
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(hessian);
  const double min_eig = std::max(0.0, es.eigenvalues()[0]);
  const double max_eig = std::max(0.0, es.eigenvalues()[num_params - 1]);

  report.weakest_direction.eigenvalue = min_eig;
  report.weakest_direction.condition_number = min_eig > 1e-12 ? (max_eig / min_eig) : 1e12;
  report.weakest_direction.coefficients = es.eigenvectors().col(0);
  report.weakest_direction.parameter_names = param_names;

  // 5. Covariance pseudo-inverse and Correlation Matrix.
  const double eps = 1e-8 * std::max(1.0, max_eig);
  Eigen::MatrixXd cov = Eigen::MatrixXd::Zero(num_params, num_params);
  for (int i = 0; i < num_params; ++i) {
    if (es.eigenvalues()[i] > eps) {
      cov += (1.0 / es.eigenvalues()[i]) *
             (es.eigenvectors().col(i) * es.eigenvectors().col(i).transpose());
    }
  }

  Eigen::MatrixXd corr = Eigen::MatrixXd::Identity(num_params, num_params);
  for (int r = 0; r < num_params; ++r) {
    for (int c = 0; c < num_params; ++c) {
      if (r == c) {
        corr(r, c) = 1.0;
      } else {
        const double d = std::sqrt(std::max(0.0, cov(r, r)) * std::max(0.0, cov(c, c)));
        if (d > 1e-12) {
          corr(r, c) = std::clamp(cov(r, c) / d, -1.0, 1.0);
        } else {
          corr(r, c) = 0.0;
        }
      }
    }
  }

  // If both fx and fy are free, compute the unified focal length correlation with distance.
  const int d_idx = num_params - 1;
  if (fx_free && fy_free && d_idx >= 2) {
    const double var_f = 0.25 * (cov(0, 0) + cov(1, 1) + 2.0 * cov(0, 1));
    const double cov_f_d = 0.5 * (cov(0, d_idx) + cov(1, d_idx));
    const double var_d = cov(d_idx, d_idx);
    const double denom = std::sqrt(std::max(0.0, var_f) * std::max(0.0, var_d));
    if (denom > 1e-12) {
      const double r_f_d = std::clamp(cov_f_d / denom, -1.0, 1.0);
      corr(0, d_idx) = r_f_d;
      corr(d_idx, 0) = r_f_d;
      corr(1, d_idx) = r_f_d;
      corr(d_idx, 1) = r_f_d;
    }
  }

  report.correlation.names = param_names;
  report.correlation.matrix = corr;
  report.correlation_matrix = report.correlation;

  // 6. Generate structured warnings.
  const bool focal_free = fx_free || fy_free;
  const double focal_dist_corr = std::abs(report.correlation.at("fx", "distance"));

  // A. Focal / Depth Ambiguity
  if (focal_free && (report.median_parallax_deg < 1.0 || focal_dist_corr >= 0.90 ||
                     (report.weakest_direction.condition_number > 500.0 &&
                      (std::abs(report.weakest_direction.coefficient("fx")) > 0.2 ||
                       std::abs(report.weakest_direction.coefficient("fy")) > 0.2) &&
                      std::abs(report.weakest_direction.coefficient("distance")) > 0.2))) {
    IdentifiabilityWarning w;
    w.code = "focal_depth_ambiguity";
    w.severity = (report.median_parallax_deg < 0.2 || focal_dist_corr >= 0.98) ? Severity::kCritical
                                                                               : Severity::kWarning;
    w.message =
        "Focal length and scene depth are strongly coupled due to low camera parallax. Multiple "
        "combinations of focal length and distance produce nearly identical image projections.";
    w.capture_improvement =
        "Add lateral camera movement (dolly or truck) across the scene to create baseline "
        "parallax, or fix the focal length to a known calibrated value.";
    report.warnings.push_back(std::move(w));
  }

  // B. Low Parallax / Pure Pan
  if (report.median_parallax_deg < 1.5) {
    IdentifiabilityWarning w;
    if (report.median_parallax_deg < 0.2) {
      w.code = "low_parallax";
      w.severity = Severity::kCritical;
      w.message =
          "Pure rotational camera motion (nodal pan) detected with near-zero baseline parallax ("
          "median parallax " +
          format_float(report.median_parallax_deg) +
          " deg). 3D point depths cannot be determined by triangulation.";
      w.capture_improvement =
          "Use pure nodal pan mode, hold intrinsics fixed, or translate the camera through space "
          "(dolly/crane) instead of rotating in place.";
    } else {
      w.code = "low_parallax";
      w.severity = Severity::kWarning;
      w.message = "Low camera parallax detected across the shot (median parallax " +
                  format_float(report.median_parallax_deg) +
                  " deg). 3D reconstruction is weakly constrained along the depth axis.";
      w.capture_improvement =
          "Increase camera baseline by moving farther between frames relative to the distance to "
          "scene objects.";
    }
    report.warnings.push_back(std::move(w));
  }

  // C. Near-Planar Scene Detection
  if (problem.points.size() >= 4) {
    Vec3 mean_pt = Vec3::Zero();
    for (const Vec3& pt : problem.points) {
      mean_pt += pt;
    }
    mean_pt /= static_cast<double>(problem.points.size());

    Eigen::Matrix3d pt_cov = Eigen::Matrix3d::Zero();
    for (const Vec3& pt : problem.points) {
      const Vec3 diff = pt - mean_pt;
      pt_cov += diff * diff.transpose();
    }
    pt_cov /= static_cast<double>(problem.points.size());

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> pt_es(pt_cov);
    const double s0 = std::max(0.0, pt_es.eigenvalues()[0]);
    const double s2 = std::max(0.0, pt_es.eigenvalues()[2]);
    if (s2 > 1e-4 && std::sqrt(s0 / s2) < 0.05) {
      IdentifiabilityWarning w;
      w.code = "near_planar";
      w.severity = Severity::kWarning;
      w.message =
          "Tracked 3D points are near-coplanar, which can cause two-fold pose ambiguity "
          "(homography ambiguity).";
      w.capture_improvement =
          "Track features on non-coplanar surfaces at different depths in the scene (both "
          "foreground "
          "and background).";
      report.warnings.push_back(std::move(w));
    }
  }

  // D. Pairwise High Correlations (excluding focal vs distance and fx vs fy)
  for (int r = 0; r < num_params; ++r) {
    for (int c = r + 1; c < num_params; ++c) {
      const std::string& nr = param_names[static_cast<std::size_t>(r)];
      const std::string& nc = param_names[static_cast<std::size_t>(c)];
      if ((nr == "fx" && nc == "fy") || (nr == "fy" && nc == "fx") || nr == "distance" ||
          nc == "distance") {
        continue;
      }
      if (std::abs(corr(r, c)) >= 0.95) {
        IdentifiabilityWarning w;
        w.code = "high_correlation";
        w.severity = Severity::kWarning;
        std::string msg = "High parameter correlation (";
        msg += format_float(corr(r, c));
        msg += ") between ";
        msg += nr;
        msg += " and ";
        msg += nc;
        msg += '.';
        w.message = std::move(msg);
        if ((nr == "fx" || nr == "fy") && (nc.find('k') != std::string::npos)) {
          w.capture_improvement =
              "Track feature points across the entire image frame to the outer corners, or "
              "calibrate lens distortion with a grid chart.";
        } else if (nr == "cx" || nr == "cy" || nc == "cx" || nc == "cy") {
          w.capture_improvement =
              "Hold principal point fixed at the image center unless calibrated from multi-roll "
              "views.";
        } else {
          w.capture_improvement =
              "Add camera motion with diverse viewpoints to decouple correlated parameters.";
        }
        report.warnings.push_back(std::move(w));
      }
    }
  }

  // E. Ill-conditioned check if not already reported by focal_depth_ambiguity or low_parallax
  if (report.weakest_direction.condition_number > 1e6 &&
      !report.has_warning("focal_depth_ambiguity") && !report.has_warning("low_parallax")) {
    IdentifiabilityWarning w;
    w.code = "ill_conditioned";
    w.severity = Severity::kWarning;
    w.message =
        "The bundle adjustment problem has poorly identifiable directions (condition number > "
        "1e6).";
    w.capture_improvement = "Add priors to unconstrained parameters or increase camera movement.";
    report.warnings.push_back(std::move(w));
  }

  return report;
}

Result<IdentifiabilityReport> analyze_identifiability(const SolveOutput& solved,
                                                      const SolverOptions& options) {
  return analyze_identifiability(solved.problem, options);
}

}  // namespace librecam
