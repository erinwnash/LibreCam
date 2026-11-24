#include "librecam/two_view.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <string>

namespace librecam {

namespace {

constexpr int kMinMatches = 8;

Error fail(const std::string& message) {
  return Error{"two view: " + message};
}

// Angle at the triangulated point between the rays back to the two camera centres.
double parallax_at(const Eigen::Matrix3d& rotation, const Vec3& translation, const Vec2& a,
                   const Vec2& b, const Intrinsics& k) {
  const Vec3 ra = unproject(k, a);
  const Vec3 rb = unproject(k, b);
  // x2 = R x1 + t. Least-squares depths along the rays: d1 * ra = point, d2 * rb = R point + t.
  Eigen::Matrix<double, 3, 2> system;
  system.col(0) = rotation * ra;
  system.col(1) = -rb;
  const Eigen::Vector2d depth = system.colPivHouseholderQr().solve(-translation);
  const Vec3 point = depth(0) * ra;
  const Vec3 centre_two = -rotation.transpose() * translation;
  const Vec3 to_first = -point;
  const Vec3 to_second = centre_two - point;
  const double product = to_first.norm() * to_second.norm();
  if (!(product > 1e-12)) {
    return 0.0;
  }
  return std::acos(std::clamp(to_first.dot(to_second) / product, -1.0, 1.0));
}

}  // namespace

Result<TwoViewResult> estimate_relative_pose(const std::vector<Match>& matches,
                                             const TwoViewOptions& options) {
  const std::size_t n = matches.size();
  if (n < static_cast<std::size_t>(kMinMatches)) {
    return fail("at least " + std::to_string(kMinMatches) + " matches are required");
  }
  const Intrinsics& k = options.calibration;
  if (!(k.fx > 0.0) || !(k.fy > 0.0) || !std::isfinite(k.cx) || !std::isfinite(k.cy)) {
    return fail("calibration intrinsics are required");
  }
  if (options.max_trials < 1 || !(options.threshold_px > 0.0)) {
    return fail("max_trials and threshold_px must be positive");
  }

  std::vector<cv::Point2d> first;
  std::vector<cv::Point2d> second;
  first.reserve(n);
  second.reserve(n);
  for (const Match& m : matches) {
    first.emplace_back(m.a.x(), m.a.y());
    second.emplace_back(m.b.x(), m.b.y());
  }
  const cv::Mat camera =
      (cv::Mat_<double>(3, 3) << k.fx, 0.0, k.cx, 0.0, k.fy, k.cy, 0.0, 0.0, 1.0);

  cv::UsacParams params;
  params.sampler = cv::SAMPLING_UNIFORM;
  params.score = cv::SCORE_METHOD_MAGSAC;
  params.loMethod = cv::LOCAL_OPTIM_SIGMA;
  params.threshold = options.threshold_px;
  params.maxIterations = options.max_trials;
  params.confidence = 0.999;
  params.isParallel = false;  // Deterministic for a seed.
  params.randomGeneratorState = static_cast<int>(options.seed & 0x7fffffffU);

  cv::Mat inlier_mask;
  cv::Mat essential = cv::findEssentialMat(first, second, camera, camera, cv::noArray(),
                                           cv::noArray(), inlier_mask, params);
  if (essential.empty() || essential.cols != 3 || essential.rows < 3) {
    return fail("no essential matrix found");
  }
  essential =
      essential.rowRange(0, 3).clone();  // Several solutions may be stacked; take the first.

  cv::Mat rotation_cv;
  cv::Mat translation_cv;
  cv::Mat cheirality_mask = inlier_mask.clone();
  const int in_front = cv::recoverPose(essential, first, second, camera, rotation_cv,
                                       translation_cv, cheirality_mask);
  if (in_front <= 0 || rotation_cv.empty()) {
    return fail("no pose places the matches in front of both cameras");
  }

  TwoViewResult result;
  for (std::size_t i = 0; i < n; ++i) {
    if (cheirality_mask.at<unsigned char>(static_cast<int>(i)) != 0) {
      result.inliers.push_back(static_cast<int>(i));
    }
  }
  if (static_cast<int>(result.inliers.size()) < options.min_inliers) {
    return fail("only " + std::to_string(result.inliers.size()) + " matches agree, " +
                std::to_string(options.min_inliers) + " required");
  }

  Eigen::Matrix3d rotation;
  Vec3 translation;
  for (int r = 0; r < 3; ++r) {
    translation(r) = translation_cv.at<double>(r);
    for (int c = 0; c < 3; ++c) {
      rotation(r, c) = rotation_cv.at<double>(r, c);
    }
  }
  translation.normalize();
  result.relative = Pose{Sophus::SE3d{rotation_from_matrix(rotation), translation}};

  std::vector<double> angles;
  angles.reserve(result.inliers.size());
  for (const int i : result.inliers) {
    const Match& m = matches[static_cast<std::size_t>(i)];
    angles.push_back(parallax_at(rotation, translation, m.a, m.b, k));
  }
  std::nth_element(angles.begin(), angles.begin() + static_cast<std::ptrdiff_t>(angles.size() / 2),
                   angles.end());
  result.parallax_angle = angles[angles.size() / 2];
  return result;
}

PairDegeneracy assess_pair(const std::vector<Match>& matches, double sigma_px) {
  PairDegeneracy out;
  if (matches.size() < 12) {
    return out;
  }
  std::vector<cv::Point2d> first;
  std::vector<cv::Point2d> second;
  for (const Match& m : matches) {
    first.emplace_back(m.a.x(), m.a.y());
    second.emplace_back(m.b.x(), m.b.y());
  }
  cv::Mat h_mask;
  cv::Mat f_mask;
  const cv::Mat h = cv::findHomography(first, second, cv::RANSAC, 3.0 * sigma_px, h_mask);
  const cv::Mat f = cv::findFundamentalMat(first, second, cv::FM_RANSAC, 3.0 * sigma_px, 0.999, f_mask);
  if (h.empty() || f.empty() || f.rows != 3) {
    return out;
  }
  const double n = static_cast<double>(matches.size());
  const double r = 4.0;                      // the dimension of the data: a point in each of two images
  const double lambda1 = std::log(r);
  const double lambda2 = std::log(r * n);
  const double lambda3 = 2.0;
  const auto rho = [&](double e2, double d) {
    return std::min(e2 / (sigma_px * sigma_px), lambda3 * (r - d));
  };
  double gh = lambda1 * 2.0 * n + lambda2 * 8.0;  // homography: model dimension 2, 8 parameters
  double gf = lambda1 * 3.0 * n + lambda2 * 7.0;  // fundamental: model dimension 3, 7 parameters
  for (std::size_t i = 0; i < matches.size(); ++i) {
    // Homography: the squared distance from the point mapped into the second view (transfer error).
    const double x = first[i].x;
    const double y = first[i].y;
    const double w = h.at<double>(2, 0) * x + h.at<double>(2, 1) * y + h.at<double>(2, 2);
    const double px = (h.at<double>(0, 0) * x + h.at<double>(0, 1) * y + h.at<double>(0, 2)) / w;
    const double py = (h.at<double>(1, 0) * x + h.at<double>(1, 1) * y + h.at<double>(1, 2)) / w;
    gh += rho((px - second[i].x) * (px - second[i].x) + (py - second[i].y) * (py - second[i].y), 2.0);
    // Fundamental: the Sampson distance to the epipolar constraint.
    const double fx = f.at<double>(0, 0) * x + f.at<double>(0, 1) * y + f.at<double>(0, 2);
    const double fy = f.at<double>(1, 0) * x + f.at<double>(1, 1) * y + f.at<double>(1, 2);
    const double fz = f.at<double>(2, 0) * x + f.at<double>(2, 1) * y + f.at<double>(2, 2);
    const double tx = f.at<double>(0, 0) * second[i].x + f.at<double>(1, 0) * second[i].y + f.at<double>(2, 0);
    const double ty = f.at<double>(0, 1) * second[i].x + f.at<double>(1, 1) * second[i].y + f.at<double>(2, 1);
    const double constraint = second[i].x * fx + second[i].y * fy + fz;
    const double denominator = fx * fx + fy * fy + tx * tx + ty * ty;
    gf += rho(denominator > 0.0 ? constraint * constraint / denominator : 0.0, 3.0);
  }
  out.gric_homography = gh;
  out.gric_fundamental = gf;
  out.degenerate = gh <= gf;
  return out;
}

}  // namespace librecam
