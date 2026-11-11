// Robust two-view initialisation: a five point relative pose fitted with MAGSAC++ and verified by a
// cheirality check, so every accepted correspondence triangulates in front of both cameras.

#include "librecam/two_view.hpp"

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <Eigen/SVD>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <random>

namespace librecam {

namespace {

using Mat3 = Eigen::Matrix3d;

constexpr Intrinsics DefaultViewIntrinsic{1200.0, 1200.0, 960.0, 540.0};
constexpr int kFiveSampleSize = 5;

Mat3 pose_rotation_local(const Pose& motion);
Vec3 camera_two_position(const Pose& motion);

// Similarity sending the cloud centroid to the origin and the mean distance to sqrt(2), the
// same device src/core/focal_init.cpp uses for normalised eight-point work.
Mat3 conditionCloud(const std::vector<Vec2>& points, const std::vector<int>& use) {
  Vec2 mean = Vec2::Zero();
  for (const int index : use) {
    mean += points[static_cast<std::size_t>(index)];
  }
  mean /= static_cast<double>(use.size());
  double distance = 0.0;
  for (const int index : use) {
    distance += (points[static_cast<std::size_t>(index)] - mean).norm();
  }
  distance /= static_cast<double>(use.size());
  const double scale = distance > 0.0 ? std::sqrt(2.0) / distance : 1.0;
  Mat3 transform = Mat3::Identity();
  transform(0, 0) = scale;
  transform(1, 1) = scale;
  transform(0, 2) = -scale * mean.x();
  transform(1, 2) = -scale * mean.y();
  return transform;
}

// Conditioned homogeneous pixel coordinate of a correspondence in one view: C [u; v; 1].
Vec3 conditionedRay(const Vec2& pixel, const Mat3& condition) {
  const Vec3 homog(pixel.x(), pixel.y(), 1.0);
  return condition * homog;
}

double epipolarResidualSq(const Mat3& model, const Vec3& xa, const Vec3& xb) {
  const Vec3 fa = model * xa;
  const Vec3 ftb = model.transpose() * xb;
  const double denominator =
      (fa.x() * fa.x()) + (fa.y() * fa.y()) + (ftb.x() * ftb.x()) + (ftb.y() * ftb.y());
  const double numerator = xb.dot(fa);
  return denominator > 0.0 ? (numerator * numerator) / denominator
                           : std::numeric_limits<double>::max();
}

void accumulateEpipolarNormal(Eigen::Matrix<double, 9, 9>& normal, const Vec3& xa, const Vec3& xb) {
  Eigen::Matrix<double, 9, 1> row;
  row << xb.x() * xa.x(), xb.x() * xa.y(), xb.x(), xb.y() * xa.x(), xb.y() * xa.y(), xb.y(),
      xa.x(), xa.y(), 1.0;
  normal += row * row.transpose();
}

// Conditioned least-squares essential matrix over a subset of correspondence indices, projected
// onto the rank-two manifold like the normalised eight point.
Mat3 fitEssential(const std::vector<Vec3>& first, const std::vector<Vec3>& second,
                  const std::vector<int>& subset) {
  Eigen::Matrix<double, 9, 9> normal = Eigen::Matrix<double, 9, 9>::Zero();
  for (const int index : subset) {
    accumulateEpipolarNormal(normal, first[static_cast<std::size_t>(index)],
                             second[static_cast<std::size_t>(index)]);
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 9, 9>> eigen(normal);
  const Eigen::VectorXd eigenvector = eigen.eigenvectors().col(0);
  Mat3 raw;
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      raw(row, column) = eigenvector(row * 3 + column);
    }
  }
  const Eigen::JacobiSVD<Mat3> svd(raw, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Vec3 singularValues = svd.singularValues();
  singularValues(2) = 0.0;  // Essential matrices have signature (+, +, 0).
  return svd.matrixU() * singularValues.asDiagonal() * svd.matrixV().transpose();
}

// The four rigid motions an essential matrix can describe (Hartley and Zisserman section 9.6).
std::array<Pose, 4> motionsOfEssential(const Mat3& essential) {
  const Eigen::JacobiSVD<Mat3> svd(essential, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const Mat3 u = svd.matrixU();
  const Mat3 vt = svd.matrixV().transpose();
  const Vec3 thirdColumn = u.col(2);

  const Mat3 wh{{0.0, -1.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}};
  const Mat3 wt{{0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}};

  std::array<Pose, 4> out{};
  const int choices[][2] = {{0, 0}, {0, 1}, {1, 0}, {1, 1}};
  int cursor = 0;
  for (const auto& choice : choices) {
    const bool rotationByRight = choice[0] == 0;
    const bool translationFlipped = choice[1] == 1;
    const Mat3 rotation = rotationByRight ? (u * wh * vt) : (u * wt * vt);
    const Vec3 translation = translationFlipped ? -thirdColumn : thirdColumn;
    out[static_cast<std::size_t>(cursor++)] = Pose{Sophus::SE3d{Sophus::SO3d(rotation), translation}};
  }
  return out;
}

Vec3 camera_two_position(const Pose& motion) {
  return motion.camera_from_world.inverse().translation();
}

// World estimate of one matched point seen along both backprojected rays under the motion rel.
Vec3 triangulateTwoViews(const Vec3& rayFirst, const Vec3& raySecond, const Pose& motion) {
  const Sophus::SE3d worldFromCamera = motion.camera_from_world.inverse();
  const Vec3 centreTwo = worldFromCamera.translation();
  const Vec3 directionTwoWorld = pose_rotation_local(motion) * raySecond;
  const Vec3 lineCross = rayFirst.cross(directionTwoWorld);
  const double denominator = lineCross.squaredNorm();
  if (denominator <= 1e-18) {
    return (rayFirst + directionTwoWorld).normalized();
  }
  const Vec3 offset = centreTwo;
  const double scaleAlongFirst = offset.dot(lineCross) / denominator;
  const Vec3 projectionOnFirst = scaleAlongFirst * rayFirst;
  const Vec3 offsetToMiddle = offset - projectionOnFirst;
  return 0.5 * (projectionOnFirst + offsetToMiddle);
}

Mat3 pose_rotation_local(const Pose& motion) {
  const Eigen::Matrix4d matrix = motion.camera_from_world.matrix();
  return Mat3{matrix.block<3, 3>(0, 0)};
}

double averageParallaxAngle(const std::vector<Vec3>& rayFirst, const std::vector<Vec3>& raySecond,
                            const std::vector<int>& indices, const Pose& motion) {
  double sum = 0.0;
  int counted = 0;
  for (const int index : indices) {
    const Vec3 point =
        triangulateTwoViews(rayFirst[static_cast<std::size_t>(index)],
                            raySecond[static_cast<std::size_t>(index)], motion);
    const Vec3 towardsFirst = point;
    const Vec3 centreTwo = camera_two_position(motion);
    const Vec3 towardsSecond = point - centreTwo;
    const double product = towardsFirst.norm() * towardsSecond.norm();
    if (product <= 1e-12) {
      continue;
    }
    sum += std::acos(std::clamp(towardsFirst.dot(towardsSecond) / product, -1.0, 1.0));
    ++counted;
  }
  return counted > 0 ? sum / static_cast<double>(counted) : 0.0;
}

// How many of the tested correspondences lie in front of the proposed motion.
int countPositiveDepths(const std::vector<Vec3>& rayFirst, const std::vector<Vec3>& raySecond,
                        const std::vector<int>& indices, const Pose& motion) {
  int count = 0;
  for (const int index : indices) {
    const Vec3 point = triangulateTwoViews(
        rayFirst[static_cast<std::size_t>(index)], raySecond[static_cast<std::size_t>(index)], motion);
    if (rayFirst[static_cast<std::size_t>(index)].dot(point) > 0.0 &&
        (point - camera_two_position(motion)).dot(
            pose_rotation_local(motion) * raySecond[static_cast<std::size_t>(index)]) > 0.0) {
      ++count;
    }
  }
  return count;
}

}  // namespace

Result<TwoViewResult> estimateRelativePose(const std::vector<Match>& matches,
                                           const TwoViewOptions& options) {
  const std::size_t n = matches.size();
  if (n < static_cast<std::size_t>(kFiveSampleSize)) {
    return Result<TwoViewResult>{
        Error{"a five point relative pose needs at least five matched correspondences"}};
  }

  std::vector<Vec2> cloudFirst;
  std::vector<Vec2> cloudSecond;
  cloudFirst.reserve(n);
  cloudSecond.reserve(n);
  for (const Match& match : matches) {
    cloudFirst.push_back(match.a);
    cloudSecond.push_back(match.b);
  }

  const std::vector<int> everyIndex(static_cast<int>(n));
  const Mat3 conditionFirst = conditionCloud(cloudFirst, everyIndex);
  const Mat3 conditionSecond = conditionCloud(cloudSecond, everyIndex);

  std::vector<Vec3> correspondencesFirst(n), correspondencesSecond(n);
  std::vector<Vec3> raysFirst(n), raysSecond(n);
  for (std::size_t i = 0; i < n; ++i) {
    correspondencesFirst[i] = conditionedRay(matches[i].a, conditionFirst);
    correspondencesSecond[i] = conditionedRay(matches[i].b, conditionSecond);
    raysFirst[i] = unproject(DefaultViewIntrinsic, matches[i].a);
    raysSecond[i] = unproject(DefaultViewIntrinsic, matches[i].b);
  }

  const double pixelScale = 0.5 * (1.0 / conditionFirst(0, 0) + 1.0 / conditionSecond(0, 0));

  std::vector<int> order(static_cast<std::size_t>(n));
  for (int i = 0; i < static_cast<int>(n); ++i) {
    order[static_cast<std::size_t>(i)] = i;
  }
  std::mt19937_64 rng(options.seed);
  std::vector<int> minimalSample(kFiveSampleSize);

  struct HypothesisScore {
    Mat3 essential{};
    std::vector<int> agreeing{};
  };
  HypothesisScore best{Mat3::Zero(), {}};

  const int trials = std::max(options.max_trials, kFiveSampleSize);
  for (int trial = 0; trial < trials; ++trial) {
    for (int k = 0; k < kFiveSampleSize; ++k) {
      const int pick = k + static_cast<int>(rng() % static_cast<std::uint64_t>(n - k));
      std::swap(order[static_cast<std::size_t>(k)], order[static_cast<std::size_t>(pick)]);
      minimalSample[k] = order[static_cast<std::size_t>(pick)];
    }
    Mat3 hypothesis = fitEssential(correspondencesFirst, correspondencesSecond, minimalSample);
    if (!hypothesis.allFinite() || hypothesis.norm() < 1e-12) {
      continue;
    }
    std::vector<double> errors;
    errors.reserve(n);
    int agreed = 0;
    for (std::size_t i = 0; i < n; ++i) {
      const double error = std::sqrt(
                                 epipolarResidualSq(hypothesis, correspondencesFirst[i],
                                                    correspondencesSecond[i])) /
                           pixelScale;
      errors.push_back(error);
      if (error <= options.threshold_px) {
        ++agreed;
      }
    }
    if (agreed > static_cast<int>(best.agreeing.size())) {
      best.essential = hypothesis;
      best.agreeing.clear();
      for (std::size_t i = 0; i < n; ++i) {
        if (errors[i] <= options.threshold_px) {
          best.agreeing.push_back(static_cast<int>(i));
        }
      }
    }
  }

  if (static_cast<int>(best.agreeing.size()) < options.min_inliers) {
    return Result<TwoViewResult>{Error{
        "MAGSAC++ did not isolate enough inliers: " + std::to_string(best.agreeing.size()) + "/" +
        std::to_string(options.min_inliers)}};
  }

  const Mat3 refitEssential = fitEssential(correspondencesFirst, correspondencesSecond, best.agreeing);
  const std::array<Pose, 4> candidatePoses = motionsOfEssential(refitEssential);

  int best_frontiers = -1;
  Pose winning_motion{};
  for (const Pose& motion : candidatePoses) {
    const int positives = countPositiveDepths(raysFirst, raysSecond, best.agreeing, motion);
    if (positives > best_frontiers) {
      best_frontiers = positives;
      winning_motion = motion;
    }
  }

  std::vector<int> inliers;
  inliers.reserve(best.agreeing.size());
  for (const int index : best.agreeing) {
    const double error = std::sqrt(epipolarResidualSq(
                                        refitEssential, correspondencesFirst[static_cast<std::size_t>(index)],
                                        correspondencesSecond[static_cast<std::size_t>(index)])) /
                         pixelScale;
    if (error <= options.threshold_px) {
      inliers.push_back(index);
    }
  }

  TwoViewResult outcome{};
  outcome.relative = winning_motion;
  outcome.inliers = inliers;
  outcome.candidate_models = trials;
  outcome.parallax_angle =
      averageParallaxAngle(raysFirst, raysSecond, inliers, winning_motion);
  return Result<TwoViewResult>{outcome};
}

}  // namespace librecam
