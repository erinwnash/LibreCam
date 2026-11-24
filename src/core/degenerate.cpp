#include "librecam/degenerate.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <map>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include "librecam/problem.hpp"

namespace librecam {

namespace {

using Mat3 = Eigen::Matrix3d;

constexpr double kPi = 3.14159265358979323846;

Mat3 to_eigen(const cv::Mat& m) {
  Mat3 out;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      out(r, c) = m.at<double>(r, c);
    }
  }
  return out;
}

// Linear triangulation of one match under P1 = [I|0], P2 = [R|t] on normalised coordinates.
bool triangulate_pair(const Vec2& a, const Vec2& b, const Mat3& r, const Vec3& t, Vec3& x) {
  Eigen::Matrix4d m;
  Eigen::Matrix<double, 3, 4> p2;
  p2.leftCols<3>() = r;
  p2.col(3) = t;
  m.row(0) = a.x() * Eigen::RowVector4d(0, 0, 1, 0) - Eigen::RowVector4d(1, 0, 0, 0);
  m.row(1) = a.y() * Eigen::RowVector4d(0, 0, 1, 0) - Eigen::RowVector4d(0, 1, 0, 0);
  m.row(2) = b.x() * p2.row(2) - p2.row(0);
  m.row(3) = b.y() * p2.row(2) - p2.row(1);
  const Eigen::JacobiSVD<Eigen::Matrix4d> svd(m, Eigen::ComputeFullV);
  const Eigen::Vector4d h = svd.matrixV().col(3);
  if (std::abs(h(3)) < 1e-12) {
    return false;
  }
  x = h.head<3>() / h(3);
  return true;
}

double rotation_inconsistency(const Mat3& h, double f, const Intrinsics& k) {
  Mat3 km = Mat3::Identity();
  km(0, 0) = f;
  km(1, 1) = f * k.fy / k.fx;
  km(0, 2) = k.cx;
  km(1, 2) = k.cy;
  Mat3 r = km.inverse() * h * km;
  const double det = r.determinant();
  if (!(std::abs(det) > 1e-12)) {
    return 1e9;
  }
  r /= std::cbrt(det);
  return (r.transpose() * r - Mat3::Identity()).squaredNorm();
}

}  // namespace

const char* to_string(ShotKind kind) {
  switch (kind) {
    case ShotKind::kGeneral:
      return "general";
    case ShotKind::kPlanar:
      return "planar";
    case ShotKind::kNodal:
      return "nodal";
    case ShotKind::kUnknown:
      return "unknown";
  }
  return "unknown";
}

ShotClassification classify_shot(const Project& project) {
  ShotClassification out;
  std::map<int, std::map<int, Vec2>> observations;
  for (const Track& t : project.tracks) {
    for (const Observation& o : t.observations) {
      observations[o.frame][t.id] = o.uv;
    }
  }
  std::vector<int> frames;
  for (const auto& [f, obs] : observations) {
    frames.push_back(f);
  }
  if (frames.size() < 2) {
    out.reason = "fewer than two frames carry tracks";
    return out;
  }
  const Intrinsics k{project.camera.fx, project.camera.fy, project.camera.cx, project.camera.cy};
  // The widest pair that still shares enough tracks.
  const std::size_t n = frames.size();
  for (const std::size_t j : {n - 1, (3 * n) / 4, n / 2}) {
    const int a = frames.front();
    const int b = frames[j];
    if (a == b) {
      continue;
    }
    std::vector<cv::Point2d> pa;
    std::vector<cv::Point2d> pb;
    for (const auto& [track, uv] : observations[a]) {
      const auto other = observations[b].find(track);
      if (other != observations[b].end()) {
        pa.emplace_back(uv.x(), uv.y());
        pb.emplace_back(other->second.x(), other->second.y());
      }
    }
    if (pa.size() < 12) {
      continue;
    }
    std::vector<unsigned char> mask;
    const cv::Mat h = cv::findHomography(pa, pb, cv::RANSAC, 2.5, mask);
    out.pair_first = a;
    out.pair_second = b;
    out.homography_inlier_fraction =
        h.empty() ? 0.0
                  : static_cast<double>(std::count(mask.begin(), mask.end(), 1)) /
                        static_cast<double>(pa.size());
    if (h.empty() || out.homography_inlier_fraction < 0.85) {
      out.kind = ShotKind::kGeneral;
      out.reason = "the tracks do not lie on one plane or share one rotation";
      return out;
    }
    const Mat3 hm = to_eigen(h);
    double best = 1e30;
    for (int i = 0; i <= 100; ++i) {
      best = std::min(best, rotation_inconsistency(
                                hm, k.fx * std::exp(std::log(4.0) * (i / 100.0 - 0.5) * 2.0), k));
    }
    out.rotation_inconsistency = best;
    if (best < 5e-3) {
      out.kind = ShotKind::kNodal;
      out.reason =
          "one homography explains the tracks and it is a pure rotation for some focal length";
    } else {
      out.kind = ShotKind::kPlanar;
      out.reason = "one homography explains the tracks and it is not a rotation: a plane in view";
    }
    return out;
  }
  out.reason = "no pair shares enough tracks";
  return out;
}

Result<TwoViewResult> homography_relative_pose(const std::vector<Match>& matches,
                                               const TwoViewOptions& options) {
  if (matches.size() < 8) {
    return Error{"homography pose: at least 8 matches are required"};
  }
  const Intrinsics& k = options.calibration;
  if (!(k.fx > 0.0) || !(k.fy > 0.0)) {
    return Error{"homography pose: calibration intrinsics are required"};
  }
  cv::setRNGSeed(static_cast<int>(options.seed & 0x7fffffffU));
  std::vector<cv::Point2d> pa;
  std::vector<cv::Point2d> pb;
  for (const Match& m : matches) {
    pa.emplace_back(m.a.x(), m.a.y());
    pb.emplace_back(m.b.x(), m.b.y());
  }
  std::vector<unsigned char> mask;
  const cv::Mat h = cv::findHomography(pa, pb, cv::RANSAC, options.threshold_px, mask);
  if (h.empty()) {
    return Error{"homography pose: no homography fits the matches"};
  }
  const cv::Mat camera = (cv::Mat_<double>(3, 3) << k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1);
  std::vector<cv::Mat> rotations;
  std::vector<cv::Mat> translations;
  std::vector<cv::Mat> normals;
  if (cv::decomposeHomographyMat(h, camera, rotations, translations, normals) == 0) {
    return Error{"homography pose: the homography could not be decomposed"};
  }
  std::vector<int> inliers;
  for (std::size_t i = 0; i < matches.size(); ++i) {
    if (mask[i] != 0) {
      inliers.push_back(static_cast<int>(i));
    }
  }
  if (static_cast<int>(inliers.size()) < options.min_inliers) {
    return Error{"homography pose: only " + std::to_string(inliers.size()) + " matches agree"};
  }

  // Of the four solutions keep the one that puts the most inliers in front of both cameras.
  int best_count = -1;
  std::size_t best = 0;
  for (std::size_t s = 0; s < rotations.size(); ++s) {
    const Mat3 r = to_eigen(rotations[s]);
    Vec3 t(translations[s].at<double>(0), translations[s].at<double>(1),
           translations[s].at<double>(2));
    int count = 0;
    for (const int i : inliers) {
      const Match& m = matches[static_cast<std::size_t>(i)];
      const Vec2 a((m.a.x() - k.cx) / k.fx, (m.a.y() - k.cy) / k.fy);
      const Vec2 b((m.b.x() - k.cx) / k.fx, (m.b.y() - k.cy) / k.fy);
      Vec3 x;
      if (triangulate_pair(a, b, r, t, x) && x.z() > 0.0 && (r * x + t).z() > 0.0) {
        ++count;
      }
    }
    if (count > best_count) {
      best_count = count;
      best = s;
    }
  }
  TwoViewResult result;
  const Mat3 r = to_eigen(rotations[best]);
  Vec3 t(translations[best].at<double>(0), translations[best].at<double>(1),
         translations[best].at<double>(2));
  t.normalize();
  result.relative = Pose{Sophus::SE3d(rotation_from_matrix(r), t)};
  std::vector<double> angles;
  for (const int i : inliers) {
    const Match& m = matches[static_cast<std::size_t>(i)];
    const Vec2 a((m.a.x() - k.cx) / k.fx, (m.a.y() - k.cy) / k.fy);
    const Vec2 b((m.b.x() - k.cx) / k.fx, (m.b.y() - k.cy) / k.fy);
    Vec3 x;
    if (triangulate_pair(a, b, r, t, x) && x.z() > 0.0 && (r * x + t).z() > 0.0) {
      result.inliers.push_back(i);
      const Vec3 centre_two = -r.transpose() * t;
      const Vec3 to_first = -x;
      const Vec3 to_second = centre_two - x;
      angles.push_back(
          std::acos(std::clamp(to_first.normalized().dot(to_second.normalized()), -1.0, 1.0)));
    }
  }
  if (angles.empty()) {
    return Error{"homography pose: no match is in front of both cameras"};
  }
  std::nth_element(angles.begin(), angles.begin() + static_cast<std::ptrdiff_t>(angles.size() / 2),
                   angles.end());
  result.parallax_angle = angles[angles.size() / 2];
  return result;
}

Result<DegeneracyReport> analyze_degeneracy(const SolveProblem& solved) {
  const auto report = analyze_identifiability(solved);
  if (!report.ok()) {
    return Error{"degeneracy: " + report.error().message};
  }
  DegeneracyReport out;
  out.median_parallax_degrees = report.value().median_parallax_deg;
  for (const IdentifiabilityWarning& w : report.value().warnings) {
    if (w.code == "low_parallax" || w.code == "near_planar" || w.code == "focal_depth_ambiguity" ||
        w.code == "pure_pan") {
      out.warnings.push_back(w);
    }
    out.near_planar = out.near_planar || w.code == "near_planar";
    out.low_parallax = out.low_parallax || w.code == "low_parallax" || w.code == "pure_pan";
  }
  return out;
}

}  // namespace librecam
