#include "librecam/nodal.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <map>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <set>

#include "librecam/problem.hpp"
#include "librecam/solver.hpp"

namespace librecam {

namespace {

using Mat3 = Eigen::Matrix3d;

struct Pairing {
  Mat3 homography = Mat3::Identity();  // Pixels of the reference frame to pixels of the other.
  int inliers = 0;
  bool ok = false;
};

Mat3 camera_matrix(double f, const Intrinsics& k) {
  Mat3 m = Mat3::Identity();
  m(0, 0) = f;
  m(1, 1) = f * k.fy / k.fx;
  m(0, 2) = k.cx;
  m(1, 2) = k.cy;
  return m;
}

Pairing fit_homography(const std::map<int, Vec2>& a, const std::map<int, Vec2>& b, double threshold,
                       int min_shared) {
  Pairing out;
  std::vector<cv::Point2d> pa;
  std::vector<cv::Point2d> pb;
  for (const auto& [track, uv] : a) {
    const auto other = b.find(track);
    if (other != b.end()) {
      pa.emplace_back(uv.x(), uv.y());
      pb.emplace_back(other->second.x(), other->second.y());
    }
  }
  if (static_cast<int>(pa.size()) < std::max(min_shared, 4)) {
    return out;
  }
  std::vector<unsigned char> mask;
  const cv::Mat h = cv::findHomography(pa, pb, cv::RANSAC, threshold, mask);
  if (h.empty()) {
    return out;
  }
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      out.homography(r, c) = h.at<double>(r, c);
    }
  }
  out.inliers = static_cast<int>(std::count(mask.begin(), mask.end(), 1));
  out.ok = out.inliers >= min_shared;
  return out;
}

// For a pure rotation K^-1 H K is a rotation up to scale. The cost is how far it is from one.
double rotation_inconsistency(const Mat3& h, double f, const Intrinsics& k) {
  const Mat3 km = camera_matrix(f, k);
  Mat3 r = km.inverse() * h * km;
  const double det = r.determinant();
  if (!(std::abs(det) > 1e-12)) {
    return 1e9;
  }
  r /= std::cbrt(det);
  return (r.transpose() * r - Mat3::Identity()).squaredNorm();
}

Mat3 nearest_rotation(const Mat3& m) {
  const Eigen::JacobiSVD<Mat3> svd(m, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Mat3 r = svd.matrixU() * svd.matrixV().transpose();
  if (r.determinant() < 0.0) {
    Mat3 u = svd.matrixU();
    u.col(2) *= -1.0;
    r = u * svd.matrixV().transpose();
  }
  return r;
}

}  // namespace

Result<NodalResult> solve_nodal(const Project& project, const NodalOptions& options) {
  NodalResult result;
  result.project = project;
  const Intrinsics k0{project.camera.fx, project.camera.fy, project.camera.cx, project.camera.cy};
  if (!(k0.fx > 0.0) || !(k0.fy > 0.0)) {
    return Error{"nodal: the camera needs a focal length (a guess is fine)"};
  }
  cv::setRNGSeed(static_cast<int>(options.seed));

  std::map<int, std::map<int, Vec2>> observations;  // frame -> track -> pixel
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
    return Error{"nodal: needs observations in at least two frames [code: too_few_frames]"};
  }
  const int reference = frames.front();

  // Homography of every frame against the reference (direct when enough tracks are shared).
  std::map<int, Pairing> to_reference;
  for (const int f : frames) {
    if (f != reference) {
      to_reference[f] = fit_homography(observations[reference], observations[f],
                                       options.homography_threshold_px, options.min_shared_tracks);
    }
  }

  // Focal length: the value that makes the pair homographies closest to rotations.
  double focal = k0.fx;
  if (options.refine_focal) {
    const auto cost = [&](double f) {
      double sum = 0.0;
      for (const auto& [frame, pairing] : to_reference) {
        if (pairing.ok) {
          sum += rotation_inconsistency(pairing.homography, f, k0);
        }
      }
      return sum;
    };
    double best_f = k0.fx;
    double best_cost = 1e30;
    for (int i = 0; i <= 120; ++i) {
      const double f =
          k0.fx * std::exp(std::log(8.0) * (static_cast<double>(i) / 120.0 - 0.5) * 2.0);
      const double c = cost(f);
      if (c < best_cost) {
        best_cost = c;
        best_f = f;
      }
    }
    double lo = best_f / 1.07;
    double hi = best_f * 1.07;
    for (int it = 0; it < 60; ++it) {  // Golden section.
      const double m1 = hi - 0.618034 * (hi - lo);
      const double m2 = lo + 0.618034 * (hi - lo);
      (cost(m1) < cost(m2) ? hi : lo) = cost(m1) < cost(m2) ? m2 : m1;
    }
    focal = 0.5 * (lo + hi);
    result.diagnostics.push_back(
        {"focal_from_rotation",
         "focal length " + std::to_string(focal) + " px from rotation consistency", -1, -1});
  }
  const Mat3 km = camera_matrix(focal, k0);

  // Rotations (camera_from_world, world = the reference camera) and directions.
  std::map<int, Sophus::SO3d> rotation;
  rotation[reference] = Sophus::SO3d();
  for (const auto& [frame, pairing] : to_reference) {
    if (!pairing.ok) {
      continue;
    }
    Mat3 r = km.inverse() * pairing.homography * km;
    r /= std::cbrt(r.determinant());
    rotation[frame] = Sophus::SO3d(nearest_rotation(r));
  }
  for (const int f : frames) {
    if (rotation.count(f) == 0) {
      result.unregistered.push_back(f);
      result.diagnostics.push_back(
          {"frame_unregistered",
           "frame " + std::to_string(f) + " shares too few tracks with the reference frame", f,
           -1});
    }
  }

  SolveProblem sp;
  sp.nodal = true;
  std::map<int, int> camera_of;
  for (const auto& [frame, r] : rotation) {
    camera_of[frame] = static_cast<int>(sp.frames.size());
    sp.frames.push_back(frame);
    sp.cameras.push_back(Sophus::SE3d(r, Vec3::Zero()));
  }
  std::map<int, int> point_of;
  for (const Track& t : project.tracks) {
    for (const Observation& o : t.observations) {
      const auto r = rotation.find(o.frame);
      if (r == rotation.end()) {
        continue;
      }
      const Vec3 ray((o.uv.x() - k0.cx) / focal, (o.uv.y() - k0.cy) / focal, 1.0);
      point_of[t.id] = static_cast<int>(sp.track_ids.size());
      sp.track_ids.push_back(t.id);
      sp.points.push_back((r->second.inverse() * ray).normalized());
      break;
    }
  }
  for (const Track& t : project.tracks) {
    const auto pt = point_of.find(t.id);
    if (pt == point_of.end()) {
      continue;
    }
    for (const Observation& o : t.observations) {
      const auto cam = camera_of.find(o.frame);
      if (cam != camera_of.end()) {
        sp.observations.push_back(ProblemObservation{cam->second, pt->second, o.uv, 1.0});
      }
    }
  }
  sp.intrinsics = ParamBlock::from_intrinsics(Intrinsics{focal, focal, k0.cx, k0.cy});
  if (options.refine_focal) {
    sp.pixel_aspect_sigma = 1e-3;
    sp.intrinsics.fix(2);
    sp.intrinsics.fix(3);
  } else {
    for (int i = 0; i < 4; ++i) {
      sp.intrinsics.fix(i);
    }
  }
  SolverOptions so;
  so.loss = options.loss;
  so.max_iterations = options.ba_iterations;
  const auto solved = solve(sp, so);
  if (!solved.ok()) {
    return Error{"nodal: " + solved.error().message};
  }
  const SolveProblem& out = solved.value().problem;
  result.project.poses.clear();
  for (std::size_t i = 0; i < out.frames.size(); ++i) {
    result.project.poses.push_back(FramePose{out.frames[i], out.cameras[i]});
  }
  result.project.points.clear();
  for (std::size_t i = 0; i < out.track_ids.size(); ++i) {
    result.project.points.push_back(PointEntry{out.track_ids[i], out.points[i]});
  }
  result.focal_px = out.intrinsics.values[0];
  result.project.camera.fx = out.intrinsics.values[0];
  result.project.camera.fy = out.intrinsics.values[1];
  result.project.camera.source =
      options.refine_focal ? ParamSource::kSolved : project.camera.source;
  result.rms_px = solved.value().summary.rms_px;
  return result;
}

}  // namespace librecam
