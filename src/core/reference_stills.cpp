#include "librecam/reference_stills.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <map>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <set>

#include "librecam/solve_terms.hpp"
#include "librecam/two_view.hpp"

namespace librecam {

namespace {

// Hold selected variable groups constant (adds no residuals).
class HoldTerm final : public SolveTerm {
 public:
  HoldTerm(std::size_t first_still_camera, bool cameras, bool points, bool main_intrinsics,
           bool translations_only)
      : first_still_(first_still_camera),
        cameras_(cameras),
        points_(points),
        main_intrinsics_(main_intrinsics),
        translations_only_(translations_only) {}
  std::string name() const override {
    return "hold fixed";
  }
  std::vector<ceres::ResidualBlockId> add_to(TermContext& c) const override {
    for (std::size_t i = 0; i < first_still_ && i < c.cameras.size(); ++i) {
      if (cameras_) {
        c.problem.SetParameterBlockConstant(c.cameras[i].q);
        c.problem.SetParameterBlockConstant(c.cameras[i].t);
      } else if (translations_only_) {
        c.problem.SetParameterBlockConstant(c.cameras[i].t);
      }
    }
    if (points_) {
      for (Vec3& x : c.points) {
        c.problem.SetParameterBlockConstant(x.data());
      }
    }
    if (main_intrinsics_) {
      c.problem.SetParameterBlockConstant(c.intrinsics.data());
    }
    return {};
  }

 private:
  std::size_t first_still_;
  bool cameras_;
  bool points_;
  bool main_intrinsics_;
  bool translations_only_;
};

// A still next to a nodal shot: the shot has no depth, so PnP has nothing to stand on. The still
// is placed against the first camera by two-view geometry (unit baseline) instead.
Sophus::SE3d place_still_two_view(const SolveProblem& problem, const ReferenceStill& still) {
  const std::vector<double>& k0 = problem.intrinsics.values;
  std::map<int, Vec2> first;
  for (const ProblemObservation& o : problem.observations) {
    if (o.camera_index == 0) {
      first[problem.track_ids[static_cast<std::size_t>(o.point_index)]] = o.uv;
    }
  }
  std::vector<Match> matches;
  for (const auto& [track, uv] : still.observations) {
    const auto it = first.find(track);
    if (it != first.end()) {
      matches.push_back(
          Match{Vec2((it->second.x() - k0[2]) / k0[0], (it->second.y() - k0[3]) / k0[1]),
                Vec2((uv.x() - still.intrinsics.cx) / still.intrinsics.fx,
                     (uv.y() - still.intrinsics.cy) / still.intrinsics.fy)});
    }
  }
  TwoViewOptions two;
  two.calibration = Intrinsics{1.0, 1.0, 0.0, 0.0};
  two.threshold_px = 4.0 / k0[0];  // Four pixels, in normalised units.
  two.min_inliers = kMinSharedPointsPerStill;
  const auto fit = estimate_relative_pose(matches, two);
  if (!fit.ok()) {
    return Sophus::SE3d();
  }
  return fit.value().relative.camera_from_world * problem.cameras.front();
}

Sophus::SE3d place_still(const SolveProblem& problem, const ReferenceStill& still,
                         const std::map<int, int>& point_of) {
  std::vector<cv::Point3d> object;
  std::vector<cv::Point2d> image;
  for (const auto& [track, uv] : still.observations) {
    const auto it = point_of.find(track);
    if (it != point_of.end()) {
      const Vec3& x = problem.points[static_cast<std::size_t>(it->second)];
      object.emplace_back(x.x(), x.y(), x.z());
      image.emplace_back(uv.x(), uv.y());
    }
  }
  const Intrinsics& k = still.intrinsics;
  const cv::Mat camera = (cv::Mat_<double>(3, 3) << k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1);
  cv::Mat rvec;
  cv::Mat tvec;
  std::vector<int> inliers;
  if (object.size() < 6 ||
      !cv::solvePnPRansac(object, image, camera, cv::noArray(), rvec, tvec, false, 300, 6.0f, 0.999,
                          inliers, cv::SOLVEPNP_EPNP)) {
    return Sophus::SE3d();
  }
  cv::Mat rotation;
  cv::Rodrigues(rvec, rotation);
  Eigen::Matrix3d r;
  for (int a = 0; a < 3; ++a) {
    for (int b = 0; b < 3; ++b) {
      r(a, b) = rotation.at<double>(a, b);
    }
  }
  return Sophus::SE3d(rotation_from_matrix(r),
                      Vec3(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2)));
}

// Linear (DLT) triangulation of every track from all cameras with the current poses, so a nodal
// shot's directions get the depth the stills give them before the joint solve.
void retriangulate(SolveProblem& sp) {
  std::vector<std::vector<std::pair<std::size_t, Vec2>>> views(sp.points.size());
  for (const ProblemObservation& o : sp.observations) {
    views[static_cast<std::size_t>(o.point_index)].emplace_back(
        static_cast<std::size_t>(o.camera_index), o.uv);
  }
  for (std::size_t j = 0; j < sp.points.size(); ++j) {
    if (views[j].size() < 2) {
      continue;
    }
    const auto n = static_cast<Eigen::Index>(views[j].size());
    Eigen::MatrixXd a(2 * n, 4);
    for (Eigen::Index i = 0; i < n; ++i) {
      const auto& [camera, uv] = views[j][static_cast<std::size_t>(i)];
      const std::size_t set =
          sp.camera_intrinsics.empty() ? 0 : static_cast<std::size_t>(sp.camera_intrinsics[camera]);
      const std::vector<double>& k =
          set == 0 ? sp.intrinsics.values : sp.extra_intrinsics[set - 1].values;
      const Eigen::Matrix<double, 3, 4> p = sp.cameras[camera].matrix3x4();
      const Vec2 normalised((uv.x() - k[2]) / k[0], (uv.y() - k[3]) / k[1]);
      a.row(2 * i) = normalised.x() * p.row(2) - p.row(0);
      a.row(2 * i + 1) = normalised.y() * p.row(2) - p.row(1);
    }
    const Eigen::JacobiSVD<Eigen::MatrixXd> svd(a, Eigen::ComputeThinV);
    const Eigen::Vector4d h = svd.matrixV().col(3);
    if (std::abs(h(3)) < 1e-12) {
      continue;
    }
    const Vec3 x = h.head<3>() / h(3);
    bool in_front = true;
    for (const auto& [camera, uv] : views[j]) {
      in_front = in_front && (sp.cameras[camera] * x).z() > 0.0;
    }
    if (in_front) {
      sp.points[j] = x;
    }
  }
}

}  // namespace

ReferenceDataCheck check_reference_data(const SolveProblem& problem,
                                        const std::vector<ReferenceStill>& stills) {
  ReferenceDataCheck check;
  if (stills.empty()) {
    check.message = "no reference stills were given";
    return check;
  }
  const std::set<int> known(problem.track_ids.begin(), problem.track_ids.end());
  for (const ReferenceStill& still : stills) {
    int shared = 0;
    for (const auto& [track, uv] : still.observations) {
      shared += known.count(track) != 0 ? 1 : 0;
    }
    if (shared < kMinSharedPointsPerStill) {
      check.message = "reference still " + std::to_string(still.frame) + " shares only " +
                      std::to_string(shared) + " points with the shot; it needs at least " +
                      std::to_string(kMinSharedPointsPerStill) +
                      " (mark the same features in both)";
      return check;
    }
  }
  check.ok = true;
  check.message = "every reference still shares at least " +
                  std::to_string(kMinSharedPointsPerStill) + " points with the shot";
  return check;
}

Result<SolveOutput> solve_with_reference_stills(const SolveProblem& problem,
                                                const std::vector<ReferenceStill>& stills,
                                                const ReferenceSolveOptions& options) {
  const ReferenceDataCheck check = check_reference_data(problem, stills);
  if (!check.ok) {
    return Error{"reference stills: " + check.message};
  }
  SolveProblem sp = problem;
  const std::size_t shot_cameras = sp.cameras.size();
  std::map<int, int> point_of;
  for (std::size_t j = 0; j < sp.track_ids.size(); ++j) {
    point_of[sp.track_ids[j]] = static_cast<int>(j);
  }
  if (sp.camera_intrinsics.empty()) {
    sp.camera_intrinsics.assign(shot_cameras, 0);
  }
  for (const ReferenceStill& still : stills) {
    if (std::find(sp.frames.begin(), sp.frames.end(), still.frame) != sp.frames.end()) {
      return Error{"reference stills: frame id " + std::to_string(still.frame) +
                   " is already a frame of the shot"};
    }
    const int camera = static_cast<int>(sp.cameras.size());
    sp.frames.push_back(still.frame);
    sp.cameras.push_back(options.hold_sequence_translation ? place_still_two_view(problem, still)
                                                           : place_still(sp, still, point_of));
    sp.extra_intrinsics.push_back(ParamBlock::from_intrinsics(still.intrinsics));
    if (!options.refine_still_intrinsics) {
      for (int i = 0; i < 4; ++i) {
        sp.extra_intrinsics.back().fix(i);
      }
    }
    sp.camera_intrinsics.push_back(static_cast<int>(sp.extra_intrinsics.size()));
    for (const auto& [track, uv] : still.observations) {
      const auto it = point_of.find(track);
      if (it != point_of.end()) {
        sp.observations.push_back(ProblemObservation{camera, it->second, uv, 1.0});
      }
    }
  }

  if (options.hold_sequence_translation) {
    // The shot's points are only directions; the stills' two-view geometry gives them depth.
    retriangulate(sp);
  } else {
    // Stage 1: the stills' poses and intrinsics against the fixed shot.
    SolveProblem first = sp;
    first.terms.push_back(std::make_shared<HoldTerm>(shot_cameras, true, true, true, false));
    SolverOptions solver = options.solver;
    solver.gauge.kind = GaugeKind::kNone;  // Everything but the stills is held; no gauge to fix.
    const auto staged = solve(first, solver);
    if (!staged.ok()) {
      return Error{"reference stills: placing the stills failed: " + staged.error().message};
    }
    sp.cameras = staged.value().problem.cameras;
    sp.extra_intrinsics = staged.value().problem.extra_intrinsics;
  }

  // Stage 2: all together.
  if (options.hold_sequence_translation) {
    sp.terms.push_back(std::make_shared<HoldTerm>(shot_cameras, false, false, false, true));
  }
  SolverOptions joint = options.solver;
  if (options.hold_sequence_translation) {
    joint.gauge.kind = GaugeKind::kFixFirstCamera;  // Scale comes from the stills' baseline.
  }
  return solve(sp, joint);
}

}  // namespace librecam
