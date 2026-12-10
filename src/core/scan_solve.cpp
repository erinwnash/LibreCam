#include "librecam/scan_solve.hpp"

#include <ceres/ceres.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <set>
#include <string>

#include "librecam/problem.hpp"
#include "librecam/solve_terms.hpp"
#include "librecam/solver.hpp"

namespace librecam {

namespace {

struct NearScan {
  Vec3 at;
  double sigma;
  template <typename T>
  bool operator()(const T* p, T* residual) const {
    for (int i = 0; i < 3; ++i) {
      residual[i] = (p[i] - T(at[i])) / T(sigma);
    }
    return true;
  }
};

class ScanPoint : public SolveTerm {
 public:
  ScanPoint(int track, const Vec3& at, double sigma) : track_(track), at_(at), sigma_(sigma) {}
  [[nodiscard]] std::string name() const override {
    return "scan point " + std::to_string(track_);
  }
  std::vector<ceres::ResidualBlockId> add_to(TermContext& context) const override {
    const int i = context.point_of(track_);
    if (i < 0) {
      return {};
    }
    auto* cost = new ceres::AutoDiffCostFunction<NearScan, 3, 3>(new NearScan{at_, sigma_});
    // Robust: a point matched to the wrong surface, or to something that has moved, must not drag the solve.
    return {context.problem.AddResidualBlock(cost, new ceres::CauchyLoss(2.0),
                                             context.points[static_cast<std::size_t>(i)].data())};
  }

 private:
  int track_;
  Vec3 at_;
  double sigma_;
};

}  // namespace

ScanCheck check_against_scan(const std::vector<PointEntry>& points, const ScanCloud& cloud, double reach) {
  ScanCheck out;
  if (cloud.size() == 0 || !(reach > 0.0)) {
    out.unmatched = static_cast<int>(points.size());
    return out;
  }
  const ScanIndex index(cloud, reach);
  std::vector<double> all;
  for (const PointEntry& p : points) {
    if (const auto near = index.nearest(p.position, reach)) {
      const double d = (*near - p.position).norm();
      out.distance[p.track_id] = d;
      all.push_back(d);
    } else {
      ++out.unmatched;
    }
  }
  if (!all.empty()) {
    std::ranges::sort(all);
    out.median = all[all.size() / 2];
    out.p90 = all[(all.size() * 9) / 10];
  }
  return out;
}

Result<ScanSolve> solve_with_scan(const Project& project, const ScanCloud& cloud, const ScanSolveOptions& options) {
  if (project.points.empty() || project.poses.empty() || cloud.size() == 0) {
    return Error{"a solve and a scan are needed"};
  }
  if (!(options.sigma > 0.0) || !(options.start_reach > 0.0) || !(options.end_reach > 0.0) || options.rounds < 1) {
    return Error{"the scan solve's distances must be positive"};
  }
  std::set<int> frames;
  for (const FramePose& p : project.poses) {
    frames.insert(p.frame);
  }
  std::set<int> solved;
  for (const PointEntry& p : project.points) {
    solved.insert(p.track_id);
  }
  Project scene = project;
  scene.lens.reset();
  std::erase_if(scene.tracks, [&](Track& t) {
    std::erase_if(t.observations, [&](const Observation& o) { return !frames.contains(o.frame); });
    return !solved.contains(t.id) || !(t.weight > 0.0) || t.observations.size() < 2;
  });
  auto built = build_problem(scene);
  if (!built.ok()) {
    return built.error();
  }
  SolveProblem problem = std::move(built.value());
  problem.intrinsics.fix(2);
  problem.intrinsics.fix(3);
  problem.pixel_aspect_sigma = 1e-3;
  if (!options.solve_focal) {
    problem.intrinsics.fix(0);
    problem.intrinsics.fix(1);
  }
  SolverOptions solver;
  solver.loss = LossConfig{LossKind::kCauchy, 2.0};
  const auto points_of = [](const SolveProblem& p) {
    std::vector<PointEntry> out;
    for (std::size_t i = 0; i < p.points.size(); ++i) {
      out.push_back(PointEntry{p.track_ids[i], p.points[i]});
    }
    return out;
  };

  ScanSolve result;
  result.before = check_against_scan(points_of(problem), cloud, options.start_reach);
  {
    // The pixel error the solve starts with, measured the same way as at the end.
    SolverOptions none = solver;
    none.max_iterations = 0;
    if (const auto at = solve(problem, none); at.ok()) {
      result.rms_px_before = at.value().summary.rms_px;
    }
  }
  const ScanIndex index(cloud, options.start_reach);
  for (int round = 0; round < options.rounds; ++round) {
    const double t = options.rounds > 1 ? static_cast<double>(round) / (options.rounds - 1) : 1.0;
    const double reach = options.start_reach * std::pow(options.end_reach / options.start_reach, t);
    SolveProblem next = problem;
    next.terms.clear();
    int matches = 0;
    for (std::size_t i = 0; i < next.points.size(); ++i) {
      if (const auto near = index.nearest(next.points[i], reach)) {
        next.terms.push_back(std::make_shared<ScanPoint>(next.track_ids[i], *near, options.sigma));
        ++matches;
      }
    }
    if (matches < options.min_matches) {
      return Error{"only " + std::to_string(matches) + " solved points are near the scan: align the world to it first"};
    }
    SolverOptions pinned = solver;
    pinned.gauge.kind = GaugeKind::kNone;  // the scan pins the world
    const auto out = solve(next, pinned);
    if (!out.ok()) {
      return out.error();
    }
    problem = out.value().problem;
    result.matches = matches;
    result.rms_px = out.value().summary.rms_px;
  }
  for (std::size_t i = 0; i < problem.cameras.size(); ++i) {
    result.poses.push_back(FramePose{problem.frames[i], problem.cameras[i]});
  }
  result.points = points_of(problem);
  result.focal_px = problem.intrinsics.values[0];
  result.after = check_against_scan(result.points, cloud, options.start_reach);
  return result;
}

}  // namespace librecam
