#include "solvers.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <set>

#include "lens/brown_conrady.hpp"
#include "lens/division.hpp"
#include "lens/fisheye.hpp"
#include "librecam/covariance.hpp"
#include "librecam/solver.hpp"

namespace librecam::validate {

namespace {

// Portable normal sampler: raw mt19937_64 output is specified by the C++ standard, whereas
// std::normal_distribution differs between standard libraries. Box-Muller keeps results
// reproducible across compilers and platforms.
class Rng {
 public:
  explicit Rng(std::uint64_t seed) : engine_(seed) {}

  double uniform01() {
    // 53 random bits mapped to (0, 1).
    return (static_cast<double>(engine_() >> 11U) + 0.5) * (1.0 / 9007199254740992.0);
  }

  double normal() {
    const double u1 = uniform01();
    const double u2 = uniform01();
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * 3.14159265358979323846 * u2);
  }

  Vec3 normal3() {
    const double x = normal();
    const double y = normal();
    const double z = normal();
    return Vec3(x, y, z);
  }

 private:
  std::mt19937_64 engine_;
};

Project truth_as_project(const Project& input, const Truth& truth) {
  Project out = input;
  out.camera.fx = truth.intrinsics.fx;
  out.camera.fy = truth.intrinsics.fy;
  out.camera.cx = truth.intrinsics.cx;
  out.camera.cy = truth.intrinsics.cy;
  out.camera.source = ParamSource::kSolved;
  out.poses.clear();
  for (const auto& [frame, pose] : truth.poses) {
    out.poses.push_back(FramePose{frame, pose});
  }
  out.points.clear();
  std::set<int> track_ids;
  for (const Track& t : input.tracks) {
    track_ids.insert(t.id);
  }
  for (const auto& [id, x] : truth.points) {
    // The generator drops tracks that are too short; their points have nothing to be solved from.
    if (track_ids.empty() || track_ids.count(id) != 0) {
      out.points.push_back(PointEntry{id, x});
    }
  }
  return out;
}

Result<librecam::SolverOptions> make_solver_options(const SolverOptions& options) {
  librecam::SolverOptions so;
  so.max_iterations = options.max_iterations;
  const std::string& l = options.loss;
  if (l == "huber") {
    so.loss = LossConfig{LossKind::kHuber, options.loss_scale_px};
  } else if (l == "cauchy") {
    so.loss = LossConfig{LossKind::kCauchy, options.loss_scale_px};
  } else if (l == "tukey") {
    so.loss = LossConfig{LossKind::kTukey, options.loss_scale_px};
  } else if (l != "none") {
    return Error{"unknown loss \"" + l + "\" (none, huber, cauchy or tukey)"};
  }
  return so;
}

Result<Project> run_bundle_adjust(const SolverOptions& options, const Project& start) {
  const auto problem = build_problem(start);
  if (!problem.ok()) {
    return Error{problem.error().message};
  }
  SolveProblem sp = problem.value();
  if (options.fix_intrinsics) {
    for (int i = 0; i < 4; ++i) {
      sp.intrinsics.fix(i);
    }
  }
  const auto so_result = make_solver_options(options);
  if (!so_result.ok()) {
    return Error{so_result.error().message};
  }
  const librecam::SolverOptions& so = so_result.value();
  const auto solved = librecam::solve(sp, so);
  if (!solved.ok()) {
    return Error{solved.error().message};
  }
  return apply_solution(start, solved.value());
}

Project perturb(Project out, const SolverOptions& options) {
  Rng rng(options.seed);
  for (FramePose& fp : out.poses) {
    const Vec3 center = fp.camera_from_world.inverse().translation();
    const Vec3 new_center = center + options.noise * rng.normal3();
    const Sophus::SO3d dr = Sophus::SO3d::exp(0.1 * options.noise * rng.normal3());
    const Sophus::SO3d r = dr * fp.camera_from_world.so3();
    fp.camera_from_world = Sophus::SE3d(r, -(r * new_center));
  }
  for (PointEntry& p : out.points) {
    p.position += 2.0 * options.noise * rng.normal3();
  }
  return out;
}

}  // namespace

Result<std::shared_ptr<const LensModel>> make_lens_by_id(const std::string& id) {
  if (id == "identity") {
    return std::shared_ptr<const LensModel>(make_identity_lens_model());
  }
  if (id == "brown_conrady") {
    auto m = make_brown_conrady_lens_model(2);
    if (!m.ok()) return Error{m.error().message};
    return std::shared_ptr<const LensModel>(std::move(m.value()));
  }
  if (id == "division") {
    auto m = make_division_lens_model(3);
    if (!m.ok()) return Error{m.error().message};
    return std::shared_ptr<const LensModel>(std::move(m.value()));
  }
  if (id == "fisheye_equidistant") {
    return std::shared_ptr<const LensModel>(make_fisheye_lens_model(FisheyeBase::kEquidistant));
  }
  if (id == "fisheye_equisolid") {
    return std::shared_ptr<const LensModel>(make_fisheye_lens_model(FisheyeBase::kEquisolid));
  }
  return Error{"unknown lens family \"" + id + "\""};
}

Result<LensRecovery> run_lens_recovery(const SolverOptions& options, const Project& input,
                                       const Truth& truth) {
  if (!truth.lens) {
    return Error{"truth file has no lens entry"};
  }
  const LensTruth& lt = *truth.lens;
  auto model = make_lens_by_id(lt.id);
  if (!model.ok()) {
    return Error{model.error().message};
  }
  LensBlock block = make_lens_block(model.value());
  const int n = block.parameter_count();
  if (static_cast<int>(lt.parameters.size()) != n) {
    return Error{"truth lens \"" + lt.id + "\" has " + std::to_string(lt.parameters.size()) +
                 " parameters, the model needs " + std::to_string(n)};
  }
  std::vector<std::string> names;
  for (int i = 0; i < n; ++i) {
    names.emplace_back(block.model->parameters()[static_cast<std::size_t>(i)].name);
  }
  for (const std::string& f : lt.fixed) {
    const auto it = std::find(names.begin(), names.end(), f);
    if (it == names.end()) {
      return Error{"truth lens fixes unknown parameter \"" + f + "\""};
    }
    // A fixed parameter is held at its true value; the others start at the ideal lens.
    const int idx = static_cast<int>(it - names.begin());
    block.parameters.values[static_cast<std::size_t>(idx)] =
        lt.parameters[static_cast<std::size_t>(idx)];
    block.fix(idx);
  }

  const Project start = perturb(truth_as_project(input, truth), options);
  const auto problem = build_problem(start);
  if (!problem.ok()) {
    return Error{problem.error().message};
  }
  SolveProblem sp = problem.value();
  for (int i = 0; i < 4; ++i) {
    sp.intrinsics.fix(i);
  }
  sp.lens = block;
  const auto so_result = make_solver_options(options);
  if (!so_result.ok()) {
    return Error{so_result.error().message};
  }
  const auto solved = librecam::solve(sp, so_result.value());
  if (!solved.ok()) {
    return Error{solved.error().message};
  }
  const auto cov = compute_covariance(solved.value(), so_result.value());
  if (!cov.ok()) {
    return Error{cov.error().message};
  }
  const LensBlock& out_block = solved.value().problem.lens;
  LensRecovery r;
  r.lens_id = lt.id;
  r.noise_sigma_px = cov.value().noise_sigma_px;
  r.rank_deficient = cov.value().rank_deficient;
  r.iterations = solved.value().summary.iterations;
  r.converged = solved.value().summary.status == SolveStatus::kConverged;
  for (int i = 0; i < n; ++i) {
    const auto u = static_cast<std::size_t>(i);
    LensParameterResult p;
    p.name = names[u];
    p.truth = lt.parameters[u];
    p.estimate = out_block.parameters.values[u];
    p.free = out_block.parameters.states[u].state != ParamState::kFixed;
    p.sigma = p.free ? std::sqrt(std::max(0.0, cov.value().lens(i, i))) : 0.0;
    r.parameters.push_back(p);
  }
  return r;
}

std::vector<std::string> solver_names() {
  return {"identity-truth", "perturbed-truth", "bundle-adjust"};
}

Result<Project> run_solver(const SolverOptions& options, const Project& input, const Truth& truth) {
  Project out = truth_as_project(input, truth);
  if (options.name == "identity-truth") {
    return out;
  }
  if (options.name == "perturbed-truth" || options.name == "bundle-adjust") {
    out = perturb(std::move(out), options);
    if (options.name == "perturbed-truth") {
      return out;
    }
    return run_bundle_adjust(options, out);
  }
  std::string known;
  for (const std::string& n : solver_names()) {
    known += (known.empty() ? "" : ", ") + n;
  }
  return Error{"unknown solver \"" + options.name + "\" (available: " + known + ")"};
}

}  // namespace librecam::validate
