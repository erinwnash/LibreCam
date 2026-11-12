#include "librecam/solve_profile.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>

#include "librecam/covariance.hpp"
#include "librecam/lens_block.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/model_select.hpp"
#include "librecam/staging.hpp"

namespace librecam {

namespace {

SolverOptions solver_options(const SolveProfile& p, double scale_override = -1.0) {
  SolverOptions o;
  o.loss = p.loss;
  if (scale_override > 0.0) {
    o.loss.scale_px = scale_override;
  }
  o.max_iterations = p.max_iterations;
  return o;
}

SolveProblem perturbed(const SolveProblem& base, double relative, unsigned seed) {
  SolveProblem out = base;
  std::mt19937 rng(seed);  // NOLINT: the seed comes from the profile, so runs repeat by design.
  std::normal_distribution<double> n(0.0, 1.0);
  double scale = 0.0;
  for (const Vec3& x : base.points) {
    scale = std::max(scale, x.norm());
  }
  scale = std::max(scale, 1.0);
  for (Vec3& x : out.points) {
    x += relative * scale * Vec3(n(rng), n(rng), n(rng));
  }
  for (Sophus::SE3d& c : out.cameras) {
    c = Sophus::SE3d(Sophus::SO3d::exp(relative * Vec3(n(rng), n(rng), n(rng))) * c.so3(),
                     c.translation() + relative * scale * Vec3(n(rng), n(rng), n(rng)));
  }
  return out;
}

std::vector<ModelCandidate> nested_candidates(const SolveProblem& problem) {
  std::vector<ModelCandidate> out;
  if (!problem.lens.model) {
    return out;
  }
  std::vector<std::string> free_names;
  const auto parameters = problem.lens.model->parameters();
  for (std::size_t i = 0; i < parameters.size(); ++i) {
    if (problem.lens.parameters.states[i].state != ParamState::kFixed) {
      free_names.emplace_back(parameters[i].name);
    }
  }
  for (std::size_t k = 1; k <= free_names.size(); ++k) {
    ModelCandidate c;
    c.name = "first " + std::to_string(k) + " lens parameters";
    c.lens_parameters.assign(free_names.begin(),
                             free_names.begin() + static_cast<std::ptrdiff_t>(k));
    out.push_back(c);
  }
  return out;
}

double rss_of(const SolveOutput& o) {
  double sum = 0.0;
  for (const double r : o.summary.residuals_px) {
    sum += r * r;
  }
  return sum;
}

}  // namespace

const char* to_string(SolveProfileKind kind) {
  switch (kind) {
    case SolveProfileKind::kFast:
      return "fast";
    case SolveProfileKind::kStandard:
      return "standard";
    case SolveProfileKind::kThorough:
      return "thorough";
  }
  return "standard";
}

Result<SolveProfileKind> parse_solve_profile_kind(const std::string& text) {
  for (const SolveProfileKind k :
       {SolveProfileKind::kFast, SolveProfileKind::kStandard, SolveProfileKind::kThorough}) {
    if (text == to_string(k)) {
      return k;
    }
  }
  return Error{"solve profile: unknown kind \"" + text + "\""};
}

SolveProfile fast_solve_profile() {
  SolveProfile p;
  p.name = "fast";
  p.kind = SolveProfileKind::kFast;
  p.max_iterations = 30;
  return p;
}

SolveProfile standard_solve_profile() {
  SolveProfile p;
  p.name = "standard";
  p.kind = SolveProfileKind::kStandard;
  p.lens_model_selection = true;
  p.identifiability = true;
  return p;
}

SolveProfile thorough_solve_profile() {
  SolveProfile p;
  p.name = "thorough";
  p.kind = SolveProfileKind::kThorough;
  p.max_iterations = 120;
  p.restarts = 3;
  p.reweighting_rounds = 3;
  p.lens_model_selection = true;
  p.try_smooth_warp = true;
  p.covariance = true;
  p.identifiability = true;
  return p;
}

std::vector<SolveProfile> built_in_solve_profiles() {
  return {fast_solve_profile(), standard_solve_profile(), thorough_solve_profile()};
}

nlohmann::json solve_profile_to_json(const SolveProfile& p) {
  nlohmann::json j = p.extra;
  j["schema_version"] = "0.1";
  j["name"] = p.name;
  j["kind"] = to_string(p.kind);
  j["loss"] = {{"kind", to_string(p.loss.kind)}, {"scale_px", p.loss.scale_px}};
  j["max_iterations"] = p.max_iterations;
  j["restarts"] = p.restarts;
  j["restart_perturbation"] = p.restart_perturbation;
  j["reweighting_rounds"] = p.reweighting_rounds;
  j["lens_model_selection"] = p.lens_model_selection;
  j["try_smooth_warp"] = p.try_smooth_warp;
  j["covariance"] = p.covariance;
  j["identifiability"] = p.identifiability;
  j["seed"] = p.seed;
  return j;
}

Result<SolveProfile> solve_profile_from_json(const nlohmann::json& j) {
  if (!j.is_object() || !j.contains("name") || !j.contains("kind")) {
    return Error{"solve profile: needs a name and a kind"};
  }
  SolveProfile p;
  p.name = j.at("name").get<std::string>();
  const auto kind = parse_solve_profile_kind(j.at("kind").get<std::string>());
  if (!kind.ok()) {
    return Error{kind.error().message};
  }
  p.kind = kind.value();
  if (j.contains("loss")) {
    const auto loss = loss_config_from_json(j.at("loss"));
    if (!loss.ok()) {
      return Error{"solve profile: " + loss.error().message};
    }
    p.loss = loss.value();
  }
  p.max_iterations = j.value("max_iterations", p.max_iterations);
  p.restarts = j.value("restarts", p.restarts);
  p.restart_perturbation = j.value("restart_perturbation", p.restart_perturbation);
  p.reweighting_rounds = j.value("reweighting_rounds", p.reweighting_rounds);
  p.lens_model_selection = j.value("lens_model_selection", p.lens_model_selection);
  p.try_smooth_warp = j.value("try_smooth_warp", p.try_smooth_warp);
  p.covariance = j.value("covariance", p.covariance);
  p.identifiability = j.value("identifiability", p.identifiability);
  p.seed = j.value("seed", p.seed);
  if (p.max_iterations < 1 || p.restarts < 1 || p.reweighting_rounds < 0) {
    return Error{"solve profile: iterations and restarts must be positive"};
  }
  p.extra = j;
  for (const char* key : {"schema_version", "name", "kind", "loss", "max_iterations", "restarts",
                          "restart_perturbation", "reweighting_rounds", "lens_model_selection",
                          "try_smooth_warp", "covariance", "identifiability", "seed"}) {
    p.extra.erase(key);
  }
  return p;
}

void set_solve_profile(Project& project, const SolveProfile& profile) {
  project.extra["solve_profile"] = solve_profile_to_json(profile);
}

Result<SolveProfile> solve_profile_of(const Project& project) {
  if (!project.extra.contains("solve_profile")) {
    return Error{"solve profile: the project has none"};
  }
  return solve_profile_from_json(project.extra.at("solve_profile"));
}

Result<SolveProfileRun> run_solve_profile(const SolveProblem& problem,
                                          const SolveProfile& profile) {
  if (problem.cameras.size() < 2 || problem.observations.empty()) {
    return Error{"solve profile \"" + profile.name +
                 "\": needs at least two cameras and some observations"};
  }
  const auto start = std::chrono::steady_clock::now();
  SolveProfileRun run;
  SolveProfileReport& report = run.report;
  report.profile = profile.name;

  // ---- Initialisations: the one given, then perturbed ones; the cheapest solution wins.
  std::vector<SolveOutput> candidates;
  for (int r = 0; r < profile.restarts; ++r) {
    const SolveProblem initial = r == 0 ? problem
                                        : perturbed(problem, profile.restart_perturbation,
                                                    profile.seed + static_cast<unsigned>(r));
    Result<SolveOutput> solved = Error{"not run"};
    if (profile.kind == SolveProfileKind::kFast) {
      SolveProblem held = initial;  // Intrinsics and lens stay as they are.
      for (int i = 0; i < 4; ++i) {
        held.intrinsics.fix(i);
      }
      if (held.lens.model) {
        for (int i = 0; i < held.lens.parameter_count(); ++i) {
          held.lens.fix(i);
        }
      }
      solved = solve(held, solver_options(profile));
      ++report.solves;
    } else {
      const auto staged =
          solve_staged(initial, default_stage_schedule(initial), solver_options(profile));
      report.solves += staged.ok() ? static_cast<int>(staged.value().log.size()) : 1;
      if (staged.ok()) {
        solved = staged.value().output;
      } else {
        solved = Error{staged.error().message};
      }
    }
    if (solved.ok()) {
      candidates.push_back(std::move(solved.value()));
    }
  }
  if (candidates.empty()) {
    return Error{"solve profile \"" + profile.name + "\": no initialisation could be solved"};
  }
  report.steps.push_back(profile.kind == SolveProfileKind::kFast
                             ? "one robust bundle adjustment, intrinsics and lens held"
                             : "staged release of intrinsics and lens parameters");
  if (profile.restarts > 1) {
    report.steps.push_back(std::to_string(profile.restarts) +
                           " initialisations tried, lowest cost kept");
  }
  auto best = std::min_element(candidates.begin(), candidates.end(),
                               [](const SolveOutput& a, const SolveOutput& b) {
                                 return a.summary.final_cost < b.summary.final_cost;
                               });
  SolveOutput current = *best;

  // ---- Lens model selection over nested candidates.
  if (profile.lens_model_selection && current.problem.lens.model) {
    const std::vector<ModelCandidate> nested = nested_candidates(current.problem);
    if (!nested.empty()) {
      const auto selected = select_lens_model(current.problem, nested, solver_options(profile));
      if (selected.ok()) {
        current = selected.value().output;
        report.solves += static_cast<int>(selected.value().scores.size());
        report.steps.push_back("lens model selected: " +
                               selected.value().scores[selected.value().selected].name);
      }
    }
  }

  // ---- The generic smooth-warp lens as one more candidate, kept when it explains the tracks
  // better.
  if (profile.try_smooth_warp) {
    auto warp_model = make_lens_model("smooth_warp");
    if (warp_model.ok()) {
      SolveProblem warped = current.problem;
      warped.lens =
          make_lens_block(std::shared_ptr<const LensModel>(std::move(warp_model.value())));
      const auto warp_solved = solve(warped, solver_options(profile));
      ++report.solves;
      if (warp_solved.ok()) {
        const double n = static_cast<double>(
            std::max<std::size_t>(warp_solved.value().summary.residuals_px.size(), 1));
        const auto bic = [&](const SolveOutput& o, int extra) {
          return n * std::log(std::max(rss_of(o), 1e-12) / n) +
                 (extra + 6.0 * static_cast<double>(o.problem.cameras.size())) * std::log(n);
        };
        const int lens_now = current.problem.lens.model ? current.problem.lens.free_count() : 0;
        const int lens_warp = warped.lens.free_count();
        if (bic(warp_solved.value(), lens_warp) < bic(current, lens_now)) {
          current = warp_solved.value();
          report.steps.push_back("smooth-warp lens fitted and kept (lower information criterion)");
        } else {
          report.steps.push_back(
              "smooth-warp lens fitted and rejected (no better than the chosen model)");
        }
      }
    }
  }

  // ---- Reweighting rounds: the robust-loss scale shrinks as the fit settles.
  double scale = profile.loss.scale_px;
  for (int round = 0; round < profile.reweighting_rounds; ++round) {
    scale = std::max(0.5, scale * 0.6);
    SolveProblem next = current.problem;
    const auto again = solve(next, solver_options(profile, scale));
    ++report.solves;
    if (again.ok() && again.value().summary.rms_px <= current.summary.rms_px * 1.02) {
      current = again.value();
    }
  }
  if (profile.reweighting_rounds > 0) {
    report.steps.push_back(std::to_string(profile.reweighting_rounds) + " reweighting rounds");
  }

  // ---- Reports.
  if (profile.covariance) {
    const auto cov = compute_covariance(current, solver_options(profile));
    if (cov.ok()) {
      report.covariance_computed = true;
      report.covariance_rank_deficient = cov.value().rank_deficient;
      report.steps.push_back("covariance computed");
    }
  }
  if (profile.identifiability) {
    const auto id = analyze_identifiability(current, solver_options(profile));
    if (id.ok()) {
      report.warnings = id.value().warnings;
      report.steps.push_back("identifiability analysed");
    }
  }
  report.final_cost = current.summary.final_cost;
  report.rms_px = current.summary.rms_px;
  report.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  run.output = std::move(current);
  return run;
}

}  // namespace librecam
