// librecam-validate: score a solver against ground truth and print a JSON result.
//
//   librecam-validate <project.json> <truth.json> --solver NAME [--seed N] [--noise S]
//                     [--max-reprojection-rms PX] [--max-abs-translation M]
//                     [--max-abs-rotation-deg DEG] [--max-point-rmse M]
//
//   librecam-validate <project.json> <truth.json> --lens-recovery [--seed N] [--noise S]
//   librecam-validate <project.json> <truth.json> --adjust-distortion fast|thorough [--seed N] [--noise S]
//                     [--fix-intrinsics]   (the Distortion page's adjustment, scored against the true lens)
//                     [--loss L] [--loss-scale PX] [--max-iterations N]
//     Lens family and fixed parameters come from the truth file's `lens` entry; the lens starts
//     ideal. Prints the recovered parameters with their 1-sigma values as JSON.
//
// Exit codes: 0 all thresholds met, 1 a threshold was exceeded, 2 usage or input error.

#include <cstdlib>
#include <exception>
#include <iostream>
#include <string>
#include <vector>

#include "librecam/metrics.hpp"
#include "librecam/project.hpp"
#include "solvers.hpp"

namespace {

using nlohmann::json;

struct Args {
  std::string project_path;
  std::string truth_path;
  librecam::validate::SolverOptions solver;
  // Negative threshold = unset.
  double max_reprojection_rms = -1.0;
  double max_abs_translation = -1.0;
  double max_abs_rotation_deg = -1.0;
  double max_point_rmse = -1.0;
  bool lens_recovery = false;
  bool unknown_lens = false;
  std::string adjust;  ///< --adjust-distortion fast|thorough
};

int usage(const std::string& message) {
  if (!message.empty()) {
    std::cerr << "error: " << message << "\n";
  }
  std::cerr << "usage: librecam-validate <project.json> <truth.json> --solver NAME [--seed N]\n"
               "         [--noise S] [--max-reprojection-rms PX] [--max-abs-translation M]\n"
               "         [--max-abs-rotation-deg DEG] [--max-point-rmse M]\n"
               "solvers:";
  for (const std::string& n : librecam::validate::solver_names()) {
    std::cerr << " " << n;
  }
  std::cerr << "\n";
  return 2;
}

bool parse_args(const std::vector<std::string>& argv, Args& a, std::string& error) {
  std::vector<std::string> positional;
  for (std::size_t i = 0; i < argv.size(); ++i) {
    const std::string& arg = argv[i];
    auto value = [&](const char* name, std::string& out) {
      if (i + 1 >= argv.size()) {
        error = std::string("missing value for ") + name;
        return false;
      }
      out = argv[++i];
      return true;
    };
    std::string v;
    if (arg == "--lens-recovery") {
      a.lens_recovery = true;
    } else if (arg == "--unknown-lens") {
      a.unknown_lens = true;
    } else if (arg == "--adjust-distortion") {
      if (!value("--adjust-distortion", a.adjust)) return false;
      if (a.adjust != "fast" && a.adjust != "thorough") {
        error = "--adjust-distortion takes fast or thorough";
        return false;
      }
    } else if (arg == "--solver") {
      if (!value("--solver", a.solver.name)) return false;
    } else if (arg == "--seed") {
      if (!value("--seed", v)) return false;
      a.solver.seed = static_cast<unsigned>(std::strtoul(v.c_str(), nullptr, 10));
    } else if (arg == "--noise") {
      if (!value("--noise", v)) return false;
      a.solver.noise = std::strtod(v.c_str(), nullptr);
    } else if (arg == "--variable-focal") {
      a.solver.variable_focal = true;
    } else if (arg == "--rolling-shutter-readout") {
      if (!value("--rolling-shutter-readout", v)) return false;
      a.solver.rolling_shutter_readout = std::strtod(v.c_str(), nullptr);
    } else if (arg == "--fix-intrinsics") {
      a.solver.fix_intrinsics = true;
    } else if (arg == "--loss") {
      if (!value("--loss", a.solver.loss)) return false;
    } else if (arg == "--loss-scale") {
      if (!value("--loss-scale", v)) return false;
      a.solver.loss_scale_px = std::strtod(v.c_str(), nullptr);
    } else if (arg == "--max-iterations") {
      if (!value("--max-iterations", v)) return false;
      a.solver.max_iterations = static_cast<int>(std::strtol(v.c_str(), nullptr, 10));
    } else if (arg == "--max-reprojection-rms") {
      if (!value(arg.c_str(), v)) return false;
      a.max_reprojection_rms = std::strtod(v.c_str(), nullptr);
    } else if (arg == "--max-abs-translation") {
      if (!value(arg.c_str(), v)) return false;
      a.max_abs_translation = std::strtod(v.c_str(), nullptr);
    } else if (arg == "--max-abs-rotation-deg") {
      if (!value(arg.c_str(), v)) return false;
      a.max_abs_rotation_deg = std::strtod(v.c_str(), nullptr);
    } else if (arg == "--max-point-rmse") {
      if (!value(arg.c_str(), v)) return false;
      a.max_point_rmse = std::strtod(v.c_str(), nullptr);
    } else if (!arg.empty() && arg[0] == '-') {
      error = "unknown option " + arg;
      return false;
    } else {
      positional.push_back(arg);
    }
  }
  if (positional.size() != 2) {
    error = "expected <project.json> and <truth.json>";
    return false;
  }
  if (a.solver.name.empty() && !a.lens_recovery && !a.unknown_lens && a.adjust.empty()) {
    error = "--solver, --lens-recovery, --unknown-lens or --adjust-distortion is required";
    return false;
  }
  a.project_path = positional[0];
  a.truth_path = positional[1];
  return true;
}

void check(const char* name, double value, double limit, json& failures, json& thresholds) {
  if (limit < 0.0) {
    return;
  }
  thresholds[name] = limit;
  if (value > limit) {
    failures.push_back(std::string(name) + ": " + std::to_string(value) + " > " +
                       std::to_string(limit));
  }
}

}  // namespace

int run(int argc, char** argv) {
  Args args;
  std::string error;
  if (!parse_args(std::vector<std::string>(argv + 1, argv + argc), args, error)) {
    return usage(error);
  }

  const auto project = librecam::load_project(args.project_path);
  if (!project.ok()) {
    return usage(project.error().message);
  }
  const auto truth = librecam::load_truth(args.truth_path);
  if (!truth.ok()) {
    return usage(truth.error().message);
  }
  if (!args.adjust.empty()) {
    const auto res = librecam::validate::run_adjust(args.solver, project.value(), truth.value(), args.adjust == "thorough");
    if (!res.ok()) {
      return usage(res.error().message);
    }
    const librecam::validate::AdjustRun& r = res.value();
    json lens = json::object();
    for (std::size_t i = 0; i < r.names.size() && i < r.params.size(); ++i) {
      lens[r.names[i]] = r.params[i];
    }
    const json out = {{"schema_version", "0.1"},
                      {"mode", "adjust-distortion"},
                      {"adjust", r.mode},
                      {"lens", {{"id", r.lens_id}, {"version", r.lens_version}, {"parameters", lens}}},
                      {"rms_px", r.rms_px},
                      {"rms_pinhole_px", r.rms_pinhole_px},
                      {"field_error_rms_px", r.field_error_rms_px},
                      {"field_error_max_px", r.field_error_max_px},
                      {"focal_truth_px", r.focal_truth_px},
                      {"focal_estimate_px", r.focal_estimate_px},
                      {"attempts", r.attempts},
                      {"seconds", r.seconds},
                      {"notes", r.notes}};
    std::cout << out.dump(2) << "\n";
    return 0;
  }
  if (args.unknown_lens) {
    const auto res =
        librecam::validate::run_unknown_lens(args.solver, project.value(), truth.value());
    if (!res.ok()) {
      return usage(res.error().message);
    }
    const librecam::validate::UnknownLensResult& r = res.value();
    json warnings = json::array();
    for (const auto& w : r.warnings) {
      warnings.push_back({{"code", w.code}, {"severity", w.severity}});
    }
    json lens = json::object();
    for (std::size_t i = 0; i < r.lens_parameters.size(); ++i) {
      lens[r.lens_parameters[i]] = r.lens_estimate[i];
    }
    const json out = {{"schema_version", "0.1"},
                      {"mode", "unknown-lens"},
                      {"converged", r.converged},
                      {"rms_px", r.rms_px},
                      {"focal",
                       {{"truth_px", r.focal_truth_px},
                        {"estimate_px", r.focal_estimate_px},
                        {"sigma_px", r.focal_sigma_px},
                        {"low_confidence", r.focal_low_confidence},
                        {"note", r.focal_note}}},
                      {"selected_model", r.selected_model},
                      {"lens", lens},
                      {"field_error_max_px", r.field_error_max_px},
                      {"field_error_rms_px", r.field_error_rms_px},
                      {"oracle_field_error_max_px", r.oracle_field_error_max_px},
                      {"oracle_available", r.oracle_available},
                      {"median_parallax_deg", r.median_parallax_deg},
                      {"warnings", warnings},
                      {"estimated", r.estimated}};
    std::cout << out.dump(2) << "\n";
    return 0;
  }
  if (args.lens_recovery) {
    const auto rec =
        librecam::validate::run_lens_recovery(args.solver, project.value(), truth.value());
    if (!rec.ok()) {
      return usage(rec.error().message);
    }
    const librecam::validate::LensRecovery& r = rec.value();
    json params = json::array();
    for (const auto& p : r.parameters) {
      params.push_back({{"name", p.name},
                        {"truth", p.truth},
                        {"estimate", p.estimate},
                        {"sigma", p.sigma},
                        {"free", p.free}});
    }
    const json out = {{"schema_version", "0.1"},
                      {"mode", "lens-recovery"},
                      {"lens", {{"id", r.lens_id}, {"parameters", params}}},
                      {"noise_sigma_px", r.noise_sigma_px},
                      {"rank_deficient", r.rank_deficient},
                      {"converged", r.converged},
                      {"iterations", r.iterations}};
    std::cout << out.dump(2) << "\n";
    return 0;
  }
  const auto estimate = librecam::validate::run_solver(args.solver, project.value(), truth.value());
  if (!estimate.ok()) {
    return usage(estimate.error().message);
  }
  const auto metrics = librecam::evaluate(estimate.value(), truth.value());
  if (!metrics.ok()) {
    return usage(metrics.error().message);
  }
  const librecam::Metrics& m = metrics.value();

  json failures = json::array();
  json thresholds = json::object();
  check("max_reprojection_rms_px", m.reprojection_rms_px, args.max_reprojection_rms, failures,
        thresholds);
  check("max_abs_translation_rmse", m.abs_translation_rmse, args.max_abs_translation, failures,
        thresholds);
  check("max_abs_rotation_deg", m.abs_rotation_mean_deg, args.max_abs_rotation_deg, failures,
        thresholds);
  check("max_point_rmse", m.point_rmse, args.max_point_rmse, failures, thresholds);

  json result = {
      {"schema_version", "0.1"},
      {"solver",
       {{"name", args.solver.name}, {"seed", args.solver.seed}, {"noise", args.solver.noise}}},
      {"metrics",
       {{"reprojection_rms_px", m.reprojection_rms_px},
        {"abs_translation_rmse", m.abs_translation_rmse},
        {"abs_rotation_mean_deg", m.abs_rotation_mean_deg},
        {"rel_translation_rmse", m.rel_translation_rmse},
        {"rel_rotation_mean_deg", m.rel_rotation_mean_deg},
        {"point_rmse", m.point_rmse},
        {"point_median_error", m.point_median_error},
        {"frames", m.frames},
        {"points", m.points},
        {"observations", m.observations}}},
      {"thresholds", thresholds},
      {"passed", failures.empty()},
      {"failures", failures},
  };
  std::cout << result.dump(2) << "\n";
  return failures.empty() ? 0 : 1;
}

int main(int argc, char** argv) {
  try {
    return run(argc, argv);
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 2;
  }
}
