// librecam: command line interface.
//
//   librecam solve <project.json> -o <solved.json> [options]
//   librecam track <images> -o <project.json> [options]     (see track_cmd.cpp)
//   librecam run   <images> -o <project.json> [options]     track, clean and solve
//   librecam batch <runfile.json|runfile.xml> [options]      many plates from a run file (batch_cmd.cpp)
//
// Options of solve:
//   --loss none|huber|cauchy|tukey   robust loss (default none)
//   --loss-scale PX                  loss scale in pixels (default 2)
//   --max-iterations N               (default 100)
//   --threads N                      solver threads (default 1 = reproducible)
//   --fix-intrinsics                 hold fx, fy, cx, cy at the project values
//   --log DIR                        write a reproducible solve log + sidecar into DIR
//
// Exit codes: 0 success, 1 solver finished without converging, 2 usage error,
//             3 input error (unreadable project, missing initial poses/points), 4 solver failure.
// Progress is machine readable: one JSON object per line on stderr.

#include <cstdlib>
#include <exception>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "librecam/gpu/device.hpp"
#include "librecam/output_guard.hpp"
#include "librecam/problem.hpp"
#include "librecam/project.hpp"
#include "librecam/solve_log.hpp"
#include "librecam/solver.hpp"
#include "librecam/version.hpp"

// track_cmd.cpp
int run_track_command(const std::vector<std::string>& argv, bool solve);
// batch_cmd.cpp
int run_batch_command(const std::vector<std::string>& argv);
// pipeline_cmd.cpp
int run_pipeline_command(const std::vector<std::string>& argv);

namespace {

using nlohmann::json;

constexpr int kExitOk = 0;
constexpr int kExitNoConvergence = 1;
constexpr int kExitUsage = 2;
constexpr int kExitInput = 3;
constexpr int kExitSolver = 4;

void progress(const json& event) {
  std::cerr << event.dump() << "\n";
}

int usage(const std::string& message) {
  if (!message.empty()) {
    std::cerr << "error: " << message << "\n";
  }
  std::cerr
      << "usage: librecam solve <project.json> -o <solved.json> [--loss none|huber|cauchy|tukey]\n"
         "         [--loss-scale PX] [--max-iterations N] [--threads N] [--fix-intrinsics]\n"
         "         [--log DIR]\n"
         "       librecam track <images> -o <project.json> [options]\n"
         "       librecam run <images> -o <project.json> [options]\n"
         "       librecam batch <runfile.json|runfile.xml> [--force] [--only NAME] [--dry-run]\n";
  return kExitUsage;
}

struct SolveArgs {
  std::string project_path;
  std::string output_path;
  std::string log_dir;
  std::string loss = "none";
  double loss_scale = 2.0;
  int max_iterations = 100;
  int threads = 1;
  bool fix_intrinsics = false;
};

bool parse_solve_args(const std::vector<std::string>& argv, SolveArgs& a, std::string& error) {
  for (std::size_t i = 0; i < argv.size(); ++i) {
    const std::string& arg = argv[i];
    auto next = [&](std::string& out) {
      if (i + 1 >= argv.size()) {
        error = "missing value for " + arg;
        return false;
      }
      out = argv[++i];
      return true;
    };
    std::string v;
    if (arg == "-o" || arg == "--output") {
      if (!next(a.output_path)) return false;
    } else if (arg == "--log") {
      if (!next(a.log_dir)) return false;
    } else if (arg == "--loss") {
      if (!next(a.loss)) return false;
    } else if (arg == "--loss-scale") {
      if (!next(v)) return false;
      a.loss_scale = std::strtod(v.c_str(), nullptr);
    } else if (arg == "--max-iterations") {
      if (!next(v)) return false;
      a.max_iterations = static_cast<int>(std::strtol(v.c_str(), nullptr, 10));
    } else if (arg == "--threads") {
      if (!next(v)) return false;
      a.threads = static_cast<int>(std::strtol(v.c_str(), nullptr, 10));
    } else if (arg == "--fix-intrinsics") {
      a.fix_intrinsics = true;
    } else if (!arg.empty() && arg[0] == '-') {
      error = "unknown option " + arg;
      return false;
    } else if (a.project_path.empty()) {
      a.project_path = arg;
    } else {
      error = "unexpected argument " + arg;
      return false;
    }
  }
  if (a.project_path.empty()) {
    error = "missing <project.json>";
    return false;
  }
  if (a.output_path.empty()) {
    error = "missing -o <solved.json>";
    return false;
  }
  if (a.max_iterations <= 0 || a.threads <= 0) {
    error = "--max-iterations and --threads must be positive";
    return false;
  }
  return true;
}

int run_solve(const std::vector<std::string>& argv) {
  SolveArgs args;
  std::string error;
  if (!parse_solve_args(argv, args, error)) {
    return usage(error);
  }

  librecam::SolverOptions options;
  options.max_iterations = args.max_iterations;
  options.num_threads = args.threads;
  const json loss = {{"kind", args.loss}, {"scale_px", args.loss_scale}};
  const auto parsed_loss = librecam::loss_config_from_json(loss);
  if (!parsed_loss.ok()) {
    return usage(parsed_loss.error().message);
  }
  options.loss = parsed_loss.value();

  const auto project = librecam::load_project(args.project_path);
  if (!project.ok()) {
    progress({{"event", "error"}, {"message", project.error().message}});
    std::cerr << "error: " << project.error().message << "\n";
    return kExitInput;
  }
  auto problem = librecam::build_problem(project.value());
  if (!problem.ok()) {
    progress({{"event", "error"}, {"message", problem.error().message}});
    std::cerr << "error: " << problem.error().message
              << "\n(the project needs initial poses and points; initialisation from scratch "
                 "arrives in a later release)\n";
    return kExitInput;
  }
  if (args.fix_intrinsics) {
    for (int i = 0; i < 4; ++i) {
      problem.value().intrinsics.fix(i);
    }
  }
  progress({{"event", "loaded"},
            {"cameras", problem.value().cameras.size()},
            {"points", problem.value().points.size()},
            {"observations", problem.value().observations.size()},
            {"librecam_version", std::string(librecam::version())}});

  progress({{"event", "solving"}, {"options", librecam::options_to_json(options)}});
  const auto solved = librecam::solve(problem.value(), options);
  if (!solved.ok()) {
    progress({{"event", "error"}, {"message", solved.error().message}});
    std::cerr << "error: " << solved.error().message << "\n";
    return kExitSolver;
  }
  const librecam::SolveSummary& s = solved.value().summary;
  progress({{"event", "solved"},
            {"status", librecam::to_string(s.status)},
            {"iterations", s.iterations},
            {"initial_cost", s.initial_cost},
            {"final_cost", s.final_cost},
            {"rms_px", s.rms_px},
            {"seconds", s.seconds}});

  librecam::Project out = librecam::apply_solution(project.value(), solved.value());
  out.provenance["solve"] = {{"librecam_version", std::string(librecam::version())},
                             {"options", librecam::options_to_json(options)},
                             {"status", librecam::to_string(s.status)},
                             {"rms_px", s.rms_px},
                             {"iterations", s.iterations}};
  if (!args.log_dir.empty()) {
    const auto log =
        librecam::write_solve_log(problem.value(), options, solved.value(), args.log_dir);
    if (!log.ok()) {
      std::cerr << "error: " << log.error().message << "\n";
      return kExitInput;
    }
    // Through the output guard: new, or a log LibreCam wrote here and nobody has changed.
    if (const auto written = librecam::write_managed_files(
            std::filesystem::path(args.log_dir), {librecam::ManagedFile{"solve_log.json", log.value().dump(2) + "\n"}});
        !written.ok()) {
      std::cerr << "error: " << written.error().message << "\n";
      return kExitInput;
    }
    progress({{"event", "log_written"}, {"dir", args.log_dir}});
  }
  const auto saved = librecam::save_project(args.output_path, out);
  if (!saved.ok()) {
    std::cerr << "error: " << saved.error().message << "\n";
    return kExitInput;
  }
  progress({{"event", "saved"}, {"path", args.output_path}});
  return s.status == librecam::SolveStatus::kConverged ? kExitOk : kExitNoConvergence;
}

}  // namespace

int run(int argc, char** argv) {
  const std::vector<std::string> args(argv + 1, argv + argc);
  if (args.empty()) {
    return usage("missing command");
  }
  if (args[0] == "solve") {
    return run_solve(std::vector<std::string>(args.begin() + 1, args.end()));
  }
  if (args[0] == "track" || args[0] == "run") {
    return run_track_command(std::vector<std::string>(args.begin() + 1, args.end()),
                             args[0] == "run");
  }
  if (args[0] == "pipeline") {
    return run_pipeline_command(std::vector<std::string>(args.begin() + 1, args.end()));
  }
  if (args[0] == "gpu") {
    // Which compute device the build and this machine give: a GPU through Vulkan (NVIDIA, AMD,
    // Intel; Apple through MoltenVK), or the CPU reference. LIBRECAM_GPU=cpu forces the CPU.
    const auto device = librecam::gpu::Device::create(true);
    std::cout << "backend: " << device->backend_name() << '\n'
              << "device: " << device->description() << '\n';
    return 0;
  }
  if (args[0] == "batch") {
    return run_batch_command(std::vector<std::string>(args.begin() + 1, args.end()));
  }
  if (args[0] == "--version" || args[0] == "version") {
    std::cout << librecam::version() << "\n";
    return kExitOk;
  }
  return usage("unknown command \"" + args[0] + "\"");
}

int main(int argc, char** argv) {
  try {
    return run(argc, argv);
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return kExitInput;
  }
}
