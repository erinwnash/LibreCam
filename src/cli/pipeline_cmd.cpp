// librecam pipeline <project.json> [-o out.json] [--mode auto|free|planar|nodal]
// Runs the solve the desktop app runs (the pipeline) on a saved project, and prints what it did:
// which mode it used and why, the fit, the frames placed, and how the camera moves. Tracks with
// weight 0 are left out, as in the app.
#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include "librecam/pipeline.hpp"
#include "librecam/project.hpp"

namespace {

int usage() {
  std::cerr << "usage: librecam pipeline <project.json> [-o out.json] [--mode auto|free|planar|nodal]\n";
  return 2;
}

}  // namespace

int run_pipeline_command(const std::vector<std::string>& argv) {
  std::string path;
  std::string out_path;
  std::string mode = "auto";
  for (std::size_t i = 0; i < argv.size(); ++i) {
    if (argv[i] == "-o" && i + 1 < argv.size()) {
      out_path = argv[++i];
    } else if (argv[i] == "--mode" && i + 1 < argv.size()) {
      mode = argv[++i];
    } else if (path.empty() && argv[i].rfind("-", 0) != 0) {
      path = argv[i];
    } else {
      return usage();
    }
  }
  if (path.empty() || (mode != "auto" && mode != "free" && mode != "planar" && mode != "nodal")) {
    return usage();
  }
  auto loaded = librecam::load_project(path);
  if (!loaded.ok()) {
    std::cerr << "error: " << loaded.error().message << "\n";
    return 3;
  }
  librecam::Project input = std::move(loaded.value());
  std::erase_if(input.tracks, [](const librecam::Track& t) { return t.weight <= 0.0; });
  input.poses.clear();
  input.points.clear();
  librecam::PipelineOptions options;
  if (mode != "auto") {
    options.force_mode = true;
    options.mode = mode == "free"     ? librecam::PipelineMode::kGeneral
                   : mode == "planar" ? librecam::PipelineMode::kPlanar
                                      : librecam::PipelineMode::kNodal;
  }
  std::cout << input.tracks.size() << " tracks in, mode " << mode << "\n";
  auto solved = librecam::solve_pipeline(input, options);
  if (!solved.ok()) {
    std::cerr << "error: " << solved.error().message << "\n";
    return 3;
  }
  const librecam::HealthReport& h = solved.value().health;
  for (const std::string& note : h.notes) {
    std::cout << "  - " << note << "\n";
  }
  const librecam::Project& p = solved.value().project;
  std::cout << "mode used: " << librecam::to_string(h.mode) << ", RMS " << h.rms_px << " px, "
            << h.registered_frames << " of " << h.frames << " frames, " << h.points << " points\n";
  // How the camera moves: the centre of each camera, frame to frame. A path that jumps (a step far
  // above the typical one) is a wrong solve, whatever the reprojection error says.
  std::vector<double> steps;
  for (std::size_t i = 1; i < p.poses.size(); ++i) {
    const auto centre = [](const librecam::FramePose& f) {
      return Eigen::Vector3d(f.camera_from_world.inverse().translation());
    };
    steps.push_back((centre(p.poses[i]) - centre(p.poses[i - 1])).norm());
  }
  if (!steps.empty()) {
    std::vector<double> sorted = steps;
    std::sort(sorted.begin(), sorted.end());
    const double median = sorted[sorted.size() / 2];
    std::cout << "camera step per frame: median " << median << ", largest " << sorted.back()
              << " (" << (median > 0 ? sorted.back() / median : 0.0) << "x the median)\n";
  }
  if (!out_path.empty()) {
    const auto saved = librecam::save_project(out_path, p);
    if (!saved.ok()) {
      std::cerr << "error: " << saved.error().message << "\n";
      return 3;
    }
    std::cout << "saved " << out_path << "\n";
  }
  return 0;
}
