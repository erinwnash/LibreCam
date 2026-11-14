// librecam track / librecam run: an image sequence in, a project with tracks (and a solve) out.
//
//   librecam track <images> -o <project.json> [options]
//   librecam run   <images> -o <project.json> [options]
//
// <images> is a directory, a pattern (shot.%04d.exr, shot.####.exr) or one file of a sequence.
//
// Options of both:
//   --project FILE         start from this project: its trackers are tracked first and kept,
//                          its camera and (for run) its camera path are used
//   --first N, --last N    frame range (default: the whole sequence)
//   --min-active N         features kept alive at least (default 40)
//   --max-active N         features added up to (default 120)
//   --min-distance PX      between features (default 16)
//   --min-length N         shorter tracks are dropped (default 8)
//   --sensitivity S        0..1 (default 0.5)
//   --search-interval N    frames between detection passes (default 1)
//   --image-scale N        detect on the frame reduced N times (default 1)
//   --pattern PX           pattern half size (default 8)
//   --search PX            search half size (default 12)
//   --seed N               (default 0)
//   --focal-px F           focal length in pixels for a new project (otherwise estimated)
// Options of run only:
//   --loss, --loss-scale, --max-iterations, --threads   as for solve (loss defaults to cauchy)
//   --fix-intrinsics       hold fx, fy, cx, cy at the project values
//   --no-lens              do not fit lens distortion after the initial solve (default: fitted
//                          from the tracks and kept only if it earns its place; an estimate)
//   --lens-profile FILE    a measured lens (calibration or lens profile file). It is the starting
//                          point and a soft prior, never the answer: the shot may move it, because
//                          a lens re-mounted since the grid was shot sits a little differently.
//                          The result reports how far it moved. Replaces the lens fit.
//   --remove-bad           remove the tracks judged bad and solve again; off by default, because
//                          which tracks to drop is the user's choice (see the guided review in the
//                          UI)
//
// `run` solves from the camera path of --project (an initial pose per frame); new tracks are
// triangulated from it. Without one it stops after tracking: solving a plate from nothing
// arrives with the initialisation sprint.
//
// Exit codes: 0 success, 1 nothing tracked or solver did not converge, 2 usage error,
//             3 input error, 4 solver failure.
// Progress is machine readable: one JSON object per line on stderr.

#include <Eigen/SVD>
#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "librecam/bad_tracks.hpp"
#include "librecam/calib_profile.hpp"
#include "librecam/image_source.hpp"
#include "librecam/lens_profile.hpp"
#include "librecam/lens_stage.hpp"
#include "librecam/pipeline.hpp"
#include "librecam/problem.hpp"
#include "librecam/project.hpp"
#include "librecam/solve_log.hpp"
#include "librecam/solver.hpp"
#include "librecam/track/autotrack.hpp"
#include "librecam/version.hpp"

namespace {

using librecam::Vec2;
using librecam::Vec3;
using nlohmann::json;

constexpr int kExitOk = 0;
constexpr int kExitNothing = 1;
constexpr int kExitUsage = 2;
constexpr int kExitInput = 3;
constexpr int kExitSolver = 4;

void progress(const json& event) {
  std::cerr << event.dump() << "\n";
}

int input_error(const std::string& message) {
  progress({{"event", "error"}, {"message", message}});
  std::cerr << "error: " << message << "\n";
  return kExitInput;
}

int usage(const std::string& message) {
  std::cerr << "error: " << message << "\n"
            << "usage: librecam track|run <images> -o <project.json> [--project FILE]\n"
               "         [--first N] [--last N] [--min-active N] [--max-active N]\n"
               "         [--min-distance PX] [--min-length N] [--sensitivity S]\n"
               "         [--search-interval N] [--image-scale N] [--pattern PX] [--search PX]\n"
               "         [--seed N] [--focal-px F]\n"
               "       run only: [--loss none|huber|cauchy|tukey] [--loss-scale PX]\n"
               "         [--max-iterations N] [--threads N] [--remove-bad] [--fix-intrinsics] [--no-lens]\n         [--lens-profile FILE]\n";
  return kExitUsage;
}

struct TrackArgs {
  std::string images;
  std::string output_path;
  std::string project_path;
  bool have_first = false;
  bool have_last = false;
  int first = 0;
  int last = 0;
  librecam::track::AutotrackSettings settings;
  unsigned seed = 0;
  double focal_px = 0.0;
  std::string loss = "cauchy";
  double loss_scale = 2.0;
  int max_iterations = 100;
  int threads = 1;
  bool remove_bad = false;
  bool fit_lens = true;
  std::string lens_profile_path;
  bool fix_intrinsics = false;
};

bool parse_args(const std::vector<std::string>& argv, bool solve, TrackArgs& a,
                std::string& error) {
  a.settings.min_active = 40;
  a.settings.max_active = 120;
  a.settings.min_distance_px = 16.0;
  a.settings.min_track_length = 8;
  a.settings.search_half = 12.0;
  for (std::size_t i = 0; i < argv.size(); ++i) {
    const std::string& arg = argv[i];
    std::string v;
    const auto value = [&]() {
      if (i + 1 >= argv.size()) {
        error = "missing value for " + arg;
        return false;
      }
      v = argv[++i];
      return true;
    };
    const auto integer = [&](int& out) {
      if (!value()) {
        return false;
      }
      out = static_cast<int>(std::strtol(v.c_str(), nullptr, 10));
      return true;
    };
    const auto real = [&](double& out) {
      if (!value()) {
        return false;
      }
      out = std::strtod(v.c_str(), nullptr);
      return true;
    };
    bool ok = true;
    if (arg == "-o" || arg == "--output") {
      ok = value();
      a.output_path = v;
    } else if (arg == "--project") {
      ok = value();
      a.project_path = v;
    } else if (arg == "--first") {
      ok = integer(a.first);
      a.have_first = true;
    } else if (arg == "--last") {
      ok = integer(a.last);
      a.have_last = true;
    } else if (arg == "--min-active") {
      ok = integer(a.settings.min_active);
    } else if (arg == "--max-active") {
      ok = integer(a.settings.max_active);
    } else if (arg == "--min-distance") {
      ok = real(a.settings.min_distance_px);
    } else if (arg == "--min-length") {
      ok = integer(a.settings.min_track_length);
    } else if (arg == "--sensitivity") {
      ok = real(a.settings.sensitivity);
    } else if (arg == "--search-interval") {
      ok = integer(a.settings.search_interval);
    } else if (arg == "--image-scale") {
      ok = integer(a.settings.image_scale);
    } else if (arg == "--pattern") {
      ok = real(a.settings.pattern_half);
    } else if (arg == "--search") {
      ok = real(a.settings.search_half);
    } else if (arg == "--seed") {
      int seed = 0;
      ok = integer(seed);
      a.seed = static_cast<unsigned>(std::max(0, seed));
    } else if (arg == "--focal-px") {
      ok = real(a.focal_px);
    } else if (solve && arg == "--loss") {
      ok = value();
      a.loss = v;
    } else if (solve && arg == "--loss-scale") {
      ok = real(a.loss_scale);
    } else if (solve && arg == "--max-iterations") {
      ok = integer(a.max_iterations);
    } else if (solve && arg == "--threads") {
      ok = integer(a.threads);
    } else if (solve && arg == "--fix-intrinsics") {
      a.fix_intrinsics = true;
    } else if (solve && arg == "--lens-profile") {
      ok = value();
      a.lens_profile_path = v;
    } else if (solve && arg == "--no-lens") {
      a.fit_lens = false;
    } else if (solve && arg == "--remove-bad") {
      a.remove_bad = true;
    } else if (!arg.empty() && arg[0] == '-') {
      error = "unknown option " + arg;
      return false;
    } else if (a.images.empty()) {
      a.images = arg;
    } else {
      error = "unexpected argument " + arg;
      return false;
    }
    if (!ok) {
      return false;
    }
  }
  if (a.images.empty()) {
    error = "missing <images>";
  } else if (a.output_path.empty()) {
    error = "missing -o <project.json>";
  } else if (a.max_iterations <= 0 || a.threads <= 0) {
    error = "--max-iterations and --threads must be positive";
  } else if (a.focal_px < 0.0) {
    error = "--focal-px must be positive";
  }
  return error.empty();
}

// The single-channel image the trackers see: the default channel mix of a tracker.
librecam::track::GrayImage to_gray(const librecam::ImageFrame& frame) {
  const librecam::ChannelFilter mix;
  librecam::track::GrayImage out(frame.width, frame.height);
  for (int y = 0; y < frame.height; ++y) {
    for (int x = 0; x < frame.width; ++x) {
      const float* p = frame.pixel(x, y);
      out.at(x, y) = static_cast<float>(mix.rgb_weights[0] * p[0] + mix.rgb_weights[1] * p[1] +
                                        mix.rgb_weights[2] * p[2]);
    }
  }
  return out;
}

json settings_to_json(const librecam::track::AutotrackSettings& s, unsigned seed) {
  return {{"min_active", s.min_active},           {"max_active", s.max_active},
          {"min_distance_px", s.min_distance_px}, {"min_track_length", s.min_track_length},
          {"sensitivity", s.sensitivity},         {"search_interval", s.search_interval},
          {"image_scale", s.image_scale},         {"pattern_half", s.pattern_half},
          {"search_half", s.search_half},         {"seed", seed}};
}

// Linear triangulation of a track from the project's poses through the pinhole camera. False
// when fewer than two posed frames see it, the rays are too nearly parallel to fix a depth, or
// the point falls behind a camera.
bool triangulate(const librecam::Project& project,
                 const std::map<int, const librecam::FramePose*>& poses,
                 const librecam::Track& track, Vec3& point) {
  const librecam::CameraDef& camera = project.camera;
  Eigen::Matrix<double, Eigen::Dynamic, 4> rows(
      2 * static_cast<Eigen::Index>(track.observations.size()), 4);
  std::vector<const librecam::FramePose*> seen;
  Eigen::Index r = 0;
  for (const librecam::Observation& o : track.observations) {
    const auto pose = poses.find(o.frame);
    if (pose == poses.end()) {
      continue;
    }
    const Eigen::Matrix<double, 3, 4> p = pose->second->camera_from_world.matrix3x4();
    rows.row(r++) = (o.uv.x() - camera.cx) / camera.fx * p.row(2) - p.row(0);
    rows.row(r++) = (o.uv.y() - camera.cy) / camera.fy * p.row(2) - p.row(1);
    seen.push_back(pose->second);
  }
  if (seen.size() < 2) {
    return false;
  }
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(rows.topRows(r), Eigen::ComputeFullV);
  const Eigen::Vector4d h = svd.matrixV().col(3);
  const Eigen::VectorXd& singular = svd.singularValues();
  if (std::abs(h.w()) < 1e-12 || singular(2) < 1e-6 * singular(0)) {
    return false;
  }
  point = h.head<3>() / h.w();
  return std::all_of(seen.begin(), seen.end(), [&](const librecam::FramePose* pose) {
    return (pose->camera_from_world * point).z() > 0.0;
  });
}

}  // namespace

int run_track_command(const std::vector<std::string>& argv, bool solve) {
  TrackArgs args;
  std::string error;
  if (!parse_args(argv, solve, args, error)) {
    return usage(error);
  }
  librecam::SolverOptions solver;
  solver.max_iterations = args.max_iterations;
  solver.num_threads = args.threads;
  const auto loss =
      librecam::loss_config_from_json({{"kind", args.loss}, {"scale_px", args.loss_scale}});
  if (!loss.ok()) {
    return usage(loss.error().message);
  }
  solver.loss = loss.value();

  // --- Frames. ---
  const auto source = librecam::open_image_source(args.images);
  if (!source.ok()) {
    return input_error(source.error().message);
  }
  const int first = args.have_first ? args.first : source.value()->first_frame();
  const int last = args.have_last ? args.last : source.value()->last_frame();
  if (first < 0 || last < first) {
    return input_error("the frame range " + std::to_string(first) + ".." + std::to_string(last) +
                       " is empty");
  }
  progress({{"event", "start"},
            {"command", solve ? "run" : "track"},
            {"first_frame", first},
            {"last_frame", last},
            {"librecam_version", std::string(librecam::version())}});
  // Indexed by frame number; frames outside the range or missing stay empty and untracked.
  std::vector<librecam::track::GrayImage> frames(static_cast<std::size_t>(last) + 1);
  int width = 0;
  int height = 0;
  int read = 0;
  for (int f = first; f <= last; ++f) {
    if (!source.value()->has_frame(f)) {
      progress({{"event", "missing_frame"}, {"frame", f}});
      continue;
    }
    const auto image = source.value()->frame(f);
    if (!image.ok()) {
      return input_error(image.error().message);
    }
    if (read > 0 && (image.value()->width != width || image.value()->height != height)) {
      return input_error("frame " + std::to_string(f) + " differs in size from the frames before");
    }
    width = image.value()->width;
    height = image.value()->height;
    frames[static_cast<std::size_t>(f)] = to_gray(*image.value());
    ++read;
    progress({{"event", "read"}, {"frame", f}});
  }
  if (read == 0) {
    return input_error("no frames in the range " + std::to_string(first) + ".." +
                       std::to_string(last));
  }

  // --- Project. ---
  librecam::Project project;
  if (!args.project_path.empty()) {
    auto loaded = librecam::load_project(args.project_path);
    if (!loaded.ok()) {
      return input_error(loaded.error().message);
    }
    project = std::move(loaded.value());
    if (project.camera.image_width != width || project.camera.image_height != height) {
      return input_error("the project camera is " + std::to_string(project.camera.image_width) +
                         " x " + std::to_string(project.camera.image_height) +
                         " but the frames are " + std::to_string(width) + " x " +
                         std::to_string(height));
    }
  } else {
    project.camera.image_width = width;
    project.camera.image_height = height;
    // Without a focal length a moderate lens is assumed, and carried as an estimate.
    project.camera.fx = args.focal_px > 0.0 ? args.focal_px : std::max(width, height);
    project.camera.fy = project.camera.fx;
    project.camera.cx = 0.5 * (width - 1.0);
    project.camera.cy = 0.5 * (height - 1.0);
    project.camera.source =
        args.focal_px > 0.0 ? librecam::ParamSource::kKnown : librecam::ParamSource::kEstimated;
  }

  // --- Track. ---
  librecam::track::AutotrackOptions options;
  librecam::track::AutotrackRegion region;
  region.settings = args.settings;
  options.regions.push_back(region);
  options.seed = args.seed;
  for (const librecam::Track& track : project.tracks) {
    options.first_id = std::max(options.first_id, track.id + 1);
  }
  options.progress = [](int frame, int frame_count, int trackers) {
    progress(
        {{"event", "tracking"}, {"frame", frame}, {"frames", frame_count}, {"trackers", trackers}});
  };
  auto tracked = librecam::track::autotrack(frames, options, project.trackers);
  if (!tracked.ok()) {
    return input_error(tracked.error().message);
  }
  librecam::track::AutotrackReport& report = tracked.value();
  progress({{"event", "tracked"},
            {"trackers", report.trackers.size()},
            {"manual", report.manual},
            {"created", report.created},
            {"discarded_short", report.discarded_short}});

  // Every tracker with at least two usable frames becomes (or replaces) a plain track.
  std::set<int> tracker_ids;
  for (const librecam::Tracker& tracker : report.trackers) {
    tracker_ids.insert(tracker.id);
  }
  std::erase_if(project.tracks,
                [&](const librecam::Track& t) { return tracker_ids.contains(t.id); });
  std::set<int> new_tracks;
  for (const librecam::Tracker& tracker : report.trackers) {
    librecam::Track track = librecam::to_track(tracker);
    if (track.observations.size() >= 2) {
      new_tracks.insert(track.id);
      project.tracks.push_back(std::move(track));
    }
  }
  std::sort(project.tracks.begin(), project.tracks.end(),
            [](const librecam::Track& a, const librecam::Track& b) { return a.id < b.id; });
  project.trackers = std::move(report.trackers);
  project.provenance["track"] = {{"librecam_version", std::string(librecam::version())},
                                 {"first_frame", first},
                                 {"last_frame", last},
                                 {"settings", settings_to_json(args.settings, args.seed)},
                                 {"created", report.created},
                                 {"discarded_short", report.discarded_short}};

  const auto save = [&](const librecam::Project& out) {
    const auto saved = librecam::save_project(args.output_path, out);
    if (!saved.ok()) {
      return input_error(saved.error().message);
    }
    progress({{"event", "saved"}, {"path", args.output_path}});
    return kExitOk;
  };
  if (!solve) {
    const int saved = save(project);
    return saved != kExitOk ? saved : (new_tracks.empty() ? kExitNothing : kExitOk);
  }

  // --- Solve: needs the camera path the project came with. ---
  std::map<int, const librecam::FramePose*> poses;
  for (const librecam::FramePose& pose : project.poses) {
    poses[pose.frame] = &pose;
  }
  if (poses.empty()) {
    // No camera path to start from: initialise from the tracks alone (two-view start, incremental
    // or global solve, self-calibration), then refine. Bad tracks stay unless --remove-bad.
    librecam::PipelineOptions pipeline;
    pipeline.remove_bad_tracks = args.remove_bad;
    progress({{"event", "initialising"}, {"tracks", project.tracks.size()}});
    auto started = librecam::solve_pipeline(project, pipeline);
    if (!started.ok()) {
      const int saved = save(project);
      progress({{"event", "error"}, {"message", started.error().message}});
      std::cerr << "error: tracked, but not solved: " << started.error().message << "\n";
      return saved != kExitOk ? saved : kExitSolver;
    }
    const librecam::HealthReport& health = started.value().health;
    progress({{"event", "solved"},
              {"status", "converged"},
              {"rms_px", health.rms_px},
              {"registered_frames", health.registered_frames},
              {"frames", health.frames},
              {"points", health.points},
              {"notes", health.notes}});
    librecam::Project out = std::move(started.value().project);
    std::string lens_note = "none";
    double final_rms = health.rms_px;
    if (!args.lens_profile_path.empty()) {
      const auto seeded = librecam::load_lens_profile_with_sigma(args.lens_profile_path);
      if (!seeded.ok()) {
        progress({{"event", "error"}, {"message", seeded.error().message}});
        std::cerr << "error: lens profile: " << seeded.error().message << "\n";
        save(out);
        return kExitUsage;
      }
      const librecam::ProjectLens& seed = seeded.value().lens;
      librecam::ProfileRefineOptions refine_options;
      refine_options.profile_sigma = seeded.value().sigma;
      auto refined = librecam::refine_lens_from_profile(out, seed, refine_options);
      if (!refined.ok()) {
        progress({{"event", "error"}, {"message", refined.error().message}});
        std::cerr << "error: lens profile: " << refined.error().message << "\n";
        save(out);
        return kExitSolver;
      }
      out = std::move(refined.value().project);
      lens_note = "profile";
      final_rms = refined.value().rms_px;
      progress({{"event", "lens"},
                {"model", lens_note},
                {"rms_px", final_rms},
                {"rms_px_as_given", refined.value().rms_px_as_given},
                {"deviation_sigma", refined.value().deviation_sigma},
                {"deviations", refined.value().deviations}});
    } else if (args.fit_lens) {
      auto fitted = librecam::calibrate_lens(out);
      if (fitted.ok() && fitted.value().applied) {
        out = std::move(fitted.value().project);
        lens_note = fitted.value().chosen;
        final_rms = fitted.value().rms_px;
      }
      json candidates = json::array();
      if (fitted.ok()) {
        for (const librecam::CandidateScore& c : fitted.value().scores) {
          candidates.push_back({{"name", c.name},
                                {"rss_px2", c.rss_px2},
                                {"criterion", c.criterion},
                                {"min_significance", c.min_significance},
                                {"accepted", c.accepted}});
        }
      }
      progress({{"event", "lens"},
                {"model", lens_note},
                {"rms_px", final_rms},
                {"candidates", candidates}});
    }
    out.provenance["solve"] = {{"librecam_version", std::string(librecam::version())},
                               {"initialised", true},
                               {"lens", lens_note},
                               {"rms_px", final_rms},
                               {"registered_frames", health.registered_frames},
                               {"notes", health.notes}};
    return save(out);
  }
  // Points for tracks that have none, and no track without a pose on each of its frames.
  std::set<int> have_point;
  for (const librecam::PointEntry& point : project.points) {
    have_point.insert(point.track_id);
  }
  int triangulated = 0;
  std::vector<int> dropped;
  for (librecam::Track& track : project.tracks) {
    std::erase_if(track.observations,
                  [&](const librecam::Observation& o) { return !poses.contains(o.frame); });
    Vec3 point = Vec3::Zero();
    if (track.observations.size() >= 2 && have_point.contains(track.id)) {
      continue;
    }
    if (track.observations.size() >= 2 && triangulate(project, poses, track, point)) {
      project.points.push_back(librecam::PointEntry{track.id, point});
      ++triangulated;
    } else {
      dropped.push_back(track.id);
    }
  }
  const std::set<int> dropped_set(dropped.begin(), dropped.end());
  std::erase_if(project.tracks,
                [&](const librecam::Track& t) { return dropped_set.contains(t.id); });
  std::erase_if(project.points,
                [&](const librecam::PointEntry& p) { return dropped_set.contains(p.track_id); });
  progress({{"event", "triangulated"}, {"points", triangulated}, {"dropped", dropped.size()}});

  auto problem = librecam::build_problem(project);
  if (!problem.ok()) {
    return input_error(problem.error().message);
  }
  if (args.fix_intrinsics) {
    for (int i = 0; i < 4; ++i) {
      problem.value().intrinsics.fix(i);
    }
  }
  progress({{"event", "solving"},
            {"cameras", problem.value().cameras.size()},
            {"points", problem.value().points.size()},
            {"observations", problem.value().observations.size()},
            {"options", librecam::options_to_json(solver)}});
  auto solved = librecam::solve(problem.value(), solver);
  if (!solved.ok()) {
    progress({{"event", "error"}, {"message", solved.error().message}});
    std::cerr << "error: " << solved.error().message << "\n";
    return kExitSolver;
  }
  progress({{"event", "solved"},
            {"status", librecam::to_string(solved.value().summary.status)},
            {"rms_px", solved.value().summary.rms_px},
            {"iterations", solved.value().summary.iterations}});

  // --- Clean: drop the tracks judged bad and solve again. ---
  std::vector<int> removed;
  if (args.remove_bad) {
    auto cleaned = librecam::remove_worst_and_resolve(solved.value(), 100.0, solver, {}, true);
    if (!cleaned.ok()) {
      progress({{"event", "error"}, {"message", cleaned.error().message}});
      std::cerr << "error: " << cleaned.error().message << "\n";
      return kExitSolver;
    }
    for (const auto& track : cleaned.value().changes.tracks) {
      removed.push_back(track.track_id);
    }
    if (!removed.empty()) {
      solved = std::move(cleaned.value().output);
    }
    progress({{"event", "cleaned"},
              {"removed_tracks", removed},
              {"status", librecam::to_string(solved.value().summary.status)},
              {"rms_px", solved.value().summary.rms_px}});
  }
  const std::set<int> removed_set(removed.begin(), removed.end());
  std::erase_if(project.tracks,
                [&](const librecam::Track& t) { return removed_set.contains(t.id); });
  std::erase_if(project.points,
                [&](const librecam::PointEntry& p) { return removed_set.contains(p.track_id); });

  const librecam::SolveSummary& summary = solved.value().summary;
  librecam::Project out = librecam::apply_solution(project, solved.value());
  out.provenance["solve"] = {{"librecam_version", std::string(librecam::version())},
                             {"options", librecam::options_to_json(solver)},
                             {"status", librecam::to_string(summary.status)},
                             {"rms_px", summary.rms_px},
                             {"iterations", summary.iterations}};
  out.provenance["solve"]["untriangulated_tracks"] = dropped;
  if (args.remove_bad) {
    out.provenance["clean"] = {{"removed_tracks", removed}};
  }
  const int saved = save(out);
  if (saved != kExitOk) {
    return saved;
  }
  return summary.status == librecam::SolveStatus::kConverged ? kExitOk : kExitNothing;
}
