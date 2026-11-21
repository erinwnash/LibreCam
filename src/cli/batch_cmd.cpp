// librecam batch: track and solve every plate of a run file, saving each project where the file says.
//
//   librecam batch <runfile.json|runfile.xml> [options]
//
// A run file lists plates (see docs/batch.md). Each job is carried out as `librecam run` (or `track`
// when its solve is switched off) with the robust tracking set by default, and its project is saved
// in `.autotracking` beside the plate unless the file directs it elsewhere. The progress of every job
// goes to a log beside its project, so a night's run can be read in the morning; one line per job goes
// to the console, and a summary of the whole run is written as JSON.
//
// Options:
//   --force              run jobs again even when their project already exists
//   --only NAME          run only the named job(s); repeatable
//   --dry-run            show what would run (paths and arguments) and do nothing
//   --summary FILE       where to write the summary (default: <runfile>.summary.json)
//   --stop-on-error      stop at the first job that fails
//
// Exit codes: 0 every job finished (or was skipped), 1 some finished but did not converge or tracked
// nothing, 2 usage error, 3 a job failed or the run file could not be read.

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <set>
#include <string>
#include <vector>

#include <sstream>

#include "librecam/batch/job_file.hpp"
#include "librecam/output_guard.hpp"
#include "librecam/version.hpp"

// track_cmd.cpp
int run_track_command(const std::vector<std::string>& argv, bool solve);

namespace {

using nlohmann::json;
namespace fs = std::filesystem;

constexpr int kExitOk = 0;
constexpr int kExitWarnings = 1;
constexpr int kExitUsage = 2;
constexpr int kExitFailed = 3;

struct Options {
  std::string run_file;
  bool force = false;
  bool dry_run = false;
  bool stop_on_error = false;
  std::set<std::string> only;
  std::string summary;
};

int usage(const std::string& message) {
  std::cerr << "error: " << message << "\n"
            << "usage: librecam batch <runfile.json|runfile.xml> [--force] [--only NAME]... [--dry-run]\n"
               "         [--summary FILE] [--stop-on-error]\n";
  return kExitUsage;
}

bool parse_options(const std::vector<std::string>& argv, Options& o, std::string& error) {
  for (std::size_t i = 0; i < argv.size(); ++i) {
    const std::string& arg = argv[i];
    if (arg == "--force") {
      o.force = true;
    } else if (arg == "--dry-run") {
      o.dry_run = true;
    } else if (arg == "--stop-on-error") {
      o.stop_on_error = true;
    } else if (arg == "--only" || arg == "--summary") {
      if (i + 1 >= argv.size()) {
        error = "missing value for " + arg;
        return false;
      }
      if (arg == "--only") {
        o.only.insert(argv[i + 1]);
      } else {
        o.summary = argv[i + 1];
      }
      ++i;
    } else if (!arg.empty() && arg[0] == '-') {
      error = "unknown option " + arg;
      return false;
    } else if (o.run_file.empty()) {
      o.run_file = arg;
    } else {
      error = "unexpected argument " + arg;
      return false;
    }
  }
  if (o.run_file.empty()) {
    error = "missing <runfile>";
  }
  return error.empty();
}

// What a job's log says about how it went: the last of each event the run command prints.
json read_log(const fs::path& path) {
  json out = json::object();
  std::ifstream in(path);
  std::string line;
  while (std::getline(in, line)) {
    const json event = json::parse(line, nullptr, false);
    if (!event.is_object() || !event.contains("event") || !event["event"].is_string()) {
      continue;
    }
    const std::string name = event["event"].get<std::string>();
    if (name == "solved" || name == "tracked" || name == "moving" || name == "error" || name == "lens") {
      out[name] = event;
    }
  }
  return out;
}

std::string seconds_text(double s) {
  const int total = static_cast<int>(s + 0.5);
  char text[32];
  if (total >= 3600) {
    std::snprintf(text, sizeof(text), "%dh%02dm", total / 3600, (total / 60) % 60);
  } else if (total >= 60) {
    std::snprintf(text, sizeof(text), "%dm%02ds", total / 60, total % 60);
  } else {
    std::snprintf(text, sizeof(text), "%ds", total);
  }
  return text;
}

}  // namespace

int run_batch_command(const std::vector<std::string>& argv) {
  Options options;
  std::string error;
  if (!parse_options(argv, options, error)) {
    return usage(error);
  }
  const auto loaded = librecam::batch::load_batch_file(options.run_file);
  if (!loaded.ok()) {
    std::cerr << "error: " << loaded.error().message << "\n";
    return kExitFailed;
  }
  const librecam::batch::BatchFile& batch = loaded.value();
  for (const std::string& warning : batch.warnings) {
    std::cerr << "warning: " << warning << "\n";
  }
  for (const std::string& name : options.only) {
    const bool known = std::any_of(batch.jobs.begin(), batch.jobs.end(),
                                   [&](const librecam::batch::Job& j) { return j.name == name; });
    if (!known) {
      return usage("no job named " + name + " in " + options.run_file);
    }
  }
  std::cout << "librecam " << librecam::version() << " batch: " << batch.jobs.size() << " job(s) from "
            << options.run_file << "\n";

  json summary = {{"run_file", options.run_file},
                  {"librecam_version", std::string(librecam::version())},
                  {"jobs", json::array()}};
  int finished = 0;
  int warned = 0;
  int failed = 0;
  int skipped = 0;
  const auto run_start = std::chrono::steady_clock::now();
  std::size_t index = 0;
  for (const librecam::batch::Job& job : batch.jobs) {
    ++index;
    const std::string label = "[" + std::to_string(index) + "/" + std::to_string(batch.jobs.size()) + "] " + job.name;
    json record = {{"name", job.name},
                   {"images", job.images},
                   {"output", job.output_path.generic_string()},
                   {"log", job.log_path.generic_string()}};
    const auto skip = [&](const std::string& why) {
      std::cout << label << ": skipped (" << why << ")\n";
      record["status"] = "skipped";
      record["note"] = why;
      ++skipped;
      summary["jobs"].push_back(record);
    };
    if (!job.enabled) {
      skip("disabled in the run file");
      continue;
    }
    if (!options.only.empty() && options.only.count(job.name) == 0) {
      skip("not named by --only");
      continue;
    }
    std::error_code ec;
    if (fs::exists(job.output_path, ec) && !options.force && !job.overwrite) {
      skip("already done: " + job.output_path.generic_string() + "; --force runs it again");
      continue;
    }
    const std::vector<std::string> arguments = librecam::batch::job_arguments(job);
    const bool solve = librecam::batch::job_solves(job);
    if (options.dry_run) {
      std::cout << label << ": would " << (solve ? "track and solve" : "track") << " -> "
                << job.output_path.generic_string() << "\n    librecam " << (solve ? "run" : "track");
      for (const std::string& a : arguments) {
        std::cout << " " << a;
      }
      std::cout << "\n";
      record["status"] = "dry-run";
      summary["jobs"].push_back(record);
      continue;
    }
    fs::create_directories(job.output_path.parent_path(), ec);
    if (ec) {
      std::cout << label << ": FAILED, cannot create " << job.output_path.parent_path().generic_string() << ": "
                << ec.message() << "\n";
      record["status"] = "failed";
      record["note"] = "cannot create the output folder: " + ec.message();
      ++failed;
      summary["jobs"].push_back(record);
      if (options.stop_on_error) {
        break;
      }
      continue;
    }

    std::cout << label << ": " << (solve ? "tracking and solving" : "tracking") << " ..." << std::flush;
    const auto start = std::chrono::steady_clock::now();
    int code = kExitFailed;
    std::string thrown;
    std::ostringstream log;
    {
      std::streambuf* previous = std::cerr.rdbuf(log.rdbuf());  // the run's progress goes to its log
      try {
        code = run_track_command(arguments, solve);
      } catch (const std::exception& e) {
        thrown = e.what();
        log << "error: " << e.what() << "\n";
      }
      std::cerr.rdbuf(previous);
    }
    // The log is written through the output guard: new, or a log LibreCam wrote there and nobody has changed.
    bool logged = false;
    {
      const fs::path log_dir = job.log_path.parent_path().empty() ? fs::path(".") : job.log_path.parent_path();
      const auto written = librecam::write_managed_files(
          log_dir, {librecam::ManagedFile{job.log_path.filename().string(), log.str()}});
      if (written.ok()) {
        logged = true;
      } else {
        code = kExitFailed;
        thrown = thrown.empty() ? written.error().message : thrown;
      }
    }
    const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    const json events = logged ? read_log(job.log_path) : json::object();
    record["exit_code"] = code;
    record["seconds"] = took;
    if (events.contains("tracked")) {
      record["tracks_created"] = events["tracked"].value("created", 0);
      record["rejected_by_vetting"] = events["tracked"].value("rejected", 0);
      record["frames_added_back"] = events["tracked"].value("extended_back", 0);
    }
    if (events.contains("moving")) {
      record["moving_whole"] = events["moving"].value("whole", 0);
      record["moving_partial"] = events["moving"].value("partial", 0);
    }
    std::string note;
    if (events.contains("solved")) {
      const json& s = events["solved"];
      record["rms_px"] = s.value("rms_px", -1.0);
      record["registered_frames"] = s.value("registered_frames", 0);
      record["frames"] = s.value("frames", 0);
      record["solve_status"] = s.value("status", std::string());
      char text[160];
      std::snprintf(text, sizeof(text), "RMS %.3f px, %d of %d frames", s.value("rms_px", -1.0),
                    s.value("registered_frames", 0), s.value("frames", 0));
      note = text;
    }
    if (code == kExitOk && thrown.empty()) {
      record["status"] = "done";
      ++finished;
      std::cout << " done in " << seconds_text(took) << (note.empty() ? "" : ": " + note) << " -> "
                << job.output_path.generic_string() << "\n";
    } else if (code == 1 && thrown.empty() && fs::exists(job.output_path, ec)) {
      record["status"] = "warning";
      ++warned;
      std::cout << " finished in " << seconds_text(took)
                << " with a warning (nothing tracked, or the solve did not converge)"
                << (note.empty() ? "" : ": " + note) << " -> " << job.output_path.generic_string() << "\n";
    } else {
      record["status"] = "failed";
      std::string why = !thrown.empty() ? thrown
                        : events.contains("error") ? events["error"].value("message", std::string("error"))
                                                   : "exit code " + std::to_string(code);
      record["note"] = why;
      ++failed;
      std::cout << " FAILED after " << seconds_text(took) << ": " << why << " (see "
                << job.log_path.generic_string() << ")\n";
    }
    if (!job.exports.empty()) {
      // Reserved: exporters (for example the 2D points for a compositor) are run here once they exist.
      std::string ids;
      for (const std::string& e : job.exports) {
        ids += (ids.empty() ? "" : ", ") + e;
      }
      std::cout << "    exports requested (" << ids << ") are not available in this build yet\n";
      record["exports_pending"] = job.exports;
    }
    summary["jobs"].push_back(record);
    if (failed > 0 && options.stop_on_error) {
      break;
    }
  }
  const double total = std::chrono::duration<double>(std::chrono::steady_clock::now() - run_start).count();
  summary["seconds"] = total;
  summary["done"] = finished;
  summary["warnings"] = warned;
  summary["failed"] = failed;
  summary["skipped"] = skipped;
  if (!options.dry_run) {
    const fs::path where =
        options.summary.empty() ? fs::path(options.run_file + ".summary.json") : fs::path(options.summary);
    const fs::path summary_dir = where.parent_path().empty() ? fs::path(".") : where.parent_path();
    const auto written =
        librecam::write_managed_files(summary_dir, {librecam::ManagedFile{where.filename().string(), summary.dump(2) + "\n"}});
    if (written.ok()) {
      std::cout << "summary: " << where.generic_string() << "\n";
    } else {
      std::cerr << "error: " << written.error().message << "\n";
    }
  }
  std::cout << finished << " done, " << warned << " with warnings, " << failed << " failed, " << skipped
            << " skipped in " << seconds_text(total) << "\n";
  return failed > 0 ? kExitFailed : (warned > 0 ? kExitWarnings : kExitOk);
}
