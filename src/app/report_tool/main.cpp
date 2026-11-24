// librecam-report: problem reports from the command line (docs/report/README.md).
//
//   librecam-report make PROJECT -o OUT.lcreport [--category C] [--description TEXT] [--frame N] [--tracker ID]...
//                        [--no-frames] [--probe] [--randomise-world] [--max-mb N]
//       Makes a report of a project, on the machine that has its plates. The plates are read to measure score maps
//       and patch statistics at the flagged frames (and, with --probe, to track the flagged steps again with other
//       settings); nothing of them goes into the file. --no-frames leaves the plates unread.
//   librecam-report probe PROJECT -o OUT.json
//       Only the local probe, its numbers written as JSON to read before attaching (make --probe-results OUT.json).
//   librecam-report inspect REPORT [--json]
//       What a report holds, in plain lines, or the whole document.
//   librecam-report replay REPORT [-o RESULT.json]
//       On the receiving side: rebuilds the project from the report and solves it again with this build, without
//       plates (stand-in frames of the plate's size), then refines. Prints what came out next to what the report
//       recorded. A report solves the same on the build that made it; a change shows what a fix changed.
//
// Exit: 0 done, 1 the work failed, 2 usage.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <optional>
#include <string>
#include <vector>

#include "librecam/output_guard.hpp"
#include "librecam/report/probes.hpp"
#include "librecam/report/report.hpp"
#include "session/session.hpp"

namespace {

namespace fs = std::filesystem;
using nlohmann::json;
using namespace librecam;

int usage(const std::string& why = {}) {
  if (!why.empty()) {
    std::cerr << "error: " << why << "\n";
  }
  std::cerr << "usage: librecam-report make PROJECT -o OUT.lcreport [--category C] [--description TEXT]\n"
               "                       [--frame N] [--tracker ID]... [--no-frames] [--probe]\n"
               "                       [--probe-results FILE] [--randomise-world] [--max-mb N]\n"
               "       librecam-report probe PROJECT -o OUT.json\n"
               "       librecam-report inspect REPORT [--json]\n"
               "       librecam-report replay REPORT [-o RESULT.json]\n";
  return 2;
}

std::optional<std::string> read_text(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return std::nullopt;
  }
  return std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}

std::map<int, std::map<int, double>> errors_of(const Session& session) {
  std::map<int, std::map<int, double>> out;
  for (const auto& t : session.track_errors()) {
    for (const auto& [frame, px] : t.by_frame) {
      out[t.id][frame] = px;
    }
  }
  return out;
}

json error_stats(const Session& session) {
  std::vector<double> all;
  for (const auto& t : session.track_errors()) {
    for (const auto& [frame, px] : t.by_frame) {
      all.push_back(px);
    }
  }
  if (all.empty()) {
    return {{"observations", 0}};
  }
  std::sort(all.begin(), all.end());
  const auto q = [&](double p) { return all[std::min(all.size() - 1, static_cast<std::size_t>(p * all.size()))]; };
  const auto r = [](double v) { return std::round(v * 1e4) / 1e4; };
  return {{"observations", all.size()}, {"median_px", r(q(0.5))}, {"p90_px", r(q(0.9))},
          {"p99_px", r(q(0.99))},       {"max_px", r(all.back())}};
}

json solve_state(const Session& session) {
  const Project& p = session.project();
  json out = {{"poses", p.poses.size()}, {"points", p.points.size()}, {"fx", p.camera.fx},
              {"kept_solves", session.solve_versions().size()}};
  if (!session.solve_versions().empty()) {
    const SolveVersion& v = session.solve_versions().back();
    out["last"] = {{"frames", v.frames}, {"registered_frames", v.registered_frames}, {"points", v.points},
                   {"rms_px", v.rms_px}};
  }
  if (const auto against = session.up_against_cameras_degrees()) {
    out["up_against_cameras_deg"] = std::round(*against * 100.0) / 100.0;
  }
  out["errors"] = error_stats(session);
  return out;
}

// Opens the project and its plates (from the path the project records). The plates stay on this machine.
Status open_project(Session& session, const fs::path& project, bool with_frames) {
  if (const Status loaded = session.load(project); !loaded.ok()) {
    return loaded;
  }
  if (!with_frames) {
    return ok_status();
  }
  const auto text = read_text(project);
  const json doc = text ? json::parse(*text, nullptr, false) : json();
  if (!doc.is_object() || !doc.contains("provenance") || !doc["provenance"].contains("sequence") ||
      !doc["provenance"]["sequence"].contains("spec")) {
    return Error{"the project does not say where its plates are; use --no-frames"};
  }
  return session.attach_sequence(doc["provenance"]["sequence"]["spec"].get<std::string>());
}

// The plate files' extension and colour space as the project records them (the extension only: not the name).
std::pair<std::string, std::string> plate_kind(const fs::path& project) {
  const auto text = read_text(project);
  const json doc = text ? json::parse(*text, nullptr, false) : json();
  if (!doc.is_object()) {
    return {};
  }
  const json seq = doc.value("provenance", json::object()).value("sequence", json::object());
  std::string ext = fs::path(seq.value("spec", std::string())).extension().string();
  if (!ext.empty() && ext[0] == '.') {
    ext.erase(0, 1);
  }
  return {ext, seq.value("input_space", std::string())};
}

int make(const std::vector<std::string>& args, bool probe_only) {
  fs::path project;
  fs::path out;
  fs::path probe_results;
  report::Problem problem;
  bool with_frames = true;
  bool probe = probe_only;
  report::ReportOptions options;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string& a = args[i];
    const auto next = [&]() -> std::optional<std::string> {
      if (i + 1 >= args.size()) {
        return std::nullopt;
      }
      return args[++i];
    };
    if (a == "-o") {
      const auto v = next();
      if (!v) return usage("-o needs a file");
      out = *v;
    } else if (a == "--category") {
      const auto v = next();
      if (!v) return usage("--category needs a value");
      problem.category = *v;
    } else if (a == "--description") {
      const auto v = next();
      if (!v) return usage("--description needs text");
      problem.description = *v;
    } else if (a == "--frame") {
      const auto v = next();
      if (!v) return usage("--frame needs a number");
      problem.frame = std::stoi(*v);
    } else if (a == "--tracker") {
      const auto v = next();
      if (!v) return usage("--tracker needs an id");
      problem.trackers.push_back(std::stoi(*v));
    } else if (a == "--no-frames") {
      with_frames = false;
    } else if (a == "--probe") {
      probe = true;
    } else if (a == "--probe-results") {
      const auto v = next();
      if (!v) return usage("--probe-results needs a file");
      probe_results = *v;
    } else if (a == "--randomise-world") {
      options.randomise_world = true;
    } else if (a == "--max-mb") {
      const auto v = next();
      if (!v) return usage("--max-mb needs a number");
      options.max_bytes = static_cast<std::size_t>(std::stod(*v) * 1024.0 * 1024.0);
    } else if (!a.empty() && a[0] == '-') {
      return usage("unknown option " + a);
    } else if (project.empty()) {
      project = a;
    } else {
      return usage("one project only");
    }
  }
  if (project.empty() || out.empty()) {
    return usage("a project and -o are needed");
  }

  Session session;
  if (const Status opened = open_project(session, project, with_frames || probe_only); !opened.ok()) {
    std::cerr << "error: " << opened.error().message << "\n";
    return 1;
  }
  report::FrameSource frames;
  if (with_frames) {
    frames = [&session](int frame) { return session.tracking_gray(frame); };
  }
  const auto errors = errors_of(session);

  json probes = json::array();
  if (probe) {
    std::cerr << "probing the flagged frames on this machine...\n";
    probes.push_back(report::run_retrack_probe(session.project(), frames, errors));
  }
  if (probe_only) {
    const Status written = write_file_guarded(out, probes[0].dump(2), OutputKind::kExport);
    if (!written.ok()) {
      std::cerr << "error: " << written.error().message << "\n";
      return 1;
    }
    std::cout << "wrote " << out.string() << "\n";
    return 0;
  }
  if (!probe_results.empty()) {
    const auto text = read_text(probe_results);
    json extra = text ? json::parse(*text, nullptr, false) : json();
    if (!extra.is_object() || !extra.contains("probe")) {
      std::cerr << "error: " << probe_results.string() << " is not a probe result\n";
      return 1;
    }
    probes.push_back(std::move(extra));
  }

  report::ReportInput in;
  in.project = &session.project();
  in.problem = problem;
  in.environment = report::current_environment();
  in.first_frame = session.first_frame();
  in.last_frame = session.last_frame();
  in.fps = session.fps();
  const auto [format, space] = plate_kind(project);
  in.plate_format = format;
  in.input_space = session.input_space().empty() ? space : session.input_space();
  in.frames = frames;
  in.errors = errors;
  in.solve = solve_state(session);
  in.probes = probes;
  const auto made = report::build_report(in, options);
  if (!made.ok()) {
    std::cerr << "error: " << made.error().message << "\n";
    return 1;
  }
  if (const Status written = report::write_report(out, made.value()); !written.ok()) {
    std::cerr << "error: " << written.error().message << "\n";
    return 1;
  }
  std::cout << report::describe_report(made.value()) << "wrote " << out.string() << "\n";
  return 0;
}

int inspect(const std::vector<std::string>& args) {
  if (args.empty()) {
    return usage("a report is needed");
  }
  const auto r = report::read_report(args[0]);
  if (!r.ok()) {
    std::cerr << "error: " << r.error().message << "\n";
    return 1;
  }
  if (args.size() > 1 && args[1] == "--json") {
    std::cout << r.value().dump(2) << "\n";
  } else {
    std::cout << report::describe_report(r.value());
  }
  return 0;
}

// Stand-in plates: the first and the last frame of the shot, blank, at the plate's size. A solve needs a sequence
// open, not its pixels.
Result<std::vector<fs::path>> stand_in_plates(const fs::path& dir, int width, int height, int first, int last) {
  const std::vector<float> blank(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4, 0.18F);
  std::vector<fs::path> made;
  for (int frame : first == last ? std::vector<int>{first} : std::vector<int>{first, last}) {
    char name[64];
    std::snprintf(name, sizeof name, "standin.%06d.png", frame);
    ImageWriteOptions o;
    if (const Status s = write_tagged_pixels(dir / name, width, height, blank, o); !s.ok()) {
      return s.error();
    }
    made.push_back(dir / name);
  }
  return made;
}

int replay(const std::vector<std::string>& args) {
  if (args.empty()) {
    return usage("a report is needed");
  }
  fs::path out;
  for (std::size_t i = 1; i < args.size(); ++i) {
    if (args[i] == "-o" && i + 1 < args.size()) {
      out = args[++i];
    } else {
      return usage("unknown option " + args[i]);
    }
  }
  const auto r = report::read_report(args[0]);
  if (!r.ok()) {
    std::cerr << "error: " << r.error().message << "\n";
    return 1;
  }
  const json& rep = r.value();
  const json& plate = rep.value("plate", json::object());
  const int width = plate.value("width", 0);
  const int height = plate.value("height", 0);
  const int first = plate.value("first", 0);
  const int last = plate.value("last", 0);
  if (width <= 0 || height <= 0 || last < first) {
    std::cerr << "error: the report has no usable plate size or frame range\n";
    return 1;
  }

  const fs::path work = fs::temp_directory_path() / ("librecam-replay-" + rep.value("report_id", std::string("x")));
  std::error_code ec;
  fs::create_directories(work, ec);
  const fs::path project_file = work / "project.json";
  if (const Status s = write_file_guarded(project_file, rep["project"].dump(), OutputKind::kProject,
                                          [](const fs::path& p) { return is_json_with_keys(p, {"schema_version"}); });
      !s.ok()) {
    std::cerr << "error: " << s.error().message << "\n";
    return 1;
  }
  const auto plates = stand_in_plates(work, width, height, first, last);
  if (!plates.ok()) {
    std::cerr << "error: " << plates.error().message << "\n";
    return 1;
  }

  Session session;
  if (const Status s = session.load(project_file); !s.ok()) {
    std::cerr << "error: the report's project does not load: " << s.error().message << "\n";
    return 1;
  }
  if (const Status s = session.attach_sequence(plates.value().front()); !s.ok()) {
    std::cerr << "error: the stand-in plates do not open: " << s.error().message << "\n";
    return 1;
  }
  json result = {{"report_id", rep.value("report_id", std::string())},
                 {"made_with", rep.value("app", json::object())},
                 {"replayed_with", {{"version", report::current_environment().version},
                                    {"commit", report::current_environment().commit}}}};
  result["recorded"] = rep.value("solve", json::object());
  result["as_loaded"] = solve_state(session);

  const auto t0 = std::chrono::steady_clock::now();
  const auto solved = session.solve();
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  if (!solved.ok()) {
    result["solve"] = {{"ok", false}, {"error", solved.error().message}, {"seconds", seconds}};
  } else {
    const SolveReport& s = solved.value();
    json notes = json::array();
    for (const std::string& n : s.notes) {
      notes.push_back(n);
    }
    result["solve"] = {{"ok", true},           {"seconds", std::round(seconds * 100.0) / 100.0},
                       {"frames", s.frames},   {"registered_frames", s.registered_frames},
                       {"points", s.points},   {"rms_px", s.rms_px},
                       {"lens", s.lens},       {"notes", notes},
                       {"state", solve_state(session)}};
    const auto refined = session.refine();
    if (refined.ok()) {
      result["refine"] = {{"ok", true}, {"rms_px", refined.value().rms_px}, {"state", solve_state(session)}};
    } else {
      result["refine"] = {{"ok", false}, {"error", refined.error().message}};
    }
  }
  // The files made here go again; the empty folder stays in the temporary folder.
  (void)remove_own_file(project_file, OutputKind::kProject,
                        [](const fs::path& p) { return is_json_with_keys(p, {"schema_version"}); });
  for (const fs::path& f : plates.value()) {
    (void)remove_own_file(f, OutputKind::kImage);
  }

  const std::string text = result.dump(2);
  if (out.empty()) {
    std::cout << text << "\n";
  } else if (const Status s = write_file_guarded(out, text, OutputKind::kExport); !s.ok()) {
    std::cerr << "error: " << s.error().message << "\n";
    return 1;
  }
  return result["solve"].value("ok", false) ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
  std::vector<std::string> args(argv + 1, argv + argc);
  if (args.empty()) {
    return usage();
  }
  const std::string command = args.front();
  args.erase(args.begin());
  try {
    if (command == "make") {
      return make(args, false);
    }
    if (command == "probe") {
      return make(args, true);
    }
    if (command == "inspect") {
      return inspect(args);
    }
    if (command == "replay") {
      return replay(args);
    }
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return usage("unknown command " + command);
}
