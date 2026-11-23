// Headless check of a real project end to end (hidden: it needs a project file and its footage).
//
//   LIBRECAM_HEADLESS_PROJECT=<project.json>  LIBRECAM_HEADLESS_OUT=<folder for the files written>
//   librecam_tests "[headless_solve]"
//
// The project is read (never written: the output folder gets everything), its footage reopened, and then: what the
// file holds (camera, lens, up, kept solves), the last kept solve put back and measured, a fresh solve from the
// tracks, a refine from it, and the camera exported with the way up checked. It prints what it finds; the REQUIREs
// only stop it where going on would mean nothing.

#include "session/session.hpp"

#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace {

namespace fs = std::filesystem;
using namespace librecam;

void report_errors(const Session& session, const char* what) {
  std::vector<double> all;
  std::vector<std::pair<double, int>> worst;
  for (const auto& t : session.track_errors()) {
    double peak = 0.0;
    for (const auto& [f, px] : t.by_frame) {
      all.push_back(px);
      peak = std::max(peak, px);
    }
    worst.emplace_back(peak, t.id);
  }
  if (all.empty()) {
    std::printf("[headless] %s: no errors to measure\n", what);
    return;
  }
  std::sort(all.begin(), all.end());
  std::sort(worst.rbegin(), worst.rend());
  const auto pct = [&](double q) { return all[std::min(all.size() - 1, static_cast<std::size_t>(q * all.size()))]; };
  std::printf("[headless] %s: %zu observations, median %.3f px, 90%% %.3f, 99%% %.3f, max %.3f\n", what, all.size(),
              pct(0.5), pct(0.9), pct(0.99), all.back());
  std::printf("[headless]   worst points:");
  for (std::size_t i = 0; i < std::min<std::size_t>(6, worst.size()); ++i) {
    std::printf(" #%d %.2f", worst[i].second, worst[i].first);
  }
  std::printf("\n");
}

void report_state(const Session& session, const char* what) {
  const Project& p = session.project();
  const Vec3 up = session.up_direction();
  std::printf("[headless] %s: %zu poses, %zu points, f %.1f px (%s), lens %s, up (%.3f %.3f %.3f) = %.1f deg from +Z\n",
              what, p.poses.size(), p.points.size(), p.camera.fx,
              p.camera.source == ParamSource::kKnown ? "known" : "estimated",
              p.lens.has_value() ? (p.lens->model + " k1 " + std::to_string(p.lens->params.empty() ? 0.0 : p.lens->params[0])).c_str()
                                 : "none",
              up.x(), up.y(), up.z(), std::acos(std::clamp(up.z(), -1.0, 1.0)) * 180.0 / 3.14159265358979);
}

}  // namespace

TEST_CASE("headless solve: a real project end to end", "[.][headless_solve]") {
  const char* proj_env = std::getenv("LIBRECAM_HEADLESS_PROJECT");
  const char* out_env = std::getenv("LIBRECAM_HEADLESS_OUT");
  REQUIRE(proj_env != nullptr);
  REQUIRE(out_env != nullptr);
  const fs::path out = out_env;
  fs::create_directories(out);
  std::ifstream in(proj_env);
  const nlohmann::json doc = nlohmann::json::parse(in);
  const std::string spec = doc.at("provenance").at("sequence").at("spec").get<std::string>();

  Session session;
  REQUIRE(session.load(proj_env).ok());
  const auto attached = session.attach_sequence(spec);
  INFO(std::string(attached.ok() ? "" : attached.error().message));
  REQUIRE(attached.ok());
  std::printf("[headless] %d x %d, frames %d-%d, %zu trackers, %zu tracks\n", session.project().camera.image_width,
              session.project().camera.image_height, session.first_frame(), session.last_frame(),
              session.project().trackers.size(), session.project().tracks.size());
  {
    std::size_t observations = 0;
    std::size_t usable = 0;
    for (const Track& t : session.project().tracks) {
      observations += t.observations.size();
    }
    for (const Tracker& t : session.project().trackers) {
      usable += to_track(t).observations.size();
    }
    std::printf("[headless] the solve's tracks hold %zu observations in %zu tracks; the trackers have %zu usable\n",
                observations, session.project().tracks.size(), usable);
  }
  if (const auto first = session.frame(session.first_frame()); first.ok()) {
    for (const char* key : {"colorInteropID", "oiio:ColorSpace", "FramesPerSecond", "framesPerSecond"}) {
      if (const auto it = first.value()->metadata.find(key); it != first.value()->metadata.end()) {
        std::printf("[headless] the plate's %s: %s\n", key, it->dump().c_str());
      }
    }
  }
  report_state(session, "as saved");
  for (std::size_t i = 0; i < session.solve_versions().size(); ++i) {
    const SolveVersion& v = session.solve_versions()[i];
    std::printf("[headless] kept solve %zu: %s %s, %d frames, %d points, RMS %.3f px\n", i, v.time.c_str(), v.label.c_str(),
                v.frames, v.points, v.rms_px);
  }

  if (!session.solve_versions().empty()) {
    REQUIRE(session.restore_solve_version(static_cast<int>(session.solve_versions().size()) - 1).ok());
    report_state(session, "last kept solve put back");
    report_errors(session, "last kept solve");
  }

  const auto t0 = std::chrono::steady_clock::now();
  const auto solved = session.solve();
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  INFO(std::string(solved.ok() ? "" : solved.error().message));
  REQUIRE(solved.ok());
  std::printf("[headless] fresh solve in %.1f s: %d/%d frames, %d points, RMS %.3f px, lens %s\n", seconds,
              solved.value().registered_frames, solved.value().frames, solved.value().points, solved.value().rms_px,
              solved.value().lens.c_str());
  for (const std::string& note : solved.value().notes) {
    std::printf("[headless]   note: %s\n", note.c_str());
  }
  report_state(session, "fresh solve");
  if (const auto against = session.up_against_cameras_degrees()) {
    std::printf("[headless] up is %.1f deg from the way the cameras are held%s\n", *against,
                *against > 90.0 ? " (the export comes out upside down)" : "");
  }
  report_errors(session, "fresh solve");
  const auto refined = session.refine();
  if (refined.ok()) {
    std::printf("[headless] refine: RMS %.3f px\n", refined.value().rms_px);
  } else {
    std::printf("[headless] refine failed: %s\n", refined.error().message.c_str());
  }

  // The camera as a Y-up package would get it: on a level shot its image-up should point along +Y.
  const auto written = session.export_to("json", out / "camera_json", {{"up_axis", "y"}});
  INFO(std::string(written.ok() ? "" : written.error().message));
  REQUIRE(written.ok());
  for (const auto& f : written.value()) {
    std::printf("[headless] wrote %s\n", f.string().c_str());
  }
}

TEST_CASE("headless solve: a plate from scratch, as --auto does it", "[.][headless_auto]") {
  const char* plate_env = std::getenv("LIBRECAM_HEADLESS_PLATE");
  REQUIRE(plate_env != nullptr);
  Session session;
  REQUIRE(session.open_sequence(plate_env).ok());
  std::printf("[auto] %d x %d, frames %d-%d, f %.0f px (%s)\n", session.project().camera.image_width,
              session.project().camera.image_height, session.first_frame(), session.last_frame(), session.project().camera.fx,
              session.project().camera.source == ParamSource::kKnown ? "known" : "estimated");
  const auto t0 = std::chrono::steady_clock::now();
  const auto tracked = session.track({}, 0, nullptr);
  REQUIRE(tracked.ok());
  std::size_t observations = 0;
  std::vector<int> per_frame(static_cast<std::size_t>(session.last_frame() + 1), 0);
  for (const Track& t : session.project().tracks) {
    observations += t.observations.size();
    for (const auto& o : t.observations) {
      ++per_frame[static_cast<std::size_t>(o.frame)];
    }
  }
  int fewest = 1 << 30;
  for (int f = session.first_frame(); f <= session.last_frame(); ++f) {
    fewest = std::min(fewest, per_frame[static_cast<std::size_t>(f)]);
  }
  std::vector<int> lengths;
  for (const Track& t : session.project().tracks) {
    lengths.push_back(static_cast<int>(t.observations.size()));
  }
  std::sort(lengths.begin(), lengths.end());
  std::printf("[auto] tracked in %.1f s: %d tracks, %zu observations, fewest on a frame %d, track length median %d max %d\n",
              std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), tracked.value().tracks,
              observations, fewest, lengths.empty() ? 0 : lengths[lengths.size() / 2], lengths.empty() ? 0 : lengths.back());
  const auto solved = session.solve();
  if (!solved.ok()) {
    std::printf("[auto] solve failed: %s\n", solved.error().message.c_str());
  } else {
    std::printf("[auto] solve: %d/%d frames, %d points, RMS %.3f px, f %.1f px\n", solved.value().registered_frames,
                solved.value().frames, solved.value().points, solved.value().rms_px, session.project().camera.fx);
    for (const std::string& note : solved.value().notes) {
      std::printf("[auto]   note: %s\n", note.c_str());
    }
  }
}
