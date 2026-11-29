// The solve -> thorough distortion -> refine workflow on a real, already tracked shot.
//
// Hidden (tag [.realshot]): it needs a project file of the user's own, which never goes into the repository. Run
//   set LIBRECAM_REAL_SHOT=<project.json>      (its plate must be where the project says)
//   librecam_tests "[.realshot]"
// There is no ground truth on a real shot, so the checks are that every step leaves the tracks no worse off, the
// lens map never folds in the frame or the overscan, the coplanar groups stay flat, and the camera path does not jump.
// The figures are printed for comparing one build with the next.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "librecam/distortion_adjust.hpp"
#include "librecam/global_sfm.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/image_source.hpp"
#include "librecam/lens_warp.hpp"
#include "librecam/output_guard.hpp"
#include "librecam/project.hpp"
#include "session/session.hpp"
// Ceres-including headers come before Catch2 so Catch's CHECK is the one that stays defined.
#include <catch2/catch_test_macros.hpp>

namespace {

using librecam::Session;
using librecam::Vec3;

std::map<int, Vec3> centres(const Session& s) {
  std::map<int, Vec3> out;
  for (const auto& pose : s.project().poses) {
    out[pose.frame] = pose.camera_from_world.inverse().translation();
  }
  return out;
}

double path_extent(const std::map<int, Vec3>& c) {
  Vec3 low = Vec3::Constant(1e300);
  Vec3 high = -low;
  for (const auto& [frame, p] : c) {
    low = low.cwiseMin(p);
    high = high.cwiseMax(p);
  }
  return std::max(1e-9, (high - low).norm());
}

double largest_move(const std::map<int, Vec3>& a, const std::map<int, Vec3>& b) {
  double moved = 0.0;
  for (const auto& [frame, p] : a) {
    if (const auto it = b.find(frame); it != b.end()) {
      moved = std::max(moved, (p - it->second).norm());
    }
  }
  return moved;
}

// RMS distance of each coplanar group's points from their best plane, over the group's own size: 0 is flat.
double worst_flatness(const Session& s) {
  std::map<int, Vec3> point;
  for (const auto& p : s.project().points) {
    point[p.track_id] = p.position;
  }
  double worst = 0.0;
  for (const std::vector<int>& group : s.coplanar_groups()) {
    std::vector<Vec3> pts;
    for (const int id : group) {
      if (const auto it = point.find(id); it != point.end()) {
        pts.push_back(it->second);
      }
    }
    if (pts.size() < 4) {
      continue;
    }
    Vec3 mean = Vec3::Zero();
    for (const Vec3& p : pts) {
      mean += p;
    }
    mean /= static_cast<double>(pts.size());
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    double size = 0.0;
    for (const Vec3& p : pts) {
      cov += (p - mean) * (p - mean).transpose();
      size = std::max(size, (p - mean).norm());
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
    const double off_plane = std::sqrt(std::max(0.0, eig.eigenvalues()(0)) / static_cast<double>(pts.size()));
    worst = std::max(worst, off_plane / std::max(size, 1e-9));
  }
  return worst;
}

bool lens_holds(const Session& s) {
  const auto check = s.distortion_check();
  return !check.ok() || check.value().monotonic;
}

std::string lens_text(const Session& s) {
  const auto& lens = s.project().lens;
  if (!lens) {
    return "none";
  }
  auto model = librecam::make_lens_model(lens->model, lens->version);
  std::string text = lens->model + " v" + std::to_string(lens->version) + ":";
  for (std::size_t i = 0; i < lens->params.size(); ++i) {
    char value[48];
    std::snprintf(value, sizeof(value), " %s=%.5f",
                  model.ok() ? std::string(model.value()->parameter_name(static_cast<int>(i))).c_str() : "?",
                  lens->params[i]);
    text += value;
  }
  return text;
}

}  // namespace

TEST_CASE("real shot: solve, thorough distortion, refine with the coplanar groups", "[.realshot]") {
  const char* path = std::getenv("LIBRECAM_REAL_SHOT");
  if (path == nullptr || !std::filesystem::exists(path)) {
    SKIP("set LIBRECAM_REAL_SHOT to a tracked project file");
  }
  // The plate first (the project records it under provenance.sequence.spec), then the project over it, as the
  // application does when a project is opened with its plate.
  const auto saved = librecam::load_project(path);
  REQUIRE(saved.ok());
  const std::string plate = saved.value().provenance.value("sequence", nlohmann::json::object()).value("spec", std::string());
  REQUIRE_FALSE(plate.empty());
  Session s;
  REQUIRE(s.open_sequence(plate).ok());
  REQUIRE(s.load(path).ok());
  REQUIRE(s.has_sequence());
  std::cout << "groups " << s.coplanar_groups().size() << ", tracks " << s.project().tracks.size() << "\n";

  const auto solved = s.solve();
  REQUIRE(solved.ok());
  const auto after_solve = centres(s);
  const double extent = path_extent(after_solve);
  std::cout << "1 solve:    rms " << solved.value().rms_px << " px, " << solved.value().registered_frames << "/"
            << solved.value().frames << " frames, flatness " << worst_flatness(s) << ", lens " << lens_text(s) << "\n";

  // The lens the solve left, scored by the same fit Thorough uses: Thorough must not end worse than this.
  const auto before = s.distortion_check();
  REQUIRE(before.ok());
  std::cout << "  lens as solved, refitted: rms " << before.value().rms_with_px << " px\n";
  const auto fitted = s.fit_distortion({}, nullptr, /*thorough=*/true);
  REQUIRE(fitted.ok());
  const auto after_lens = centres(s);
  std::cout << "2 thorough: rms " << fitted.value().rms_px << " px (no lens " << fitted.value().rms_pinhole_px
            << "), " << fitted.value().attempts.size() << " solves, camera moved " << largest_move(after_solve, after_lens) / extent
            << " of the path, flatness " << worst_flatness(s) << ", lens " << lens_text(s) << "\n";
  for (const std::string& note : fitted.value().notes) {
    std::cout << "   note: " << note << "\n";
  }
  // The refit above has no coplanar groups; Thorough holds them, which costs the tracks a little (3.9 % on the shot
  // this was written on: 0.106 to 0.110 px for eight planes). More than 5 % would be the lens getting worse.
  CHECK(fitted.value().rms_px <= before.value().rms_with_px * 1.05);
  CHECK(lens_holds(s));

  const auto refined = s.refine();
  REQUIRE(refined.ok());
  const auto after_refine = centres(s);
  std::cout << "3 refine:   rms " << refined.value().rms_px << " px, camera moved "
            << largest_move(after_lens, after_refine) / extent << " of the path, flatness " << worst_flatness(s)
            << ", lens " << lens_text(s) << "\n";
  CHECK(refined.value().rms_px <= fitted.value().rms_px * 1.02);
  CHECK(lens_holds(s));
  CHECK(largest_move(after_lens, after_refine) < 0.05 * extent);
  CHECK(worst_flatness(s) < 0.05);

  // A second refine changes next to nothing: the workflow has settled.
  const auto again = s.refine();
  REQUIRE(again.ok());
  std::cout << "4 refine:   rms " << again.value().rms_px << " px, camera moved "
            << largest_move(after_refine, centres(s)) / extent << " of the path\n";
  CHECK(again.value().rms_px <= refined.value().rms_px * 1.01);
  CHECK(largest_move(after_refine, centres(s)) < 0.01 * extent);
}

TEST_CASE("real shot: how fast the undistort disk cache fills", "[.cachebench]") {
  const char* path = std::getenv("LIBRECAM_REAL_SHOT");
  if (path == nullptr || !std::filesystem::exists(path)) {
    SKIP("set LIBRECAM_REAL_SHOT to a tracked project file whose lens is solved");
  }
  const auto saved = librecam::load_project(path);
  REQUIRE(saved.ok());
  const std::string plate = saved.value().provenance.value("sequence", nlohmann::json::object()).value("spec", std::string());
  REQUIRE_FALSE(plate.empty());
  Session s;
  REQUIRE(s.open_sequence(plate).ok());
  REQUIRE(s.load(path).ok());
  REQUIRE(s.project().lens.has_value());
  // A fresh folder each run, so no frame is already there; emptied again afterwards.
  const std::filesystem::path folder =
      std::filesystem::temp_directory_path() /
      ("librecam_cache_bench_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  Session::UndistortDiskCache cache;
  cache.folder = folder;
  if (const char* compression = std::getenv("LIBRECAM_CACHE_COMPRESSION"); compression != nullptr) {
    cache.compression = compression;
  }
  s.set_undistort_disk_cache(cache);
  const auto began = std::chrono::steady_clock::now();
  const auto written = s.fill_undistort_disk_cache({}, nullptr);
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
  INFO((written.ok() ? std::string() : written.error().message));
  REQUIRE(written.ok());
  const char* threads = std::getenv("LIBRECAM_CACHE_THREADS");
  std::cout << "undistort cache: " << written.value() << " frames in " << seconds << " s, "
            << (seconds > 0.0 ? written.value() / seconds : 0.0) << " frames/s (frames in flight: "
            << (threads != nullptr ? threads : "default") << ", compression " << cache.compression << ")\n";
  CHECK(written.value() > 0);
  CHECK(s.undistort_cached(s.project().poses.front().frame));
  (void)s.clear_undistort_disk_cache();
}

TEST_CASE("real shot: where an undistort cache frame's time goes", "[.cachebench]") {
  const char* path = std::getenv("LIBRECAM_REAL_SHOT");
  if (path == nullptr || !std::filesystem::exists(path)) {
    SKIP("set LIBRECAM_REAL_SHOT to a tracked project file whose lens is solved");
  }
  const auto saved = librecam::load_project(path);
  REQUIRE(saved.ok());
  const std::string plate = saved.value().provenance.value("sequence", nlohmann::json::object()).value("spec", std::string());
  Session s;
  REQUIRE(s.open_sequence(plate).ok());
  REQUIRE(s.load(path).ok());
  const auto& lens = s.project().lens;
  REQUIRE(lens.has_value());
  using clock = std::chrono::steady_clock;
  const auto ms = [](clock::time_point a) { return std::chrono::duration<double, std::milli>(clock::now() - a).count(); };

  auto t = clock::now();
  const auto plain = librecam::read_image_file(plate);
  const double read_ms = ms(t);
  REQUIRE(plain.ok());
  t = clock::now();
  const auto via_session = s.frame(s.project().poses.front().frame);
  const double session_ms = ms(t);
  REQUIRE(via_session.ok());

  auto model = librecam::make_lens_model(lens->model, lens->version);
  REQUIRE(model.ok());
  librecam::LensWarp warp;
  warp.model = model.value().get();
  warp.params = lens->params;
  warp.kind = librecam::StmapKind::kUndistort;
  warp.source = librecam::Intrinsics{s.project().camera.fx, s.project().camera.fy, s.project().camera.cx, s.project().camera.cy};
  warp.output = warp.source;
  warp.overscan = s.undistort_overscan();
  t = clock::now();
  const auto map = librecam::lens_warp_map(warp, plain.value().width, plain.value().height);
  const double map_ms = ms(t);
  REQUIRE(map.ok());
  t = clock::now();
  const librecam::ImageFrame straight = librecam::apply_lens_map(plain.value(), map.value());
  const double apply_ms = ms(t);

  const std::filesystem::path out = std::filesystem::temp_directory_path() /
                                    ("librecam_stage_bench_" + std::to_string(clock::now().time_since_epoch().count()) + ".exr");
  librecam::ImageWriteOptions options;
  options.compression = "dwaa";
  options.float32 = false;
  t = clock::now();
  const auto wrote = librecam::write_tagged_image(out, straight, options);
  const double write_ms = ms(t);
  REQUIRE(wrote.ok());
  options.compression = "zip";
  const std::filesystem::path out_zip = out.string() + ".zip.exr";
  t = clock::now();
  REQUIRE(librecam::write_tagged_image(out_zip, straight, options).ok());
  const double zip_ms = ms(t);
  (void)librecam::remove_own_file(out, librecam::OutputKind::kImage);
  (void)librecam::remove_own_file(out_zip, librecam::OutputKind::kImage);

  {
    // The fixed cost of one guarded write, with the plate's files registered as inputs: a 16 x 16 image.
    librecam::ImageFrame tiny;
    tiny.width = 16;
    tiny.height = 16;
    tiny.rgba.assign(16 * 16 * 4, 0.5F);
    const std::filesystem::path small = std::filesystem::temp_directory_path() /
                                        ("librecam_tiny_" + std::to_string(clock::now().time_since_epoch().count()) + ".exr");
    librecam::ImageWriteOptions zip;
    zip.compression = "zip";
    t = clock::now();
    REQUIRE(librecam::write_tagged_image(small, tiny, zip).ok());
    const double tiny_ms = ms(t);
    t = clock::now();
    const auto allowed = librecam::check_output_path(small.parent_path() / "another.exr", librecam::OutputKind::kImage);
    const double check_ms = ms(t);
    (void)librecam::remove_own_file(small, librecam::OutputKind::kImage);
    std::cout << "guarded write of a 16x16 EXR: " << tiny_ms << " ms; the path check alone: " << check_ms << " ms ("
              << (allowed.ok() ? "allowed" : "refused") << ")\n";
  }
  const std::string bytes(reinterpret_cast<const char*>(straight.rgba.data()), straight.rgba.size() * sizeof(float) / 2);
  t = clock::now();
  const std::string digest = librecam::content_sha256(bytes);
  const double hash_ms = ms(t);
  std::cout << "SHA-256 of " << bytes.size() / (1024 * 1024) << " MB (one frame's half-float pixels): " << hash_ms
            << " ms (" << digest.substr(0, 8) << ")\n";
  std::cout << "one frame " << plain.value().width << "x" << plain.value().height << " -> " << straight.width << "x"
            << straight.height << ": read " << read_ms << " ms, Session::frame (read + tracking picture) " << session_ms
            << " ms, map " << map_ms << " ms, apply " << apply_ms << " ms, write DWAA " << write_ms << " ms, write ZIP "
            << zip_ms << " ms\n";
}

// Which strategy the automatic solve keeps on a real shot, and what each strategy alone gives. Hidden: set
// LIBRECAM_REAL_SHOT as above and run librecam_tests "[.realsolve]".
TEST_CASE("real shot: the global and the incremental solve on the same tracks", "[.realsolve]") {
  const char* path = std::getenv("LIBRECAM_REAL_SHOT");
  if (path == nullptr || !std::filesystem::exists(path)) {
    SKIP("set LIBRECAM_REAL_SHOT to a tracked project file");
  }
  const auto saved = librecam::load_project(path);
  REQUIRE(saved.ok());
  const std::string plate = saved.value().provenance.value("sequence", nlohmann::json::object()).value("spec", std::string());
  Session s;
  REQUIRE(s.open_sequence(plate).ok());
  REQUIRE(s.load(path).ok());
  librecam::Project input = s.project();
  std::erase_if(input.tracks, [](const librecam::Track& t) { return t.weight <= 0.0; });
  input.poses.clear();
  input.points.clear();
  std::cout << "tracks on " << input.tracks.size() << "\n";
  // LIBRECAM_REAL_SOLVE_ONLY=global runs only the global solve (the incremental one takes many minutes on a long shot).
  const char* only = std::getenv("LIBRECAM_REAL_SOLVE_ONLY");
  const bool global_only = only != nullptr && std::string(only) == "global";
  for (const auto strategy : {librecam::SolveStrategy::kGlobal, librecam::SolveStrategy::kIncremental,
                              librecam::SolveStrategy::kAuto}) {
    if (global_only && strategy != librecam::SolveStrategy::kGlobal) {
      continue;
    }
    librecam::StrategyOptions options;
    options.strategy = strategy;
    librecam::SolveStrategy used = librecam::SolveStrategy::kAuto;
    const auto t0 = std::chrono::steady_clock::now();
    const auto r = librecam::solve_shot(input, options, &used);
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const char* name = strategy == librecam::SolveStrategy::kGlobal        ? "global"
                       : strategy == librecam::SolveStrategy::kIncremental ? "incremental"
                                                                           : "auto";
    if (!r.ok()) {
      std::cout << name << ": failed: " << r.error().message << " (" << secs << " s)\n";
      continue;
    }
    std::cout << name << ": used " << (used == librecam::SolveStrategy::kGlobal ? "global" : "incremental") << ", "
              << r.value().registered.size() << " frames, " << r.value().points << " points, rms "
              << r.value().rms_px << " px (" << secs << " s)\n";
    int shown = 0;
    for (const auto& d : r.value().diagnostics) {
      if (shown++ < 6) {
        std::cout << "   " << d.code << ": " << d.message << "\n";
      }
    }
  }
  if (global_only) {
    return;
  }
  const auto solved = s.solve();
  if (solved.ok()) {
    std::cout << "session solve: " << solved.value().registered_frames << "/" << solved.value().frames << " frames, "
              << solved.value().points << " points, rms " << solved.value().rms_px << ", lens " << solved.value().lens
              << ", label " << (s.solve_versions().empty() ? "" : s.solve_versions().back().label) << "\n";
    for (const auto& n : solved.value().notes) {
      std::cout << "   " << n << "\n";
    }
  } else {
    std::cout << "session solve failed: " << solved.error().message << "\n";
  }
}

// What a reopened project keeps: hidden, LIBRECAM_REAL_SHOT as above, librecam_tests "[.realload]".
TEST_CASE("real shot: a saved solve comes back when the project is opened", "[.realload]") {
  const char* path = std::getenv("LIBRECAM_REAL_SHOT");
  if (path == nullptr || !std::filesystem::exists(path)) {
    SKIP("set LIBRECAM_REAL_SHOT to a tracked project file");
  }
  const auto saved = librecam::load_project(path);
  REQUIRE(saved.ok());
  std::cout << "in the file: " << saved.value().poses.size() << " poses, " << saved.value().points.size() << " points\n";
  const std::string plate = saved.value().provenance.value("sequence", nlohmann::json::object()).value("spec", std::string());
  Session s;
  REQUIRE(s.open_sequence(plate).ok());
  const auto loaded = s.load(path);
  std::cout << "load: " << (loaded.ok() ? std::string("ok") : loaded.error().message) << "\n";
  std::cout << "after load: " << s.project().poses.size() << " poses, " << s.project().points.size() << " points, health "
            << (s.health().has_value() ? "yes" : "no") << ", edited " << s.edited_since_solve() << ", versions "
            << s.solve_versions().size() << ", depth problem '" << s.depth_pass_problem() << "'\n";
  // As the application opens it: the project first (no plate yet), then its footage attached.
  Session app;
  const auto loaded2 = app.load(path);
  std::cout << "app order, load: " << (loaded2.ok() ? std::string("ok") : loaded2.error().message) << ", "
            << app.project().poses.size() << " poses, " << app.project().points.size() << " points, depth "
            << (app.depth_pass() != nullptr ? "loaded" : "none") << " '" << app.depth_pass_problem() << "'\n";
  const auto& seq = saved.value().provenance.at("sequence");
  std::optional<std::pair<int, int>> range;
  if (seq.contains("first") && seq.contains("last")) {
    range = std::make_pair(seq.value("first", 0), seq.value("last", 0));
  }
  const auto attached = app.attach_sequence(plate, range);
  std::cout << "attach: " << (attached.ok() ? std::string("ok") : attached.error().message) << ", "
            << app.project().poses.size() << " poses, " << app.project().points.size() << " points, depth "
            << (app.depth_pass() != nullptr ? "loaded" : "none") << "\n";
}
