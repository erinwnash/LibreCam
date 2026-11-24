// Problem reports: what goes in, and above all what never does (docs/report/README.md).

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <random>
#include <string>

#include "librecam/output_guard.hpp"
#include "librecam/report/flags.hpp"
#include "librecam/report/flight_recorder.hpp"
#include "librecam/report/report.hpp"
#include "librecam/report/score_map.hpp"

namespace {

using namespace librecam;
using namespace librecam::report;
using nlohmann::json;
namespace fs = std::filesystem;

// A textured plate: smooth noise, the same for a seed, moved by (dx, dy).
track::GrayImage textured(int w, int h, double dx = 0.0, double dy = 0.0, unsigned seed = 7) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 6.283);
  double phase[12];
  double fx[12];
  double fy[12];
  for (int i = 0; i < 12; ++i) {
    phase[i] = u(rng);
    fx[i] = 0.05 + 0.04 * std::sin(u(rng));
    fy[i] = 0.05 + 0.04 * std::cos(u(rng));
  }
  track::GrayImage img(w, h);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      double v = 0.5;
      for (int i = 0; i < 12; ++i) {
        v += 0.04 * std::sin(fx[i] * (x - dx) * (1 + i % 3) + fy[i] * (y - dy) * (1 + i % 4) + phase[i]);
      }
      img.at(x, y) = static_cast<float>(v);
    }
  }
  return img;
}

// A track moving in a straight line. Keys go in first: placing a key afterwards would invalidate the results around it.
Tracker straight_tracker(int id, int first, int last, Vec2 start, Vec2 step, std::vector<int> keys = {}) {
  Tracker t;
  t.id = id;
  t.set_start(first, start);
  for (int k : keys) {
    t.set_key(k, start + step * (k - first));
  }
  for (int f = first + 1; f <= last; ++f) {
    if (std::find(keys.begin(), keys.end(), f) == keys.end()) {
      REQUIRE(t.set_tracked(f, start + step * (f - first)));
    }
    t.quality[f] = 0.97;
  }
  return t;
}

// Every number array with more than `limit` floating values, outside the places positions and scores live.
void find_float_runs(const json& v, const std::string& where, std::size_t limit, std::vector<std::string>& out) {
  if (v.is_array()) {
    std::size_t floats = 0;
    for (const auto& item : v) {
      floats += item.is_number_float() ? 1 : 0;
    }
    if (floats > limit) {
      out.push_back(where);
    }
  }
  if (v.is_structured()) {
    for (auto it = v.begin(); it != v.end(); ++it) {
      find_float_runs(*it, where + "/" + (v.is_object() ? it.key() : std::string("[]")), limit, out);
    }
  }
}

}  // namespace

TEST_CASE("flight recorder keeps codes and numbers, never free text", "[report]") {
  FlightRecorder rec(3);
  rec.record("solve.done", {{"rms_px", 0.21}, {"code", "no_initial_pair"}, {"file", "/home/someone/shot/a.exr"}});
  rec.record("Tracker 'Client Logo'", {{"names", {"ok", "Has Space"}}});
  const json events = rec.to_json();
  REQUIRE(events.size() == 2);
  CHECK(events[0]["kind"] == "solve.done");
  CHECK(events[0]["fields"]["rms_px"] == 0.21);
  CHECK(events[0]["fields"]["code"] == "no_initial_pair");
  CHECK(events[0]["fields"]["file"] == "<text>");
  CHECK(events[1]["kind"] == "<text>");
  CHECK(events[1]["fields"]["names"][1] == "<text>");
  rec.record("a");
  rec.record("b");
  CHECK(rec.size() == 3);
  CHECK(rec.dropped() == 1);
}

TEST_CASE("score map peaks where the pattern moved to, and shows a close second on a repeating pattern", "[report]") {
  const track::GrayImage a = textured(160, 120);
  const track::GrayImage b = textured(160, 120, 3.0, -2.0);
  const auto map = score_map(a, Vec2(80, 60), b, Vec2(80, 60), 8, 8, 10, 10);
  REQUIRE(map.has_value());
  CHECK(map->scores.size() == 21u * 21u);
  CHECK(map->best.dx == 3);
  CHECK(map->best.dy == -2);
  CHECK(map->best.score > 0.99);
  CHECK(map->second.score < map->best.score);
  CHECK(map->sharpness > 0.0);

  // Vertical stripes with a period of 6 px: another peak 6 px away scores as well as the right one.
  track::GrayImage stripes(160, 120);
  for (int y = 0; y < 120; ++y) {
    for (int x = 0; x < 160; ++x) {
      stripes.at(x, y) = static_cast<float>(0.5 + 0.4 * std::sin(x * 6.283185 / 6.0) + 0.001 * y);
    }
  }
  const auto repeat = score_map(stripes, Vec2(80, 60), stripes, Vec2(80, 60), 6, 6, 8, 8);
  REQUIRE(repeat.has_value());
  CHECK(repeat->second.score > 0.95);
}

TEST_CASE("patch statistics measure contrast, noise and clipping", "[report]") {
  track::GrayImage flat(40, 40, 0.3F);
  const auto f = patch_stats(flat, Vec2(20, 20), 6, 6);
  REQUIRE(f.has_value());
  CHECK(f->contrast == Catch::Approx(0.0).margin(1e-9));

  std::mt19937 rng(3);
  std::normal_distribution<float> n(0.5F, 0.02F);
  track::GrayImage noisy(64, 64);
  for (float& p : noisy.pixels) {
    p = n(rng);
  }
  const auto s = patch_stats(noisy, Vec2(32, 32), 15, 15);
  REQUIRE(s.has_value());
  CHECK(s->noise == Catch::Approx(0.02).epsilon(0.25));

  track::GrayImage clipped(40, 40, 0.2F);
  for (int y = 0; y < 40; ++y) {
    for (int x = 20; x < 40; ++x) {
      clipped.at(x, y) = 1.0F;
    }
  }
  const auto c = patch_stats(clipped, Vec2(20, 20), 6, 6);
  REQUIRE(c.has_value());
  CHECK(c->clipped > 0.8);
  CHECK_FALSE(patch_stats(flat, Vec2(2, 2), 6, 6).has_value());
}

TEST_CASE("flags find a one-frame jump, a stop, a pick-up, a step outside the box and a repair", "[report]") {
  // A person fixed frame 25 (a key between tracked frames).
  Tracker t = straight_tracker(4, 10, 40, Vec2(100, 100), Vec2(0.5, 0.0), {25});
  REQUIRE(t.set_tracked(20, Vec2(105.0 + 3.0, 100.0)));       // 3 px off its line: a spike
  REQUIRE(t.invalidate(30));                                 // lost after 29, picked up on 33
  REQUIRE(t.invalidate(31));
  REQUIRE(t.invalidate(32));
  REQUIRE(t.set_tracked(36, Vec2(113.0 + 40.0, 100.0)));     // 40 px: beyond the 32 px box
  t.quality[15] = 0.5;

  const auto flags = find_flags(t);
  const auto has = [&](int frame, FlagReason r) {
    for (const Flag& f : flags) {
      if (f.frame == frame) {
        return std::find(f.reasons.begin(), f.reasons.end(), r) != f.reasons.end();
      }
    }
    return false;
  };
  CHECK(has(20, FlagReason::kSpike));
  CHECK(has(29, FlagReason::kLost));
  CHECK(has(33, FlagReason::kReacquired));
  CHECK(has(25, FlagReason::kRepaired));
  CHECK(has(36, FlagReason::kOutsideBox));
  CHECK(has(15, FlagReason::kLowScore));
  CHECK_FALSE(has(12, FlagReason::kSpike));

  std::map<int, double> errors;
  for (int f = 10; f <= 40; ++f) {
    errors[f] = 0.2;
  }
  errors[18] = 5.0;
  CHECK(find_flags(t, errors).size() > flags.size() - 1);
  bool high = false;
  for (const Flag& f : find_flags(t, errors)) {
    high = high || (f.frame == 18 && f.reasons.front() == FlagReason::kHighError);
  }
  CHECK(high);

  FlagOptions few;
  few.max_per_tracker = 2;
  const auto top = find_flags(t, {}, few);
  REQUIRE(top.size() == 2);
  for (const Flag& f : top) {
    CHECK((f.reasons.front() == FlagReason::kOutsideBox || f.reasons.front() == FlagReason::kSpike));
  }
}

TEST_CASE("the anonymised project keeps the numbers and drops names, paths and unknown fields", "[report]") {
  Project p;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  p.camera.fx = p.camera.fy = 1500;
  p.camera.cx = 960;
  p.camera.cy = 540;
  Tracker t = straight_tracker(3, 0, 5, Vec2(10.123456789, 20), Vec2(1, 0));
  t.name = "Client Logo Corner";
  p.trackers.push_back(t);
  p.provenance = {{"sequence", {{"spec", "/jobs/secretshow/plates/sh010.####.exr"}, {"first", 1001}, {"last", 1100},
                                {"input_space", "ACEScg"}}}};
  p.extra["units"] = "cm";
  p.extra["client_notes"] = "the director wants this by friday";
  p.extra["dummies"] = json::array({{{"kind", "box"}, {"name", "Hero Car"}, {"size", {1, 2, 3}}}});

  std::vector<std::string> removed;
  const json out = anonymised_project(p, &removed);
  const std::string text = out.dump();
  CHECK(text.find("Client Logo") == std::string::npos);
  CHECK(text.find("secretshow") == std::string::npos);
  CHECK(text.find("director") == std::string::npos);
  CHECK(text.find("Hero Car") == std::string::npos);
  CHECK(out["units"] == "cm");
  CHECK(out["provenance"]["sequence"]["first"] == 1001);
  CHECK(out["provenance"]["sequence"]["input_space"] == "ACEScg");
  CHECK(out["dummies"][0]["size"][2] == 3);
  CHECK(out["camera"]["fx"] == 1500.0);
  CHECK_FALSE(removed.empty());

  // It is still a project this build reads.
  const auto back = parse_project(out.dump());
  REQUIRE(back.ok());
  REQUIRE(back.value().trackers.size() == 1);
  CHECK(back.value().trackers[0].sample(0)->position.x() == Catch::Approx(10.1235).margin(1e-9));
}

TEST_CASE("a report holds score maps at flagged frames and no pixels", "[report]") {
  Project p;
  p.camera.image_width = 200;
  p.camera.image_height = 150;
  p.camera.fx = p.camera.fy = 200;
  p.camera.cx = 100;
  p.camera.cy = 75;
  Tracker t = straight_tracker(1, 0, 12, Vec2(90, 70), Vec2(1.0, 0.0));
  REQUIRE(t.set_tracked(6, Vec2(96.0 + 5.0, 70.0)));  // a spike the plate does not show
  t.name = "/home/someone/clients/bigstudio";
  p.trackers.push_back(t);

  std::vector<track::GrayImage> plates;
  for (int f = 0; f <= 12; ++f) {
    plates.push_back(textured(200, 150, f, 0.0));
  }
  FlightRecorder events;
  events.record("track.done", {{"trackers", 1}});

  ReportInput in;
  in.project = &p;
  in.problem.category = "tracking";
  in.problem.description = "jumps on frame 6, plates are in /mnt/server/job123 mail me at someone@example.com";
  in.problem.frame = 6;
  in.environment = current_environment();
  in.first_frame = 0;
  in.last_frame = 12;
  in.events = &events;
  in.frames = [&](int f) -> Result<track::GrayImage> {
    if (f < 0 || f > 12) {
      return Error{"no frame"};
    }
    return plates[static_cast<std::size_t>(f)];
  };
  ReportOptions options;
  options.seed = 42;
  const auto made = build_report(in, options);
  REQUIRE(made.ok());
  const json& r = made.value();

  CHECK(r["librecam_problem_report"] == kReportFormat);
  CHECK(r["report_id"].get<std::string>().size() == 16);
  CHECK(r["problem"]["category"] == "tracking");
  const std::string description = r["problem"]["description"];
  CHECK(description.find("/mnt") == std::string::npos);
  CHECK(description.find("example.com") == std::string::npos);
  CHECK(description.find("jumps on frame 6") != std::string::npos);
  CHECK(r.dump().find("bigstudio") == std::string::npos);
  CHECK(find_identifying(r).empty());
  CHECK(r["redaction"]["pixels"] == "none");

  // The spike on 6 is flagged and measured: the map says the pattern really is at the line's position, 5 px from
  // where the track put it.
  const json* spike = nullptr;
  for (const json& f : r["flags"]) {
    if (f["frame"] == 6) {
      spike = &f;
    }
  }
  REQUIRE(spike != nullptr);
  REQUIRE(spike->contains("score_map"));
  const json& m = (*spike)["score_map"];
  CHECK(m["reference_frame"] == 5);
  CHECK(m["best"]["dx"] == 1);  // from frame 5's position the pattern moved by 1 px...
  CHECK(m["best"]["score"].get<double>() > 0.98);
  CHECK(m["result"][0].get<double>() == Catch::Approx(6.0));  // ...the track says 6
  CHECK(spike->contains("patch"));
  CHECK(spike->contains("reference_patch"));

  // No pixels: score maps are whole numbers in [-1000, 1000], and no run of floating values exists outside the
  // project's positions and scores.
  for (const json& f : r["flags"]) {
    if (f.contains("score_map")) {
      for (const json& v : f["score_map"]["values"]) {
        REQUIRE(v.is_number_integer());
        REQUIRE(std::abs(v.get<int>()) <= 1000);
      }
    }
  }
  std::vector<std::string> runs;
  json without_project = r;
  without_project.erase("project");
  find_float_runs(without_project, "", 8, runs);
  CHECK(runs.empty());

  // Round trip through the file format.
  const auto bytes = encode_report(r);
  REQUIRE(bytes.ok());
  const auto back = decode_report(bytes.value());
  REQUIRE(back.ok());
  CHECK(back.value()["report_id"] == r["report_id"]);
  CHECK(describe_report(r).find("no image data") != std::string::npos);
}

TEST_CASE("a report without frames still carries the project and the flags", "[report]") {
  Project p;
  p.camera.image_width = 100;
  p.camera.image_height = 100;
  Tracker t = straight_tracker(2, 0, 8, Vec2(50, 50), Vec2(0.5, 0.5));
  REQUIRE(t.set_tracked(4, Vec2(60, 52)));
  p.trackers.push_back(t);
  ReportInput in;
  in.project = &p;
  in.last_frame = 8;
  const auto made = build_report(in);
  REQUIRE(made.ok());
  CHECK_FALSE(made.value()["flags"].empty());
  CHECK(made.value()["limits"]["score_maps"] == 0);
  CHECK(made.value()["project"]["trackers"].size() == 1);
}

TEST_CASE("a randomised world solves the same", "[report]") {
  Project p;
  p.camera.image_width = 640;
  p.camera.image_height = 480;
  p.camera.fx = p.camera.fy = 500;
  p.camera.cx = 320;
  p.camera.cy = 240;
  for (int f = 0; f < 3; ++f) {
    p.poses.push_back({f, Sophus::SE3d(Sophus::SO3d::rotY(0.1 * f), Vec3(0.2 * f, 0.0, 4.0))});
  }
  p.points.push_back({1, Vec3(0.3, -0.2, 1.0)});
  p.points.push_back({2, Vec3(-0.5, 0.4, 0.5)});
  p.extra["world_up"] = {{"v", {0.0, 0.0, 1.0}}, {"history", 0}};
  p.extra["dummies"] = json::array({{{"kind", "box"}}});
  const auto project = [&](const Sophus::SE3d& pose, const Vec3& x) {
    const Vec3 c = pose * x;
    return Vec2(500 * c.x() / c.z() + 320, 500 * c.y() / c.z() + 240);
  };

  ReportInput in;
  in.project = &p;
  ReportOptions options;
  options.randomise_world = true;
  options.seed = 99;
  const auto made = build_report(in, options);
  REQUIRE(made.ok());
  const auto moved = parse_project(made.value()["project"].dump());
  REQUIRE(moved.ok());
  const Project& q = moved.value();
  REQUIRE(q.poses.size() == 3);
  for (int f = 0; f < 3; ++f) {
    for (std::size_t i = 0; i < 2; ++i) {
      const Vec2 before = project(p.poses[f].camera_from_world, p.points[i].position);
      const Vec2 after = project(q.poses[f].camera_from_world, q.points[i].position);
      CHECK((before - after).norm() < 1e-6);
    }
  }
  CHECK((q.points[0].position - p.points[0].position).norm() > 1e-3);
  CHECK_FALSE(made.value()["project"].contains("dummies"));
  CHECK(made.value()["world"] == "randomised");
}

TEST_CASE("report files go through the output guard and are read back with a size limit", "[report]") {
  const fs::path dir = fs::temp_directory_path() / "librecam_report_test";
  fs::create_directories(dir);
  Project p;
  p.camera.image_width = 10;
  p.camera.image_height = 10;
  ReportInput in;
  in.project = &p;
  const auto made = build_report(in);
  REQUIRE(made.ok());

  const fs::path file = dir / "a.lcreport";
  REQUIRE(write_report(file, made.value()).ok());
  CHECK(is_report_file(file));
  REQUIRE(write_report(file, made.value()).ok());  // a report may replace a report

  const fs::path other = dir / "notes.txt";
  REQUIRE(write_file_guarded(other, "mine", OutputKind::kAppOwned).ok());
  CHECK_FALSE(write_report(other, made.value()).ok());  // anything else is never replaced

  const auto big = gzip_compress(std::string(4u << 20, 'x'));
  REQUIRE(big.ok());
  CHECK_FALSE(gzip_decompress(big.value(), 1u << 20).ok());
  CHECK(gzip_decompress(big.value()).ok());
  CHECK_FALSE(decode_report("not gzip").ok());
  fs::remove_all(dir);
}

TEST_CASE("frames switched off by hand are not flagged as lost", "[report]") {
  Tracker t = straight_tracker(5, 0, 30, Vec2(50, 50), Vec2(0.5, 0.0));
  t.force_disable({10, 14});
  t.disable({10, 14});
  CHECK(find_flags(t).empty());
}

TEST_CASE("reports name an address to send them to", "[report]") {
  const std::string_view contact = report_contact();
  CHECK(contact.find('@') != std::string_view::npos);
}
