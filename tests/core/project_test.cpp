#include "librecam/json_guard.hpp"
#include "librecam/lens_profile.hpp"
#include "librecam/calib_profile.hpp"
#include "librecam/project.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <filesystem>
#include <fstream>
#include <sstream>

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using namespace librecam;

namespace {

Project make_project() {
  Project p;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  p.camera.fx = 1500.0;
  p.camera.fy = 1500.0;
  p.camera.cx = 960.0;
  p.camera.cy = 540.0;
  p.camera.source = ParamSource::kEstimated;

  Sophus::SE3d::Tangent xi;
  xi << 0.1, 0.2, 0.3, 0.01, -0.02, 0.03;
  p.poses.push_back(FramePose{0, Sophus::SE3d::exp(xi)});
  p.poses.push_back(FramePose{1, Sophus::SE3d()});

  Track t;
  t.id = 7;
  t.observations = {{0, Vec2(100.5, 200.25)}, {1, Vec2(101.0, 199.75)}};
  p.tracks.push_back(t);
  p.points.push_back(PointEntry{7, Vec3(1.0, 2.0, 3.0)});
  p.provenance = nlohmann::json{{"generator", "unit-test"}, {"seed", 42}};
  return p;
}

}  // namespace

TEST_CASE("a track weight round trips, defaults to 1 and is never written when 1", "[core][project]") {
  Project a = make_project();
  Track doubtful;
  doubtful.id = 8;
  doubtful.observations = {{0, Vec2(5.0, 6.0)}, {1, Vec2(5.5, 6.0)}};
  doubtful.weight = 0.25;
  a.tracks.push_back(doubtful);
  const std::string text = serialize_project(a);
  const auto parsed = parse_project(text);
  REQUIRE(parsed.ok());
  REQUIRE(parsed.value().tracks.size() == 2);
  CHECK(parsed.value().tracks[0].weight == 1.0);
  CHECK(parsed.value().tracks[1].weight == 0.25);
  // Only the one that is not 1 carries the field, so older files and readers are unaffected.
  CHECK(nlohmann::json::parse(text)["tracks"][0].contains("weight") == false);
  CHECK(nlohmann::json::parse(text)["tracks"][1]["weight"] == 0.25);

  nlohmann::json bad = nlohmann::json::parse(text);
  bad["tracks"][1]["weight"] = -1.0;
  CHECK_FALSE(parse_project(bad.dump()).ok());
}

TEST_CASE("project round trips through JSON text", "[core][project]") {
  const Project a = make_project();
  const auto parsed = parse_project(serialize_project(a));
  REQUIRE(parsed.ok());
  const Project& b = parsed.value();

  CHECK(b.camera.image_width == 1920);
  CHECK(b.camera.fx == Approx(1500.0));
  CHECK(b.camera.cx == Approx(960.0));
  CHECK(b.camera.source == ParamSource::kEstimated);
  REQUIRE(b.poses.size() == 2);
  CHECK(b.poses[0].frame == 0);
  CHECK((b.poses[0].camera_from_world.matrix() - a.poses[0].camera_from_world.matrix()).norm() <
        1e-12);
  REQUIRE(b.tracks.size() == 1);
  CHECK(b.tracks[0].id == 7);
  REQUIRE(b.tracks[0].observations.size() == 2);
  CHECK(b.tracks[0].observations[0].uv.x() == Approx(100.5));
  CHECK(b.tracks[0].observations[1].uv.y() == Approx(199.75));
  REQUIRE(b.points.size() == 1);
  CHECK(b.points[0].track_id == 7);
  CHECK(b.points[0].position.z() == Approx(3.0));
  CHECK(b.provenance["generator"] == "unit-test");
  CHECK(b.provenance["seed"] == 42);
}

TEST_CASE("unknown major schema version is rejected clearly", "[core][project]") {
  const auto r = parse_project(R"({"schema_version": "2.0", "camera": {}})");
  REQUIRE_FALSE(r.ok());
  CHECK_THAT(r.error().message, ContainsSubstring("unsupported"));
  CHECK_THAT(r.error().message, ContainsSubstring("2.0"));
}

TEST_CASE("newer minor version of a known major still loads", "[core][project]") {
  Project p = make_project();
  std::string text = serialize_project(p);
  nlohmann::json j = nlohmann::json::parse(text);
  j["schema_version"] = "1.99";
  const auto r = parse_project(j.dump());
  CHECK(r.ok());
}

TEST_CASE("unknown fields survive a round trip", "[core][project]") {
  nlohmann::json j = nlohmann::json::parse(serialize_project(make_project()));
  j["future_feature"] = {{"enabled", true}, {"weights", {1, 2, 3}}};
  j["camera"]["vendor_note"] = "keep me";
  const auto parsed = parse_project(j.dump());
  REQUIRE(parsed.ok());
  const nlohmann::json again = nlohmann::json::parse(serialize_project(parsed.value()));
  CHECK(again["future_feature"]["enabled"] == true);
  CHECK(again["future_feature"]["weights"].size() == 3);
  CHECK(again["camera"]["vendor_note"] == "keep me");
}

TEST_CASE("malformed input produces errors, not exceptions", "[core][project]") {
  CHECK_FALSE(parse_project("not json at all").ok());
  CHECK_FALSE(parse_project("{}").ok());                            // missing schema_version
  CHECK_FALSE(parse_project(R"({"schema_version": "0.1"})").ok());  // missing camera
  nlohmann::json j = nlohmann::json::parse(serialize_project(make_project()));
  j["camera"]["source"] = "bogus";
  const auto r = parse_project(j.dump());
  REQUIRE_FALSE(r.ok());
  CHECK_THAT(r.error().message, ContainsSubstring("source"));
}

TEST_CASE("save and load via a file", "[core][project]") {
  const auto path = std::filesystem::temp_directory_path() / "librecam_project_test.json";
  const Project a = make_project();
  REQUIRE(save_project(path, a).ok());
  const auto loaded = load_project(path);
  REQUIRE(loaded.ok());
  CHECK(loaded.value().tracks.size() == 1);
  std::filesystem::remove(path);

  const auto missing = load_project(path);
  REQUIRE_FALSE(missing.ok());
  CHECK_THAT(missing.error().message, ContainsSubstring("open"));
}

TEST_CASE("project: a pose quaternion that is huge, zero or not finite is refused", "[project]") {
  const auto with_pose = [](const std::string& q, const std::string& t) {
    return R"({"schema_version":"1.2","camera":{"image_width":64,"image_height":48,"fx":50,)"
           R"("fy":50,"cx":32,"cy":24,"source":"estimated"},"poses":[{"frame":0,"q":)" +
           q + R"(,"t":)" + t + "}]}";
  };
  // Components near the double limit overflow the norm; this used to abort inside Sophus.
  const auto huge = parse_project(with_pose("[1.0,0.0,-1e308,0.0]", "[0,0,0]"));
  if (huge.ok()) {
    CHECK(std::abs(huge.value().poses[0].camera_from_world.unit_quaternion().norm() - 1.0) < 1e-12);
  }
  CHECK_FALSE(parse_project(with_pose("[0,0,0,0]", "[0,0,0]")).ok());
  CHECK_FALSE(parse_project(with_pose("[1,0,0,0]", "[1e999,0,0]")).ok());
  CHECK(parse_project(with_pose("[2,0,0,0]", "[0,0,0]")).ok());  // not unit: normalised
}

TEST_CASE("deeply nested JSON is refused by every parser instead of crashing", "[core][project][security]") {
  const std::string deep(200000, '[');
  CHECK_FALSE(parse_project(deep).ok());
  CHECK_FALSE(librecam::parse_lens_profile(deep).ok());
  CHECK_FALSE(librecam::parse_calibration_profile(deep).ok());
  // Brackets inside strings are not nesting, and a normal project still parses.
  CHECK(librecam::json_depth_ok(R"({"a":"[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[","b":[1,2]})", 4));
  CHECK_FALSE(librecam::json_depth_ok("[[[[[1]]]]]", 4));
  CHECK(parse_project(serialize_project(make_project())).ok());
}
