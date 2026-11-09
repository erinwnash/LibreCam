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
  const auto r = parse_project(R"({"schema_version": "1.0", "camera": {}})");
  REQUIRE_FALSE(r.ok());
  CHECK_THAT(r.error().message, ContainsSubstring("unsupported"));
  CHECK_THAT(r.error().message, ContainsSubstring("1.0"));
}

TEST_CASE("newer minor version of a known major still loads", "[core][project]") {
  Project p = make_project();
  std::string text = serialize_project(p);
  nlohmann::json j = nlohmann::json::parse(text);
  j["schema_version"] = "0.99";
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
