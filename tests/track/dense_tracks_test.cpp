#include "librecam/track/dense_tracks.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

using Catch::Approx;
using librecam::Tracker;
using librecam::TrackerState;
using librecam::Vec2;
using librecam::track::dense_request;
using librecam::track::DenseEvent;
using librecam::track::DenseRequest;
using librecam::track::DenseTrack;
using librecam::track::dense_trackers;
using librecam::track::GrayImage;
using librecam::track::matcher_bytes;
using librecam::track::matcher_levels;
using librecam::track::parse_dense_event;

TEST_CASE("dense request carries what the helper needs") {
  DenseRequest r;
  r.width = 1920;
  r.height = 1080;
  r.frames = {3, 4, 5};
  r.target = 250;
  r.min_distance_px = 14.0;
  r.setting = "fast";
  const std::string line = dense_request(r);
  REQUIRE(line.back() == '\n');
  REQUIRE(line.find('\n') == line.size() - 1);  // exactly one line
  const auto j = nlohmann::json::parse(line);
  CHECK(j["version"] == 1);
  CHECK(j["width"] == 1920);
  CHECK(j["height"] == 1080);
  CHECK(j["frames"] == nlohmann::json::array({3, 4, 5}));
  CHECK(j["target"] == 250);
  CHECK(j["min_distance_px"].get<double>() == Approx(14.0));
  CHECK(j["setting"] == "fast");
}

TEST_CASE("matcher levels stretch the grey range and are robust to a few hot pixels") {
  GrayImage img(10, 10, 0.25F);
  for (int i = 0; i < 50; ++i) {
    img.pixels[static_cast<std::size_t>(i)] = 0.75F;
  }
  img.pixels[0] = 1000.0F;  // one hot pixel must not set the white point
  const auto [lo, hi] = matcher_levels(img);
  CHECK(lo == Approx(0.25F));
  CHECK(hi == Approx(0.75F));
  const std::vector<unsigned char> bytes = matcher_bytes(img, lo, hi);
  REQUIRE(bytes.size() == 100);
  CHECK(bytes[0] == 255);  // clamped
  CHECK(bytes[1] == 255);
  CHECK(bytes[99] == 0);
}

TEST_CASE("matcher levels of a flat image do not divide by zero") {
  GrayImage img(4, 4, 0.5F);
  const auto [lo, hi] = matcher_levels(img);
  CHECK(hi > lo);
  const auto bytes = matcher_bytes(img, lo, hi);
  CHECK(bytes.size() == 16);
}

TEST_CASE("dense events are parsed line by line") {
  auto ready = parse_dense_event(R"({"event":"ready","device":"cuda"})");
  REQUIRE(ready.ok());
  CHECK(ready.value().kind == DenseEvent::Kind::kReady);
  CHECK(ready.value().message == "cuda");

  auto progress = parse_dense_event(R"({"event":"progress","done":3,"total":10,"live":42})");
  REQUIRE(progress.ok());
  CHECK(progress.value().kind == DenseEvent::Kind::kProgress);
  CHECK(progress.value().done == 3);
  CHECK(progress.value().total == 10);
  CHECK(progress.value().live == 42);

  auto tracks = parse_dense_event(R"({"event":"tracks","tracks":[[[0,1.5,2.5,0.9],[1,2.0,3.0,0.8]]]})");
  REQUIRE(tracks.ok());
  REQUIRE(tracks.value().tracks.size() == 1);
  const DenseTrack& t = tracks.value().tracks[0];
  REQUIRE(t.points.size() == 2);
  CHECK(t.points[1].frame == 1);
  CHECK(t.points[1].position.x() == Approx(2.0));
  CHECK(t.points[1].certainty == Approx(0.8));

  auto error = parse_dense_event(R"({"event":"error","message":"no GPU"})");
  REQUIRE(error.ok());
  CHECK(error.value().kind == DenseEvent::Kind::kError);
  CHECK(error.value().message == "no GPU");
}

TEST_CASE("malformed dense events are errors, not crashes") {
  CHECK_FALSE(parse_dense_event("not json").ok());
  CHECK_FALSE(parse_dense_event(R"({"event":"mystery"})").ok());
  CHECK_FALSE(parse_dense_event(R"({"event":"tracks","tracks":[[[0,1]]]})").ok());
  CHECK_FALSE(parse_dense_event(R"({"event":"tracks","tracks":[[[1,0,0,1],[0,0,0,1]]]})").ok());  // frames go back
  CHECK_FALSE(parse_dense_event(R"({"event":"tracks","tracks":[[[0,"x",0,1]]]})").ok());
}

TEST_CASE("dense tracks become trackers numbered from the first free id") {
  std::vector<DenseTrack> tracks(3);
  for (int f = 0; f < 6; ++f) {
    tracks[0].points.push_back({f, Vec2(10.0 + f, 20.0), 0.9});
  }
  for (int f = 2; f < 4; ++f) {  // too short
    tracks[1].points.push_back({f, Vec2(5.0, 5.0), 0.9});
  }
  for (int f = 1; f < 7; ++f) {
    tracks[2].points.push_back({f, Vec2(30.0, 40.0 - f), 0.5});
  }
  const std::vector<Tracker> made = dense_trackers(tracks, 12, 5, 3);
  REQUIRE(made.size() == 2);
  CHECK(made[0].id == 12);
  CHECK(made[1].id == 13);
  CHECK(made[0].point_group == 3);
  CHECK(made[0].sample(0)->state == TrackerState::kStart);
  CHECK(made[0].sample(5)->state == TrackerState::kEnd);
  CHECK(made[0].sample(3)->state == TrackerState::kTracked);
  CHECK(made[0].sample(3)->position.x() == Approx(13.0));
  CHECK(made[1].quality.at(4) == Approx(0.5));
  CHECK_FALSE(made[1].sample(0).has_value());
  CHECK(made[0].name.find("RoMaV2") != std::string::npos);
}
