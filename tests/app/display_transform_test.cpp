// Display colour management: what the viewer shows for known pixel values.
#include "viewer/display_transform.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

using LibreCam::DisplayChannel;
using LibreCam::DisplayPipeline;
using LibreCam::DisplaySettings;

namespace {

// One pixel through the pipeline; the three bytes of the result.
std::vector<int> shown(const DisplayPipeline& p, const DisplaySettings& s, float r, float g, float b) {
  const float px[4] = {r, g, b, 1.0F};
  std::vector<unsigned char> out;
  REQUIRE(p.render(px, 1, 1, s, out));
  REQUIRE(out.size() == 4);
  return {out[0], out[1], out[2]};
}

DisplaySettings plain(const DisplayPipeline& p, bool linear) {
  DisplaySettings s;
  s.input_space = linear ? p.linear_input_space() : p.default_input_space();
  s.display = p.default_display();
  s.view = p.default_view(s.display);
  return s;
}

}  // namespace

TEST_CASE("display: the configuration offers colour spaces, displays and views", "[display]") {
  DisplayPipeline p;
  CHECK_FALSE(p.input_spaces().empty());
  CHECK_FALSE(p.displays().empty());
  CHECK_FALSE(p.views(p.default_display()).empty());
  CHECK_FALSE(p.describe({}).empty());
  if (std::getenv("LIBRECAM_LIST_DISPLAY") != nullptr) {
    for (const auto& n : p.input_spaces()) std::cerr << "space: " << n << "\n";
    for (const auto& d : p.displays()) {
      for (const auto& v : p.views(d)) std::cerr << "display: " << d << " view: " << v << "\n";
    }
    std::cerr << "default in: " << p.default_input_space() << " linear: " << p.linear_input_space()
              << " display: " << p.default_display() << " view: " << p.default_view(p.default_display()) << "\n";
  }
}

TEST_CASE("display: a plate stored as sRGB is shown as it is stored", "[display]") {
  DisplayPipeline p;
  const DisplaySettings s = plain(p, false);
  for (const float v : {0.0F, 0.2F, 0.5F, 0.8F, 1.0F}) {
    const auto px = shown(p, s, v, v, v);
    for (const int c : px) {
      CHECK(c == Catch::Approx(v * 255.0F).margin(1.5));
    }
  }
}

TEST_CASE("display: linear light is encoded for the screen", "[display]") {
  DisplayPipeline p;
  const DisplaySettings s = plain(p, true);
  // 18 % grey is 0.4615 on an sRGB display: 118 of 255.
  for (const int c : shown(p, s, 0.18F, 0.18F, 0.18F)) {
    CHECK(c == Catch::Approx(117.7).margin(2.0));
  }
  // One stop up doubles the light: 0.36 is 0.6296 encoded, 160.
  DisplaySettings up = s;
  up.exposure_stops = 1.0;
  for (const int c : shown(p, up, 0.18F, 0.18F, 0.18F)) {
    CHECK(c == Catch::Approx(160.6).margin(2.5));
  }
}

TEST_CASE("display: colour is kept, and one channel can be shown on its own", "[display]") {
  DisplayPipeline p;
  DisplaySettings s = plain(p, false);
  const auto colour = shown(p, s, 0.8F, 0.3F, 0.2F);
  CHECK(colour[0] > colour[1]);
  CHECK(colour[1] > colour[2]);  // not a grey picture

  s.channel = DisplayChannel::kRed;
  const auto red = shown(p, s, 0.8F, 0.3F, 0.2F);
  CHECK(red[0] == red[1]);
  CHECK(red[1] == red[2]);
  CHECK(red[0] == colour[0]);
  s.channel = DisplayChannel::kBlue;
  CHECK(shown(p, s, 0.8F, 0.3F, 0.2F)[0] == colour[2]);
}

TEST_CASE("display: unknown names are refused, not shown wrong", "[display]") {
  DisplayPipeline p;
  DisplaySettings s = plain(p, false);
  s.input_space = "no such space";
  const float px[4] = {0.5F, 0.5F, 0.5F, 1.0F};
  std::vector<unsigned char> out;
  if (p.colour_managed()) {
    CHECK_FALSE(p.render(px, 1, 1, s, out));
    CHECK(out.empty());
  }
  CHECK_FALSE(p.render(nullptr, 1, 1, plain(p, false), out));
  CHECK_FALSE(p.render(px, 0, 1, plain(p, false), out));
}
