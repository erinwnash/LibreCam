// Display colour management: what the viewer shows for known pixel values.
#include "viewer/display_transform.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cmath>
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

TEST_CASE("display: a tall picture rendered in parallel bands equals its rows rendered alone",
          "[display]") {
  const DisplayPipeline p;
  constexpr int kWidth = 7;
  constexpr int kHeight = 301;  // not a multiple of any band count, so band edges fall unevenly
  std::vector<float> image(static_cast<std::size_t>(kWidth) * kHeight * 4U);
  for (std::size_t i = 0; i < image.size(); i += 4) {
    const auto n = static_cast<float>(i / 4U);
    image[i + 0] = std::fmod(n * 0.0137F, 1.0F);
    image[i + 1] = std::fmod(n * 0.0291F, 1.0F);
    image[i + 2] = std::fmod(n * 0.0073F, 1.0F);
    image[i + 3] = 1.0F;
  }
  for (const DisplayChannel channel : {DisplayChannel::kWeights, DisplayChannel::kLuma}) {
    DisplaySettings s = plain(p, false);
    s.channel = channel;
    s.exposure_stops = 0.5;
    std::vector<unsigned char> whole;
    REQUIRE(p.render(image.data(), kWidth, kHeight, s, whole));
    REQUIRE(whole.size() == static_cast<std::size_t>(kWidth) * kHeight * 4U);
    for (int y = 0; y < kHeight; ++y) {
      std::vector<unsigned char> row;
      REQUIRE(p.render(&image[static_cast<std::size_t>(y) * kWidth * 4U], kWidth, 1, s, row));
      const bool same = std::equal(row.begin(), row.end(),
                                   whole.begin() + static_cast<std::ptrdiff_t>(y) * kWidth * 4);
      CHECK(same);
    }
  }
}

TEST_CASE("display: a file's colour-space ID picks the matching input space", "[display]") {
  DisplayPipeline p;
  if (!p.colour_managed()) {
    SKIP("no colour configuration in this build");
  }
  CHECK(p.input_space_for_interop("lin_ap1_scene") == "ACEScg");
  CHECK(p.input_space_for_interop("lin_ap0_scene") == "ACES2065-1");
  CHECK(p.input_space_for_interop("lin_rec709_scene") == p.linear_input_space());
  CHECK(p.input_space_for_interop("srgb_rec709_scene") == p.default_input_space());
  CHECK(p.input_space_for_interop("ACEScg") == "ACEScg");  // a space's own name
  CHECK(p.input_space_for_interop("made_up_space").empty());
  CHECK(p.input_space_for_interop("").empty());
}
