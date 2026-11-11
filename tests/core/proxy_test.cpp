#include "librecam/proxy.hpp"

#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>

#include "librecam/project.hpp"

using Catch::Approx;
using librecam::FilterKind;
using librecam::ImageFrame;
using librecam::MixKind;
using librecam::ProxyImage;
using librecam::ProxyMaker;
using librecam::ProxySpec;

namespace {

ImageFrame flat(int w, int h, float r, float g, float b) {
  ImageFrame frame;
  frame.width = w;
  frame.height = h;
  for (int i = 0; i < w * h; ++i) {
    frame.rgba.insert(frame.rgba.end(), {r, g, b, 1.0F});
  }
  return frame;
}

ImageFrame from_grey(int w, int h, double (*f)(int, int)) {
  ImageFrame frame = flat(w, h, 0.0F, 0.0F, 0.0F);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const auto v = static_cast<float>(f(x, y));
      const auto i = 4 * (static_cast<std::size_t>(y) * static_cast<std::size_t>(w) +
                          static_cast<std::size_t>(x));
      frame.rgba[i] = frame.rgba[i + 1] = frame.rgba[i + 2] = v;
    }
  }
  return frame;
}

ProxyImage make(const ProxySpec& spec, const ImageFrame& frame) {
  auto maker = ProxyMaker::create(spec);
  REQUIRE(maker.ok());
  return maker.value().make(frame);
}

double mixed(MixKind kind, float r, float g, float b, double saturation = 1.0) {
  ProxySpec spec;
  spec.mix = kind;
  spec.saturation = saturation;
  return static_cast<double>(make(spec, flat(1, 1, r, g, b)).at(0, 0));
}

}  // namespace

TEST_CASE("proxy: channel mixes pick the documented channel", "[proxy]") {
  CHECK(mixed(MixKind::kLuma, 1.0F, 0.0F, 0.0F) == Approx(0.2126));
  CHECK(mixed(MixKind::kRed, 0.2F, 0.4F, 0.6F) == Approx(0.2));
  CHECK(mixed(MixKind::kGreen, 0.2F, 0.4F, 0.6F) == Approx(0.4));
  CHECK(mixed(MixKind::kBlue, 0.2F, 0.4F, 0.6F) == Approx(0.6));
  CHECK(mixed(MixKind::kCb, 0.5F, 0.5F, 0.5F) == Approx(0.5));
  CHECK(mixed(MixKind::kCr, 0.5F, 0.5F, 0.5F) == Approx(0.5));
  CHECK(mixed(MixKind::kCb, 0.0F, 0.0F, 1.0F) ==
        Approx(0.5 + (1.0 - 0.0722) / 1.8556).margin(1e-6));
  CHECK(mixed(MixKind::kCr, 1.0F, 0.0F, 0.0F) == Approx(0.5 + 0.7874 / 1.5748).margin(1e-6));
  CHECK(mixed(MixKind::kHsvValue, 0.2F, 0.8F, 0.4F) == Approx(0.8));
  CHECK(mixed(MixKind::kHsvSaturation, 0.2F, 0.8F, 0.4F) == Approx(0.75));
  CHECK(mixed(MixKind::kHsvHue, 0.0F, 1.0F, 0.0F) == Approx(1.0 / 3.0));
  CHECK(mixed(MixKind::kHsvHue, 0.0F, 0.0F, 1.0F) == Approx(2.0 / 3.0));
  CHECK(mixed(MixKind::kHslLightness, 0.2F, 0.8F, 0.4F) == Approx(0.5));
  CHECK(mixed(MixKind::kHslSaturation, 0.2F, 0.8F, 0.4F) == Approx(0.6 / (1.0 - 0.0)));
  CHECK(mixed(MixKind::kHslHue, 1.0F, 0.0F, 0.0F) == Approx(0.0));
}

TEST_CASE("proxy: custom weights and saturation", "[proxy]") {
  ProxySpec spec;
  spec.mix = MixKind::kWeights;
  spec.weights = {1.0, 0.0, -1.0};
  CHECK(make(spec, flat(1, 1, 0.9F, 0.3F, 0.4F)).at(0, 0) == Approx(0.5));
  // Zero saturation collapses every channel to luma; 2 pushes the colour away from it.
  const double luma = 0.2126 * 0.9 + 0.7152 * 0.3 + 0.0722 * 0.4;
  CHECK(mixed(MixKind::kRed, 0.9F, 0.3F, 0.4F, 0.0) == Approx(luma));
  CHECK(mixed(MixKind::kRed, 0.9F, 0.3F, 0.4F, 2.0) == Approx(luma + 2.0 * (0.9 - luma)));
}

TEST_CASE("proxy: band pass keeps the middle frequencies and edge finds the step", "[proxy]") {
  ProxySpec band;
  band.filter = FilterKind::kBandPass;
  band.low_sigma_px = 1.0;
  band.high_sigma_px = 6.0;
  const auto amplitude = [&](double period) {
    static double wave_period = 0.0;
    wave_period = period;
    const ImageFrame frame = from_grey(96, 8, [](int x, int) {
      return 0.5 + 0.4 * std::sin(2.0 * 3.14159265358979 * x / wave_period);
    });
    const ProxyImage image = make(band, frame);
    float peak = 0.0F;
    for (int x = 30; x < 66; ++x) {
      peak = std::max(peak, std::abs(image.at(x, 4)));
    }
    return static_cast<double>(peak);
  };
  const double mid = amplitude(8.0);
  CHECK(mid > 3.0 * amplitude(64.0));  // Slow variation is removed.
  CHECK(mid > 3.0 * amplitude(2.0));   // Pixel-level detail is removed.
  CHECK(make(band, flat(16, 16, 0.4F, 0.4F, 0.4F)).at(8, 8) == Approx(0.0).margin(1e-6));

  ProxySpec edge;
  edge.filter = FilterKind::kEdge;
  edge.low_sigma_px = 1.0;
  const ProxyImage step =
      make(edge, from_grey(32, 8, [](int x, int) { return x < 16 ? 0.2 : 0.8; }));
  CHECK(step.at(15, 4) > 0.1F);
  CHECK(step.at(16, 4) > 0.1F);
  CHECK(step.at(4, 4) == Approx(0.0).margin(1e-6));
  CHECK(step.at(27, 4) == Approx(0.0).margin(1e-6));
}

TEST_CASE("proxy: colour transform converts to the working space", "[proxy]") {
  ProxySpec spec;
  spec.input_space = "sRGB - Texture";
  spec.working_space = "Linear Rec.709 (sRGB)";
  // sRGB-encoded mid grey is 0.214 in linear light.
  CHECK(make(spec, flat(2, 2, 0.5F, 0.5F, 0.5F)).at(1, 1) == Approx(0.2140).margin(0.002));

  spec.input_space = "no such space";
  const auto bad = ProxyMaker::create(spec);
  CHECK_FALSE(bad.ok());
  spec.input_space.clear();
  CHECK_FALSE(ProxyMaker::create(spec).ok());  // Only one of the two spaces given.
}

TEST_CASE("proxy: spec round-trips through JSON and the project, and keys the cache", "[proxy]") {
  ProxySpec spec;
  spec.input_space = "sRGB - Texture";
  spec.working_space = "Linear Rec.709 (sRGB)";
  spec.mix = MixKind::kHsvValue;
  spec.saturation = 1.5;
  spec.filter = FilterKind::kBandPass;
  spec.low_sigma_px = 1.5;
  spec.high_sigma_px = 5.0;
  const auto back = ProxySpec::from_json(spec.to_json());
  REQUIRE(back.ok());
  CHECK(back.value().cache_key() == spec.cache_key());
  ProxySpec other = spec;
  other.high_sigma_px = 5.5;
  CHECK(other.cache_key() != spec.cache_key());

  librecam::Project project;
  project.camera = {.image_width = 8, .image_height = 8, .fx = 10, .fy = 10, .cx = 3.5, .cy = 3.5};
  project.proxy = spec;
  const auto loaded = librecam::parse_project(librecam::serialize_project(project));
  REQUIRE(loaded.ok());
  REQUIRE(loaded.value().proxy.has_value());
  CHECK(loaded.value().proxy.value_or(ProxySpec{}).cache_key() == spec.cache_key());
  librecam::Project plain;
  plain.camera = project.camera;
  CHECK_FALSE(librecam::parse_project(librecam::serialize_project(plain)).value().proxy);

  CHECK_FALSE(ProxySpec::from_json(nlohmann::json{{"mix", "sepia"}}).ok());
  CHECK_FALSE(
      ProxySpec::from_json(
          nlohmann::json{{"filter", "band_pass"}, {"low_sigma_px", 5.0}, {"high_sigma_px", 2.0}})
          .ok());
}
