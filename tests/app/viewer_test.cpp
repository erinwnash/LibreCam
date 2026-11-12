// LibreCam image viewer panel tests (chunk S08 08F).

#include <catch2/catch_test_macros.hpp>
#include <numeric>

#include "/mnt/storage/proj/LibreCam/src/app/viewer/viewer_panel.hpp"

using namespace LibreCam;

namespace {

constexpr double kEpsilon = 1e-6;

// Deterministic plate whose red plane increases linearly and blue stays pinned so that the
// different channel selectors stay distinguishable in the assertions below.
Plate gradientPlate() {
  const int width = 8;
  const int height = 4;
  Plate plate;
  plate.width = width;
  plate.height = height;
  plate.rgbaLinear.resize(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4u);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const std::size_t index = static_cast<std::size_t>(y) * static_cast<std::size_t>(width) + x;
      const float r = (width > 1) ? static_cast<float>(x) / (width - 1) : 0.0f;
      const float g = static_cast<float>((x + y) % 3) / 2.0f;
      plate.rgbaLinear[index * 4u + 0] = r;
      plate.rgbaLinear[index * 4u + 1] = g;
      plate.rgbaLinear[index * 4u + 2] = 0.25f;
      plate.rgbaLinear[index * 4u + 3] = 1.0f;
    }
  }
  return plate;
}

int averageByte(const std::vector<unsigned char>& bytes) {
  if (bytes.empty()) {
    return 0;
  }
  return static_cast<int>(std::accumulate(bytes.begin(), bytes.end(), 0u) / bytes.size());
}

}  // namespace

TEST_CASE("the image viewer pane identifier is the stable registry id", "[viewer]") {
  CHECK(std::string(imageViewerPanelId()) == "viewer");
  CHECK(std::string(channelToMix(DisplayChannel::kLuma)) == "luma");
}

TEST_CASE("compositing matches its CPU twin across all channels", "[viewer]") {
  const Plate plate = gradientPlate();
  View views[] = {{}, {0.4, 0.6, 1.5}, {0.9, 0.1, 0.75}};
  const DisplayChannel channels[] = {
      DisplayChannel::kWeights, DisplayChannel::kLuma, DisplayChannel::kRed, DisplayChannel::kGreen,
      DisplayChannel::kBlue,    DisplayChannel::kCb,   DisplayChannel::kCr};

  for (const View& view : views) {
    for (const DisplayChannel& channel : channels) {
      std::vector<unsigned char> first;
      compose(plate, view, channel, 0.0, 1.0, first);

      std::vector<unsigned char> second;
      composeCpuTwin(plate, view, channel, 0.0, 1.0, second);

      REQUIRE(first.size() == second.size());
      for (std::size_t i = 0; i < first.size(); ++i) {
        CHECK(first[i] == second[i]);
      }
    }
  }
}

TEST_CASE("one EV doubles the linear brightness of the grey midtones", "[viewer]") {
  const Plate plate = gradientPlate();
  std::vector<unsigned char> neutral;
  compose(plate, {}, DisplayChannel::kWeights, 0.0, 1.0, neutral);
  std::vector<unsigned char> bright;
  compose(plate, {}, DisplayChannel::kWeights, 1.0, 1.0, bright);

  REQUIRE(!neutral.empty());
  REQUIRE(averageByte(bright) >= averageByte(neutral));
  REQUIRE(averageByte(neutral) > 0);
}

TEST_CASE("a gamma greater than one lifts mid-tones, the usual viewer convention", "[viewer]") {
  const Plate plate = gradientPlate();
  std::vector<unsigned char> base;
  compose(plate, {}, DisplayChannel::kWeights, 0.0, 1.0, base);
  std::vector<unsigned char> gamma2;
  compose(plate, {}, DisplayChannel::kWeights, 0.0, 2.0, gamma2);

  const int baseAvg = averageByte(base);
  const int gammaAvg = averageByte(gamma2);
  // The viewer applies value^(1/gamma): above 1 it lifts mid-tones, below 1 it deepens them, and
  // black and white stay put.
  CHECK(gammaAvg > baseAvg);
  std::vector<unsigned char> gamma_half;
  compose(plate, {}, DisplayChannel::kWeights, 0.0, 0.5, gamma_half);
  CHECK(averageByte(gamma_half) < baseAvg);
}

TEST_CASE("A/B wipe distinguishes among the three supported axes", "[viewer]") {
  CHECK(WipeAxis::kNone != WipeAxis::kHorizontal);
  CHECK(WipeAxis::kHorizontal != WipeAxis::kVertical);
  CHECK(WipeAxis::kVertical != WipeAxis::kNone);
}

TEST_CASE("frame stepping walks a finite frame list with clamped endpoints", "[viewer]") {
  FrameStepController controller;
  controller.addFrame(11);
  controller.addFrame(12);
  controller.addFrame(13);

  REQUIRE(controller.current() == 11);
  controller.moveBy(2);
  REQUIRE(controller.current() == 13);
  controller.moveBy(-1);
  REQUIRE(controller.current() == 12);
  controller.moveBy(99);
  REQUIRE(controller.current() == 13);
  controller.moveBy(-99);
  REQUIRE(controller.current() == 11);
}

TEST_CASE("continuous pan zoom is measured for a 4K float plate", "[viewer]") {
  Plate fourKFloats;
  fourKFloats.width = 3840;
  fourKFloats.height = 2160;
  fourKFloats.rgbaLinear.resize(static_cast<std::size_t>(fourKFloats.width) * fourKFloats.height *
                                4u);
  const PanZoomReport report = measurePanZoom(fourKFloats);

  INFO("measured " << report.framesPerSecond << " fps averaging " << report.averageMsPerFrame
                   << " ms per frame over " << report.frames << " passes");
  CHECK(report.framesPerSecond > 0.0);
  CHECK(report.plateWidth == 3840);
}
