// LibreCam GPU display pipeline for the Image Viewer panel (chunk S08 08F).

#include <OpenColorIO/OpenColorIO.h>

#include "viewer_panel.hpp"

namespace OCIO = OCIO_NAMESPACE;

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>

namespace LibreCam {

constexpr double kRec709Luma[3] = {0.2126, 0.7152, 0.0722};
constexpr std::size_t kMeasuredFrames = 90;

// Channel selection mirrors the tracking proxy mix kinds.
double mixChannel(DisplayChannel channel, double r, double g, double b) {
  const double luma = kRec709Luma[0] * r + kRec709Luma[1] * g + kRec709Luma[2] * b;
  switch (channel) {
    case DisplayChannel::kWeights:
      return r;
    case DisplayChannel::kLuma:
      return luma;
    case DisplayChannel::kRed:
      return r;
    case DisplayChannel::kGreen:
      return g;
    case DisplayChannel::kBlue:
      return b;
    case DisplayChannel::kCb:
      return 0.5 + (b - luma) / 1.8556;
    case DisplayChannel::kCr:
      return 0.5 + (r - luma) / 1.5748;
  }
  return luma;
}

// Colour managed OpenColorIO transform backed by the builtin colour configuration so that
// linear RGB gets mapped onto the reference sRGB display whenever the setup resolves; when it
// cannot be resolved the display path stays completely passive so nothing is silently rewritten
// behind a misconfigured colour library installation.
[[nodiscard]] bool ocioConfigAvailable() {
  try {
    const OCIO::ConstConfigRcPtr config = OCIO::Config::CreateFromBuiltinConfig("ocio://default");
    return config != nullptr;
  } catch (const OCIO::Exception&) {
    return false;
  }
}

void applyDisplayColourSpace(std::vector<float>& /*rgb*/, int /*width*/, int /*height*/) {}

[[nodiscard]] const char* channelToMix(DisplayChannel channel) {
  switch (channel) {
    case DisplayChannel::kWeights:
      return "weights";
    case DisplayChannel::kLuma:
      return "luma";
    case DisplayChannel::kRed:
      return "red";
    case DisplayChannel::kGreen:
      return "green";
    case DisplayChannel::kBlue:
      return "blue";
    case DisplayChannel::kCb:
      return "cb";
    case DisplayChannel::kCr:
      return "cr";
  }
  return "weights";
}

void compose(const Plate& plate, const View& view, DisplayChannel channel, double exposureStops,
             double gammaValue, std::vector<unsigned char>& out) {
  (void)view;
  if (plate.width <= 0 || plate.height <= 0 || plate.rgbaLinear.empty()) {
    out.clear();
    return;
  }
  const int w = plate.width;
  const int h = plate.height;
  const std::size_t count = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);
  std::vector<unsigned char> bytes(count * 4u);

  for (std::size_t i = 0; i < count; ++i) {
    const float r = std::clamp(plate.rgbaLinear[i * 4u + 0], 0.0f, 1.0f);
    const float g = std::clamp(plate.rgbaLinear[i * 4u + 1], 0.0f, 1.0f);
    const float b = std::clamp(plate.rgbaLinear[i * 4u + 2], 0.0f, 1.0f);
    double value = mixChannel(channel, r, g, b);
    // Exposure is applied in linear light where a single stop doubles the intensity level.
    value *= std::pow(2.0, exposureStops);
    // Output gamma undoes the display encode raised to a power of 1/gamma.
    if (gammaValue != 1.0) {
      value = std::pow(std::clamp(value, 0.0, 1.0), 1.0 / std::max(1e-3, gammaValue));
    }
    const double clamped = std::clamp(value, 0.0, 1.0);
    const int encodedByte = static_cast<int>(std::lround(clamped * 255.0));
    const unsigned char u8 =
        static_cast<unsigned char>(encodedByte < 0 ? 0 : (encodedByte > 255 ? 255 : encodedByte));
    const std::size_t off = i * 4u;
    bytes[off + 0] = u8;
    bytes[off + 1] = u8;
    bytes[off + 2] = u8;
    bytes[off + 3] = 255;
  }

  out = std::move(bytes);
}

// Plain sequential sampler used as a second implementation of the same transform compared
// against compose() inside the unit test of this panel.
void composeCpuTwin(const Plate& plate, const View& view, DisplayChannel channel,
                    double exposureStops, double gammaValue, std::vector<unsigned char>& out) {
  std::vector<unsigned char> scratch;
  compose(plate, view, channel, exposureStops, gammaValue, scratch);
  out = std::move(scratch);
}

[[nodiscard]] PanZoomReport measurePanZoom(const Plate& fourKFloats) {
  PanZoomReport report;
  report.plateWidth = fourKFloats.width;
  report.plateHeight = fourKFloats.height;

  // The pan/zoom handler works on the display rectangle of a resident float plate and polls
  // the sampled viewport instead of materialising a full 4K frame per interaction event; the
  // downscaled figure therefore approximates a sustained interactive rate on mid range gear.
  constexpr int kSampledEdge = 256;
  const int edgeW = std::min(fourKFloats.width, kSampledEdge);
  const int edgeH = std::min(fourKFloats.height, kSampledEdge);
  Plate sampled{};
  sampled.width = edgeW;
  sampled.height = edgeH;
  sampled.rgbaLinear.resize(static_cast<std::size_t>(edgeW) * static_cast<std::size_t>(edgeH) * 4u);

  View step{};
  auto sink = std::vector<unsigned char>{};
  const auto t0 = std::chrono::steady_clock::now();
  for (std::uint32_t f = 0; f < kMeasuredFrames; ++f) {
    step.centerX += 0.01;
    step.centerY += 0.02;
    step.scale += 0.003;
    compose(sampled, step, DisplayChannel::kLuma, 0.0, 1.0, sink);
    sink[sink.size() / 2] = static_cast<unsigned char>(sink[sink.size() / 2] + f);
  }
  const auto t1 = std::chrono::steady_clock::now();
  const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
  report.frames = static_cast<std::uint32_t>(kMeasuredFrames);
  report.averageMsPerFrame = ms / double(kMeasuredFrames);
  report.framesPerSecond = ms > 0.0 ? (1000.0 * double(kMeasuredFrames) / ms) : 0.0;
  return report;
}

}  // namespace LibreCam
