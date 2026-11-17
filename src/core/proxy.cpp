#include "librecam/proxy.hpp"

#include "librecam/colour_config.hpp"

#include <OpenColorIO/OpenColorIO.h>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>

namespace librecam {

namespace OCIO = OCIO_NAMESPACE;
using nlohmann::json;

namespace {

constexpr std::array<MixKind, 13> kMixKinds = {
    MixKind::kWeights,       MixKind::kLuma,     MixKind::kRed,    MixKind::kGreen,
    MixKind::kBlue,          MixKind::kCb,       MixKind::kCr,     MixKind::kHsvHue,
    MixKind::kHsvSaturation, MixKind::kHsvValue, MixKind::kHslHue, MixKind::kHslSaturation,
    MixKind::kHslLightness};
constexpr std::array<FilterKind, 3> kFilterKinds = {FilterKind::kNone, FilterKind::kBandPass,
                                                    FilterKind::kEdge};
constexpr std::array<double, 3> kRec709 = {0.2126, 0.7152, 0.0722};

Error fail(const std::string& message) {
  return Error{message};
}

double hue_of(double r, double g, double b, double max, double delta) {
  if (delta <= 0.0) {
    return 0.0;
  }
  double h = 0.0;
  if (max == r) {
    h = (g - b) / delta;
    h -= 6.0 * std::floor(h / 6.0);
  } else if (max == g) {
    h = (b - r) / delta + 2.0;
  } else {
    h = (r - g) / delta + 4.0;
  }
  return h / 6.0;
}

double mix_pixel(const ProxySpec& spec, double r, double g, double b) {
  const double luma = kRec709[0] * r + kRec709[1] * g + kRec709[2] * b;
  const double s = spec.saturation;
  r = luma + s * (r - luma);
  g = luma + s * (g - luma);
  b = luma + s * (b - luma);
  const double max = std::max({r, g, b});
  const double min = std::min({r, g, b});
  const double delta = max - min;
  switch (spec.mix) {
    case MixKind::kWeights:
      return spec.weights[0] * r + spec.weights[1] * g + spec.weights[2] * b;
    case MixKind::kLuma:
      return kRec709[0] * r + kRec709[1] * g + kRec709[2] * b;
    case MixKind::kRed:
      return r;
    case MixKind::kGreen:
      return g;
    case MixKind::kBlue:
      return b;
    case MixKind::kCb:
      return 0.5 + (b - (kRec709[0] * r + kRec709[1] * g + kRec709[2] * b)) / 1.8556;
    case MixKind::kCr:
      return 0.5 + (r - (kRec709[0] * r + kRec709[1] * g + kRec709[2] * b)) / 1.5748;
    case MixKind::kHsvHue:
    case MixKind::kHslHue:
      return hue_of(r, g, b, max, delta);
    case MixKind::kHsvSaturation:
      return max > 0.0 ? delta / max : 0.0;
    case MixKind::kHsvValue:
      return max;
    case MixKind::kHslSaturation: {
      const double l = 0.5 * (max + min);
      const double d = 1.0 - std::abs(2.0 * l - 1.0);
      return d > 0.0 ? delta / d : 0.0;
    }
    case MixKind::kHslLightness:
      return 0.5 * (max + min);
  }
  return luma;
}

// A Gaussian blur, edges repeated. OpenCV's is vectorised and runs over several threads, which is
// what makes a band-pass on a 6K plate playable.
std::vector<float> blur(const std::vector<float>& in, int w, int h, double sigma) {
  std::vector<float> out(in.size());
  if (w <= 0 || h <= 0) {
    return out;
  }
  const cv::Mat source(h, w, CV_32F, const_cast<float*>(in.data()));
  cv::Mat target(h, w, CV_32F, out.data());
  // A wide blur is smooth, so it loses nothing at a smaller size: shrink, blur there, and enlarge.
  // That costs a fraction of the full-size blur and is what keeps a band-pass playable on a big plate.
  int shrink = 1;
  while (shrink < 8 && sigma / (2.0 * shrink) >= 3.0) {
    shrink *= 2;
  }
  if (shrink == 1) {
    cv::GaussianBlur(source, target, cv::Size(0, 0), sigma, sigma, cv::BORDER_REPLICATE);
    return out;
  }
  cv::Mat small;
  cv::resize(source, small, cv::Size((w + shrink - 1) / shrink, (h + shrink - 1) / shrink), 0, 0, cv::INTER_AREA);
  cv::GaussianBlur(small, small, cv::Size(0, 0), sigma / shrink, sigma / shrink, cv::BORDER_REPLICATE);
  cv::resize(small, target, cv::Size(w, h), 0, 0, cv::INTER_LINEAR);
  return out;
}

// The levels of a spec on one value.
float apply_levels(const ProxySpec& spec, float v) {
  const double range = spec.white - spec.black;
  double x = (static_cast<double>(v) - spec.black) / (range != 0.0 ? range : 1.0);
  x = std::clamp(x, 0.0, 1.0);
  if (spec.gamma != 1.0) {
    x = std::pow(x, 1.0 / spec.gamma);
  }
  x = (x - 0.5) * spec.contrast + 0.5;
  return static_cast<float>(x);
}

std::vector<float> sobel_magnitude(const std::vector<float>& in, int w, int h) {
  const auto at = [&](int x, int y) {
    return static_cast<double>(
        in[static_cast<std::size_t>(std::clamp(y, 0, h - 1)) * static_cast<std::size_t>(w) +
           static_cast<std::size_t>(std::clamp(x, 0, w - 1))]);
  };
  std::vector<float> out(in.size());
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const double gx = (at(x + 1, y - 1) + 2.0 * at(x + 1, y) + at(x + 1, y + 1) -
                         at(x - 1, y - 1) - 2.0 * at(x - 1, y) - at(x - 1, y + 1)) /
                        8.0;
      const double gy = (at(x - 1, y + 1) + 2.0 * at(x, y + 1) + at(x + 1, y + 1) -
                         at(x - 1, y - 1) - 2.0 * at(x, y - 1) - at(x + 1, y - 1)) /
                        8.0;
      out[static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x)] =
          static_cast<float>(std::hypot(gx, gy));
    }
  }
  return out;
}

template <typename Kind, std::size_t N>
bool parse_kind(const std::string& text, const std::array<Kind, N>& kinds, Kind& out) {
  for (const Kind kind : kinds) {
    if (text == to_string(kind)) {
      out = kind;
      return true;
    }
  }
  return false;
}

}  // namespace

const char* to_string(MixKind kind) {
  switch (kind) {
    case MixKind::kWeights:
      return "weights";
    case MixKind::kLuma:
      return "luma";
    case MixKind::kRed:
      return "red";
    case MixKind::kGreen:
      return "green";
    case MixKind::kBlue:
      return "blue";
    case MixKind::kCb:
      return "cb";
    case MixKind::kCr:
      return "cr";
    case MixKind::kHsvHue:
      return "hsv_hue";
    case MixKind::kHsvSaturation:
      return "hsv_saturation";
    case MixKind::kHsvValue:
      return "hsv_value";
    case MixKind::kHslHue:
      return "hsl_hue";
    case MixKind::kHslSaturation:
      return "hsl_saturation";
    case MixKind::kHslLightness:
      return "hsl_lightness";
  }
  return "luma";
}

const char* to_string(FilterKind kind) {
  switch (kind) {
    case FilterKind::kNone:
      return "none";
    case FilterKind::kBandPass:
      return "band_pass";
    case FilterKind::kEdge:
      return "edge";
  }
  return "none";
}

json ProxySpec::to_json() const {
  return {{"input_space", input_space},   {"working_space", working_space},
          {"saturation", saturation},     {"mix", to_string(mix)},
          {"weights", weights},           {"black", black},
          {"white", white},               {"gamma", gamma},
          {"contrast", contrast},         {"filter", to_string(filter)},
          {"low_sigma_px", low_sigma_px}, {"high_sigma_px", high_sigma_px}};
}

Result<ProxySpec> ProxySpec::from_json(const json& j) {
  if (!j.is_object()) {
    return fail("proxy must be an object");
  }
  ProxySpec spec;
  try {
    spec.input_space = j.value("input_space", spec.input_space);
    spec.working_space = j.value("working_space", spec.working_space);
    spec.saturation = j.value("saturation", spec.saturation);
    spec.black = j.value("black", spec.black);
    spec.white = j.value("white", spec.white);
    spec.gamma = j.value("gamma", spec.gamma);
    spec.contrast = j.value("contrast", spec.contrast);
    spec.low_sigma_px = j.value("low_sigma_px", spec.low_sigma_px);
    spec.high_sigma_px = j.value("high_sigma_px", spec.high_sigma_px);
    if (j.contains("weights")) {
      const auto weights = j.at("weights").get<std::vector<double>>();
      if (weights.size() != 3) {
        return fail("proxy weights need three numbers");
      }
      std::copy(weights.begin(), weights.end(), spec.weights.begin());
    }
    const std::string mix = j.value("mix", std::string(to_string(spec.mix)));
    if (!parse_kind(mix, kMixKinds, spec.mix)) {
      return fail("proxy mix \"" + mix + "\" is not a known channel mix");
    }
    const std::string filter = j.value("filter", std::string(to_string(spec.filter)));
    if (!parse_kind(filter, kFilterKinds, spec.filter)) {
      return fail("proxy filter \"" + filter + "\" is not a known filter");
    }
  } catch (const json::exception& e) {
    return fail(std::string("proxy is malformed: ") + e.what());
  }
  if (const std::string problem = spec.validate(); !problem.empty()) {
    return fail("proxy " + problem);
  }
  return spec;
}

std::string ProxySpec::cache_key() const {
  return to_json().dump();
}

std::string ProxySpec::validate() const {
  if (input_space.empty() != working_space.empty()) {
    return "needs both input_space and working_space, or neither";
  }
  if (!(saturation >= 0.0)) {
    return "saturation must not be negative";
  }
  if (!(white != black)) {
    return "white must differ from black";
  }
  if (!(gamma > 0.0)) {
    return "gamma must be positive";
  }
  if (filter == FilterKind::kEdge && !(low_sigma_px > 0.0)) {
    return "low_sigma_px must be positive";
  }
  if (filter == FilterKind::kBandPass && !(low_sigma_px >= 0.0)) {
    return "low_sigma_px must not be negative";
  }
  if (filter == FilterKind::kBandPass && !(high_sigma_px > low_sigma_px)) {
    return "band pass needs high_sigma_px above low_sigma_px";
  }
  return {};
}

struct ProxyMaker::Transform {
  OCIO::ConstCPUProcessorRcPtr cpu;
};

Result<ProxyMaker> ProxyMaker::create(const ProxySpec& spec) {
  if (const std::string problem = spec.validate(); !problem.empty()) {
    return fail("proxy " + problem);
  }
  ProxyMaker maker;
  maker.spec_ = spec;
  if (!spec.input_space.empty()) {
    try {
      const OCIO::ConstConfigRcPtr config = colour_config();
      const OCIO::ConstProcessorRcPtr processor =
          config->getProcessor(spec.input_space.c_str(), spec.working_space.c_str());
      auto transform = std::make_shared<Transform>();
      transform->cpu = processor->getDefaultCPUProcessor();
      maker.transform_ = std::move(transform);
    } catch (const OCIO::Exception& e) {
      return fail(std::string("colour transform: ") + e.what());
    }
  }
  return maker;
}

std::vector<float> band_pass_pixels(const std::vector<float>& pixels, int width, int height,
                                    double low_sigma_px, double high_sigma_px) {
  std::vector<float> out = pixels;
  const std::vector<float> high = blur(pixels, width, height, high_sigma_px);
  if (low_sigma_px > 0.0) {
    const std::vector<float> low = blur(pixels, width, height, low_sigma_px);
    for (std::size_t i = 0; i < out.size(); ++i) {
      out[i] = low[i] - high[i];
    }
  } else {
    for (std::size_t i = 0; i < out.size(); ++i) {
      out[i] -= high[i];
    }
  }
  return out;
}

std::vector<float> edge_pixels(const std::vector<float>& pixels, int width, int height, double sigma_px) {
  return sobel_magnitude(blur(pixels, width, height, sigma_px), width, height);
}

ProxyImage ProxyMaker::make(const ImageFrame& frame) const {
  const auto count = static_cast<std::size_t>(frame.width) * static_cast<std::size_t>(frame.height);
  std::vector<float> rgb(3 * count);
  const int width = frame.width;
  const auto rows = [&](const std::function<void(int, int)>& body) {
    cv::parallel_for_(cv::Range(0, frame.height), [&](const cv::Range& r) { body(r.start, r.end); });
  };
  rows([&](int y0, int y1) {
    for (std::size_t i = static_cast<std::size_t>(y0) * width; i < static_cast<std::size_t>(y1) * width; ++i) {
      // The frame is premultiplied; colours are transformed and mixed straight.
      const float* p = &frame.rgba[4 * i];
      const float alpha = p[3];
      const float scale = alpha > 0.0F ? 1.0F / alpha : 1.0F;
      for (std::size_t c = 0; c < 3; ++c) {
        rgb[3 * i + c] = p[c] * scale;
      }
    }
  });
  if (transform_) {
    OCIO::PackedImageDesc desc(rgb.data(), frame.width, frame.height, OCIO::CHANNEL_ORDERING_RGB);
    transform_->cpu->apply(desc);
  }
  ProxyImage out;
  out.width = frame.width;
  out.height = frame.height;
  out.pixels.resize(count);
  const bool levels = spec_.has_levels();
  rows([&](int y0, int y1) {
    for (std::size_t i = static_cast<std::size_t>(y0) * width; i < static_cast<std::size_t>(y1) * width; ++i) {
      float v = static_cast<float>(mix_pixel(spec_, rgb[3 * i], rgb[3 * i + 1], rgb[3 * i + 2]));
      out.pixels[i] = levels ? apply_levels(spec_, v) : v;
    }
  });
  switch (spec_.filter) {
    case FilterKind::kNone:
      break;
    case FilterKind::kBandPass: {
      // The plate less a blurred copy of itself; with a little softening first, to leave out the grain.
      const std::vector<float> high = blur(out.pixels, out.width, out.height, spec_.high_sigma_px);
      if (spec_.low_sigma_px > 0.0) {
        const std::vector<float> low = blur(out.pixels, out.width, out.height, spec_.low_sigma_px);
        for (std::size_t i = 0; i < count; ++i) {
          out.pixels[i] = low[i] - high[i];
        }
      } else {
        for (std::size_t i = 0; i < count; ++i) {
          out.pixels[i] -= high[i];
        }
      }
      break;
    }
    case FilterKind::kEdge:
      out.pixels = sobel_magnitude(blur(out.pixels, out.width, out.height, spec_.low_sigma_px),
                                   out.width, out.height);
      break;
  }
  return out;
}

}  // namespace librecam
