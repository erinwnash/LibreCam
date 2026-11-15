#include "display_transform.hpp"

#include "librecam/colour_config.hpp"

#include <OpenColorIO/OpenColorIO.h>

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace OCIO = OCIO_NAMESPACE;

namespace LibreCam {

namespace {

// The plain fallback: names the pipeline offers when no configuration loaded.
constexpr const char* kSrgbStored = "sRGB (as stored)";
constexpr const char* kLinear = "Linear";
constexpr const char* kFallbackDisplay = "sRGB";
constexpr const char* kFallbackView = "Standard";

double srgb_encode(double v) {
  v = std::clamp(v, 0.0, 1.0);
  return v <= 0.0031308 ? 12.92 * v : 1.055 * std::pow(v, 1.0 / 2.4) - 0.055;
}

double luma709(double r, double g, double b) {
  return 0.2126 * r + 0.7152 * g + 0.0722 * b;
}

unsigned char to_byte(double v) {
  return static_cast<unsigned char>(std::lround(std::clamp(v, 0.0, 1.0) * 255.0));
}

// One channel shown as grey, after the colour transform; the colour picture otherwise.
void pick_channel(std::vector<float>& rgba, DisplayChannel channel) {
  if (channel == DisplayChannel::kWeights) {
    return;
  }
  for (std::size_t i = 0; i + 3 < rgba.size(); i += 4) {
    const double r = rgba[i];
    const double g = rgba[i + 1];
    const double b = rgba[i + 2];
    double v = luma709(r, g, b);
    switch (channel) {
      case DisplayChannel::kRed:
        v = r;
        break;
      case DisplayChannel::kGreen:
        v = g;
        break;
      case DisplayChannel::kBlue:
        v = b;
        break;
      case DisplayChannel::kCb:
        v = 0.5 + (b - v) / 1.8556;
        break;
      case DisplayChannel::kCr:
        v = 0.5 + (r - v) / 1.5748;
        break;
      case DisplayChannel::kWeights:
      case DisplayChannel::kLuma:
        break;
    }
    rgba[i] = rgba[i + 1] = rgba[i + 2] = static_cast<float>(v);
  }
}

}  // namespace

struct DisplayPipeline::Impl {
  OCIO::ConstConfigRcPtr config;
};

DisplayPipeline::DisplayPipeline() : impl_(std::make_unique<Impl>()) {
  try {
    impl_->config = librecam::colour_config();
  } catch (const OCIO::Exception&) {
    impl_->config = nullptr;
  }
  if (impl_->config != nullptr) {
    managed_ = true;
    for (int i = 0; i < impl_->config->getNumColorSpaces(); ++i) {
      spaces_.emplace_back(impl_->config->getColorSpaceNameByIndex(i));
    }
    for (int i = 0; i < impl_->config->getNumDisplays(); ++i) {
      displays_.emplace_back(impl_->config->getDisplay(i));
    }
  }
  if (spaces_.empty() || displays_.empty()) {
    managed_ = false;
    impl_->config = nullptr;
    spaces_ = {kSrgbStored, kLinear};
    displays_ = {kFallbackDisplay};
  }
}

DisplayPipeline::~DisplayPipeline() = default;

std::vector<std::string> DisplayPipeline::views(const std::string& display) const {
  std::vector<std::string> out;
  if (!managed_) {
    return {kFallbackView};
  }
  for (int i = 0; i < impl_->config->getNumViews(display.c_str()); ++i) {
    out.emplace_back(impl_->config->getView(display.c_str(), i));
  }
  return out;
}

namespace {

const std::string* find_containing(const std::vector<std::string>& names,
                                   const std::vector<std::string>& needles) {
  for (const std::string& n : names) {
    bool all = true;
    for (const std::string& needle : needles) {
      all = all && n.find(needle) != std::string::npos;
    }
    if (all) {
      return &n;
    }
  }
  return nullptr;
}

}  // namespace

std::string DisplayPipeline::default_input_space() const {
  if (!managed_) {
    return kSrgbStored;
  }
  // Image files are almost always sRGB encoded; "sRGB - Display" is a display, not an encoding.
  for (const auto& needles : {std::vector<std::string>{"sRGB Encoded", "Rec.709"},
                              std::vector<std::string>{"sRGB Encoded"}}) {
    if (const std::string* s = find_containing(spaces_, needles)) {
      return *s;
    }
  }
  return spaces_.front();
}

std::string DisplayPipeline::linear_input_space() const {
  if (!managed_) {
    return kLinear;
  }
  if (const std::string* s = find_containing(spaces_, {"Linear", "Rec.709"})) {
    return *s;
  }
  return impl_->config->getRoleColorSpace("scene_linear");
}

std::string DisplayPipeline::default_display() const {
  if (!managed_) {
    return kFallbackDisplay;
  }
  return impl_->config->getDefaultDisplay();
}

std::string DisplayPipeline::default_view(const std::string& display) const {
  if (!managed_) {
    return kFallbackView;
  }
  // The un-tone-mapped view shows the picture as it is; a tone-mapped default would change the
  // look of the plate, which is the wrong thing to track on.
  const std::vector<std::string> all = views(display);
  if (const std::string* v = find_containing(all, {"Un-tone-mapped"})) {
    return *v;
  }
  if (const std::string* v = find_containing(all, {"Raw"})) {
    return *v;
  }
  return impl_->config->getDefaultView(display.c_str());
}

std::string DisplayPipeline::describe(const DisplaySettings& settings) const {
  const std::string input = settings.input_space.empty() ? default_input_space() : settings.input_space;
  const std::string display = settings.display.empty() ? default_display() : settings.display;
  const std::string view = settings.view.empty() ? default_view(display) : settings.view;
  std::string text = input + " -> " + display + " / " + view;
  if (settings.exposure_stops != 0.0) {
    text += " " + std::string(settings.exposure_stops > 0 ? "+" : "") +
            std::to_string(settings.exposure_stops).substr(0, 4) + " EV";
  }
  if (!managed_) {
    text += " (no colour configuration: plain sRGB handling)";
  }
  return text;
}

bool DisplayPipeline::render(const float* rgba, int width, int height, const DisplaySettings& settings,
                             std::vector<unsigned char>& out) const {
  out.clear();
  if (rgba == nullptr || width <= 0 || height <= 0) {
    return false;
  }
  const std::size_t count = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  std::vector<float> work(rgba, rgba + count * 4U);
  const std::string input = settings.input_space.empty() ? default_input_space() : settings.input_space;
  const double gain = std::pow(2.0, settings.exposure_stops);

  if (!managed_) {
    // Linear light is encoded for sRGB; a plate already stored as sRGB only gets the exposure,
    // applied in linear light by decoding first.
    const bool stored_srgb = input == kSrgbStored;
    for (std::size_t i = 0; i < count; ++i) {
      for (int c = 0; c < 3; ++c) {
        double v = work[i * 4U + static_cast<std::size_t>(c)];
        if (stored_srgb) {
          v = v <= 0.04045 ? v / 12.92 : std::pow((v + 0.055) / 1.055, 2.4);
        }
        work[i * 4U + static_cast<std::size_t>(c)] = static_cast<float>(srgb_encode(v * gain));
      }
    }
  } else {
    try {
      const std::string display = settings.display.empty() ? default_display() : settings.display;
      const std::string view = settings.view.empty() ? default_view(display) : settings.view;
      const char* scene_linear = "scene_linear";
      auto group = OCIO::GroupTransform::Create();
      auto in = OCIO::ColorSpaceTransform::Create();
      in->setSrc(input.c_str());
      in->setDst(scene_linear);
      group->appendTransform(in);
      if (settings.exposure_stops != 0.0) {
        auto exposure = OCIO::ExposureContrastTransform::Create();
        exposure->setStyle(OCIO::EXPOSURE_CONTRAST_LINEAR);
        exposure->setExposure(settings.exposure_stops);
        group->appendTransform(exposure);
      }
      auto show = OCIO::DisplayViewTransform::Create();
      show->setSrc(scene_linear);
      show->setDisplay(display.c_str());
      show->setView(view.c_str());
      group->appendTransform(show);
      const OCIO::ConstCPUProcessorRcPtr cpu = impl_->config->getProcessor(group)->getDefaultCPUProcessor();
      OCIO::PackedImageDesc image(work.data(), width, height, 4);
      cpu->apply(image);
    } catch (const OCIO::Exception&) {
      return false;
    }
  }

  pick_channel(work, settings.channel);
  out.resize(count * 4U);
  for (std::size_t i = 0; i < count; ++i) {
    out[i * 4U + 0] = to_byte(work[i * 4U + 0]);
    out[i * 4U + 1] = to_byte(work[i * 4U + 1]);
    out[i * 4U + 2] = to_byte(work[i * 4U + 2]);
    out[i * 4U + 3] = 255;
  }
  return true;
}

}  // namespace LibreCam
