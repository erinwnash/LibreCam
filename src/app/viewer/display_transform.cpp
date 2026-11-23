#include "display_transform.hpp"

#include "librecam/colour_config.hpp"

#include <OpenColorIO/OpenColorIO.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <mutex>
#include <thread>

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
  // Building a processor from the large configuration takes far longer than applying it, so the
  // last one is kept; it is rebuilt only when the colour settings change.
  std::mutex processor_mutex;
  std::string processor_key;
  OCIO::ConstCPUProcessorRcPtr processor;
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

std::string DisplayPipeline::input_space_for_interop(const std::string& id) const {
  if (id.empty() || !managed_) {
    return {};
  }
  if (std::find(spaces_.begin(), spaces_.end(), id) != spaces_.end()) {
    return id;  // already a space of this configuration
  }
  // The colour interop IDs (OpenEXR 3.3, the ASWF list) of the spaces plates come in.
  const std::pair<const char*, std::vector<std::string>> known[] = {
      {"lin_ap1", {"ACEScg"}},
      {"lin_ap0", {"ACES2065-1"}},
      {"lin_rec709", {"Linear", "Rec.709"}},
      {"lin_srgb", {"Linear", "Rec.709"}},
      {"srgb_rec709", {"sRGB Encoded", "Rec.709"}},
      {"srgb_tx", {"sRGB Encoded", "Rec.709"}},
      {"lin_p3d65", {"Linear", "P3-D65"}},
      {"lin_rec2020", {"Linear", "Rec.2020"}},
      {"g22_rec709", {"Gamma 2.2", "Rec.709", "Encoded"}},
  };
  for (const auto& [prefix, needles] : known) {
    if (id.rfind(prefix, 0) == 0) {
      if (const std::string* s = find_containing(spaces_, needles)) {
        return *s;
      }
    }
  }
  return {};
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
  const auto row_floats = static_cast<std::size_t>(width) * 4U;
  const std::string input = settings.input_space.empty() ? default_input_space() : settings.input_space;
  const double gain = std::pow(2.0, settings.exposure_stops);

  OCIO::ConstCPUProcessorRcPtr cpu;
  if (managed_) {
    try {
      const std::string display = settings.display.empty() ? default_display() : settings.display;
      const std::string view = settings.view.empty() ? default_view(display) : settings.view;
      const std::string key =
          input + '|' + display + '|' + view + '|' + std::to_string(settings.exposure_stops);
      const std::lock_guard<std::mutex> lock(impl_->processor_mutex);
      if (impl_->processor == nullptr || impl_->processor_key != key) {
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
        impl_->processor = impl_->config->getProcessor(group)->getDefaultCPUProcessor();
        impl_->processor_key = key;
      }
      cpu = impl_->processor;
    } catch (const OCIO::Exception&) {
      return false;
    }
  }

  out.resize(row_floats * static_cast<std::size_t>(height));
  std::atomic<bool> failed{false};
  // Rows [y0, y1) on their own: copied, converted, channel picked and written as bytes. Bands are
  // independent, so they run side by side and no full-frame float copy is ever made.
  const auto band = [&](int y0, int y1) {
    const std::size_t first = static_cast<std::size_t>(y0) * row_floats;
    const std::size_t last = static_cast<std::size_t>(y1) * row_floats;
    std::vector<float> work(rgba + first, rgba + last);
    if (cpu == nullptr) {
      // Linear light is encoded for sRGB; a plate already stored as sRGB only gets the exposure,
      // applied in linear light by decoding first.
      const bool stored_srgb = input == kSrgbStored;
      for (std::size_t i = 0; i + 3 < work.size(); i += 4) {
        for (std::size_t c = 0; c < 3; ++c) {
          double v = work[i + c];
          if (stored_srgb) {
            v = v <= 0.04045 ? v / 12.92 : std::pow((v + 0.055) / 1.055, 2.4);
          }
          work[i + c] = static_cast<float>(srgb_encode(v * gain));
        }
      }
    } else {
      try {
        OCIO::PackedImageDesc image(work.data(), width, y1 - y0, 4);
        cpu->apply(image);
      } catch (const OCIO::Exception&) {
        failed = true;
        return;
      }
    }
    pick_channel(work, settings.channel);
    unsigned char* o = out.data() + first;
    for (std::size_t i = 0; i + 3 < work.size(); i += 4) {
      o[i + 0] = to_byte(work[i + 0]);
      o[i + 1] = to_byte(work[i + 1]);
      o[i + 2] = to_byte(work[i + 2]);
      o[i + 3] = 255;
    }
  };

  constexpr int kMinRowsPerThread = 32;
  const int hardware = static_cast<int>(std::max(1U, std::thread::hardware_concurrency()));
  const int threads = std::clamp(height / kMinRowsPerThread, 1, std::min(hardware, 32));
  if (threads == 1) {
    band(0, height);
  } else {
    std::vector<std::thread> pool;
    pool.reserve(static_cast<std::size_t>(threads));
    for (int t = 0; t < threads; ++t) {
      const int y0 = static_cast<int>(static_cast<long long>(height) * t / threads);
      const int y1 = static_cast<int>(static_cast<long long>(height) * (t + 1) / threads);
      pool.emplace_back(band, y0, y1);
    }
    for (std::thread& t : pool) {
      t.join();
    }
  }
  if (failed) {
    out.clear();
    return false;
  }
  return true;
}

}  // namespace LibreCam
