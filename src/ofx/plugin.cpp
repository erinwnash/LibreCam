// The OFX entry points (chunk 15D): a thin layer over render.cpp.
//
// OFX gives a plugin one host pointer for the whole process, so `g_host` below is the one piece of
// global state, set once by `setHost` and the load action and read-only after that. Everything
// else lives in the per-instance data the host hands back to us.
//
// OFX images start at the bottom row; ours start at the top. Rows are flipped on the way in and
// out, so "undistort" does to the picture what it does in the application.

#include <ofxCore.h>
#include <ofxImageEffect.h>
#include <ofxParam.h>
#include <ofxProperty.h>

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>

#include "params.hpp"
#include "render.hpp"

#if defined(_WIN32)
#define LIBRECAM_OFX_EXPORT extern "C" __declspec(dllexport)
#else
#define LIBRECAM_OFX_EXPORT extern "C" __attribute__((visibility("default")))
#endif

namespace librecam::ofx {

namespace {

constexpr const char* kPluginId = "org.librecam.LensWarp";
constexpr unsigned kVersionMajor = 1;
constexpr unsigned kVersionMinor = 0;
constexpr const char* kLabel = "LibreCam Lens Warp";
constexpr const char* kGrouping = "LibreCam";
constexpr std::size_t kMaxLensFileBytes = std::size_t{64} * 1024U * 1024U;

OfxHost* g_host = nullptr;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)
HostSuites g_suites;        // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

struct Instance {
  OfxImageClipHandle source = nullptr;
  OfxImageClipHandle output = nullptr;
  ParamHandles params;
  // The parsed file is kept by path so a render does not read it again.
  std::string loaded_path;
  std::unique_ptr<LensFile> lens;
};

std::string read_text_file(const std::string& path, bool* ok) {
  std::ifstream in(path, std::ios::binary);
  *ok = false;
  if (!in) {
    return {};
  }
  std::ostringstream text;
  text << in.rdbuf();
  const std::string out = text.str();
  *ok = in.good() || in.eof();
  return out.size() > kMaxLensFileBytes ? std::string() : out;
}

OfxStatus load_suites() {
  if (g_host == nullptr) {
    return kOfxStatErrBadHandle;
  }
  g_suites.property = static_cast<const OfxPropertySuiteV1*>(
      g_host->fetchSuite(g_host->host, kOfxPropertySuite, 1));
  g_suites.parameter = static_cast<const OfxParameterSuiteV1*>(
      g_host->fetchSuite(g_host->host, kOfxParameterSuite, 1));
  g_suites.effect = static_cast<const OfxImageEffectSuiteV1*>(
      g_host->fetchSuite(g_host->host, kOfxImageEffectSuite, 1));
  return g_suites.property != nullptr && g_suites.parameter != nullptr && g_suites.effect != nullptr
             ? kOfxStatOK
             : kOfxStatErrMissingHostFeature;
}

OfxStatus describe(OfxImageEffectHandle effect) {
  OfxPropertySetHandle props = nullptr;
  if (const OfxStatus s = g_suites.effect->getPropertySet(effect, &props); s != kOfxStatOK) {
    return s;
  }
  const OfxPropertySuiteV1* p = g_suites.property;
  p->propSetString(props, kOfxPropLabel, 0, kLabel);
  p->propSetString(props, kOfxImageEffectPluginPropGrouping, 0, kGrouping);
  p->propSetString(props, kOfxImageEffectPropSupportedContexts, 0, kOfxImageEffectContextFilter);
  p->propSetString(props, kOfxImageEffectPropSupportedPixelDepths, 0, kOfxBitDepthFloat);
  p->propSetString(props, kOfxImageEffectPluginRenderThreadSafety, 0,
                   kOfxImageEffectRenderFullySafe);
  p->propSetInt(props, kOfxImageEffectPropSupportsMultipleClipDepths, 0, 0);
  return kOfxStatOK;
}

OfxStatus describe_in_context(OfxImageEffectHandle effect) {
  for (const char* name : {kOfxImageEffectSimpleSourceClipName, kOfxImageEffectOutputClipName}) {
    OfxPropertySetHandle props = nullptr;
    if (const OfxStatus s = g_suites.effect->clipDefine(effect, name, &props); s != kOfxStatOK) {
      return s;
    }
    g_suites.property->propSetString(props, kOfxImageEffectPropSupportedComponents, 0,
                                     kOfxImageComponentRGBA);
  }
  return define_params(g_suites, effect);
}

OfxStatus create_instance(OfxImageEffectHandle effect) {
  auto instance = std::make_unique<Instance>();
  if (const OfxStatus s = g_suites.effect->clipGetHandle(
          effect, kOfxImageEffectSimpleSourceClipName, &instance->source, nullptr);
      s != kOfxStatOK) {
    return s;
  }
  if (const OfxStatus s = g_suites.effect->clipGetHandle(effect, kOfxImageEffectOutputClipName,
                                                         &instance->output, nullptr);
      s != kOfxStatOK) {
    return s;
  }
  if (const OfxStatus s = fetch_params(g_suites, effect, &instance->params); s != kOfxStatOK) {
    return s;
  }
  OfxPropertySetHandle props = nullptr;
  if (const OfxStatus s = g_suites.effect->getPropertySet(effect, &props); s != kOfxStatOK) {
    return s;
  }
  g_suites.property->propSetPointer(props, kOfxPropInstanceData, 0, instance.release());
  return kOfxStatOK;
}

Instance* instance_of(OfxImageEffectHandle effect) {
  OfxPropertySetHandle props = nullptr;
  if (g_suites.effect->getPropertySet(effect, &props) != kOfxStatOK) {
    return nullptr;
  }
  void* data = nullptr;
  if (g_suites.property->propGetPointer(props, kOfxPropInstanceData, 0, &data) != kOfxStatOK) {
    return nullptr;
  }
  return static_cast<Instance*>(data);
}

OfxStatus destroy_instance(OfxImageEffectHandle effect) {
  std::unique_ptr<Instance> instance(instance_of(effect));
  OfxPropertySetHandle props = nullptr;
  if (g_suites.effect->getPropertySet(effect, &props) == kOfxStatOK) {
    g_suites.property->propSetPointer(props, kOfxPropInstanceData, 0, nullptr);
  }
  return kOfxStatOK;
}

/// A fetched image: its pixels, bounds and row stride.
struct HostImage {
  OfxPropertySetHandle props = nullptr;
  float* data = nullptr;
  int x1 = 0;
  int y1 = 0;
  int x2 = 0;
  int y2 = 0;
  int row_bytes = 0;

  [[nodiscard]] int width() const {
    return x2 - x1;
  }
  [[nodiscard]] int height() const {
    return y2 - y1;
  }
  [[nodiscard]] float* row(int y) const {  // y counted from the bottom, as OFX does
    return reinterpret_cast<float*>(reinterpret_cast<char*>(data) +
                                    static_cast<std::ptrdiff_t>(y) * row_bytes);
  }
};

OfxStatus describe_image(OfxPropertySetHandle props, HostImage* image) {
  const OfxPropertySuiteV1* p = g_suites.property;
  image->props = props;
  void* data = nullptr;
  if (p->propGetPointer(props, kOfxImagePropData, 0, &data) != kOfxStatOK || data == nullptr) {
    return kOfxStatFailed;
  }
  image->data = static_cast<float*>(data);
  int bounds[4] = {0, 0, 0, 0};
  if (p->propGetIntN(props, kOfxImagePropBounds, 4, bounds) != kOfxStatOK ||
      p->propGetInt(props, kOfxImagePropRowBytes, 0, &image->row_bytes) != kOfxStatOK) {
    return kOfxStatFailed;
  }
  image->x1 = bounds[0];
  image->y1 = bounds[1];
  image->x2 = bounds[2];
  image->y2 = bounds[3];
  char* depth = nullptr;
  char* components = nullptr;
  if (p->propGetString(props, kOfxImageEffectPropPixelDepth, 0, &depth) != kOfxStatOK ||
      p->propGetString(props, kOfxImageEffectPropComponents, 0, &components) != kOfxStatOK) {
    return kOfxStatFailed;
  }
  if (std::strcmp(depth, kOfxBitDepthFloat) != 0 ||
      std::strcmp(components, kOfxImageComponentRGBA) != 0 || image->width() <= 0 ||
      image->height() <= 0 ||
      image->row_bytes < static_cast<int>(sizeof(float)) * 4 * image->width()) {
    return kOfxStatErrImageFormat;
  }
  return kOfxStatOK;
}

OfxStatus render_action(OfxImageEffectHandle effect, OfxPropertySetHandle in_args) {
  Instance* instance = instance_of(effect);
  if (instance == nullptr) {
    return kOfxStatErrBadHandle;
  }
  double time = 0.0;
  if (g_suites.property->propGetDouble(in_args, kOfxPropTime, 0, &time) != kOfxStatOK) {
    return kOfxStatFailed;
  }
  ParamValues values;
  if (const OfxStatus s = read_params(g_suites, instance->params, time, &values); s != kOfxStatOK) {
    return s;
  }
  if (values.lens_file.empty()) {
    return kOfxStatFailed;
  }
  if (instance->lens == nullptr || instance->loaded_path != values.lens_file) {
    bool ok = false;
    const std::string text = read_text_file(values.lens_file, &ok);
    auto parsed = ok ? parse_lens_file(text) : Result<LensFile>(Error{"cannot read the lens file"});
    if (!parsed.ok()) {
      return kOfxStatFailed;
    }
    instance->lens = std::make_unique<LensFile>(std::move(parsed.value()));
    instance->loaded_path = values.lens_file;
  }

  OfxPropertySetHandle source_props = nullptr;
  OfxPropertySetHandle output_props = nullptr;
  if (g_suites.effect->clipGetImage(instance->source, time, nullptr, &source_props) != kOfxStatOK) {
    return kOfxStatFailed;
  }
  if (g_suites.effect->clipGetImage(instance->output, time, nullptr, &output_props) != kOfxStatOK) {
    g_suites.effect->clipReleaseImage(source_props);
    return kOfxStatFailed;
  }
  HostImage src;
  HostImage dst;
  OfxStatus status = describe_image(source_props, &src);
  if (status == kOfxStatOK) {
    status = describe_image(output_props, &dst);
  }
  if (status == kOfxStatOK) {
    ImageFrame frame;
    frame.width = src.width();
    frame.height = src.height();
    frame.rgba.resize(static_cast<std::size_t>(frame.width) *
                      static_cast<std::size_t>(frame.height) * 4U);
    for (int j = 0; j < frame.height; ++j) {  // our top row is the host's last row
      const float* from = src.row(frame.height - 1 - j);
      std::copy(from, from + static_cast<std::ptrdiff_t>(frame.width) * 4,
                frame.rgba.begin() + static_cast<std::ptrdiff_t>(j) * frame.width * 4);
    }
    const auto warped = render(*instance->lens, time, values.direction, frame);
    if (!warped.ok()) {
      status = kOfxStatFailed;
    } else {
      // The output may be a different size from the source; copy what both have, from the corner.
      const int w = std::min(dst.width(), warped.value().width);
      const int h = std::min(dst.height(), warped.value().height);
      for (int y = 0; y < dst.height(); ++y) {
        std::fill_n(dst.row(y), static_cast<std::ptrdiff_t>(dst.width()) * 4, 0.0F);
      }
      for (int j = 0; j < h; ++j) {
        const float* from =
            warped.value().rgba.data() + static_cast<std::ptrdiff_t>(j) * warped.value().width * 4;
        std::copy(from, from + static_cast<std::ptrdiff_t>(w) * 4, dst.row(dst.height() - 1 - j));
      }
    }
  }
  g_suites.effect->clipReleaseImage(source_props);
  g_suites.effect->clipReleaseImage(output_props);
  return status;
}

void set_host(OfxHost* host) {
  g_host = host;
}

OfxStatus main_entry(const char* action, const void* handle, OfxPropertySetHandle in_args,
                     OfxPropertySetHandle /*out_args*/) {
  try {
    const auto effect = static_cast<OfxImageEffectHandle>(const_cast<void*>(handle));
    if (std::strcmp(action, kOfxActionLoad) == 0) {
      return load_suites();
    }
    if (std::strcmp(action, kOfxActionUnload) == 0) {
      g_suites = HostSuites{};
      return kOfxStatOK;
    }
    if (g_suites.effect == nullptr) {
      return kOfxStatErrBadHandle;
    }
    if (std::strcmp(action, kOfxActionDescribe) == 0) {
      return describe(effect);
    }
    if (std::strcmp(action, kOfxImageEffectActionDescribeInContext) == 0) {
      return describe_in_context(effect);
    }
    if (std::strcmp(action, kOfxActionCreateInstance) == 0) {
      return create_instance(effect);
    }
    if (std::strcmp(action, kOfxActionDestroyInstance) == 0) {
      return destroy_instance(effect);
    }
    if (std::strcmp(action, kOfxImageEffectActionRender) == 0) {
      return render_action(effect, in_args);
    }
    return kOfxStatReplyDefault;
  } catch (...) {
    return kOfxStatFailed;  // nothing may cross the C boundary
  }
}

OfxPlugin g_plugin = {kOfxImageEffectPluginApi,
                      1,
                      kPluginId,
                      kVersionMajor,
                      kVersionMinor,
                      set_host,
                      main_entry};  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

}  // namespace

}  // namespace librecam::ofx

LIBRECAM_OFX_EXPORT int OfxGetNumberOfPlugins(void) {
  return 1;
}

LIBRECAM_OFX_EXPORT OfxPlugin* OfxGetPlugin(int nth) {
  return nth == 0 ? &librecam::ofx::g_plugin : nullptr;
}
