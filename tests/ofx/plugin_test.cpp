// The OFX layer against a fake host: the host side of the OFX suites, just enough to drive the
// plugin's entry point through load, describe, create, render and destroy. It is not a real host;
// the real ones are the host matrix of 15E.
#include <ofxCore.h>
#include <ofxImageEffect.h>
#include <ofxParam.h>
#include <ofxProperty.h>

#include "librecam/export/lens_export.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cstdarg>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <variant>
#include <vector>

#include "render.hpp"

extern "C" int OfxGetNumberOfPlugins(void);
extern "C" OfxPlugin* OfxGetPlugin(int nth);

using namespace librecam;  // NOLINT(google-build-using-namespace)
namespace fs = std::filesystem;

namespace {

// ---- the fake host ------------------------------------------------------------------------

using Value = std::variant<int, double, std::string, void*>;

struct FakeProps {
  std::map<std::string, std::vector<Value>> values;
};

template <typename T>
OfxStatus put(OfxPropertySetHandle h, const char* name, int index, T v) {
  auto* p = reinterpret_cast<FakeProps*>(h);
  auto& list = p->values[name];
  if (list.size() <= static_cast<std::size_t>(index)) {
    list.resize(static_cast<std::size_t>(index) + 1);
  }
  list[static_cast<std::size_t>(index)] = v;
  return kOfxStatOK;
}

template <typename T>
OfxStatus get(OfxPropertySetHandle h, const char* name, int index, T* out) {
  auto* p = reinterpret_cast<FakeProps*>(h);
  const auto it = p->values.find(name);
  if (it == p->values.end() || it->second.size() <= static_cast<std::size_t>(index) ||
      !std::holds_alternative<T>(it->second[static_cast<std::size_t>(index)])) {
    return kOfxStatErrUnknown;
  }
  *out = std::get<T>(it->second[static_cast<std::size_t>(index)]);
  return kOfxStatOK;
}

OfxStatus set_pointer(OfxPropertySetHandle h, const char* n, int i, void* v) {
  return put<void*>(h, n, i, v);
}
OfxStatus set_int(OfxPropertySetHandle h, const char* n, int i, int v) {
  return put<int>(h, n, i, v);
}
OfxStatus set_double(OfxPropertySetHandle h, const char* n, int i, double v) {
  return put<double>(h, n, i, v);
}
OfxStatus set_string(OfxPropertySetHandle h, const char* n, int i, const char* v) {
  return put<std::string>(h, n, i, std::string(v));
}
OfxStatus get_pointer(OfxPropertySetHandle h, const char* n, int i, void** v) {
  return get<void*>(h, n, i, v);
}
OfxStatus get_int(OfxPropertySetHandle h, const char* n, int i, int* v) {
  return get<int>(h, n, i, v);
}
OfxStatus get_double(OfxPropertySetHandle h, const char* n, int i, double* v) {
  return get<double>(h, n, i, v);
}
OfxStatus get_string(OfxPropertySetHandle h, const char* n, int i, char** v) {
  std::string s;
  const OfxStatus st = get<std::string>(h, n, i, &s);
  if (st == kOfxStatOK) {
    // The host owns the string; hand out a pointer into the stored value.
    auto* p = reinterpret_cast<FakeProps*>(h);
    *v = std::get<std::string>(p->values[n][static_cast<std::size_t>(i)]).data();
  }
  return st;
}
OfxStatus get_int_n(OfxPropertySetHandle h, const char* n, int count, int* v) {
  for (int i = 0; i < count; ++i) {
    if (const OfxStatus s = get<int>(h, n, i, &v[i]); s != kOfxStatOK) {
      return s;
    }
  }
  return kOfxStatOK;
}

struct FakeParam {
  std::string type;
  FakeProps props;
  std::string text;
  int choice = 0;
};

struct FakeClip {
  FakeProps props;
  FakeProps image;  // what clipGetImage hands back
};

struct FakeEffect {
  FakeProps props;
  std::map<std::string, FakeParam> params;
  std::map<std::string, FakeClip> clips;
  bool describing_in_context = false;
};

OfxStatus effect_props(OfxImageEffectHandle e, OfxPropertySetHandle* out) {
  *out = reinterpret_cast<OfxPropertySetHandle>(&reinterpret_cast<FakeEffect*>(e)->props);
  return kOfxStatOK;
}
OfxStatus effect_params(OfxImageEffectHandle e, OfxParamSetHandle* out) {
  *out = reinterpret_cast<OfxParamSetHandle>(e);  // the param set is the effect here
  return kOfxStatOK;
}
OfxStatus clip_define(OfxImageEffectHandle e, const char* name, OfxPropertySetHandle* out) {
  auto* fe = reinterpret_cast<FakeEffect*>(e);
  *out = reinterpret_cast<OfxPropertySetHandle>(&fe->clips[name].props);
  return kOfxStatOK;
}
OfxStatus clip_handle(OfxImageEffectHandle e, const char* name, OfxImageClipHandle* clip,
                      OfxPropertySetHandle* props) {
  auto* fe = reinterpret_cast<FakeEffect*>(e);
  const auto it = fe->clips.find(name);
  if (it == fe->clips.end()) {
    return kOfxStatErrUnknown;
  }
  *clip = reinterpret_cast<OfxImageClipHandle>(&it->second);
  if (props != nullptr) {
    *props = reinterpret_cast<OfxPropertySetHandle>(&it->second.props);
  }
  return kOfxStatOK;
}
OfxStatus clip_image(OfxImageClipHandle c, OfxTime, const OfxRectD*, OfxPropertySetHandle* out) {
  *out = reinterpret_cast<OfxPropertySetHandle>(&reinterpret_cast<FakeClip*>(c)->image);
  return kOfxStatOK;
}
OfxStatus clip_release(OfxPropertySetHandle) {
  return kOfxStatOK;
}

OfxStatus param_define(OfxParamSetHandle set, const char* type, const char* name,
                       OfxPropertySetHandle* out) {
  auto* fe = reinterpret_cast<FakeEffect*>(set);
  FakeParam& p = fe->params[name];
  p.type = type;
  *out = reinterpret_cast<OfxPropertySetHandle>(&p.props);
  return kOfxStatOK;
}
OfxStatus param_handle(OfxParamSetHandle set, const char* name, OfxParamHandle* out,
                       OfxPropertySetHandle* props) {
  auto* fe = reinterpret_cast<FakeEffect*>(set);
  const auto it = fe->params.find(name);
  if (it == fe->params.end()) {
    return kOfxStatErrUnknown;
  }
  *out = reinterpret_cast<OfxParamHandle>(&it->second);
  if (props != nullptr) {
    *props = reinterpret_cast<OfxPropertySetHandle>(&it->second.props);
  }
  return kOfxStatOK;
}
OfxStatus param_value_at_time(OfxParamHandle h, OfxTime, ...) {
  auto* p = reinterpret_cast<FakeParam*>(h);
  va_list args;
  va_start(args, h);  // NOLINT: the varargs are part of the OFX signature
  if (p->type == kOfxParamTypeString) {
    *va_arg(args, char**) = p->text.data();
  } else if (p->type == kOfxParamTypeChoice) {
    *va_arg(args, int*) = p->choice;
  }
  va_end(args);
  return kOfxStatOK;
}

OfxPropertySuiteV1 g_property_suite{};
OfxParameterSuiteV1 g_param_suite{};
OfxImageEffectSuiteV1 g_effect_suite{};
FakeProps g_host_props;

const void* fetch_suite(OfxPropertySetHandle, const char* name, int version) {
  if (version != 1) {
    return nullptr;
  }
  if (std::strcmp(name, kOfxPropertySuite) == 0) {
    return &g_property_suite;
  }
  if (std::strcmp(name, kOfxParameterSuite) == 0) {
    return &g_param_suite;
  }
  if (std::strcmp(name, kOfxImageEffectSuite) == 0) {
    return &g_effect_suite;
  }
  return nullptr;
}

OfxHost g_host{reinterpret_cast<OfxPropertySetHandle>(&g_host_props), fetch_suite};

void init_suites() {
  g_property_suite.propSetPointer = set_pointer;
  g_property_suite.propSetInt = set_int;
  g_property_suite.propSetDouble = set_double;
  g_property_suite.propSetString = set_string;
  g_property_suite.propGetPointer = get_pointer;
  g_property_suite.propGetInt = get_int;
  g_property_suite.propGetDouble = get_double;
  g_property_suite.propGetString = get_string;
  g_property_suite.propGetIntN = get_int_n;
  g_effect_suite.getPropertySet = effect_props;
  g_effect_suite.getParamSet = effect_params;
  g_effect_suite.clipDefine = clip_define;
  g_effect_suite.clipGetHandle = clip_handle;
  g_effect_suite.clipGetImage = clip_image;
  g_effect_suite.clipReleaseImage = clip_release;
  g_param_suite.paramDefine = param_define;
  g_param_suite.paramGetHandle = param_handle;
  g_param_suite.paramGetValueAtTime = param_value_at_time;
}

OfxStatus call(OfxPlugin* plugin, const char* action, FakeEffect* effect, FakeProps* in = nullptr) {
  return plugin->mainEntry(action, effect, reinterpret_cast<OfxPropertySetHandle>(in), nullptr);
}

// ---- helpers ------------------------------------------------------------------------------

constexpr int kW = 64;
constexpr int kH = 48;

std::string lens_file_text() {
  Project p;
  p.camera.image_width = kW;
  p.camera.image_height = kH;
  p.camera.fx = 60.0;
  p.camera.fy = 60.0;
  p.camera.cx = kW / 2.0;
  p.camera.cy = kH / 2.0;
  p.poses.push_back(FramePose{.frame = 1, .camera_from_world = Sophus::SE3d()});
  ExportInput in;
  in.project = &p;
  in.filmback = Filmback::user(36.0, 24.0);
  auto made = make_lens_model("brown_conrady", 1);
  REQUIRE(made.ok());
  in.lens = std::shared_ptr<const LensModel>(std::move(made.value()));
  in.lens_params = {-0.10, 0.01, 0.0, 0.0};
  const LensExporter exporter;
  auto result = exporter.run(in, nlohmann::json::object());
  REQUIRE(result.ok());
  for (const ExportFile& f : result.value().files) {
    if (f.name == "lens.ofx.json") {
      return f.bytes;
    }
  }
  FAIL("no lens.ofx.json");
  return {};
}

/// A bottom-up float RGBA buffer the way a host lays it out, filled with a smooth picture.
struct HostBuffer {
  std::vector<float> pixels;
  int width = 0;
  int height = 0;
  [[nodiscard]] float* at(int x, int y_from_bottom) {
    return pixels.data() + 4 * (static_cast<std::size_t>(y_from_bottom) * width + x);
  }
};

HostBuffer make_buffer(int w, int h, bool fill) {
  HostBuffer b;
  b.width = w;
  b.height = h;
  b.pixels.assign(static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 4U, 0.0F);
  if (fill) {
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        float* p = b.at(x, y);
        p[0] = static_cast<float>(x) / static_cast<float>(w);
        p[1] = static_cast<float>(y) / static_cast<float>(h);
        p[2] = 0.5F;
        p[3] = 1.0F;
      }
    }
  }
  return b;
}

void describe_image(FakeProps& props, HostBuffer& b, const char* depth = kOfxBitDepthFloat) {
  props.values.clear();
  put<void*>(reinterpret_cast<OfxPropertySetHandle>(&props), kOfxImagePropData, 0, b.pixels.data());
  for (int i = 0; i < 4; ++i) {
    put<int>(reinterpret_cast<OfxPropertySetHandle>(&props), kOfxImagePropBounds, i,
             i == 2 ? b.width : (i == 3 ? b.height : 0));
  }
  put<int>(reinterpret_cast<OfxPropertySetHandle>(&props), kOfxImagePropRowBytes, 0,
           static_cast<int>(sizeof(float)) * 4 * b.width);
  put<std::string>(reinterpret_cast<OfxPropertySetHandle>(&props), kOfxImageEffectPropPixelDepth, 0,
                   std::string(depth));
  put<std::string>(reinterpret_cast<OfxPropertySetHandle>(&props), kOfxImageEffectPropComponents, 0,
                   std::string(kOfxImageComponentRGBA));
}

struct Described {
  OfxPlugin* plugin = nullptr;
  FakeEffect effect;
};

void bring_up(Described& d) {
  init_suites();
  REQUIRE(OfxGetNumberOfPlugins() == 1);
  d.plugin = OfxGetPlugin(0);
  REQUIRE(d.plugin != nullptr);
  d.plugin->setHost(&g_host);
  REQUIRE(call(d.plugin, kOfxActionLoad, nullptr) == kOfxStatOK);
  REQUIRE(call(d.plugin, kOfxActionDescribe, &d.effect) == kOfxStatOK);
  REQUIRE(call(d.plugin, kOfxImageEffectActionDescribeInContext, &d.effect) == kOfxStatOK);
  REQUIRE(call(d.plugin, kOfxActionCreateInstance, &d.effect) == kOfxStatOK);
}

fs::path write_lens_file() {
  const fs::path dir = fs::temp_directory_path() / "librecam_ofx_plugin_test";
  fs::create_directories(dir);
  const fs::path path = dir / "lens.ofx.json";
  std::ofstream(path, std::ios::binary) << lens_file_text();
  return path;
}

}  // namespace

TEST_CASE("ofx plugin: it names itself and describes what it needs", "[ofx_plugin]") {
  Described d;
  bring_up(d);
  CHECK(std::string(d.plugin->pluginApi) == kOfxImageEffectPluginApi);
  CHECK(std::string(d.plugin->pluginIdentifier) == "org.librecam.LensWarp");
  CHECK(OfxGetPlugin(1) == nullptr);
  // Float RGBA only, a filter, fully thread safe.
  CHECK(std::get<std::string>(d.effect.props.values[kOfxImageEffectPropSupportedPixelDepths][0]) ==
        kOfxBitDepthFloat);
  CHECK(std::get<std::string>(d.effect.props.values[kOfxImageEffectPropSupportedContexts][0]) ==
        kOfxImageEffectContextFilter);
  CHECK(std::get<std::string>(d.effect.props.values[kOfxImageEffectPluginRenderThreadSafety][0]) ==
        kOfxImageEffectRenderFullySafe);
  REQUIRE(d.effect.clips.contains(kOfxImageEffectSimpleSourceClipName));
  REQUIRE(d.effect.clips.contains(kOfxImageEffectOutputClipName));
  CHECK(std::get<std::string>(
            d.effect.clips["Source"].props.values[kOfxImageEffectPropSupportedComponents][0]) ==
        kOfxImageComponentRGBA);
  // The two parameters.
  REQUIRE(d.effect.params.contains("lensFile"));
  REQUIRE(d.effect.params.contains("direction"));
  CHECK(d.effect.params["lensFile"].type == kOfxParamTypeString);
  CHECK(
      std::get<std::string>(d.effect.params["lensFile"].props.values[kOfxParamPropStringMode][0]) ==
      kOfxParamStringIsFilePath);
  CHECK(d.effect.params["direction"].type == kOfxParamTypeChoice);
  CHECK(d.effect.params["direction"].props.values[kOfxParamPropChoiceOption].size() == 2);
  CHECK(call(d.plugin, kOfxActionDestroyInstance, &d.effect) == kOfxStatOK);
  CHECK(call(d.plugin, "OfxSomeActionWeDoNotKnow", &d.effect) == kOfxStatReplyDefault);
}

TEST_CASE("ofx plugin: a render equals the core's, with the host's rows bottom-up",
          "[ofx_plugin]") {
  Described d;
  bring_up(d);
  const fs::path lens = write_lens_file();
  const auto parsed = ofx::parse_lens_file(lens_file_text());
  REQUIRE(parsed.ok());

  for (const int direction : {0, 1}) {
    d.effect.params["lensFile"].text = lens.string();
    d.effect.params["direction"].choice = direction;
    HostBuffer src = make_buffer(kW, kH, true);
    HostBuffer dst = make_buffer(kW, kH, false);
    describe_image(d.effect.clips["Source"].image, src);
    describe_image(d.effect.clips["Output"].image, dst);
    FakeProps args;
    put<double>(reinterpret_cast<OfxPropertySetHandle>(&args), kOfxPropTime, 0, 1.0);
    REQUIRE(call(d.plugin, kOfxImageEffectActionRender, &d.effect, &args) == kOfxStatOK);

    // The same through the core, with the picture turned top-down first.
    ImageFrame top_down;
    top_down.width = kW;
    top_down.height = kH;
    top_down.rgba.resize(src.pixels.size());
    for (int y = 0; y < kH; ++y) {
      std::copy_n(src.at(0, kH - 1 - y), kW * 4,
                  top_down.rgba.begin() + static_cast<std::ptrdiff_t>(y) * kW * 4);
    }
    const auto want = ofx::render(
        parsed.value(), 1.0,
        direction == 0 ? ofx::Direction::kUndistort : ofx::Direction::kRedistort, top_down);
    REQUIRE(want.ok());
    double worst = 0.0;
    for (int y = 0; y < kH; ++y) {
      for (int x = 0; x < kW; ++x) {
        for (int c = 0; c < 4; ++c) {
          worst = std::max(worst, static_cast<double>(std::abs(dst.at(x, kH - 1 - y)[c] -
                                                               want.value().pixel(x, y)[c])));
        }
      }
    }
    CHECK(worst < 1e-6);
  }
  CHECK(call(d.plugin, kOfxActionDestroyInstance, &d.effect) == kOfxStatOK);
}

TEST_CASE("ofx plugin: a render the plugin cannot do fails cleanly", "[ofx_plugin]") {
  Described d;
  bring_up(d);
  HostBuffer src = make_buffer(kW, kH, true);
  HostBuffer dst = make_buffer(kW, kH, false);
  describe_image(d.effect.clips["Source"].image, src);
  describe_image(d.effect.clips["Output"].image, dst);
  FakeProps args;
  put<double>(reinterpret_cast<OfxPropertySetHandle>(&args), kOfxPropTime, 0, 1.0);

  d.effect.params["lensFile"].text = "";  // no file chosen yet
  CHECK(call(d.plugin, kOfxImageEffectActionRender, &d.effect, &args) == kOfxStatFailed);
  d.effect.params["lensFile"].text = "/no/such/folder/lens.ofx.json";
  CHECK(call(d.plugin, kOfxImageEffectActionRender, &d.effect, &args) == kOfxStatFailed);

  const fs::path junk = fs::temp_directory_path() / "librecam_ofx_plugin_test" / "junk.json";
  std::ofstream(junk) << "{\"format\": \"something else\"}";
  d.effect.params["lensFile"].text = junk.string();
  CHECK(call(d.plugin, kOfxImageEffectActionRender, &d.effect, &args) == kOfxStatFailed);

  d.effect.params["lensFile"].text = write_lens_file().string();
  describe_image(d.effect.clips["Source"].image, src, kOfxBitDepthByte);  // not float
  CHECK(call(d.plugin, kOfxImageEffectActionRender, &d.effect, &args) == kOfxStatErrImageFormat);
  CHECK(call(d.plugin, kOfxActionDestroyInstance, &d.effect) == kOfxStatOK);
}

TEST_CASE("ofx plugin: nothing is called before the host is set", "[ofx_plugin]") {
  init_suites();
  OfxPlugin* plugin = OfxGetPlugin(0);
  REQUIRE(plugin != nullptr);
  FakeEffect effect;
  plugin->setHost(nullptr);
  CHECK(call(plugin, kOfxActionLoad, nullptr) != kOfxStatOK);
}
