#pragma once

// The plugin's parameters and how it reads them from a host (chunk 15D). Private to the plugin.
//
//   "lensFile"   string, a file path: the lens.ofx.json written by the lens exporter
//   "direction"  choice: 0 removes the lens (undistort), 1 puts it back (redistort)

#include <ofxCore.h>
#include <ofxImageEffect.h>
#include <ofxParam.h>
#include <ofxProperty.h>

#include <string>

#include "render.hpp"

namespace librecam::ofx {

inline constexpr const char* kParamLensFile = "lensFile";
inline constexpr const char* kParamDirection = "direction";

/// The suites the host gave us. Valid from the load action until the plugin is unloaded.
struct HostSuites {
  const OfxPropertySuiteV1* property = nullptr;
  const OfxParameterSuiteV1* parameter = nullptr;
  const OfxImageEffectSuiteV1* effect = nullptr;
};

struct ParamHandles {
  OfxParamHandle lens_file = nullptr;
  OfxParamHandle direction = nullptr;
};

struct ParamValues {
  std::string lens_file;
  Direction direction = Direction::kUndistort;
};

/// Defines the parameters. Call inside the describe-in-context action.
[[nodiscard]] OfxStatus define_params(const HostSuites& host, OfxImageEffectHandle effect);

/// Looks the parameters up on an instance. Call inside the create-instance action.
[[nodiscard]] OfxStatus fetch_params(const HostSuites& host, OfxImageEffectHandle effect,
                                     ParamHandles* out);

/// The values at `time`. Fails for a handle the host rejects.
[[nodiscard]] OfxStatus read_params(const HostSuites& host, const ParamHandles& handles,
                                    double time, ParamValues* out);

}  // namespace librecam::ofx
