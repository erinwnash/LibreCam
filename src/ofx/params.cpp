#include "params.hpp"

namespace librecam::ofx {

namespace {

constexpr int kDirectionRedistort = 1;

}  // namespace

OfxStatus define_params(const HostSuites& host, OfxImageEffectHandle effect) {
  OfxParamSetHandle set = nullptr;
  if (const OfxStatus s = host.effect->getParamSet(effect, &set); s != kOfxStatOK) {
    return s;
  }
  OfxPropertySetHandle props = nullptr;
  if (const OfxStatus s =
          host.parameter->paramDefine(set, kOfxParamTypeString, kParamLensFile, &props);
      s != kOfxStatOK) {
    return s;
  }
  host.property->propSetString(props, kOfxPropLabel, 0, "Lens file");
  host.property->propSetString(props, kOfxParamPropHint, 0,
                               "The lens.ofx.json written by the LibreCam lens export");
  host.property->propSetString(props, kOfxParamPropStringMode, 0, kOfxParamStringIsFilePath);
  host.property->propSetString(props, kOfxParamPropDefault, 0, "");

  if (const OfxStatus s =
          host.parameter->paramDefine(set, kOfxParamTypeChoice, kParamDirection, &props);
      s != kOfxStatOK) {
    return s;
  }
  host.property->propSetString(props, kOfxPropLabel, 0, "Direction");
  host.property->propSetString(props, kOfxParamPropChoiceOption, 0, "Remove lens (undistort)");
  host.property->propSetString(props, kOfxParamPropChoiceOption, 1, "Apply lens (redistort)");
  host.property->propSetInt(props, kOfxParamPropDefault, 0, 0);
  return kOfxStatOK;
}

OfxStatus fetch_params(const HostSuites& host, OfxImageEffectHandle effect, ParamHandles* out) {
  OfxParamSetHandle set = nullptr;
  if (const OfxStatus s = host.effect->getParamSet(effect, &set); s != kOfxStatOK) {
    return s;
  }
  if (const OfxStatus s =
          host.parameter->paramGetHandle(set, kParamLensFile, &out->lens_file, nullptr);
      s != kOfxStatOK) {
    return s;
  }
  return host.parameter->paramGetHandle(set, kParamDirection, &out->direction, nullptr);
}

OfxStatus read_params(const HostSuites& host, const ParamHandles& handles, double time,
                      ParamValues* out) {
  char* path = nullptr;
  if (const OfxStatus s = host.parameter->paramGetValueAtTime(handles.lens_file, time, &path);
      s != kOfxStatOK) {
    return s;
  }
  out->lens_file = path != nullptr ? path : "";
  int direction = 0;
  if (const OfxStatus s = host.parameter->paramGetValueAtTime(handles.direction, time, &direction);
      s != kOfxStatOK) {
    return s;
  }
  out->direction = direction == kDirectionRedistort ? Direction::kRedistort : Direction::kUndistort;
  return kOfxStatOK;
}

}  // namespace librecam::ofx
