#include "librecam/colour_config.hpp"

#include <cmath>
#include <string>

namespace librecam {

namespace {

namespace OCIO = OCIO_NAMESPACE;

OCIO::ConstConfigRcPtr base_config() {
  try {
    return OCIO::Config::CreateFromBuiltinConfig("ocio://studio-config-latest");
  } catch (const OCIO::Exception&) {
    return OCIO::Config::CreateFromBuiltinConfig("ocio://default");
  }
}

// Cineon: linear = (10^((code - 685) * 0.002 / 0.6) - offset) / (1 - offset), with
// offset = 10^((95 - 685) * 0.002 / 0.6), on codes normalised by 1023. The gamut is not defined by
// the format; scans are taken as Rec.709 primaries, the usual practice.
OCIO::ConstConfigRcPtr with_cineon(const OCIO::ConstConfigRcPtr& base) {
  const char* const kLinear709 = "Linear Rec.709 (sRGB)";
  const char* const kReference = "ACES2065-1";
  if (base->getColorSpace(std::string(kCineonSpace).c_str()) != nullptr ||
      base->getColorSpace(kLinear709) == nullptr || base->getColorSpace(kReference) == nullptr) {
    return base;
  }
  constexpr double kCodeMax = 1023.0;
  const double offset = std::pow(10.0, (95.0 - 685.0) * 0.002 / 0.6);
  const double slope = 0.6 / (0.002 * kCodeMax);

  OCIO::LogAffineTransformRcPtr log = OCIO::LogAffineTransform::Create();
  log->setBase(10.0);
  const double log_slope[3] = {slope, slope, slope};
  const double log_offset[3] = {685.0 / kCodeMax, 685.0 / kCodeMax, 685.0 / kCodeMax};
  const double lin_slope[3] = {1.0 - offset, 1.0 - offset, 1.0 - offset};
  const double lin_offset[3] = {offset, offset, offset};
  log->setLogSideSlopeValue(log_slope);
  log->setLogSideOffsetValue(log_offset);
  log->setLinSideSlopeValue(lin_slope);
  log->setLinSideOffsetValue(lin_offset);
  log->setDirection(OCIO::TRANSFORM_DIR_INVERSE);  // forward is lin to log; this is log to lin

  OCIO::ColorSpaceTransformRcPtr gamut = OCIO::ColorSpaceTransform::Create();
  gamut->setSrc(kLinear709);
  gamut->setDst(kReference);

  OCIO::GroupTransformRcPtr to_reference = OCIO::GroupTransform::Create();
  to_reference->appendTransform(log);
  to_reference->appendTransform(gamut);

  OCIO::ColorSpaceRcPtr space = OCIO::ColorSpace::Create();
  space->setName(std::string(kCineonSpace).c_str());
  space->setFamily("Film Scan");
  space->setEncoding("log");
  space->setDescription("Kodak Cineon 10-bit printing density log; Rec.709 primaries assumed.");
  space->setTransform(to_reference, OCIO::COLORSPACE_DIR_TO_REFERENCE);

  OCIO::ConfigRcPtr edited = base->createEditableCopy();
  edited->addColorSpace(space);
  try {
    edited->validate();
  } catch (const OCIO::Exception&) {
    return base;  // a config that does not validate is worse than one without Cineon
  }
  return edited;
}

}  // namespace

OCIO::ConstConfigRcPtr colour_config() {
  static const OCIO::ConstConfigRcPtr config = with_cineon(base_config());
  return config;
}

}  // namespace librecam
