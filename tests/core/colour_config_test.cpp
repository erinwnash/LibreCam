// The shared colour configuration: camera encodings are present and Cineon decodes correctly.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <string>

#include "librecam/colour_config.hpp"

namespace {

namespace OCIO = OCIO_NAMESPACE;

bool has_space_containing(const OCIO::ConstConfigRcPtr& config, const std::string& needle) {
  for (int i = 0; i < config->getNumColorSpaces(); ++i) {
    if (std::string(config->getColorSpaceNameByIndex(i)).find(needle) != std::string::npos) {
      return true;
    }
  }
  return false;
}

}  // namespace

TEST_CASE("colour_config: the common camera encodings are offered", "[colour]") {
  const OCIO::ConstConfigRcPtr config = librecam::colour_config();
  REQUIRE(config != nullptr);
  CHECK(has_space_containing(config, "LogC"));       // ARRI Alexa
  CHECK(has_space_containing(config, "Log3G10"));    // RED
  CHECK(has_space_containing(config, "S-Log3"));     // Sony (Venice)
  CHECK(has_space_containing(config, "V-Log"));      // Panasonic
  CHECK(has_space_containing(config, "sRGB"));
  CHECK(config->getColorSpace("Cineon") != nullptr);
}

TEST_CASE("colour_config: Cineon decodes to the published curve", "[colour]") {
  const OCIO::ConstConfigRcPtr config = librecam::colour_config();
  const OCIO::ConstCPUProcessorRcPtr cpu =
      config->getProcessor("Cineon", "Linear Rec.709 (sRGB)")->getDefaultCPUProcessor();

  const auto decode = [&](double code) {
    float rgb[3] = {static_cast<float>(code / 1023.0), static_cast<float>(code / 1023.0),
                    static_cast<float>(code / 1023.0)};
    cpu->applyRGB(rgb);
    return static_cast<double>(rgb[1]);
  };
  const double offset = std::pow(10.0, (95.0 - 685.0) * 0.002 / 0.6);
  const auto reference = [&](double code) {
    return (std::pow(10.0, (code - 685.0) * 0.002 / 0.6) - offset) / (1.0 - offset);
  };

  CHECK(decode(685.0) == Catch::Approx(1.0).margin(1e-4));  // diffuse white
  CHECK(decode(95.0) == Catch::Approx(0.0).margin(1e-5));   // black
  for (const double code : {200.0, 400.0, 500.0, 600.0, 800.0}) {
    CHECK(decode(code) == Catch::Approx(reference(code)).epsilon(1e-3).margin(1e-5));
  }
}
