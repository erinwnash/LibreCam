// libFuzzer entry point (chunk 13I): feeds arbitrary bytes to the file loaders. Build with
// -DLIBRECAM_BUILD_FUZZ=ON using clang; it links with -fsanitize=fuzzer,address,undefined.
//   build/fuzz/librecam_loaders_fuzz corpus_dir -max_total_time=600
// The deterministic mutation test in loaders_fuzz_test.cpp is the part that runs in every build.

#include <cstddef>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <string>

#include "librecam/calib_profile.hpp"
#include "librecam/lens_profile.hpp"
#include "librecam/project.hpp"
#include "librecam/proxy.hpp"

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
  const std::string text(reinterpret_cast<const char*>(data), size);
  (void)librecam::parse_project(text);
  (void)librecam::parse_lens_profile(text);
  (void)librecam::parse_calibration_profile(text);
  const nlohmann::json j = nlohmann::json::parse(text, nullptr, false);
  if (!j.is_discarded()) {
    (void)librecam::ProxySpec::from_json(j);
  }
  return 0;
}
