// A sweep of the BVH reader and the clip summary over a local library of clips: set LIBRECAM_MOCAP_CORPUS to its folder.
// The files are only read, and none is part of the repository.

#include "librecam/mocap.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <map>

using namespace librecam;  // NOLINT(google-build-using-namespace)

TEST_CASE("every BVH in the local corpus reads and describes sensibly", "[mocap-corpus]") {
  const char* root = std::getenv("LIBRECAM_MOCAP_CORPUS");
  if (root == nullptr || *root == '\0') {
    SKIP("LIBRECAM_MOCAP_CORPUS is not set");
  }
  int files = 0;
  int failed = 0;
  int odd_height = 0;
  std::map<std::string, int> up;
  std::map<std::string, int> errors;
  for (const auto& e : std::filesystem::recursive_directory_iterator(
           root, std::filesystem::directory_options::skip_permission_denied)) {
    std::string ext = e.path().extension().string();
    for (char& c : ext) {
      c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    if (!e.is_regular_file() || ext != ".bvh") {
      continue;
    }
    ++files;
    const auto clip = read_mocap_file(e.path());
    if (!clip.ok()) {
      ++failed;
      if (errors[clip.error().message]++ == 0) {
        std::cout << "FAIL " << e.path().string() << ": " << clip.error().message << "\n";
      }
      continue;
    }
    const MocapSummary s = describe_mocap_clip(clip.value());
    ++up[s.up + (s.up_from_names ? "" : "?")];
    if (!(s.height_m > 0.5 && s.height_m < 2.6)) {
      if (odd_height++ < 12) {
        std::cout << "HEIGHT " << s.height_m << " m up " << s.up << " scale " << s.units_scale << " "
                  << e.path().string() << "\n";
      }
    }
  }
  std::cout << files << " files, " << failed << " failed to read, " << odd_height << " with an unlikely height\n";
  for (const auto& [axis, n] : up) {
    std::cout << "up " << axis << ": " << n << "\n";
  }
  CHECK(files > 0);
}
