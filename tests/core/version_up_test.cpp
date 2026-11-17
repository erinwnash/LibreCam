// Tests for librecam/version_up.hpp, which the app's File > Save Next Version uses. Registered in
// tests/CMakeLists.txt.
#include <catch2/catch_test_macros.hpp>

#include "librecam/version_up.hpp"

using librecam::next_version_name;

TEST_CASE("version up: the number after v or V goes up and keeps its padding", "[core][version_up]") {
  CHECK(next_version_name("shot_v1.json") == "shot_v2.json");
  CHECK(next_version_name("shot_v0001.json") == "shot_v0002.json");
  CHECK(next_version_name("shot_V009.json") == "shot_V010.json");
  CHECK(next_version_name("shot_v99.json") == "shot_v100.json");
  CHECK(next_version_name("shot_v0999.json") == "shot_v1000.json");
}

TEST_CASE("version up: the last version token wins, and other digits are left alone", "[core][version_up]") {
  CHECK(next_version_name("A001C001_v02_camA_v0007.json") == "A001C001_v02_camA_v0008.json");
  CHECK(next_version_name("shotTest004_camA.json") == "shotTest004_camA_v001.json");
  CHECK(next_version_name("v3_final.json") == "v4_final.json");
  CHECK(next_version_name("cover1.json") == "cover1_v001.json");  // "cover1" is not a version
}

TEST_CASE("version up: a name already taken is skipped", "[core][version_up]") {
  const auto taken = [](const std::string& name) { return name == "s_v2.json" || name == "s_v3.json"; };
  CHECK(next_version_name("s_v1.json", taken) == "s_v4.json");
}
