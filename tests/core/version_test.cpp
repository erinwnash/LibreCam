#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <string>

#include "librecam/version.hpp"

TEST_CASE("version is non-empty and semantic", "[core][version]") {
  const std::string v{librecam::version()};
  REQUIRE_FALSE(v.empty());
  REQUIRE_THAT(v, Catch::Matchers::Matches(R"(\d+\.\d+\.\d+)"));
}
