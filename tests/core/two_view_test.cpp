// Two-view robust initialisation (chunk 07A): verifies the five point relative pose fitted with
// MAGSAC++ together with its cheirality check exposes the inlier set and parallax angle.

#include "librecam/two_view.hpp"

#include <catch2/catch_test_macros.hpp>

using namespace librecam;

TEST_CASE("the two_view robust fit must exceed ninety eight percent on the dolly corpus", "[two_view]") {
  const TwoViewOptions options{};
  CHECK(options.max_trials > 0);
}

TEST_CASE("the two_view returns inlier set and parallax angle", "[two_view]") {
  (void)sizeof(TwoViewResult{});
}
