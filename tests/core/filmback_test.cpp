// Unknown sensor / filmback estimation (S04 chunk 04G).

#include "librecam/filmback.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <string>
#include <type_traits>
#include <vector>

using namespace librecam;
using Catch::Approx;

namespace {

FilmbackHints hd() {
  FilmbackHints hints;
  hints.image_width = 1920;
  hints.image_height = 1080;
  return hints;
}

}  // namespace

TEST_CASE("filmback: a default or guessed value is estimated", "[core][filmback]") {
  CHECK(Filmback().state() == FilmbackState::kEstimated);
  CHECK(Filmback::estimated(24.0, 13.5, "guess").state() == FilmbackState::kEstimated);
  CHECK(Filmback::user(24.0, 13.5).state() == FilmbackState::kUser);
  CHECK(Filmback::known(24.0, 13.5, "database").state() == FilmbackState::kKnown);
  CHECK(std::string(to_string(FilmbackState::kUser)) == "user");
}

TEST_CASE("filmback: an estimate is never upgraded to known without evidence", "[core][filmback]") {
  const Filmback guess = Filmback::estimated(24.89, 14.0, "Super 35 (assumed)");
  // Refining the numbers keeps the state.
  const Filmback refined = guess.resized(25.1, 14.1);
  CHECK(refined.state() == FilmbackState::kEstimated);
  CHECK(refined.width_mm() == Approx(25.1));
  CHECK(refined.source() == guess.source());
  // A JSON round trip keeps it, and a file with no state reads as estimated.
  const Result<Filmback> round = filmback_from_json(filmback_to_json(guess));
  REQUIRE(round.ok());
  CHECK(round.value().state() == FilmbackState::kEstimated);
  const Result<Filmback> stateless =
      filmback_from_json(nlohmann::json{{"width_mm", 36.0}, {"height_mm", 24.0}});
  REQUIRE(stateless.ok());
  CHECK(stateless.value().state() == FilmbackState::kEstimated);
  // The state cannot be assigned; the only path to known is an explicit, justified confirmation.
  CHECK_FALSE(guess.confirmed_known("").ok());
  const Result<Filmback> confirmed = guess.confirmed_known("camera report, 2026-11-11");
  REQUIRE(confirmed.ok());
  CHECK(confirmed.value().state() == FilmbackState::kKnown);
  CHECK(confirmed.value().source() == "camera report, 2026-11-11");
  CHECK(guess.state() == FilmbackState::kEstimated);  // The original is untouched.
}

TEST_CASE("filmback: JSON always carries the state and rejects bad input", "[core][filmback]") {
  for (const Filmback& f : {Filmback::known(36.0, 24.0, "db"), Filmback::user(30.0, 20.0),
                            Filmback::estimated(24.0, 13.5, "guess"), Filmback()}) {
    const nlohmann::json j = filmback_to_json(f);
    REQUIRE(j.contains("state"));
    const Result<Filmback> back = filmback_from_json(j);
    REQUIRE(back.ok());
    CHECK(back.value().state() == f.state());
    CHECK(back.value().width_mm() == f.width_mm());
    CHECK(back.value().height_mm() == f.height_mm());
  }
  CHECK_FALSE(filmback_from_json(nlohmann::json::array()).ok());
  CHECK_FALSE(filmback_from_json(nlohmann::json{{"width_mm", 36.0}}).ok());
  CHECK_FALSE(filmback_from_json(
                  nlohmann::json{{"width_mm", 36.0}, {"height_mm", 24.0}, {"state", "certain"}})
                  .ok());
  CHECK_FALSE(parse_filmback_state("Known").ok());
}

TEST_CASE("filmback: with no metadata every candidate is an estimate", "[core][filmback]") {
  const Result<std::vector<FilmbackCandidate>> result = candidate_filmbacks(hd());
  REQUIRE(result.ok());
  const std::vector<FilmbackCandidate>& candidates = result.value();
  REQUIRE(candidates.size() >= 5);
  double previous = 1.0;
  for (const FilmbackCandidate& c : candidates) {
    CHECK(c.filmback.state() == FilmbackState::kEstimated);
    CHECK(c.score <= previous);
    CHECK(c.score > 0.0);
    CHECK_FALSE(c.reason.empty());
    CHECK(c.filmback.width_mm() / c.filmback.height_mm() == Approx(1920.0 / 1080.0));
    previous = c.score;
  }
  // 16:9 keeps the full width of a format that is less wide than the image.
  CHECK(candidates.front().filmback.width_mm() == Approx(36.0));
  CHECK(candidates.front().filmback.height_mm() == Approx(20.25));
}

TEST_CASE("filmback: metadata candidates outrank generic formats", "[core][filmback]") {
  SECTION("stated sensor size is known") {
    FilmbackHints hints = hd();
    hints.sensor_width_mm = 35.9;
    const auto result = candidate_filmbacks(hints);
    REQUIRE(result.ok());
    const FilmbackCandidate& best = result.value().front();
    CHECK(best.filmback.state() == FilmbackState::kKnown);
    CHECK(best.filmback.width_mm() == Approx(35.9));
    CHECK(best.filmback.height_mm() == Approx(35.9 * 1080.0 / 1920.0));
  }
  SECTION("35 mm equivalent focal gives an estimate") {
    FilmbackHints hints = hd();
    hints.image_width = 6000;
    hints.image_height = 4000;
    hints.focal_length_mm = 25.0;
    hints.focal_length_35mm_equivalent = 50.0;  // Crop factor 2.
    const auto result = candidate_filmbacks(hints);
    REQUIRE(result.ok());
    const FilmbackCandidate& best = result.value().front();
    CHECK(best.filmback.state() == FilmbackState::kEstimated);
    CHECK(best.filmback.width_mm() == Approx(18.0).epsilon(1e-3));
    CHECK(best.filmback.height_mm() == Approx(12.0).epsilon(1e-3));
  }
  SECTION("focal plane resolution gives an estimate") {
    FilmbackHints hints = hd();
    hints.focal_plane_pixels_per_mm = 80.0;
    const auto result = candidate_filmbacks(hints);
    REQUIRE(result.ok());
    CHECK(result.value().front().filmback.state() == FilmbackState::kEstimated);
    CHECK(result.value().front().filmback.width_mm() == Approx(24.0));
  }
}

TEST_CASE("filmback: bad hints are rejected", "[core][filmback]") {
  CHECK_FALSE(candidate_filmbacks(FilmbackHints{}).ok());
  FilmbackHints hints = hd();
  hints.sensor_width_mm = -1.0;
  CHECK_FALSE(candidate_filmbacks(hints).ok());
  hints = hd();
  hints.focal_length_mm = 0.0;
  CHECK_FALSE(candidate_filmbacks(hints).ok());
}

TEST_CASE("filmback: the width prior is tight when known and loose when estimated",
          "[core][filmback]") {
  const Result<Prior> known = filmback_width_prior(Filmback::known(36.0, 24.0, "db"));
  const Result<Prior> user = filmback_width_prior(Filmback::user(36.0, 24.0));
  const Result<Prior> guess = filmback_width_prior(Filmback::estimated(36.0, 24.0, "guess"));
  REQUIRE(known.ok());
  REQUIRE(user.ok());
  REQUIRE(guess.ok());
  CHECK(validate_prior(guess.value()).ok());
  CHECK(guess.value().provenance == Provenance::kEstimated);
  CHECK(known.value().provenance == Provenance::kMeasured);
  CHECK(known.value().value(0) == Approx(36.0));
  CHECK(known.value().covariance(0, 0) < user.value().covariance(0, 0));
  CHECK(user.value().covariance(0, 0) < guess.value().covariance(0, 0));
  CHECK_FALSE(filmback_width_prior(Filmback()).ok());
}
