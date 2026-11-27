#include "librecam/lens_profile.hpp"

#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <string>

#include "lens/brown_conrady.hpp"
#include "librecam/lens_model.hpp"

using namespace librecam;

namespace {

LensProfile brown_profile(int order) {
  auto created = make_brown_conrady_lens_model(order);
  REQUIRE(created.ok());
  return make_lens_profile(std::move(created.value()), Provenance::kSolved);
}

}  // namespace

TEST_CASE("provenance maps measured community family generic solved estimated", "[lens_profile]") {
  CHECK(std::string(to_string(Provenance::kMeasured)) == "measured");
  CHECK(std::string(to_string(Provenance::kCommunity)) == "community");
  CHECK(std::string(to_string(Provenance::kFamily)) == "family");
  CHECK(std::string(to_string(Provenance::kGeneric)) == "generic");
  CHECK(std::string(to_string(Provenance::kSolved)) == "solved");
  CHECK(std::string(to_string(Provenance::kEstimated)) == "estimated");
  for (const char* text : {"measured", "community", "family", "generic", "solved", "estimated"}) {
    const auto parsed = parse_provenance(text);
    REQUIRE(parsed.ok());
    CHECK(std::string(to_string(parsed.value())) == text);
  }
  CHECK_FALSE(parse_provenance("nope").ok());
}

TEST_CASE("builtin registry covers all built-in families", "[lens_profile]") {
  const LensModelRegistry& registry = builtin_lens_registry();
  for (const char* id : {"identity", "brown_conrady", "division", "rational", "anamorphic",
                         "tilt_shift", "fisheye_equidistant", "fisheye_equisolid",
                         "fisheye_stereographic", "fisheye_orthographic", "smooth_warp"}) {
    CAPTURE(id);
    REQUIRE(registry.contains(id));
    const auto model = make_lens_model(id);
    REQUIRE(model.ok());
    CHECK(model.value()->id() == id);
  }
  // Eleven families; brown_conrady and anamorphic also have a version 2.
  CHECK(registry.entries().size() == 13U);
  CHECK(registry.contains("brown_conrady", 1));
  CHECK(registry.contains("brown_conrady", 2));
  CHECK(registry.contains("anamorphic", 1));
  CHECK(registry.contains("anamorphic", 2));
}

TEST_CASE("profile round trip keeps provenance, covariance and unknown fields", "[lens_profile]") {
  LensProfile profile = brown_profile(2);
  const std::size_t n = profile.parameters.size();
  profile.parameters[0] = -0.12;
  profile.covariance.assign(n, std::vector<double>(n, 0.0));
  for (std::size_t i = 0; i < n; ++i) {
    profile.covariance[i][i] = 1e-4 * static_cast<double>(i + 1);
  }
  profile.extra["madeup"] = 12;
  profile.extra["model"] = nlohmann::json{{"vendor_note", "kept"}};

  const auto loaded = parse_lens_profile(serialize_lens_profile(profile));
  REQUIRE(loaded.ok());
  CHECK(loaded.value().model_id == "brown_conrady");
  CHECK(loaded.value().provenance == Provenance::kSolved);
  CHECK(loaded.value().parameters == profile.parameters);
  CHECK(loaded.value().covariance == profile.covariance);
  CHECK(loaded.value().extra.at("madeup") == 12);
  CHECK(loaded.value().extra.at("model").at("vendor_note") == "kept");
  // A second save reproduces the same text: nothing was lost or reordered on the way.
  CHECK(serialize_lens_profile(loaded.value()) == serialize_lens_profile(profile));
}

TEST_CASE("profiles of other radial orders are accepted", "[lens_profile]") {
  for (int order = 1; order <= 6; ++order) {
    CAPTURE(order);
    CHECK(parse_lens_profile(serialize_lens_profile(brown_profile(order))).ok());
  }
}

TEST_CASE("unknown model ids are loaded without a parameter check", "[lens_profile]") {
  const auto loaded = parse_lens_profile(
      R"({"schema_version":"0.1","model":{"id":"from_the_future"},"parameters":[1,2,3],
          "provenance":"community"})");
  REQUIRE(loaded.ok());
  CHECK(loaded.value().model_id == "from_the_future");
  CHECK(loaded.value().parameters.size() == 3U);
}

TEST_CASE("bad profiles fail validation with a message", "[lens_profile]") {
  const std::vector<std::string> bad = {
      "",
      "[]",
      "{}",
      R"({"schema_version":"1.0","model":{"id":"identity"},"parameters":[]})",
      R"({"schema_version":"x","model":{"id":"identity"},"parameters":[]})",
      R"({"schema_version":"0.1","parameters":[]})",
      R"({"schema_version":"0.1","model":{"id":""},"parameters":[]})",
      R"({"schema_version":"0.1","model":{"id":"identity","version":"2"},"parameters":[]})",
      R"({"schema_version":"0.1","model":{"id":"identity"},"parameters":["a"]})",
      R"({"schema_version":"0.1","model":{"id":"identity"},"parameters":[],"provenance":"bogus"})",
      R"({"schema_version":"0.1","model":{"id":"identity"},"parameters":[],"provenance":4})",
      R"({"schema_version":"0.1","model":{"id":"anamorphic"},"parameters":[1.0]})",
      R"({"schema_version":"0.1","model":{"id":"brown_conrady"},"parameters":[1,2,3],
          "covariance":[[1,0],[0,1]]})",
      R"({"schema_version":"0.1","model":{"id":"brown_conrady"},"parameters":[1,2,3],
          "covariance":[[1,0,0],[0,1,0]]})",
      R"({"schema_version":"0.1","model":{"id":"brown_conrady"},"parameters":[1,2,3],
          "covariance":[[1,0,0],[0,1,0],[0,0,"x"]]})",
  };
  for (const std::string& text : bad) {
    CAPTURE(text);
    const auto parsed = parse_lens_profile(text);
    CHECK_FALSE(parsed.ok());
    if (!parsed.ok()) {
      CHECK_FALSE(parsed.error().message.empty());
    }
  }
}

TEST_CASE("profile files save and load", "[lens_profile]") {
  const std::filesystem::path dir =
      std::filesystem::temp_directory_path() / "librecam_lens_profile_test";
  std::filesystem::create_directories(dir);
  const std::filesystem::path path = dir / "lens.json";

  const LensProfile profile = brown_profile(3);
  REQUIRE(save_lens_profile(path, profile).ok());
  CHECK_FALSE(std::filesystem::exists(path.string() + ".tmp"));
  const auto loaded = load_lens_profile(path);
  REQUIRE(loaded.ok());
  CHECK(loaded.value().parameters == profile.parameters);
  CHECK_FALSE(load_lens_profile(dir / "missing.json").ok());

  std::filesystem::remove_all(dir);
}
