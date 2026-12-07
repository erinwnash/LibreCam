#include "librecam/ml_plugin.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <fstream>

#include "librecam/output_guard.hpp"

using namespace librecam;  // NOLINT(google-build-using-namespace)
using nlohmann::json;
namespace fs = std::filesystem;

namespace {

json manifest() {
  return {{"protocol", 1},
          {"id", "test.head"},
          {"name", "Head test"},
          {"kind", "landmarks"},
          {"command", {"python3", "run.py"}},
          {"code_licence", "MIT"},
          {"model", {{"name", "face"}, {"licence", "Apache-2.0"}}},
          {"template_units", "cm"},
          {"landmarks",
           {{{"name", "nose"}, {"rigid", true}, {"template", {0, 0, 0}}},
            {{"name", "left_eye"}, {"rigid", true}, {"template", {-3, 3, -2}}},
            {{"name", "mouth"}, {"rigid", false}}}}};
}

fs::path scratch(const std::string& name) {
  const fs::path dir = fs::temp_directory_path() / ("librecam_ml_test_" + name);
  fs::remove_all(dir);
  fs::create_directories(dir);
  return dir;
}

}  // namespace

TEST_CASE("ml: licences are checked before a plugin is listed", "[ml]") {
  CHECK(check_licence("MIT").allowed);
  CHECK(check_licence("Apache-2.0 WITH LLVM-exception").allowed);
  CHECK(check_licence("(MIT OR GPL-3.0-only)").allowed);
  CHECK(check_licence("MIT AND BSD-3-Clause").allowed);
  CHECK_FALSE(check_licence("CC-BY-NC-4.0").allowed);
  CHECK_FALSE(check_licence("CC-BY-ND-4.0").allowed);
  CHECK_FALSE(check_licence("MIT AND CC-BY-NC-SA-4.0").allowed);
  CHECK_FALSE(check_licence("LicenseRef-Apple-ML-Research").allowed);
  CHECK_FALSE(check_licence("").allowed);
  CHECK_FALSE(check_licence("NOASSERTION").allowed);
  CHECK_FALSE(check_licence("GPL-3.0-only").allowed);  // not on the permissive list: reviewed by hand first
}

TEST_CASE("ml: a manifest is read, and refused for a bad licence or missing weights", "[ml]") {
  const fs::path dir = scratch("manifest");
  const auto ok = parse_ml_manifest(manifest(), dir);
  REQUIRE(ok.ok());
  CHECK(ok.value().landmarks.size() == 3);
  json nc = manifest();
  nc["model"]["licence"] = "CC-BY-NC-4.0";
  const auto refused = parse_ml_manifest(nc, dir);
  REQUIRE_FALSE(refused.ok());
  CHECK(refused.error().message.find("weights") != std::string::npos);
  json missing = manifest();
  missing["model"]["file"] = "models/face.onnx";
  CHECK_FALSE(parse_ml_manifest(missing, dir).ok());
  json escape = manifest();
  escape["model"]["file"] = "../face.onnx";
  CHECK_FALSE(parse_ml_manifest(escape, dir).ok());
  // With the file, its checksum is checked when given.
  fs::create_directories(dir / "models");
  std::ofstream(dir / "models" / "face.onnx") << "weights";
  missing["model"]["sha256"] = content_sha256("weights");
  CHECK(parse_ml_manifest(missing, dir).ok());
  missing["model"]["sha256"] = content_sha256("other");
  CHECK_FALSE(parse_ml_manifest(missing, dir).ok());
  json unnamespaced = manifest();
  unnamespaced["id"] = "head";
  CHECK_FALSE(parse_ml_manifest(unnamespaced, dir).ok());
  fs::remove_all(dir);
}

TEST_CASE("ml: discovery lists usable plugins and says why others are refused", "[ml]") {
  const fs::path root = scratch("discover");
  fs::create_directories(root / "good");
  std::ofstream(root / "good" / kMlManifestName) << manifest().dump();
  json nc = manifest();
  nc["code_licence"] = "CC-BY-NC-4.0";
  fs::create_directories(root / "bad");
  std::ofstream(root / "bad" / kMlManifestName) << nc.dump();
  fs::create_directories(root / "broken");
  std::ofstream(root / "broken" / kMlManifestName) << "{not json";
  const MlDiscovery found = discover_ml_plugins(root);
  REQUIRE(found.plugins.size() == 1);
  CHECK(found.plugins[0].id == "test.head");
  CHECK(found.refused.size() == 2);
  CHECK(discover_ml_plugins(root / "nowhere").plugins.empty());
  fs::remove_all(root);
}

TEST_CASE("ml: landmarks become estimated trackers and a template in scene units", "[ml]") {
  const MlPlugin plugin = parse_ml_manifest(manifest(), fs::temp_directory_path()).value();
  json frames = json::array();
  for (int f = 1; f <= 5; ++f) {
    frames.push_back({{"frame", f},
                      {"landmarks",
                       {{{"name", "nose"}, {"x", 100.0 + f}, {"y", 200.0}, {"confidence", 0.9}},
                        {{"name", "left_eye"}, {"x", 80.0}, {"y", 180.0}, {"confidence", f == 3 ? 0.2 : 0.9}},
                        {{"name", "mouth"}, {"x", 100.0}, {"y", 240.0}}}}});
  }
  const auto answer = parse_landmark_answer({{"protocol", 1}, {"frames", frames}}, plugin, 1920, 1080);
  REQUIRE(answer.ok());
  const auto trackers = landmark_trackers(answer.value(), plugin, 100, 2);
  REQUIRE(trackers.size() == 2);  // mouth is not rigid
  CHECK(trackers[0].id == 100);
  CHECK(trackers[0].point_group == 2);
  CHECK(trackers[0].samples().size() == 5);
  CHECK(trackers[1].samples().size() == 4);  // the low-confidence frame is left out
  const auto tmpl = landmark_template(plugin, "m");
  REQUIRE(tmpl.size() == 2);
  CHECK(tmpl.at("left_eye").x() == Catch::Approx(-0.03));
  // An answer naming a landmark it did not promise is refused.
  const json rogue = {{"protocol", 1}, {"frames", {{{"frame", 1}, {"landmarks", {{{"name", "ear"}, {"x", 1}, {"y", 1}}}}}}}};
  CHECK_FALSE(parse_landmark_answer(rogue, plugin, 1920, 1080).ok());
}
