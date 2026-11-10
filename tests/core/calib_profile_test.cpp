// Shareable calibration profile and its anonymiser (S04 chunk 04O).

#include "librecam/calib_profile.hpp"

#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <nlohmann/json.hpp>
#include <string>

using namespace librecam;

namespace {

CalibrationProfile sample() {
  CalibrationProfile p;
  p.lens_maker = "Acme";
  p.lens_model = "Prime 35";
  p.lens_mount = "PL";
  p.lens_serial = "SN-0042-XK";
  p.focal_mm = 35.0;
  p.focus_m = 2.5;
  p.aperture = 2.8;
  p.squeeze = 1.0;
  p.camera_body = "Acme One";
  p.filmback_width_mm = 24.0;
  p.filmback_height_mm = 13.5;
  p.profile.model_id = "brown_conrady";
  p.profile.parameters = {-0.05, 0.01, 0.0, 0.0};
  p.profile.provenance = Provenance::kMeasured;
  p.profile.extra["exported_from"] = "/home/jdoe/calib/session.lcproj";
  p.created = "2026-11-11T09:30:12Z";
  p.author = "jdoe";
  p.host = "render-node-17";
  p.software = "LibreCam 0.0.1";
  p.source_files = {"/mnt/shows/secret_show/plates/grid_0001.exr",
                    "C:\\Users\\jdoe\\Desktop\\grid_0002.exr"};
  p.notes =
      "Shot by JDoe on render-node-17 at f/2.8, 1/3 stop under. Grid from "
      "/mnt/shows/secret_show/plates and C:\\Users\\jdoe\\Desktop\\grid.exr "
      "(see \\\\fileserver\\share\\calib, ~/calib/notes.txt, ./local/grid.exr).";
  p.extra["studio"] = {{"project", "secret_show"}, {"machine", "render-node-17"}};
  p.extra["capture"] = {{"ip", "10.0.0.17"}};
  return p;
}

bool has(const std::string& text, const std::string& needle) {
  return text.find(needle) != std::string::npos;
}

}  // namespace

TEST_CASE("calib_profile: round trip keeps every field, known or not", "[core][calib_profile]") {
  const CalibrationProfile original = sample();
  const std::string text = serialize_calibration_profile(original);
  const auto parsed = parse_calibration_profile(text);
  REQUIRE(parsed.ok());
  const CalibrationProfile& p = parsed.value();
  CHECK(p.lens_serial == original.lens_serial);
  CHECK(p.focus_m == original.focus_m);
  CHECK(p.filmback_height_mm == original.filmback_height_mm);
  CHECK(p.profile.parameters == original.profile.parameters);
  CHECK(p.profile.provenance == Provenance::kMeasured);
  CHECK(p.source_files == original.source_files);
  CHECK(p.notes == original.notes);
  CHECK_FALSE(p.anonymised);
  CHECK(p.extra["studio"]["project"] == "secret_show");
  CHECK(p.extra["capture"]["ip"] == "10.0.0.17");
  CHECK(serialize_calibration_profile(p) == text);

  const std::filesystem::path file =
      std::filesystem::temp_directory_path() / "librecam_calib_profile_test.json";
  REQUIRE(save_calibration_profile(file, original).ok());
  const auto loaded = load_calibration_profile(file);
  std::filesystem::remove(file);
  REQUIRE(loaded.ok());
  CHECK(serialize_calibration_profile(loaded.value()) == text);
}

TEST_CASE("calib_profile: anonymiser leaves no path, host, user or time", "[core][calib_profile]") {
  const CalibrationProfile original = sample();
  const CalibrationProfile clean = anonymise(original);
  const std::string text = serialize_calibration_profile(clean);
  INFO(text);

  for (const char* leak :
       {"jdoe",    "JDoe",    "render-node-17", "secret_show", "/home",   "/mnt",
        "C:\\\\",  "Users",   "fileserver",     "~/",          "./local", "2026-11-11",
        "09:30",   "SN-0042", "10.0.0.17",      ".exr",        ".lcproj", "source_files",
        "created", "author",  "host",           "serial"}) {
    INFO("leak: " << leak);
    CHECK_FALSE(has(text, leak));
  }
  // No path separator survives anywhere except the fractions in the notes.
  const nlohmann::json j = nlohmann::json::parse(text);
  CHECK_FALSE(has(text, "\\\\"));
  CHECK(j["notes"].get<std::string>() ==
        "Shot by [removed] on [removed] at f/2.8, 1/3 stop under. Grid from [removed] and "
        "[removed] (see [removed] [removed] [removed]");

  // The optics survive untouched and the copy says what it is.
  CHECK(clean.anonymised);
  CHECK(j["anonymised"] == true);
  CHECK(clean.lens_maker == "Acme");
  CHECK(clean.lens_model == "Prime 35");
  CHECK(clean.focal_mm == original.focal_mm);
  CHECK(clean.camera_body == "Acme One");
  CHECK(clean.profile.parameters == original.profile.parameters);
  CHECK(clean.profile.provenance == Provenance::kMeasured);
  CHECK(clean.software == "LibreCam 0.0.1");

  // Opt-in: the original is untouched, and anonymising twice changes nothing.
  CHECK(original.author == "jdoe");
  CHECK(serialize_calibration_profile(anonymise(clean)) == text);
  REQUIRE(parse_calibration_profile(text).ok());
}

TEST_CASE("calib_profile: rejects malformed input", "[core][calib_profile]") {
  CHECK_FALSE(parse_calibration_profile("not json").ok());
  CHECK_FALSE(parse_calibration_profile(R"({"profile": {}})").ok());
  nlohmann::json j = nlohmann::json::parse(serialize_calibration_profile(sample()));
  j["schema_version"] = "1.0";
  CHECK_FALSE(parse_calibration_profile(j.dump()).ok());
  j["schema_version"] = "0.1";
  j["squeeze"] = -2.0;
  CHECK_FALSE(parse_calibration_profile(j.dump()).ok());
  j["squeeze"] = 2.0;
  j["capture"]["source_files"] = "one.exr";
  CHECK_FALSE(parse_calibration_profile(j.dump()).ok());
  j["capture"].erase("source_files");
  j.erase("profile");
  CHECK_FALSE(parse_calibration_profile(j.dump()).ok());
}
