#include "lens/db_browser.hpp"

#include <atomic>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "librecam/lens_profile.hpp"

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;
namespace fs = std::filesystem;

namespace {

// A name no other test, and no other process running tests at the same time, shares: the tests run in
// parallel and each rebuilds and removes its directory.
std::string unique_suffix() {
  static std::atomic<int> counter{0};
  return std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "_" +
         std::to_string(counter.fetch_add(1));
}

struct TempDir {
  fs::path path;
  explicit TempDir(const std::string& name)
      : path(fs::temp_directory_path() / ("librecam_db_browser_" + name + "_" + unique_suffix())) {
    std::error_code ec;
    fs::remove_all(path, ec);
    fs::create_directories(path);
  }
  TempDir(const TempDir&) = delete;
  TempDir& operator=(const TempDir&) = delete;
  ~TempDir() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
};

void write(const fs::path& path, const std::string& text) {
  fs::create_directories(path.parent_path());
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  out << text;
}

const char* const kSensors = R"(schema_version: "0.1"
records:
  - id: acme-one
    maker: Acme
    model: One Mk II
    kind: cine
    sensor:
      active_area_mm: {width: 24.0, height: 12.0}
      photosite_pitch_um: 6.0
      resolution: {width: 4000, height: 2000}
      shutter: rolling
    modes:
      - name: full
        resolution: {width: 4000, height: 2000}
        filmback_mm: {width: 24.0, height: 12.0}
      - name: crop
        resolution: {width: 3000, height: 1500}
        filmback_mm: {width: 18.0, height: 9.0}
    estimated_fields:
      - modes.crop.filmback_mm
    sources: ["https://example.org/one"]
  - id: acme-pocket
    maker: Acme
    model: Pocket
    kind: phone
    sensor:
      active_area_mm: {width: 8.0, height: 6.0}
      photosite_pitch_um: 2.0
      resolution: {width: 4000, height: 3000}
      shutter: rolling
    sources: ["https://example.org/pocket"]
)";

const char* const kLenses = R"(schema_version: "0.1"
records:
  - id: acme-zoom
    maker: Acme
    model: Zoom 24-70
    mount: PL
    focal_length_mm: {min: 24.0, max: 70.0}
    distortion:
      model: {id: brown_conrady, version: 1}
      samples:
        - at: {focal_mm: 24.0}
          parameters: [-0.10, 0.02, 0.0, 0.0]
          sigma: [0.02, 0.01, 0.001, 0.001]
        - at: {focal_mm: 70.0}
          parameters: [0.01, 0.0, 0.0, 0.0]
          sigma: [0.01, 0.01, 0.001, 0.001]
    provenance: measured
    licence: CC0-1.0
    sources: ["https://example.org/zoom"]
  - id: acme-generic
    maker: Acme
    model: Generic 50
    mount: EF
    focal_length_mm: {min: 50.0, max: 50.0}
    provenance: generic
    licence: CC0-1.0
    sources: ["https://example.org/generic"]
)";

struct Fixture {
  TempDir dir{"fixture"};
  std::vector<fs::path> dirs;
  Fixture() {
    write(dir.path / "sensors" / "a.yaml", kSensors);
    write(dir.path / "lenses" / "a.yaml", kLenses);
    dirs = {dir.path / "sensors", dir.path / "lenses"};
  }
  DbBrowserModel open() const {
    auto browser = DbBrowserModel::open(dir.path / "cache.sqlite", dirs);
    REQUIRE(browser.ok());
    return std::move(browser.value());
  }
};

CalibrationProfile identified_profile() {
  CalibrationProfile p;
  p.lens_maker = "Acme";
  p.lens_model = "Prime 35";
  p.lens_serial = "SN-0042";
  p.author = "Someone";
  p.host = "workstation-7";
  p.created = "2026-11-13T10:00:00Z";
  p.source_files = {"/home/someone/shots/plate.0001.exr"};
  p.notes = "Shot at /home/someone/shots by Someone on workstation-7.";
  p.focal_mm = 35.0;
  p.profile.model_id = "brown_conrady";
  p.profile.parameters = {-0.05, 0.0, 0.0, 0.0};
  return p;
}

}  // namespace

TEST_CASE("db_browser: search lists records with a confidence each", "[db_browser]") {
  const Fixture f;
  const DbBrowserModel browser = f.open();
  CHECK(browser.report().files_scanned == 2);

  const auto all = browser.search(DbQuery{});
  REQUIRE(all.ok());
  CHECK(all.value().size() == 4);
  const auto zoom = browser.search(DbQuery{.kind = "lens", .name = "zoom"});
  REQUIRE(zoom.ok());
  REQUIRE(zoom.value().size() == 1);
  CHECK(zoom.value()[0].id == "acme-zoom");
  CHECK(zoom.value()[0].mount == "PL");
  CHECK(zoom.value()[0].can_apply);
  CHECK_FALSE(zoom.value()[0].summary.empty());

  const auto generic = browser.search(DbQuery{.kind = "lens", .name = "generic"});
  REQUIRE(generic.ok());
  CHECK_FALSE(generic.value()[0].can_apply);  // nothing to apply
}

TEST_CASE("db_browser: no entry is ever shown as exact", "[db_browser]") {
  const Fixture f;
  const DbBrowserModel browser = f.open();
  const auto all = browser.search(DbQuery{});
  REQUIRE(all.ok());
  for (const BrowserRow& row : all.value()) {
    INFO(row.id);
    CHECK(row.confidence.value > 0.0);
    CHECK(row.confidence.value <= kMaxRecordConfidence);
    CHECK_FALSE(row.confidence.label.empty());
    CHECK_FALSE(row.confidence.caveat.empty());
    CHECK(row.confidence.label.find("exact") == std::string::npos);
    CHECK(row.confidence.caveat.find("not") != std::string::npos);
  }
}

TEST_CASE("db_browser: confidence follows provenance and estimated fields", "[db_browser]") {
  const Fixture f;
  const DbBrowserModel browser = f.open();
  const auto lens = [&](const char* name) {
    return browser.search(DbQuery{.kind = "lens", .name = name}).value().at(0).confidence;
  };
  const RecordConfidence measured = lens("zoom");
  const RecordConfidence generic = lens("generic");
  CHECK(measured.value > generic.value);
  CHECK(measured.level == ConfidenceLevel::kHigh);
  CHECK(generic.level == ConfidenceLevel::kLow);

  const auto sensors = browser.search(DbQuery{.kind = "sensor"}).value();
  // The one with estimated fields is trusted less than the one without.
  double with_estimates = 0.0;
  double without = 0.0;
  for (const BrowserRow& r : sensors) {
    (r.id == "acme-one" ? with_estimates : without) = r.confidence.value;
  }
  CHECK(with_estimates < without);
}

TEST_CASE("db_browser: applying a lens record gives a soft prior", "[db_browser]") {
  const Fixture f;
  const DbBrowserModel browser = f.open();

  const auto at24 = browser.lens_prior("acme-zoom", 24.0);
  REQUIRE(at24.ok());
  const Prior& p = at24.value();
  REQUIRE(p.value.size() == 4);
  CHECK(p.value[0] == Approx(-0.10));
  CHECK(p.provenance == Provenance::kMeasured);
  CHECK(p.confidence <= kMaxRecordConfidence);
  CHECK(validate_prior(p).ok());
  CHECK(p.covariance(0, 0) == Approx(0.02 * 0.02));  // exactly at a sample: sigma as recorded

  // Between samples the nearest is used and the uncertainty grows with the distance.
  const auto at30 = browser.lens_prior("acme-zoom", 30.0);
  REQUIRE(at30.ok());
  CHECK(at30.value().value[0] == Approx(-0.10));
  CHECK(at30.value().covariance(0, 0) > p.covariance(0, 0));

  CHECK_FALSE(browser.lens_prior("acme-generic", 50.0).ok());  // no samples
  CHECK_FALSE(browser.lens_prior("ghost", 50.0).ok());
  CHECK_FALSE(browser.lens_prior("acme-zoom", -1.0).ok());
}

TEST_CASE("db_browser: a lens record becomes a starting lens with widened sigma", "[db_browser]") {
  const Fixture f;
  const DbBrowserModel browser = f.open();
  const auto lens = browser.lens_from_record("acme-zoom", 24.0);
  REQUIRE(lens.ok());
  CHECK(lens.value().model == "brown_conrady");
  REQUIRE(lens.value().parameters.size() == 4);
  CHECK(lens.value().parameters[0] == Approx(-0.10));
  // Confidence is below 1, so the sigma is wider than the record's own 0.02.
  CHECK(lens.value().sigma[0] > 0.02);
  CHECK(lens.value().confidence <= kMaxRecordConfidence);
  CHECK_FALSE(browser.lens_from_record("acme-generic", 50.0).ok());
}

TEST_CASE("db_browser: sensor modes keep estimated filmbacks estimated", "[db_browser]") {
  const Fixture f;
  const DbBrowserModel browser = f.open();
  const auto choices = browser.filmback_choices("acme-one");
  REQUIRE(choices.ok());
  REQUIRE(choices.value().size() == 3);  // full, crop, custom
  CHECK(choices.value()[0].name == "full");
  CHECK(choices.value()[0].filmback.state() == FilmbackState::kKnown);
  CHECK(choices.value()[0].width_px == 4000);
  CHECK(choices.value()[1].filmback.state() == FilmbackState::kEstimated);
  CHECK(choices.value()[1].filmback.width_mm() == 18.0);
  CHECK(choices.value().back().custom);

  // A sensor with no modes offers its whole area, then custom.
  const auto pocket = browser.filmback_choices("acme-pocket");
  REQUIRE(pocket.ok());
  REQUIRE(pocket.value().size() == 2);
  CHECK(pocket.value()[0].filmback.width_mm() == 8.0);
  CHECK_FALSE(browser.filmback_choices("ghost").ok());
}

TEST_CASE("db_browser: a custom filmback is always available", "[db_browser]") {
  // Even with no database files at all.
  const TempDir dir("empty");
  const auto browser = DbBrowserModel::open(dir.path / "cache.sqlite", {dir.path / "missing"});
  REQUIRE(browser.ok());
  CHECK(browser.value().search(DbQuery{}).value().empty());
  const auto choices = browser.value().filmback_choices("");
  REQUIRE(choices.ok());
  REQUIRE(choices.value().size() == 1);
  CHECK(choices.value()[0].custom);
  CHECK(choices.value()[0].name == "Custom");

  const auto custom = DbBrowserModel::custom_filmback(36.0, 24.0, 6000, 4000);
  REQUIRE(custom.ok());
  CHECK(custom.value().filmback.state() == FilmbackState::kUser);
  CHECK(custom.value().filmback.width_mm() == 36.0);
  CHECK_FALSE(DbBrowserModel::custom_filmback(0.0, 24.0).ok());
  CHECK_FALSE(DbBrowserModel::custom_filmback(36.0, -1.0).ok());
}

TEST_CASE("db_browser: a bad file is reported and does not block the rest", "[db_browser]") {
  Fixture f;
  write(f.dir.path / "lenses" / "broken.yaml", "records: [this is: not: valid");
  const DbBrowserModel browser = f.open();
  CHECK_FALSE(browser.report().warnings.empty());
  CHECK(browser.search(DbQuery{.kind = "lens"}).value().size() == 2);
}

TEST_CASE("db_browser: saving a profile never overwrites an earlier one", "[db_browser]") {
  const TempDir dir("save");
  const CalibrationProfile profile = identified_profile();
  const auto first = DbBrowserModel::save_profile(profile, dir.path / "profiles");
  const auto second = DbBrowserModel::save_profile(profile, dir.path / "profiles");
  REQUIRE(first.ok());
  REQUIRE(second.ok());
  CHECK(first.value() != second.value());
  CHECK(first.value().filename().string().find("acme") != std::string::npos);
  CHECK(first.value().filename().string().find(' ') == std::string::npos);
  const auto back = load_calibration_profile(first.value());
  REQUIRE(back.ok());
  CHECK(back.value().lens_serial == "SN-0042");  // your own copy keeps everything
  CHECK(back.value().profile.parameters.size() == 4);
}

TEST_CASE("db_browser: export for submission strips identifying fields", "[db_browser]") {
  const TempDir dir("export");
  const CalibrationProfile profile = identified_profile();

  const std::vector<std::string> preview = DbBrowserModel::anonymisation_preview(profile);
  const auto mentions = [&](const char* word) {
    return std::ranges::any_of(
        preview, [&](const std::string& s) { return s.find(word) != std::string::npos; });
  };
  CHECK(mentions("serial"));
  CHECK(mentions("author"));
  CHECK(mentions("machine"));
  CHECK(mentions("source file"));
  CHECK(mentions("time"));

  const auto out = DbBrowserModel::export_for_submission(profile, dir.path);
  REQUIRE(out.ok());
  const auto back = load_calibration_profile(out.value());
  REQUIRE(back.ok());
  CHECK(back.value().anonymised);
  CHECK(back.value().lens_serial.empty());
  CHECK(back.value().author.empty());
  CHECK(back.value().host.empty());
  CHECK(back.value().source_files.empty());
  CHECK(back.value().lens_model == "Prime 35");  // the optics stay
  CHECK(back.value().profile.parameters.size() == 4);
  CHECK(identified_profile().author == "Someone");  // the original is untouched

  const auto raw = DbBrowserModel::export_for_submission(profile, dir.path / "raw",
                                                         SubmissionOptions{.anonymise = false});
  REQUIRE(raw.ok());
  CHECK(load_calibration_profile(raw.value()).value().author == "Someone");
  CHECK(raw.value() != out.value());
}

TEST_CASE("db_browser: nothing to strip gives an empty preview", "[db_browser]") {
  CalibrationProfile clean;
  clean.lens_maker = "Acme";
  CHECK(DbBrowserModel::anonymisation_preview(clean).empty());
}
