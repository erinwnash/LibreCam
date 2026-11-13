#include "lens/wizard.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <fstream>
#include <string>

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;
namespace fs = std::filesystem;

namespace {

struct TempDir {
  fs::path path;
  explicit TempDir(const std::string& name)
      : path(fs::temp_directory_path() / ("librecam_wizard_" + name)) {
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

const char* const kLenses = R"(schema_version: "0.1"
records:
  - id: acme-prime-35
    maker: Acme
    model: Prime 35
    mount: PL
    focal_length_mm: {min: 35.0, max: 35.0}
    distortion:
      model: {id: brown_conrady, version: 1}
      samples:
        - at: {focal_mm: 35.0}
          parameters: [-0.05, 0.01, 0.0, 0.0]
          sigma: [0.02, 0.01, 0.001, 0.001]
    provenance: measured
    licence: CC0-1.0
    sources: ["https://example.org/prime"]
)";

struct Library {
  TempDir dir{"lib"};
  DbBrowserModel browser;
  Library() : browser(make(dir)) {}
  static DbBrowserModel make(const TempDir& dir) {
    fs::create_directories(dir.path / "lenses");
    std::ofstream(dir.path / "lenses" / "a.yaml", std::ios::binary) << kLenses;
    auto b = DbBrowserModel::open(dir.path / "cache.sqlite", {dir.path / "lenses"});
    REQUIRE(b.ok());
    return std::move(b.value());
  }
};

CameraMetadata metadata_with_lens() {
  CameraMetadata m;
  m.lens_model.value = "Acme Prime 35";
  m.lens_model.confidence = 0.8;
  m.focal_length_mm.value = 35.0;
  m.focal_length_mm.confidence = 0.8;
  return m;
}

SelfCalibrationOutcome weak_outcome() {
  SelfCalibrationOutcome out;
  out.rms_px = 0.4;
  IdentifiabilityWarning w;
  w.code = "focal_depth_ambiguity";
  w.severity = Severity::kWarning;
  w.message = "Focal length and depth are coupled.";
  w.capture_improvement = "Add lateral camera movement.";
  out.identifiability.warnings.push_back(w);
  return out;
}

}  // namespace

TEST_CASE("wizard: the metadata step reads the lens and focal length", "[wizard]") {
  CalibrationWizard wizard(WizardInputs{.metadata = metadata_with_lens()});
  CHECK(wizard.current() == WizardStep::kMetadata);
  wizard.run_metadata();
  CHECK(wizard.result(WizardStep::kMetadata).status == StepStatus::kDone);
  CHECK(wizard.result(WizardStep::kMetadata).summary.find("35") != std::string::npos);
  CHECK(wizard.outcome().lens_name == "Acme Prime 35");
  CHECK(wizard.outcome().focal_mm.value_or(0.0) == Approx(35.0));
  CHECK(wizard.outcome().focal_confidence == Approx(0.8));
  CHECK(wizard.current() == WizardStep::kDatabase);
}

TEST_CASE("wizard: a file with no lens information is a result, not an error", "[wizard]") {
  CalibrationWizard wizard(WizardInputs{});
  wizard.run_metadata();
  CHECK(wizard.result(WizardStep::kMetadata).status == StepStatus::kNotNeeded);
  CHECK_FALSE(wizard.result(WizardStep::kMetadata).summary.empty());
  CHECK_FALSE(wizard.outcome().focal_mm.has_value());
  CHECK(wizard.current() == WizardStep::kDatabase);
}

TEST_CASE("wizard: every step can be skipped and the solve is never held up", "[wizard]") {
  CalibrationWizard wizard(WizardInputs{.metadata = metadata_with_lens()});
  for (const WizardStep step : {WizardStep::kMetadata, WizardStep::kDatabase,
                                WizardStep::kSelfCalibrate, WizardStep::kGridSuggestion}) {
    CHECK(CalibrationWizard::can_solve());
    CHECK(wizard.current() == step);
    wizard.skip();
    CHECK(wizard.result(step).status == StepStatus::kSkipped);
  }
  CHECK(wizard.current() == WizardStep::kDone);
  CHECK(CalibrationWizard::can_solve());
  CHECK_FALSE(wizard.outcome().lens_prior.has_value());
  CHECK_FALSE(wizard.outcome().self_calibration.has_value());
  wizard.skip();  // nothing left; harmless
  CHECK(wizard.current() == WizardStep::kDone);
}

TEST_CASE("wizard: finish ends it at any step", "[wizard]") {
  CalibrationWizard wizard(WizardInputs{});
  wizard.run_metadata();
  wizard.finish();
  CHECK(wizard.current() == WizardStep::kDone);
  CHECK(wizard.result(WizardStep::kDatabase).status == StepStatus::kPending);
  CHECK(CalibrationWizard::can_solve());
}

TEST_CASE("wizard: the database step finds the lens and applies it as a prior", "[wizard]") {
  const Library lib;
  CalibrationWizard wizard(
      WizardInputs{.metadata = metadata_with_lens(), .database = &lib.browser});
  wizard.run_metadata();
  wizard.run_database();
  CHECK(wizard.result(WizardStep::kDatabase).status == StepStatus::kDone);
  REQUIRE(wizard.candidates().size() == 1);
  CHECK(wizard.candidates()[0].id == "acme-prime-35");
  CHECK(wizard.candidates()[0].confidence.value < 1.0);  // never presented as exact

  REQUIRE(wizard.choose_candidate("acme-prime-35").ok());
  const Prior prior = wizard.outcome().lens_prior.value_or(Prior{});
  REQUIRE(prior.value.size() == 4);
  CHECK(wizard.outcome().lens_prior_source == "acme-prime-35");
  CHECK(prior.value[0] == Approx(-0.05));
  CHECK(wizard.current() == WizardStep::kSelfCalibrate);
}

TEST_CASE("wizard: a typed search works when the file names no lens", "[wizard]") {
  const Library lib;
  CalibrationWizard wizard(WizardInputs{.metadata = {}, .database = &lib.browser});
  wizard.run_database();  // nothing to search for
  CHECK(wizard.result(WizardStep::kDatabase).status == StepStatus::kNotNeeded);
  CHECK(wizard.candidates().empty());

  wizard.run_database("prime");
  CHECK(wizard.candidates().size() == 1);
  // The file has no focal length, so choosing needs one.
  CHECK_FALSE(wizard.choose_candidate("acme-prime-35").ok());
  CHECK_FALSE(wizard.outcome().lens_prior.has_value());
  CHECK(wizard.choose_candidate("acme-prime-35", 35.0).ok());
  CHECK_FALSE(wizard.choose_candidate("ghost", 35.0).ok());
}

TEST_CASE("wizard: without a database the step fails softly", "[wizard]") {
  CalibrationWizard wizard(WizardInputs{.metadata = metadata_with_lens()});
  wizard.run_database();
  CHECK(wizard.result(WizardStep::kDatabase).status == StepStatus::kFailed);
  CHECK(wizard.current() == WizardStep::kSelfCalibrate);  // moves on regardless
  CHECK(CalibrationWizard::can_solve());
  CHECK_FALSE(wizard.choose_candidate("acme-prime-35").ok());
}

TEST_CASE("wizard: self-calibration starts from the chosen prior", "[wizard]") {
  const Library lib;
  CalibrationWizard wizard(
      WizardInputs{.metadata = metadata_with_lens(), .database = &lib.browser});
  wizard.run_metadata();
  wizard.run_database();
  REQUIRE(wizard.choose_candidate("acme-prime-35").ok());

  bool had_prior = false;
  wizard.run_self_calibration([&](const std::optional<Prior>& prior) {
    had_prior = prior.has_value();
    return Result<SelfCalibrationOutcome>(SelfCalibrationOutcome{});
  });
  CHECK(had_prior);
  CHECK(wizard.result(WizardStep::kSelfCalibrate).status == StepStatus::kDone);
  CHECK(wizard.outcome().self_calibration.has_value());

  CalibrationWizard bare(WizardInputs{});
  bool bare_had_prior = true;
  bare.run_self_calibration([&](const std::optional<Prior>& prior) {
    bare_had_prior = prior.has_value();
    return Result<SelfCalibrationOutcome>(SelfCalibrationOutcome{});
  });
  CHECK_FALSE(bare_had_prior);  // the step does not need the earlier ones
}

TEST_CASE("wizard: a failed self-calibration reports why and does not stop the wizard",
          "[wizard]") {
  CalibrationWizard wizard(WizardInputs{});
  wizard.run_self_calibration([](const std::optional<Prior>&) {
    return Result<SelfCalibrationOutcome>(Error{"Too few tracks to calibrate."});
  });
  CHECK(wizard.result(WizardStep::kSelfCalibrate).status == StepStatus::kFailed);
  CHECK(wizard.result(WizardStep::kSelfCalibrate).summary.find("Too few tracks") !=
        std::string::npos);
  CHECK_FALSE(wizard.outcome().self_calibration.has_value());
  CHECK(wizard.current() == WizardStep::kGridSuggestion);
  CHECK(CalibrationWizard::can_solve());

  CalibrationWizard none(WizardInputs{});
  none.run_self_calibration(nullptr);
  CHECK(none.result(WizardStep::kSelfCalibrate).status == StepStatus::kFailed);
}

TEST_CASE("wizard: a poorly identified lens gets a grid-shot suggestion", "[wizard]") {
  CalibrationWizard wizard(WizardInputs{});
  wizard.run_self_calibration(
      [](const std::optional<Prior>&) { return Result<SelfCalibrationOutcome>(weak_outcome()); });
  wizard.run_grid_suggestion();
  CHECK(wizard.result(WizardStep::kGridSuggestion).status == StepStatus::kDone);
  REQUIRE(wizard.outcome().grid_suggestion.has_value());
  const GridSuggestion s = wizard.outcome().grid_suggestion.value_or(GridSuggestion{});
  CHECK_FALSE(s.message.empty());
  CHECK(s.steps.size() >= 3);
  CHECK(std::ranges::any_of(s.steps, [](const std::string& t) {
    return t.find("lateral camera movement") != std::string::npos;  // the report's own advice
  }));
  CHECK(std::ranges::any_of(s.steps, [](const std::string& t) {
    return t.find("perpendicular") != std::string::npos;  // the grid rules from 11E
  }));
  CHECK(wizard.current() == WizardStep::kDone);
}

TEST_CASE("wizard: a well identified lens needs no grid", "[wizard]") {
  CalibrationWizard wizard(WizardInputs{});
  wizard.run_self_calibration([](const std::optional<Prior>&) {
    return Result<SelfCalibrationOutcome>(SelfCalibrationOutcome{});
  });
  wizard.run_grid_suggestion();
  CHECK(wizard.result(WizardStep::kGridSuggestion).status == StepStatus::kNotNeeded);
  CHECK_FALSE(wizard.outcome().grid_suggestion.has_value());

  // Scene-geometry warnings are not about the lens.
  SelfCalibrationOutcome planar;
  IdentifiabilityWarning w;
  w.code = "near_planar";
  w.severity = Severity::kWarning;
  planar.identifiability.warnings.push_back(w);
  CHECK_FALSE(CalibrationWizard::needs_grid(planar.identifiability));
}

TEST_CASE("wizard: with no self-calibration there is nothing to judge", "[wizard]") {
  CalibrationWizard wizard(WizardInputs{});
  wizard.run_grid_suggestion();
  CHECK(wizard.result(WizardStep::kGridSuggestion).status == StepStatus::kNotNeeded);
  CHECK(wizard.result(WizardStep::kGridSuggestion).summary.find("skipped") != std::string::npos);
}

TEST_CASE("wizard: a critical warning or a coupled lens asks for a grid", "[wizard]") {
  IdentifiabilityReport critical;
  IdentifiabilityWarning c;
  c.code = "low_parallax";
  c.severity = Severity::kCritical;
  critical.warnings.push_back(c);
  CHECK(CalibrationWizard::needs_grid(critical));

  IdentifiabilityReport correlated;
  IdentifiabilityWarning h;
  h.code = "high_correlation";
  h.severity = Severity::kWarning;
  correlated.warnings.push_back(h);
  CHECK(CalibrationWizard::needs_grid(correlated));

  CHECK_FALSE(CalibrationWizard::needs_grid(IdentifiabilityReport{}));
}

TEST_CASE("wizard: a skipped step can be run again", "[wizard]") {
  CalibrationWizard wizard(WizardInputs{.metadata = metadata_with_lens()});
  wizard.skip();
  CHECK(wizard.result(WizardStep::kMetadata).status == StepStatus::kSkipped);
  wizard.go_to(WizardStep::kMetadata);
  CHECK(wizard.current() == WizardStep::kMetadata);
  wizard.run_metadata();
  CHECK(wizard.result(WizardStep::kMetadata).status == StepStatus::kDone);
}
