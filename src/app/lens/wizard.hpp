#pragma once

// Calibration wizard for unknown lenses (chunk 11G): read the file's metadata, try the lens
// database, self-calibrate from the shot, and suggest a grid shot when the lens is poorly
// identified. Qt-free; the UI walks the steps.
//
// The wizard only ever advises. Every step can be skipped or can fail, and neither stops the
// next one; `can_solve()` is true at every moment, so the solve is never held up. What the
// wizard has gathered so far is in `outcome()`, and a solve can start from it or without it.

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "lens/db_browser.hpp"
#include "librecam/identifiability.hpp"
#include "librecam/lens_profile.hpp"
#include "librecam/metadata.hpp"
#include "librecam/prior.hpp"
#include "librecam/result.hpp"

namespace librecam {

enum class WizardStep : std::uint8_t {
  kMetadata,
  kDatabase,
  kSelfCalibrate,
  kGridSuggestion,
  kDone,
};

[[nodiscard]] const char* to_string(WizardStep step);

enum class StepStatus : std::uint8_t {
  kPending,
  kDone,
  kSkipped,
  kFailed,
  kNotNeeded,  ///< The step looked and found nothing to do.
};

[[nodiscard]] const char* to_string(StepStatus status);

struct StepResult {
  StepStatus status = StepStatus::kPending;
  std::string summary;  ///< One plain-language line for the step's row.
};

/// What a self-calibration run reports back to the wizard.
struct SelfCalibrationOutcome {
  IdentifiabilityReport identifiability;
  double rms_px = 0.0;
  std::optional<LensProfile> lens;  ///< The solved lens, when the run produced one.
};

/// Runs a calibration of the shot's lens, starting from the prior when there is one. Supplied by
/// the application: the wizard does not know about solvers.
using SelfCalibrateFn =
    std::function<Result<SelfCalibrationOutcome>(const std::optional<Prior>& lens_prior)>;

struct GridSuggestion {
  std::string message;
  std::vector<std::string> steps;  ///< How to shoot and use the grid.
};

struct WizardOutcome {
  std::optional<double> focal_mm;  ///< From the file; check `focal_confidence`.
  double focal_confidence = 0.0;
  std::string lens_name;
  std::optional<Prior> lens_prior;  ///< From the chosen database record.
  std::string lens_prior_source;    ///< Record id.
  std::optional<SelfCalibrationOutcome> self_calibration;
  std::optional<GridSuggestion> grid_suggestion;
};

struct WizardInputs {
  CameraMetadata metadata;
  const DbBrowserModel* database = nullptr;  ///< Optional; not owned.
};

class CalibrationWizard {
 public:
  explicit CalibrationWizard(WizardInputs inputs);

  [[nodiscard]] WizardStep current() const {
    return current_;
  }
  [[nodiscard]] const StepResult& result(WizardStep step) const;
  [[nodiscard]] const WizardOutcome& outcome() const {
    return outcome_;
  }
  /// Always true: nothing in the wizard holds up the solve.
  [[nodiscard]] static constexpr bool can_solve() {
    return true;
  }

  /// Skips the current step and moves on. Does nothing once the wizard is done.
  void skip();
  /// Ends the wizard now; the steps not yet run stay pending.
  void finish();
  /// Goes back to a step to run it again.
  void go_to(WizardStep step);

  /// Step 1: reads the lens name and focal length the file carries. Finding nothing is a result,
  /// not a failure.
  void run_metadata();

  /// Step 2: searches the database for the lens named in the metadata, or for `search_text` when
  /// given. The matches are in `candidates()`.
  void run_database(const std::string& search_text = {});
  [[nodiscard]] const std::vector<BrowserRow>& candidates() const {
    return candidates_;
  }
  /// Applies a candidate as the lens prior at the file's focal length, or at `focal_mm` when the
  /// file does not say.
  [[nodiscard]] Status choose_candidate(const std::string& record_id,
                                        std::optional<double> focal_mm = std::nullopt);

  /// Step 3: runs `calibrate` with the prior from step 2, when there is one.
  void run_self_calibration(const SelfCalibrateFn& calibrate);

  /// Step 4: judges the self-calibration's identifiability and suggests a grid shot if the lens
  /// is poorly determined.
  void run_grid_suggestion();

  /// True when the report says the lens or focal length is poorly determined by the shot.
  [[nodiscard]] static bool needs_grid(const IdentifiabilityReport& report);

 private:
  static constexpr std::size_t kStepCount = 4;
  void record(WizardStep step, StepStatus status, std::string summary);

  WizardInputs inputs_;
  WizardStep current_ = WizardStep::kMetadata;
  std::vector<StepResult> results_;
  WizardOutcome outcome_;
  std::vector<BrowserRow> candidates_;
};

}  // namespace librecam
