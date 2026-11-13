#include "lens/wizard.hpp"

#include <algorithm>
#include <sstream>
#include <utility>

#include "lens/lens_panel.hpp"

namespace librecam {

namespace {

constexpr std::size_t index_of(WizardStep step) {
  return static_cast<std::size_t>(step);
}

WizardStep next_of(WizardStep step) {
  return static_cast<WizardStep>(
      std::min<std::size_t>(index_of(step) + 1, index_of(WizardStep::kDone)));
}

bool lens_related(const IdentifiabilityWarning& w) {
  return w.severity == Severity::kCritical || w.code == "focal_depth_ambiguity" ||
         w.code == "high_correlation" || w.code == "ill_conditioned";
}

std::string number_text(double v) {
  std::ostringstream out;
  out << v;
  return out.str();
}

std::vector<std::string> words_of(const std::string& text) {
  std::istringstream in(text);
  std::vector<std::string> words;
  for (std::string w; in >> w;) {
    words.push_back(std::move(w));
  }
  return words;
}

std::string joined(const std::vector<std::string>& words, std::size_t count) {
  std::string out;
  for (std::size_t i = 0; i < count; ++i) {
    out += i == 0 ? "" : " ";
    out += words[i];
  }
  return out;
}

}  // namespace

const char* to_string(WizardStep step) {
  switch (step) {
    case WizardStep::kMetadata:
      return "metadata";
    case WizardStep::kDatabase:
      return "database";
    case WizardStep::kSelfCalibrate:
      return "self_calibrate";
    case WizardStep::kGridSuggestion:
      return "grid_suggestion";
    case WizardStep::kDone:
      return "done";
  }
  return "unknown";
}

const char* to_string(StepStatus status) {
  switch (status) {
    case StepStatus::kPending:
      return "pending";
    case StepStatus::kDone:
      return "done";
    case StepStatus::kSkipped:
      return "skipped";
    case StepStatus::kFailed:
      return "failed";
    case StepStatus::kNotNeeded:
      return "not_needed";
  }
  return "unknown";
}

CalibrationWizard::CalibrationWizard(WizardInputs inputs)
    : inputs_(std::move(inputs)), results_(kStepCount) {}

const StepResult& CalibrationWizard::result(WizardStep step) const {
  static const StepResult pending;
  return index_of(step) < results_.size() ? results_[index_of(step)] : pending;
}

void CalibrationWizard::record(WizardStep step, StepStatus status, std::string summary) {
  results_[index_of(step)] = StepResult{.status = status, .summary = std::move(summary)};
  current_ = next_of(step);
}

void CalibrationWizard::skip() {
  if (current_ == WizardStep::kDone) {
    return;
  }
  record(current_, StepStatus::kSkipped, "Skipped.");
}

void CalibrationWizard::finish() {
  current_ = WizardStep::kDone;
}

void CalibrationWizard::go_to(WizardStep step) {
  current_ = step;
}

void CalibrationWizard::run_metadata() {
  const CameraMetadata& m = inputs_.metadata;
  outcome_.lens_name = m.lens_model.value.value_or(std::string());
  outcome_.focal_mm = m.focal_length_mm.value;
  outcome_.focal_confidence = m.focal_length_mm.has_value() ? m.focal_length_mm.confidence : 0.0;
  if (outcome_.lens_name.empty() && !outcome_.focal_mm) {
    record(WizardStep::kMetadata, StepStatus::kNotNeeded,
           "The file does not name the lens or give a focal length.");
    return;
  }
  std::string found = "Found ";
  if (!outcome_.lens_name.empty()) {
    found += "lens '" + outcome_.lens_name + "'";
  }
  if (outcome_.focal_mm) {
    found += std::string(outcome_.lens_name.empty() ? "" : ", ") + number_text(*outcome_.focal_mm) +
             " mm";
  }
  record(WizardStep::kMetadata, StepStatus::kDone, found + ".");
}

void CalibrationWizard::run_database(const std::string& search_text) {
  candidates_.clear();
  if (inputs_.database == nullptr) {
    record(WizardStep::kDatabase, StepStatus::kFailed, "No lens database is loaded.");
    return;
  }
  const std::string text = search_text.empty() ? outcome_.lens_name : search_text;
  const std::vector<std::string> words = words_of(text);
  if (words.empty()) {
    record(WizardStep::kDatabase, StepStatus::kNotNeeded,
           "Nothing to search for: type a lens name to look it up.");
    return;
  }
  // Lens names in files often carry extra words; drop them from the end until something matches.
  const std::size_t shortest = std::min<std::size_t>(words.size(), 2);
  for (std::size_t count = words.size(); count >= shortest && candidates_.empty(); --count) {
    auto found = inputs_.database->search(DbQuery{.kind = "lens", .name = joined(words, count)});
    if (!found.ok()) {
      record(WizardStep::kDatabase, StepStatus::kFailed, found.error().message);
      return;
    }
    candidates_ = std::move(found.value());
  }
  if (candidates_.empty()) {
    record(WizardStep::kDatabase, StepStatus::kDone,
           "No matching lens in the database; the shot will be solved without one.");
    return;
  }
  record(
      WizardStep::kDatabase, StepStatus::kDone,
      std::to_string(candidates_.size()) +
          " possible match(es). None is exact: pick the closest, and the footage can overrule it.");
}

Status CalibrationWizard::choose_candidate(const std::string& record_id,
                                           std::optional<double> focal_mm) {
  if (inputs_.database == nullptr) {
    return Error{"No lens database is loaded."};
  }
  const std::optional<double> focal = focal_mm ? focal_mm : outcome_.focal_mm;
  if (!focal) {
    return Error{"The focal length is not known; enter it to apply a database lens."};
  }
  auto prior = inputs_.database->lens_prior(record_id, *focal);
  if (!prior.ok()) {
    return Error{prior.error().message};
  }
  outcome_.lens_prior = std::move(prior.value());
  outcome_.lens_prior_source = record_id;
  current_ = WizardStep::kSelfCalibrate;
  return ok_status();
}

void CalibrationWizard::run_self_calibration(const SelfCalibrateFn& calibrate) {
  if (!calibrate) {
    record(WizardStep::kSelfCalibrate, StepStatus::kFailed, "Self-calibration is not available.");
    return;
  }
  auto result = calibrate(outcome_.lens_prior);
  if (!result.ok()) {
    record(WizardStep::kSelfCalibrate, StepStatus::kFailed,
           "Self-calibration did not finish: " + result.error().message);
    return;
  }
  outcome_.self_calibration = std::move(result.value());
  record(
      WizardStep::kSelfCalibrate, StepStatus::kDone,
      "Calibrated from the shot, RMS " + number_text(outcome_.self_calibration->rms_px) + " px.");
}

bool CalibrationWizard::needs_grid(const IdentifiabilityReport& report) {
  return std::ranges::any_of(report.warnings, lens_related);
}

void CalibrationWizard::run_grid_suggestion() {
  if (!outcome_.self_calibration) {
    record(WizardStep::kGridSuggestion, StepStatus::kNotNeeded,
           "Self-calibration was skipped or did not finish, so there is nothing to judge. A grid "
           "shot is optional.");
    return;
  }
  const IdentifiabilityReport& report = outcome_.self_calibration->identifiability;
  if (!needs_grid(report)) {
    record(WizardStep::kGridSuggestion, StepStatus::kNotNeeded,
           "The shot pins the lens down well enough; no grid shot is needed.");
    return;
  }
  GridSuggestion suggestion;
  suggestion.message =
      "The shot alone does not pin down the lens well. A short grid shot would settle it.";
  for (const IdentifiabilityWarning& w : report.warnings) {
    if (lens_related(w) && !w.capture_improvement.empty()) {
      suggestion.steps.push_back(w.capture_improvement);
    }
  }
  for (std::string& rule : LensPanelModel::guidance()) {
    suggestion.steps.push_back(std::move(rule));
  }
  outcome_.grid_suggestion = std::move(suggestion);
  record(WizardStep::kGridSuggestion, StepStatus::kDone,
         "A grid shot is suggested: the lens is poorly determined by the shot alone.");
}

}  // namespace librecam
