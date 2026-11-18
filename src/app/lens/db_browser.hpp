#pragma once

// Lens and sensor database browser model (chunk 11F): search, apply a record as a prior, save the
// user's own profile, export a profile for submission (opt-in anonymisation). Qt-free.
//
// Honesty rules: a record describes a design, never the copy on the camera, so every row carries
// a confidence below 1 and a caveat saying so, and applying a record only ever produces a soft
// prior that carries the same confidence. A custom filmback is always on offer, whatever the
// database holds.

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include "librecam/calib_profile.hpp"
#include "librecam/database.hpp"
#include "librecam/filmback.hpp"
#include "librecam/prior.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// Highest confidence any record is shown with: a database entry is never exact.
inline constexpr double kMaxRecordConfidence = 0.9;

enum class ConfidenceLevel : std::uint8_t { kLow, kMedium, kHigh };

struct RecordConfidence {
  double value = 0.0;  ///< 0..kMaxRecordConfidence.
  ConfidenceLevel level = ConfidenceLevel::kLow;
  std::string label;   ///< Short, for a badge: "Medium confidence".
  std::string caveat;  ///< Always present: what the entry is not.
};

struct BrowserRow {
  std::string id;
  std::string kind;  ///< "sensor" or "lens".
  std::string maker;
  std::string model;
  std::string mount;
  std::string summary;  ///< One line: focal range, or sensor size.
  RecordConfidence confidence;
  bool can_apply = false;  ///< A lens with distortion samples, or a sensor with a mode.
};

/// A choice in the filmback picker. The last choice is always the custom one.
struct FilmbackChoice {
  std::string name;  ///< Mode name, or "Custom".
  int width_px = 0;
  int height_px = 0;
  Filmback filmback;
  bool custom = false;
};

struct SubmissionOptions {
  /// True removes the identifying fields (see `anonymise`). False exports the profile as it is;
  /// a UI must ask first.
  bool anonymise = true;
};

class DbBrowserModel {
 public:
  /// Opens the cache and brings it in line with the `.yaml` files directly inside `directories`.
  /// A missing or empty directory is fine: the browser then lists nothing but still works.
  [[nodiscard]] static Result<DbBrowserModel> open(const std::filesystem::path& cache_path,
                                                   const std::vector<std::filesystem::path>& dirs);

  /// Files that could not be read, and the rest of the sync outcome.
  [[nodiscard]] const SyncReport& report() const {
    return report_;
  }

  /// Matching records, each with its confidence.
  [[nodiscard]] Result<std::vector<BrowserRow>> search(const DbQuery& query) const;

  /// How far a record can be trusted, from where its numbers came from. Never exact.
  [[nodiscard]] static RecordConfidence confidence_of(const DbRecord& record);

  /// Applies a lens record as a prior on the "lens" parameter block: the sample nearest
  /// `focal_mm`, its sigmas widened by the relative distance to that sample, the record's
  /// provenance, and the record's confidence as the prior's weight.
  [[nodiscard]] Result<Prior> lens_prior(const std::string& record_id, double focal_mm) const;

  /// The same record as a lens the solve can start from: its model, the sample nearest `focal_mm`
  /// and the per-parameter sigma, already widened by the distance to that sample and by the
  /// record's confidence (a record is a design value, never this copy). Always `estimated`.
  struct LensFromRecord {
    std::string model;
    int version = 1;
    std::vector<double> parameters;
    std::vector<double> sigma;
    double confidence = 0.0;
  };
  [[nodiscard]] Result<LensFromRecord> lens_from_record(const std::string& record_id,
                                                        double focal_mm) const;

  /// The modes of a sensor record, then the custom choice. With an empty id only the custom choice.
  [[nodiscard]] Result<std::vector<FilmbackChoice>> filmback_choices(
      const std::string& sensor_id) const;
  /// A filmback typed in by the user; available with or without a database.
  [[nodiscard]] static Result<FilmbackChoice> custom_filmback(double width_mm, double height_mm,
                                                              int width_px = 0, int height_px = 0);

  /// Saves the profile in `directory` under a name made from the lens, never overwriting a file.
  [[nodiscard]] static Result<std::filesystem::path> save_profile(
      const CalibrationProfile& profile, const std::filesystem::path& directory);
  /// What anonymising would remove from this profile, in plain words, for the user to read first.
  [[nodiscard]] static std::vector<std::string> anonymisation_preview(
      const CalibrationProfile& profile);
  /// Writes a copy for submission into `directory`; the profile itself is untouched.
  [[nodiscard]] static Result<std::filesystem::path> export_for_submission(
      const CalibrationProfile& profile, const std::filesystem::path& directory,
      const SubmissionOptions& options = {});

 private:
  DbBrowserModel(Database db, SyncReport report) : db_(std::move(db)), report_(std::move(report)) {}

  [[nodiscard]] Result<DbRecord> find_record(const std::string& kind, const std::string& id) const;

  Database db_;
  SyncReport report_;
};

}  // namespace librecam
