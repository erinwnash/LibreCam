#include "lens/db_browser.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <iterator>
#include <sstream>
#include <system_error>
#include <utility>

namespace librecam {

namespace {

namespace fs = std::filesystem;

constexpr double kHighConfidence = 0.7;
constexpr double kMediumConfidence = 0.4;
constexpr double kPublishedSensor = 0.8;
constexpr double kEstimatedFieldPenalty = 0.2;

double provenance_confidence(const std::string& provenance) {
  if (provenance == "measured") {
    return 0.85;
  }
  if (provenance == "community" || provenance == "solved") {
    return 0.6;
  }
  if (provenance == "family") {
    return 0.45;
  }
  if (provenance == "generic") {
    return 0.25;
  }
  return 0.1;  // estimated, or not stated
}

std::string number_text(double v) {
  std::ostringstream out;
  out << std::setprecision(4) << v;
  return out.str();
}

bool lists_field(const nlohmann::json& record, const std::string& field) {
  if (!record.contains("estimated_fields") || !record["estimated_fields"].is_array()) {
    return false;
  }
  return std::ranges::any_of(record["estimated_fields"], [&](const nlohmann::json& f) {
    return f.is_string() && f.get<std::string>() == field;
  });
}

bool has_estimated_fields(const nlohmann::json& record) {
  return record.contains("estimated_fields") && record["estimated_fields"].is_array() &&
         !record["estimated_fields"].empty();
}

std::string summary_of(const DbRecord& r) {
  if (r.kind == "lens" && r.data.contains("focal_length_mm")) {
    const nlohmann::json& f = r.data["focal_length_mm"];
    const double lo = f.value("min", 0.0);
    const double hi = f.value("max", lo);
    return lo == hi ? number_text(lo) + " mm" : number_text(lo) + "-" + number_text(hi) + " mm";
  }
  if (r.kind == "sensor" && r.data.contains("sensor") &&
      r.data["sensor"].contains("active_area_mm")) {
    const nlohmann::json& a = r.data["sensor"]["active_area_mm"];
    return number_text(a.value("width", 0.0)) + " x " + number_text(a.value("height", 0.0)) + " mm";
  }
  return {};
}

bool can_apply(const DbRecord& r) {
  if (r.kind == "lens") {
    return r.data.contains("distortion") && r.data["distortion"].contains("samples") &&
           r.data["distortion"]["samples"].is_array() && !r.data["distortion"]["samples"].empty();
  }
  return true;
}

std::string slug_of(const CalibrationProfile& p) {
  std::string raw = p.lens_maker + " " + p.lens_model;
  if (p.focal_mm) {
    raw += " " + number_text(*p.focal_mm) + "mm";
  }
  std::string slug;
  for (const char c : raw) {
    const auto u = static_cast<unsigned char>(c);
    if (std::isalnum(u) != 0) {
      slug += static_cast<char>(std::tolower(u));
    } else if (!slug.empty() && slug.back() != '-') {
      slug += '-';
    }
  }
  while (!slug.empty() && slug.back() == '-') {
    slug.pop_back();
  }
  return slug.empty() ? "lens-profile" : slug;
}

fs::path unique_path(const fs::path& directory, const std::string& stem, const std::string& ext) {
  fs::path candidate = directory / (stem + ext);
  for (int n = 2; fs::exists(candidate); ++n) {
    std::string name = stem;
    name += '-';
    name += std::to_string(n);
    name += ext;
    candidate = directory / name;
  }
  return candidate;
}

FilmbackChoice custom_placeholder() {
  return FilmbackChoice{
      .name = "Custom", .width_px = 0, .height_px = 0, .filmback = {}, .custom = true};
}

}  // namespace

Result<DbBrowserModel> DbBrowserModel::open(const fs::path& cache_path,
                                            const std::vector<fs::path>& dirs) {
  auto db = Database::open(cache_path);
  if (!db.ok()) {
    return Error{db.error().message};
  }
  std::vector<fs::path> existing;
  std::ranges::copy_if(dirs, std::back_inserter(existing),
                       [](const fs::path& d) { return fs::is_directory(d); });
  auto report = db.value().sync(existing);
  if (!report.ok()) {
    return Error{report.error().message};
  }
  return DbBrowserModel(std::move(db.value()), std::move(report.value()));
}

RecordConfidence DbBrowserModel::confidence_of(const DbRecord& record) {
  RecordConfidence c;
  std::string caveat;
  if (record.kind == "lens") {
    c.value = provenance_confidence(record.data.value("provenance", std::string()));
    caveat =
        "A typical value for this lens design, not measured on your copy; the footage can "
        "overrule it.";
  } else {
    c.value = kPublishedSensor - (has_estimated_fields(record.data) ? kEstimatedFieldPenalty : 0.0);
    caveat =
        "Published figures for this camera, not checked against your recording mode; "
        "confirm the size before relying on it.";
  }
  c.value = std::min(c.value, kMaxRecordConfidence);
  c.level = c.value >= kHighConfidence     ? ConfidenceLevel::kHigh
            : c.value >= kMediumConfidence ? ConfidenceLevel::kMedium
                                           : ConfidenceLevel::kLow;
  const char* word = c.level == ConfidenceLevel::kHigh     ? "High"
                     : c.level == ConfidenceLevel::kMedium ? "Medium"
                                                           : "Low";
  c.label = std::string(word) + " confidence (" +
            std::to_string(static_cast<int>(std::lround(c.value * 100.0))) + "%)";
  c.caveat = std::move(caveat);
  return c;
}

Result<std::vector<BrowserRow>> DbBrowserModel::search(const DbQuery& query) const {
  auto found = db_.query(query);
  if (!found.ok()) {
    return Error{found.error().message};
  }
  std::vector<BrowserRow> rows;
  rows.reserve(found.value().size());
  for (const DbRecord& r : found.value()) {
    rows.push_back(BrowserRow{.id = r.id,
                              .kind = r.kind,
                              .maker = r.maker,
                              .model = r.model,
                              .mount = r.mount,
                              .summary = summary_of(r),
                              .confidence = confidence_of(r),
                              .can_apply = can_apply(r)});
  }
  return rows;
}

Result<DbRecord> DbBrowserModel::find_record(const std::string& kind, const std::string& id) const {
  auto found = db_.query(DbQuery{.kind = kind});
  if (!found.ok()) {
    return Error{found.error().message};
  }
  for (DbRecord& r : found.value()) {
    if (r.id == id) {
      return std::move(r);
    }
  }
  return Error{"There is no " + kind + " record '" + id + "'."};
}

Result<Prior> DbBrowserModel::lens_prior(const std::string& record_id, double focal_mm) const {
  if (!(focal_mm > 0.0) || !std::isfinite(focal_mm)) {
    return Error{"The focal length must be a positive number of millimetres."};
  }
  auto record = find_record("lens", record_id);
  if (!record.ok()) {
    return Error{record.error().message};
  }
  const DbRecord& r = record.value();
  if (!can_apply(r)) {
    return Error{"'" + record_id + "' has no distortion data to apply."};
  }
  const nlohmann::json* best = nullptr;
  double best_distance = 0.0;
  for (const nlohmann::json& s : r.data["distortion"]["samples"]) {
    const double at = s.value("at", nlohmann::json::object()).value("focal_mm", 0.0);
    const double distance = std::abs(at - focal_mm);
    if (best == nullptr || distance < best_distance) {
      best = &s;
      best_distance = distance;
    }
  }
  const nlohmann::json& sample = *best;
  const std::vector<double> value = sample.value("parameters", std::vector<double>{});
  const std::vector<double> sigma = sample.value("sigma", std::vector<double>{});
  if (value.empty() || value.size() != sigma.size()) {
    return Error{"The distortion sample of '" + record_id + "' is malformed."};
  }
  const double sample_focal = sample["at"].value("focal_mm", focal_mm);
  const double widen = 1.0 + best_distance / sample_focal;

  Prior prior;
  prior.value =
      Eigen::Map<const Eigen::VectorXd>(value.data(), static_cast<Eigen::Index>(value.size()));
  prior.covariance = Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(value.size()),
                                           static_cast<Eigen::Index>(value.size()));
  for (std::size_t i = 0; i < sigma.size(); ++i) {
    const double s = sigma[i] * widen;
    prior.covariance(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(i)) = s * s;
  }
  auto provenance = parse_provenance(r.data.value("provenance", std::string("estimated")));
  prior.provenance = provenance.ok() ? provenance.value() : Provenance::kEstimated;
  prior.confidence = confidence_of(r).value;
  if (const Status valid = validate_prior(prior); !valid.ok()) {
    return Error{valid.error().message};
  }
  return prior;
}

Result<DbBrowserModel::LensFromRecord> DbBrowserModel::lens_from_record(const std::string& record_id,
                                                                        double focal_mm) const {
  auto prior = lens_prior(record_id, focal_mm);
  if (!prior.ok()) {
    return Error{prior.error().message};
  }
  auto record = find_record("lens", record_id);
  if (!record.ok()) {
    return Error{record.error().message};
  }
  const nlohmann::json& model = record.value().data["distortion"].value("model", nlohmann::json::object());
  LensFromRecord out;
  out.model = model.value("id", std::string());
  out.version = model.value("version", 1);
  if (out.model.empty()) {
    return Error{"'" + record_id + "' does not name its distortion model."};
  }
  const Prior& p = prior.value();
  out.confidence = p.confidence;
  const double widen = 1.0 / std::sqrt(std::max(p.confidence, 1e-3));
  for (Eigen::Index i = 0; i < p.value.size(); ++i) {
    out.parameters.push_back(p.value[i]);
    out.sigma.push_back(std::sqrt(p.covariance(i, i)) * widen);
  }
  return out;
}

Result<FilmbackChoice> DbBrowserModel::custom_filmback(double width_mm, double height_mm,
                                                       int width_px, int height_px) {
  if (!(width_mm > 0.0) || !(height_mm > 0.0) || !std::isfinite(width_mm) ||
      !std::isfinite(height_mm)) {
    return Error{"The filmback width and height must be positive numbers of millimetres."};
  }
  return FilmbackChoice{.name = "Custom",
                        .width_px = width_px,
                        .height_px = height_px,
                        .filmback = Filmback::user(width_mm, height_mm),
                        .custom = true};
}

Result<std::vector<FilmbackChoice>> DbBrowserModel::filmback_choices(
    const std::string& sensor_id) const {
  std::vector<FilmbackChoice> choices;
  if (!sensor_id.empty()) {
    auto record = find_record("sensor", sensor_id);
    if (!record.ok()) {
      return Error{record.error().message};
    }
    const DbRecord& r = record.value();
    const std::string origin = "database: " + r.maker + " " + r.model;
    const auto make = [&](const std::string& name, const nlohmann::json& size_mm,
                          const nlohmann::json& size_px, bool estimated) {
      const double w = size_mm.value("width", 0.0);
      const double h = size_mm.value("height", 0.0);
      const std::string source = origin + ", " + name;
      return FilmbackChoice{
          .name = name,
          .width_px = size_px.value("width", 0),
          .height_px = size_px.value("height", 0),
          .filmback = estimated ? Filmback::estimated(w, h, source) : Filmback::known(w, h, source),
          .custom = false};
    };
    if (r.data.contains("modes") && r.data["modes"].is_array() && !r.data["modes"].empty()) {
      for (const nlohmann::json& m : r.data["modes"]) {
        const std::string name = m.value("name", std::string("mode"));
        choices.push_back(make(name, m.value("filmback_mm", nlohmann::json::object()),
                               m.value("resolution", nlohmann::json::object()),
                               lists_field(r.data, "modes." + name + ".filmback_mm")));
      }
    } else if (r.data.contains("sensor")) {
      const nlohmann::json& s = r.data["sensor"];
      choices.push_back(make("Full sensor", s.value("active_area_mm", nlohmann::json::object()),
                             s.value("resolution", nlohmann::json::object()),
                             lists_field(r.data, "sensor.active_area_mm")));
    }
  }
  choices.push_back(custom_placeholder());
  return choices;
}

Result<fs::path> DbBrowserModel::save_profile(const CalibrationProfile& profile,
                                              const fs::path& directory) {
  std::error_code ec;
  fs::create_directories(directory, ec);
  if (ec) {
    return Error{"Cannot create '" + directory.string() + "': " + ec.message()};
  }
  const fs::path path = unique_path(directory, slug_of(profile), ".calibration.json");
  if (const Status saved = save_calibration_profile(path, profile); !saved.ok()) {
    return Error{saved.error().message};
  }
  return path;
}

std::vector<std::string> DbBrowserModel::anonymisation_preview(const CalibrationProfile& profile) {
  std::vector<std::string> removed;
  if (!profile.lens_serial.empty()) {
    removed.emplace_back("lens serial number");
  }
  if (!profile.created.empty()) {
    removed.emplace_back("creation time");
  }
  if (!profile.author.empty()) {
    removed.emplace_back("author name");
  }
  if (!profile.host.empty()) {
    removed.emplace_back("machine name");
  }
  if (!profile.source_files.empty()) {
    removed.push_back("source file paths (" + std::to_string(profile.source_files.size()) + ")");
  }
  const std::size_t unknown = profile.extra.size() + profile.profile.extra.size();
  if (unknown > 0) {
    removed.push_back("fields this version does not know (" + std::to_string(unknown) + ")");
  }
  if (anonymise(profile).notes != profile.notes) {
    removed.emplace_back("paths and names in the notes");
  }
  return removed;
}

Result<fs::path> DbBrowserModel::export_for_submission(const CalibrationProfile& profile,
                                                       const fs::path& directory,
                                                       const SubmissionOptions& options) {
  std::error_code ec;
  fs::create_directories(directory, ec);
  if (ec) {
    return Error{"Cannot create '" + directory.string() + "': " + ec.message()};
  }
  const CalibrationProfile copy = options.anonymise ? anonymise(profile) : profile;
  const fs::path path = unique_path(directory, slug_of(profile), ".submission.json");
  if (const Status saved = save_calibration_profile(path, copy); !saved.ok()) {
    return Error{saved.error().message};
  }
  return path;
}

}  // namespace librecam
