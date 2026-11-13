#include "librecam/export/exporter.hpp"

#include <algorithm>
#include <cstdio>
#include <exception>
#include <fstream>
#include <set>
#include <sstream>
#include <system_error>
#include <utility>

#include "librecam/version.hpp"

namespace librecam {

namespace {

namespace fs = std::filesystem;

std::string number_text(double v) {
  std::ostringstream out;
  out.precision(10);
  out << v;
  return out.str();
}

/// A name that is just a file name: not empty, no separators, no parent references.
bool plain_file_name(const std::string& name) {
  return !name.empty() && name != "." && name != ".." &&
         name.find_first_of("/\\") == std::string::npos && name.find('\0') == std::string::npos &&
         name.find(':') == std::string::npos;
}

Status write_atomic(const fs::path& path, const std::string& bytes) {
  const fs::path tmp = path.string() + ".part";
  {
    std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
    if (!out) {
      return Error{"Cannot write '" + path.string() + "'."};
    }
    out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    if (!out) {
      return Error{"Writing '" + path.string() + "' failed."};
    }
  }
  std::error_code ec;
  fs::rename(tmp, path, ec);
  if (ec) {
    fs::remove(tmp, ec);
    return Error{"Cannot finish writing '" + path.string() + "'."};
  }
  return ok_status();
}

}  // namespace

nlohmann::json ExportReport::to_json() const {
  nlohmann::json lens = nullptr;
  if (has_lens) {
    nlohmann::json params = nlohmann::json::array();
    for (const ReportLensParam& p : lens_params) {
      params.push_back({{"name", p.name}, {"value", p.value}, {"estimated", p.estimated}});
    }
    lens = {{"model", lens_model_id},
            {"version", lens_model_version},
            {"provenance", to_string(lens_provenance)},
            {"parameters", params}};
  }
  return {{"exporter", exporter},
          {"software", software},
          {"target", target},
          {"target_verified", target_verified},
          {"lens", lens},
          {"sensor",
           {{"width_mm", filmback_width_mm},
            {"height_mm", filmback_height_mm},
            {"state", to_string(filmback_state)},
            {"source", filmback_source}}},
          {"files", files},
          {"warnings", warnings}};
}

std::vector<std::string> ExportReport::to_lines() const {
  std::vector<std::string> lines;
  lines.push_back("Export report: " + exporter + " (" + software + ")");
  if (!target.empty()) {
    lines.push_back("Target: " + target + (target_verified ? "" : " (unverified)"));
  }
  if (has_lens) {
    lines.push_back("Lens model: " + lens_model_id + " version " +
                    std::to_string(lens_model_version) + ", " + to_string(lens_provenance));
    for (const ReportLensParam& p : lens_params) {
      lines.push_back("  " + p.name + " = " + number_text(p.value) +
                      (p.estimated ? " (estimated)" : ""));
    }
  } else {
    lines.emplace_back("Lens model: none (ideal pinhole camera, no lens distortion)");
  }
  lines.push_back("Sensor size: " + number_text(filmback_width_mm) + " x " +
                  number_text(filmback_height_mm) + " mm, " + to_string(filmback_state) +
                  (filmback_source.empty() ? "" : " (" + filmback_source + ")"));
  for (const std::string& w : warnings) {
    lines.push_back("Warning: " + w);
  }
  return lines;
}

std::string ExportReport::as_comment_block(const std::string& comment_prefix) const {
  std::string out;
  for (const std::string& line : to_lines()) {
    out += comment_prefix + line + "\n";
  }
  return out;
}

ExportReport make_report(const ExportInput& input, const std::string& exporter_id) {
  ExportReport r;
  r.exporter = exporter_id;
  r.software = "LibreCam " + std::string(version());

  if (input.lens) {
    r.has_lens = true;
    r.lens_model_id = std::string(input.lens->id());
    r.lens_model_version = input.lens->version();
    r.lens_provenance = input.lens_provenance;
    const int n = input.lens->parameter_count();
    int estimated = 0;
    for (int i = 0; i < n; ++i) {
      const auto idx = static_cast<std::size_t>(i);
      ReportLensParam p;
      p.name = std::string(input.lens->parameter_meta(i).name);
      p.value = idx < input.lens_params.size() ? input.lens_params[idx] : 0.0;
      p.estimated = input.lens_estimated.empty() ||
                    (idx < input.lens_estimated.size() && input.lens_estimated[idx]);
      estimated += p.estimated ? 1 : 0;
      r.lens_params.push_back(std::move(p));
    }
    if (estimated > 0) {
      r.warnings.push_back(std::to_string(estimated) + " of " + std::to_string(n) +
                           " lens parameter(s) are estimated, not measured.");
    }
  }

  r.filmback_width_mm = input.filmback.width_mm();
  r.filmback_height_mm = input.filmback.height_mm();
  r.filmback_state = input.filmback.state();
  r.filmback_source = input.filmback.source();
  if (input.filmback.state() == FilmbackState::kEstimated) {
    r.warnings.emplace_back(
        "The sensor size is estimated, not known: lengths in the exported file that depend on it "
        "(focal length in mm, field of view) are only as good as that guess.");
  }
  return r;
}

Result<ExportResult> CallbackExporter::run(const ExportInput& input,
                                           const nlohmann::json& settings) const {
  try {
    return fn_(input, settings);
  } catch (const std::exception& e) {
    return Error{"Exporter '" + id_ + "' failed: " + e.what()};
  } catch (...) {
    return Error{"Exporter '" + id_ + "' failed with an unknown error."};
  }
}

Status ExporterRegistry::add(std::unique_ptr<Exporter> exporter) {
  if (!exporter) {
    return Error{"No exporter given."};
  }
  const std::string id = exporter->id();
  if (id.empty()) {
    return Error{"An exporter needs an id."};
  }
  if (exporters_.contains(id)) {
    return Error{"An exporter with id '" + id + "' is already registered."};
  }
  exporters_.emplace(id, std::move(exporter));
  return ok_status();
}

const Exporter* ExporterRegistry::find(const std::string& id) const {
  const auto it = exporters_.find(id);
  return it == exporters_.end() ? nullptr : it->second.get();
}

std::vector<std::string> ExporterRegistry::ids() const {
  std::vector<std::string> out;
  out.reserve(exporters_.size());
  for (const auto& entry : exporters_) {
    out.push_back(entry.first);
  }
  return out;
}

Result<ExportOutcome> run_export(const ExporterRegistry& registry, const std::string& exporter_id,
                                 const ExportInput& input, const nlohmann::json& settings,
                                 const fs::path& directory) {
  const Exporter* exporter = registry.find(exporter_id);
  if (exporter == nullptr) {
    return Error{"There is no exporter '" + exporter_id + "'."};
  }
  if (input.project == nullptr) {
    return Error{"There is no project to export."};
  }
  auto made = exporter->run(input, settings);
  if (!made.ok()) {
    return Error{made.error().message};
  }
  ExportResult& result = made.value();
  if (result.files.empty()) {
    return Error{"Exporter '" + exporter_id + "' produced no files."};
  }
  std::set<std::string> names;
  for (const ExportFile& f : result.files) {
    if (!plain_file_name(f.name)) {
      return Error{"Exporter '" + exporter_id + "' returned the file name '" + f.name +
                   "', which is not a plain file name."};
    }
    if (f.name == kReportFileName) {
      return Error{std::string("The file name '") + kReportFileName + "' is reserved."};
    }
    if (!names.insert(f.name).second) {
      return Error{"Exporter '" + exporter_id + "' returned '" + f.name + "' twice."};
    }
  }

  // Common parts from the input, then the exporter's own additions on top.
  ExportReport report = make_report(input, exporter_id);
  report.target = result.report.target;
  report.target_verified = result.report.target_verified;
  for (std::string& w : result.report.warnings) {
    report.warnings.push_back(std::move(w));
  }
  for (const ExportFile& f : result.files) {
    report.files.push_back(f.name);
  }

  std::error_code ec;
  fs::create_directories(directory, ec);
  if (ec) {
    return Error{"Cannot create '" + directory.string() + "': " + ec.message()};
  }
  ExportOutcome outcome;
  for (const ExportFile& f : result.files) {
    const fs::path path = directory / f.name;
    if (const Status s = write_atomic(path, f.bytes); !s.ok()) {
      return Error{s.error().message};
    }
    outcome.files.push_back(path);
  }
  const fs::path report_path = directory / kReportFileName;
  if (const Status s = write_atomic(report_path, report.to_json().dump(2) + "\n"); !s.ok()) {
    return Error{s.error().message};
  }
  outcome.files.push_back(report_path);
  outcome.report = std::move(report);
  return outcome;
}

}  // namespace librecam
