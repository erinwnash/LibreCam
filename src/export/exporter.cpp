#include "librecam/export/exporter.hpp"

#include <algorithm>
#include <cstdio>
#include <exception>
#include <fstream>
#include <set>
#include <sstream>
#include <system_error>
#include <utility>

#include "librecam/export/setup_sheet.hpp"
#include "librecam/output_guard.hpp"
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

  for (const std::string& note : input.notes) {
    r.warnings.push_back(note);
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

Result<Overscan> overscan_setting(const nlohmann::json& settings, int width, int height, const Overscan& fallback) {
  if (!settings.is_object() || !settings.contains("overscan")) {
    return fallback;
  }
  OverscanSpec spec{.mode = OverscanMode::kPixels, .amount = 0.0};
  {
    const nlohmann::json& o = settings["overscan"];
    if (o.is_number_integer() && o.get<int>() >= 0) {
      spec.amount = o.get<int>();
    } else if (o.is_object() && o.contains("mode") && o["mode"].is_string()) {
      const std::string mode = o["mode"].get<std::string>();
      if ((mode == "pixels" || mode == "percent") && o.contains("amount") && o["amount"].is_number()) {
        spec.mode = mode == "pixels" ? OverscanMode::kPixels : OverscanMode::kPercent;
        spec.amount = o["amount"].get<double>();
      } else if (mode == "size" && o.contains("width") && o.contains("height") && o["width"].is_number_integer() &&
                 o["height"].is_number_integer()) {
        spec.mode = OverscanMode::kSize;
        spec.width = o["width"].get<int>();
        spec.height = o["height"].get<int>();
      } else {
        return Error{R"(The overscan must be {"mode": "pixels" or "percent", "amount": n} or {"mode": "size", "width": w, "height": h}.)"};
      }
    } else {
      return Error{"The overscan must be a whole number of pixels, 0 or more, or an overscan object."};
    }
  }
  return resolve_overscan(spec, width, height);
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
  ExportInput placed = input;
  if (placed.directory.empty() && !directory.empty()) {
    std::error_code ec;
    const fs::path full = fs::absolute(directory, ec);
    const std::u8string text = (ec ? directory : full).lexically_normal().generic_u8string();
    placed.directory.assign(reinterpret_cast<const char*>(text.data()), text.size());
    while (placed.directory.size() > 1 && placed.directory.back() == '/') {
      placed.directory.pop_back();
    }
  }
  auto made = exporter->run(placed, settings);
  if (!made.ok()) {
    return Error{made.error().message};
  }
  ExportResult& result = made.value();
  if (result.files.empty()) {
    return Error{"Exporter '" + exporter_id + "' produced no files."};
  }
  if (placed.setup_sheet && has_setup_sheet(exporter_id)) {
    std::vector<std::string> names;
    for (const ExportFile& f : result.files) {
      names.push_back(f.name);
    }
    result.files.push_back(setup_sheet(placed, exporter_id, settings, names));
  }
  // A named export's report says which export it belongs to, so several exports can share a folder.
  const std::string report_name =
      export_file_name(input, kReportFileName, "_" + exporter_id + "_report.json");
  std::set<std::string> names;
  for (const ExportFile& f : result.files) {
    if (!plain_file_name(f.name)) {
      return Error{"Exporter '" + exporter_id + "' returned the file name '" + f.name +
                   "', which is not a plain file name."};
    }
    if (f.name == report_name) {
      return Error{"The file name '" + report_name + "' is reserved."};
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
    if (std::ranges::find(report.warnings, w) == report.warnings.end()) {  // the common warnings are in both
      report.warnings.push_back(std::move(w));
    }
  }
  for (const ExportFile& f : result.files) {
    report.files.push_back(export_relative_path(f.name, f.sidecar));  // sidecars are listed as .data/<name>
  }

  // Everything goes through the output guard in one call: each file is checked first (new, or listed in the folder's
  // manifest and unchanged since LibreCam wrote it), and nothing is written if any check fails.
  ExportOutcome outcome;
  std::vector<ManagedFile> managed;
  for (const ExportFile& f : result.files) {
    managed.push_back(ManagedFile{f.name, f.bytes, f.sidecar});
    outcome.files.push_back(directory / export_relative_path(f.name, f.sidecar));
  }
  managed.push_back(ManagedFile{report_name, report.to_json().dump(2) + "\n", true});
  outcome.files.push_back(directory / export_relative_path(report_name, true));
  // Sidecars (the report, check files, the lens profile) go in the .data folder, made when missing; the rest in
  // `directory`.
  if (const Status s = write_export_files(directory, managed); !s.ok()) {
    return Error{s.error().message};
  }
  outcome.report = std::move(report);
  return outcome;
}

}  // namespace librecam
