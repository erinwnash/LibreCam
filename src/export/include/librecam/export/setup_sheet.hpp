#pragma once

// Setup sheets: a short Markdown file written beside a camera export that says how to load the camera, how to render
// with it (the overscan in the EXR data window, or as a bigger image) and how comp packages treat the render, with this
// solve's values filled in. The templates are src/export/setup_templates/*.md, compiled in.

#include <map>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "librecam/export/exporter.hpp"

namespace librecam {

/// Whether `exporter_id` gets a setup sheet: the 3D packages' camera exporters and the Nuke scripts.
[[nodiscard]] bool has_setup_sheet(const std::string& exporter_id);

/// The sheet for an export by `exporter_id` of `input` with `settings`, which wrote `files` (plain names).
[[nodiscard]] ExportFile setup_sheet(const ExportInput& input, const std::string& exporter_id,
                                     const nlohmann::json& settings, const std::vector<std::string>& files);

/// Fills a template: {{key}} becomes values[key]; {{#flag}}...{{/flag}} is kept when the flag is set and
/// {{^flag}}...{{/flag}} when it is not (blocks of one flag do not nest). A key with no value is left as it is.
[[nodiscard]] std::string fill_template(std::string text, const std::map<std::string, std::string>& values,
                                        const std::map<std::string, bool>& flags);

}  // namespace librecam
