// A project's pipeline settings: where a studio's production tracking wants the shot's files and what it wants them
// called. A plugin (or a person) sets them; the Export panel and Save take them as their defaults and say which values
// came from a template. Kept in the project's extra fields ("pipeline"), so older readers keep them untouched.
//
// A name template holds fields in braces: {shot}, {task}, {version}, {user}, {date} and any field the settings define.
// A field can carry a format after a colon: {version:03} pads a number with zeros to three digits. A field with no
// value is an error, not an empty string, so a half-filled name never reaches disk.

#pragma once

#include <map>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>

#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

struct PipelineSettings {
  std::string save_folder;    ///< Where the project is saved; empty: the user chooses.
  std::string export_folder;  ///< Where exports go; may hold fields ({shot}/{task}); empty: the user chooses.
  std::string name_template;  ///< What exports are called, e.g. "{shot}_{task}_v{version:03}"; empty: none.
  /// The fields the templates fill in: shot, task, version and whatever else a pipeline adds.
  std::map<std::string, std::string> fields;
  /// Who set them ("plugin:ftrack", "user"), shown beside the values.
  std::string source;

  [[nodiscard]] bool empty() const {
    return save_folder.empty() && export_folder.empty() && name_template.empty() && fields.empty();
  }
};

[[nodiscard]] nlohmann::json pipeline_settings_to_json(const PipelineSettings& settings);
[[nodiscard]] Result<PipelineSettings> pipeline_settings_from_json(const nlohmann::json& j);

/// The project's settings (none when it has none, or they cannot be read).
[[nodiscard]] PipelineSettings project_pipeline_settings(const Project& project);
/// Stores them in the project (empty settings remove the block).
void set_project_pipeline_settings(Project& project, const PipelineSettings& settings);

/// Fills a template's fields. `extra` adds to (and overrides) the settings' own fields; {date} is today as YYYYMMDD
/// unless a field gives it. Errors name the field that has no value, or the brace that is not closed.
[[nodiscard]] Result<std::string> expand_name_template(std::string_view text,
                                                       const std::map<std::string, std::string>& fields);

/// The export name of the settings (their name template filled in), or nothing when there is no template.
[[nodiscard]] Result<std::string> pipeline_export_name(const PipelineSettings& settings);
/// The export folder of the settings (its fields filled in), or nothing when there is none.
[[nodiscard]] Result<std::string> pipeline_export_folder(const PipelineSettings& settings);

}  // namespace librecam
