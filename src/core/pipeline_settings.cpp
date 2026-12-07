#include "librecam/pipeline_settings.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <ctime>

namespace librecam {

namespace {

constexpr const char* kKey = "pipeline";

std::string today() {
  const std::time_t now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm local{};
#if defined(_WIN32)
  localtime_s(&local, &now);
#else
  localtime_r(&now, &local);
#endif
  char text[16];
  std::snprintf(text, sizeof(text), "%04d%02d%02d", local.tm_year + 1900, local.tm_mon + 1, local.tm_mday);
  return text;
}

/// Applies a field's format: "0N" pads a whole number with zeros to N digits; anything else is refused.
Result<std::string> formatted(const std::string& name, const std::string& value, const std::string& format) {
  if (format.empty()) {
    return value;
  }
  if (format.size() < 2 || format[0] != '0' ||
      !std::all_of(format.begin() + 1, format.end(), [](char c) { return std::isdigit(static_cast<unsigned char>(c)); })) {
    return Error{"the format of {" + name + ":" + format + "} is not known (use :03 to pad a number to three digits)"};
  }
  const bool negative = !value.empty() && value[0] == '-';
  const std::string digits = negative ? value.substr(1) : value;
  if (digits.empty() ||
      !std::all_of(digits.begin(), digits.end(), [](char c) { return std::isdigit(static_cast<unsigned char>(c)); })) {
    return Error{"{" + name + ":" + format + "} pads a whole number, but " + name + " is \"" + value + "\""};
  }
  const auto width = static_cast<std::size_t>(std::stoi(format.substr(1)));
  std::string out = digits;
  if (out.size() < width) {
    out.insert(0, width - out.size(), '0');
  }
  return negative ? "-" + out : out;
}

}  // namespace

nlohmann::json pipeline_settings_to_json(const PipelineSettings& s) {
  nlohmann::json j = nlohmann::json::object();
  if (!s.save_folder.empty()) {
    j["save_folder"] = s.save_folder;
  }
  if (!s.export_folder.empty()) {
    j["export_folder"] = s.export_folder;
  }
  if (!s.name_template.empty()) {
    j["name_template"] = s.name_template;
  }
  if (!s.fields.empty()) {
    j["fields"] = s.fields;
  }
  if (!s.source.empty()) {
    j["source"] = s.source;
  }
  return j;
}

Result<PipelineSettings> pipeline_settings_from_json(const nlohmann::json& j) {
  if (!j.is_object()) {
    return Error{"pipeline settings must be an object"};
  }
  PipelineSettings s;
  const std::array<std::pair<const char*, std::string*>, 4> texts = {{{"save_folder", &s.save_folder},
                                                                      {"export_folder", &s.export_folder},
                                                                      {"name_template", &s.name_template},
                                                                      {"source", &s.source}}};
  for (const auto& [key, target] : texts) {
    if (j.contains(key)) {
      if (!j[key].is_string()) {
        return Error{std::string("pipeline setting \"") + key + "\" must be text"};
      }
      *target = j[key].get<std::string>();
    }
  }
  if (j.contains("fields")) {
    if (!j["fields"].is_object()) {
      return Error{"pipeline fields must be an object of names to values"};
    }
    for (const auto& [name, value] : j["fields"].items()) {
      if (value.is_string()) {
        s.fields[name] = value.get<std::string>();
      } else if (value.is_number_integer()) {
        s.fields[name] = std::to_string(value.get<long long>());
      } else {
        return Error{"pipeline field \"" + name + "\" must be text or a whole number"};
      }
    }
  }
  return s;
}

PipelineSettings project_pipeline_settings(const Project& project) {
  const auto it = project.extra.find(kKey);
  if (it == project.extra.end()) {
    return {};
  }
  auto s = pipeline_settings_from_json(*it);
  return s.ok() ? s.value() : PipelineSettings{};
}

void set_project_pipeline_settings(Project& project, const PipelineSettings& settings) {
  if (settings.empty()) {
    project.extra.erase(kKey);
  } else {
    project.extra[kKey] = pipeline_settings_to_json(settings);
  }
}

Result<std::string> expand_name_template(std::string_view text, const std::map<std::string, std::string>& fields) {
  std::string out;
  std::size_t i = 0;
  while (i < text.size()) {
    const char c = text[i];
    if (c == '}') {
      return Error{"a \"}\" in the template has no \"{\""};
    }
    if (c != '{') {
      out += c;
      ++i;
      continue;
    }
    const std::size_t close = text.find('}', i + 1);
    if (close == std::string_view::npos) {
      return Error{"a \"{\" in the template is not closed"};
    }
    const std::string inside(text.substr(i + 1, close - i - 1));
    const std::size_t colon = inside.find(':');
    const std::string name = inside.substr(0, colon);
    const std::string format = colon == std::string::npos ? std::string() : inside.substr(colon + 1);
    if (name.empty()) {
      return Error{"the template has an empty {}"};
    }
    std::string value;
    if (const auto f = fields.find(name); f != fields.end()) {
      value = f->second;
    } else if (name == "date") {
      value = today();
    } else {
      return Error{"the template needs {" + name + "}, which has no value"};
    }
    if (value.empty()) {
      return Error{"the template needs {" + name + "}, which is empty"};
    }
    auto shown = formatted(name, value, format);
    if (!shown.ok()) {
      return shown.error();
    }
    out += shown.value();
    i = close + 1;
  }
  return out;
}

Result<std::string> pipeline_export_name(const PipelineSettings& settings) {
  if (settings.name_template.empty()) {
    return std::string();
  }
  return expand_name_template(settings.name_template, settings.fields);
}

Result<std::string> pipeline_export_folder(const PipelineSettings& settings) {
  if (settings.export_folder.empty()) {
    return std::string();
  }
  return expand_name_template(settings.export_folder, settings.fields);
}

}  // namespace librecam
