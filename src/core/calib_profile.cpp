#include "librecam/json_guard.hpp"
#include "librecam/calib_profile.hpp"

#include <array>
#include <cctype>
#include <charconv>
#include <cstddef>
#include <fstream>
#include <initializer_list>
#include <sstream>
#include <system_error>
#include <utility>

namespace librecam {

namespace {

using nlohmann::json;

Error fail(const std::string& message) {
  return Error{"calibration profile: " + message};
}

json take_unknown(const json& object, std::initializer_list<const char*> known) {
  json extra = json::object();
  for (auto it = object.begin(); it != object.end(); ++it) {
    bool is_known = false;
    for (const char* key : known) {
      is_known = is_known || it.key() == key;
    }
    if (!is_known) {
      extra[it.key()] = it.value();
    }
  }
  return extra;
}

// Optional string / positive number members of an object. False on a wrong type.
bool read_string(const json& object, const char* key, std::string& out) {
  if (!object.contains(key)) {
    return true;
  }
  if (!object[key].is_string()) {
    return false;
  }
  out = object[key].get<std::string>();
  return true;
}

bool read_positive(const json& object, const char* key, std::optional<double>& out) {
  if (!object.contains(key)) {
    return true;
  }
  if (!object[key].is_number() || !(object[key].get<double>() > 0.0)) {
    return false;
  }
  out = object[key].get<double>();
  return true;
}

// The named member when it is an object, an empty object when absent. False on a wrong type.
bool section(const json& root, const char* key, json& out) {
  out = json::object();
  if (!root.contains(key)) {
    return true;
  }
  if (!root[key].is_object()) {
    return false;
  }
  out = root[key];
  return true;
}

void put(json& object, const char* key, const std::string& value) {
  if (!value.empty()) {
    object[key] = value;
  }
}

void put(json& object, const char* key, const std::optional<double>& value) {
  if (value) {
    object[key] = *value;
  }
}

// Section of the output: unknown members restored from `extra`, known ones added by `fill`.
template <typename Fill>
void write_section(json& root, const json& extra, const char* key, const Fill& fill) {
  json object = extra.contains(key) && extra[key].is_object() ? extra[key] : json::object();
  fill(object);
  if (!object.empty()) {
    root[key] = std::move(object);
  }
}

bool is_space(char c) {
  return std::isspace(static_cast<unsigned char>(c)) != 0;
}

// A path as it appears in prose: has a separator and is rooted (/, ~, \\, drive letter) or
// relative with a dot prefix. Plain fractions such as "1/3" or "f/2.8" are not paths.
bool looks_like_path(std::string_view token) {
  while (!token.empty() && (token.front() == '"' || token.front() == '\'' || token.front() == '(' ||
                            token.front() == '<')) {
    token.remove_prefix(1);
  }
  if (token.size() < 2) {
    return false;
  }
  const bool drive = std::isalpha(static_cast<unsigned char>(token[0])) != 0 && token[1] == ':' &&
                     token.size() > 2 && (token[2] == '\\' || token[2] == '/');
  const bool rooted = token[0] == '/' || token[0] == '~' || token[0] == '\\' || token[0] == '.';
  const bool url = token.find("://") != std::string_view::npos;
  const bool separator = token.find_first_of("/\\") != std::string_view::npos;
  return drive || url || (rooted && separator);
}

std::string lower(std::string text) {
  for (char& c : text) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return text;
}

// Replace every case-insensitive occurrence of `needle`.
void redact(std::string& text, const std::string& needle) {
  if (needle.empty()) {
    return;
  }
  static constexpr std::string_view kRemoved = "[removed]";
  const std::string low_needle = lower(needle);
  std::size_t from = 0;
  while (true) {
    const std::size_t at = lower(text).find(low_needle, from);
    if (at == std::string::npos) {
      return;
    }
    text.replace(at, needle.size(), kRemoved);
    from = at + kRemoved.size();
  }
}

std::string scrub(const std::string& text, const CalibrationProfile& original) {
  std::string out;
  std::size_t i = 0;
  while (i < text.size()) {
    if (is_space(text[i])) {
      out.push_back(text[i++]);
      continue;
    }
    std::size_t end = i;
    while (end < text.size() && !is_space(text[end])) {
      ++end;
    }
    const std::string_view token(text.data() + i, end - i);
    out += looks_like_path(token) ? std::string("[removed]") : std::string(token);
    i = end;
  }
  redact(out, original.author);
  redact(out, original.host);
  redact(out, original.lens_serial);
  return out;
}

}  // namespace

Result<CalibrationProfile> parse_calibration_profile(std::string_view json_text) {
  if (!json_depth_ok(json_text)) {
    return fail("not a calibration profile: nested too deeply");
  }
  const json j = json::parse(json_text.begin(), json_text.end(), nullptr, false);
  if (j.is_discarded() || !j.is_object()) {
    return fail("not a JSON object");
  }
  if (!j.contains("schema_version") || !j["schema_version"].is_string()) {
    return fail("no schema_version");
  }
  const std::string version = j["schema_version"].get<std::string>();
  int major = -1;
  const char* const version_end = version.data() + version.size();
  if (std::from_chars(version.data(), version_end, major).ec != std::errc() ||
      major != kCalibrationProfileSchemaMajor) {
    return fail("unsupported schema_version " + version + " (this build reads " +
                std::to_string(kCalibrationProfileSchemaMajor) + ".x)");
  }
  if (!j.contains("profile") || !j["profile"].is_object()) {
    return fail("no lens profile");
  }

  CalibrationProfile out;
  Result<LensProfile> lens_profile = parse_lens_profile(j["profile"].dump());
  if (!lens_profile.ok()) {
    return fail("lens profile: " + lens_profile.error().message);
  }
  out.profile = std::move(lens_profile.value());

  json lens;
  json setting;
  json camera;
  json capture;
  if (!section(j, "lens", lens) || !section(j, "setting", setting) ||
      !section(j, "camera", camera) || !section(j, "capture", capture)) {
    return fail("lens, setting, camera and capture must be objects");
  }
  bool ok =
      read_string(lens, "maker", out.lens_maker) && read_string(lens, "model", out.lens_model) &&
      read_string(lens, "mount", out.lens_mount) && read_string(lens, "serial", out.lens_serial) &&
      read_positive(setting, "focal_mm", out.focal_mm) &&
      read_positive(setting, "focus_m", out.focus_m) &&
      read_positive(setting, "aperture", out.aperture) &&
      read_string(camera, "body", out.camera_body) &&
      read_string(capture, "created", out.created) && read_string(capture, "author", out.author) &&
      read_string(capture, "host", out.host) && read_string(capture, "software", out.software) &&
      read_string(j, "notes", out.notes);
  std::optional<double> squeeze;
  ok = ok && read_positive(j, "squeeze", squeeze);
  out.squeeze = squeeze.value_or(1.0);
  json filmback;
  ok = ok && section(camera, "filmback_mm", filmback) &&
       read_positive(filmback, "width", out.filmback_width_mm) &&
       read_positive(filmback, "height", out.filmback_height_mm);
  if (capture.contains("source_files")) {
    ok = ok && capture["source_files"].is_array();
    for (const json& file : ok ? capture["source_files"] : json::array()) {
      ok = ok && file.is_string();
      if (ok) {
        out.source_files.push_back(file.get<std::string>());
      }
    }
  }
  if (j.contains("anonymised")) {
    ok = ok && j["anonymised"].is_boolean();
    out.anonymised = ok && j["anonymised"].get<bool>();
  }
  if (!ok) {
    return fail("a field has the wrong type or a non-positive value");
  }

  out.extra = take_unknown(j, {"schema_version", "anonymised", "lens", "setting", "squeeze",
                               "camera", "profile", "capture", "notes"});
  const auto keep = [&](const char* key, const json& unknown) {
    if (!unknown.empty()) {
      out.extra[key] = unknown;
    }
  };
  keep("lens", take_unknown(lens, {"maker", "model", "mount", "serial"}));
  keep("setting", take_unknown(setting, {"focal_mm", "focus_m", "aperture"}));
  keep("camera", take_unknown(camera, {"body", "filmback_mm"}));
  keep("capture", take_unknown(capture, {"created", "author", "host", "software", "source_files"}));
  return out;
}

std::string serialize_calibration_profile(const CalibrationProfile& p) {
  json j = json::object();
  if (p.extra.is_object()) {
    for (auto it = p.extra.begin(); it != p.extra.end(); ++it) {
      const std::string& key = it.key();
      if (key != "lens" && key != "setting" && key != "camera" && key != "capture") {
        j[key] = it.value();
      }
    }
  }
  const json extra = p.extra.is_object() ? p.extra : json::object();
  j["schema_version"] = std::to_string(kCalibrationProfileSchemaMajor) + "." +
                        std::to_string(kCalibrationProfileSchemaMinor);
  j["anonymised"] = p.anonymised;
  write_section(j, extra, "lens", [&](json& o) {
    put(o, "maker", p.lens_maker);
    put(o, "model", p.lens_model);
    put(o, "mount", p.lens_mount);
    put(o, "serial", p.lens_serial);
  });
  write_section(j, extra, "setting", [&](json& o) {
    put(o, "focal_mm", p.focal_mm);
    put(o, "focus_m", p.focus_m);
    put(o, "aperture", p.aperture);
  });
  j["squeeze"] = p.squeeze;
  write_section(j, extra, "camera", [&](json& o) {
    put(o, "body", p.camera_body);
    if (p.filmback_width_mm && p.filmback_height_mm) {
      o["filmback_mm"] = {{"width", *p.filmback_width_mm}, {"height", *p.filmback_height_mm}};
    }
  });
  j["profile"] = json::parse(serialize_lens_profile(p.profile));
  write_section(j, extra, "capture", [&](json& o) {
    put(o, "created", p.created);
    put(o, "author", p.author);
    put(o, "host", p.host);
    put(o, "software", p.software);
    if (!p.source_files.empty()) {
      o["source_files"] = p.source_files;
    }
  });
  put(j, "notes", p.notes);
  return j.dump(2);
}

Result<CalibrationProfile> load_calibration_profile(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return fail("cannot open " + path.string());
  }
  std::ostringstream buffer;
  buffer << in.rdbuf();
  return parse_calibration_profile(buffer.str());
}

Status save_calibration_profile(const std::filesystem::path& path,
                                const CalibrationProfile& profile) {
  const std::filesystem::path tmp = path.string() + ".tmp";
  {
    std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
    if (!out) {
      return fail("cannot open for writing: " + tmp.string());
    }
    out << serialize_calibration_profile(profile);
    if (!out) {
      return fail("failed while writing: " + tmp.string());
    }
  }
  std::error_code ec;
  std::filesystem::rename(tmp, path, ec);
  if (ec) {
    return fail("cannot replace " + path.string() + ": " + ec.message());
  }
  return ok_status();
}

CalibrationProfile anonymise(const CalibrationProfile& profile) {
  CalibrationProfile out = profile;
  out.created.clear();
  out.author.clear();
  out.host.clear();
  out.source_files.clear();
  out.lens_serial.clear();
  out.extra = json::object();
  out.profile.extra = json::object();
  for (std::string* text : {&out.lens_maker, &out.lens_model, &out.lens_mount, &out.camera_body,
                            &out.software, &out.notes}) {
    *text = scrub(*text, profile);
  }
  out.anonymised = true;
  return out;
}

}  // namespace librecam
