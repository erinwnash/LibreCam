#include "librecam/batch/job_file.hpp"

#include <expat.h>

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <map>
#include <memory>
#include <set>
#include <sstream>

namespace librecam::batch {

namespace {

using nlohmann::json;
namespace fs = std::filesystem;

// ---- The keys, and the type each takes: s text, i whole number, n number, b yes/no,
// ---- v a number or "auto", a a list of text.
const std::map<std::string, char>& job_keys() {
  static const std::map<std::string, char> keys = {
      {"name", 's'},       {"images", 's'},       {"enabled", 'b'},   {"first", 'i'},
      {"last", 'i'},       {"output_dir", 's'},   {"output_name", 's'}, {"focal_px", 'n'},
      {"focal_mm", 'n'},   {"sensor_width_mm", 'n'},
      {"lens_profile", 's'}, {"fit_lens", 'b'},   {"matte", 's'},     {"overwrite", 'b'},
      {"exports", 'a'}};
  return keys;
}
const std::map<std::string, char>& tracking_keys() {
  static const std::map<std::string, char> keys = {
      {"target_points", 'i'},   {"sensitivity", 'n'},    {"min_distance_px", 'n'},
      {"min_track_length", 'i'}, {"pattern_half", 'n'},  {"search_half", 'n'},
      {"image_scale", 'i'},     {"search_interval", 'i'}, {"seed", 'i'},
      {"robust", 'b'},          {"reacquire", 'b'},      {"back_pass", 'b'},
      {"vet_px", 'v'},          {"moving", 'b'}};
  return keys;
}
const std::map<std::string, char>& solve_keys() {
  static const std::map<std::string, char> keys = {
      {"enabled", 'b'},     {"loss", 's'},       {"loss_scale", 'n'}, {"max_iterations", 'i'},
      {"threads", 'i'},     {"fix_intrinsics", 'b'}, {"remove_bad", 'b'}};
  return keys;
}

// Text values that stay text when read from XML, whatever they look like.
bool stays_text(const std::string& key) {
  static const std::set<std::string> keys = {"name", "images", "output_dir", "output_name", "lens_profile",
                                             "matte", "id", "loss"};
  return keys.count(key) != 0;
}

bool type_ok(char type, const json& v) {
  switch (type) {
    case 's':
      return v.is_string();
    case 'i':
      return v.is_number_integer();
    case 'n':
      return v.is_number();
    case 'b':
      return v.is_boolean();
    case 'v':
      return v.is_number() || (v.is_string() && v.get<std::string>() == "auto");
    case 'a':
      return v.is_array() && std::all_of(v.begin(), v.end(), [](const json& e) { return e.is_string(); });
    default:
      return false;
  }
}

// Checks one object's keys against a table: wrong types are an error, unknown keys a warning.
Status check_object(const json& object, const std::map<std::string, char>& keys, const std::string& where,
                    std::vector<std::string>& warnings, const std::set<std::string>& nested = {}) {
  for (const auto& [key, value] : object.items()) {
    if (nested.count(key) != 0) {
      continue;
    }
    const auto known = keys.find(key);
    if (known == keys.end()) {
      warnings.push_back(where + ": unknown key \"" + key + "\" is ignored");
      continue;
    }
    if (!type_ok(known->second, value)) {
      return Error{where + ": \"" + key + "\" has the wrong type (" + value.dump() + ")"};
    }
  }
  return ok_status();
}

// The defaults with the job's own settings on top, object by object.
json merged(const json& base, const json& over) {
  if (!base.is_object() || !over.is_object()) {
    return over;
  }
  json out = base;
  for (const auto& [key, value] : over.items()) {
    out[key] = (out.contains(key) && out[key].is_object() && value.is_object()) ? merged(out[key], value) : value;
  }
  return out;
}

std::string safe_name(const std::string& name) {
  std::string out;
  for (const char c : name) {
    out += (std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '.' || c == '_' || c == '-') ? c : '_';
  }
  return out.empty() ? std::string("plate") : out;
}

std::string expand(std::string text, const std::string& dir, const std::string& name) {
  const auto replace = [&](const std::string& token, const std::string& with) {
    for (std::size_t at = text.find(token); at != std::string::npos; at = text.find(token, at + with.size())) {
      text.replace(at, token.size(), with);
    }
  };
  replace("{dir}", dir);
  replace("{name}", name);
  return text;
}

fs::path resolved(const std::string& text, const fs::path& base) {
  fs::path p(text);
  if (p.is_relative() && !base.empty()) {
    p = base / p;
  }
  return p.lexically_normal();
}

// ---- XML (through expat).

struct XmlNode {
  std::string name;
  std::vector<std::pair<std::string, std::string>> attributes;
  std::vector<std::unique_ptr<XmlNode>> children;
};

struct XmlParse {
  std::unique_ptr<XmlNode> root;
  std::vector<XmlNode*> open;
};

void XMLCALL on_start(void* user, const XML_Char* name, const XML_Char** attributes) {
  auto* parse = static_cast<XmlParse*>(user);
  auto node = std::make_unique<XmlNode>();
  node->name = name;
  for (int i = 0; attributes[i] != nullptr; i += 2) {
    node->attributes.emplace_back(attributes[i], attributes[i + 1]);
  }
  XmlNode* raw = node.get();
  if (parse->open.empty()) {
    parse->root = std::move(node);
  } else {
    parse->open.back()->children.push_back(std::move(node));
  }
  parse->open.push_back(raw);
}

void XMLCALL on_end(void* user, const XML_Char* /*name*/) {
  auto* parse = static_cast<XmlParse*>(user);
  if (!parse->open.empty()) {
    parse->open.pop_back();
  }
}

json typed(const std::string& key, const std::string& text) {
  if (stays_text(key)) {
    return text;
  }
  if (text == "true") {
    return true;
  }
  if (text == "false") {
    return false;
  }
  if (!text.empty()) {
    char* end = nullptr;
    const long long whole = std::strtoll(text.c_str(), &end, 10);
    if (end != nullptr && *end == '\0') {
      return whole;
    }
    const double real = std::strtod(text.c_str(), &end);
    if (end != nullptr && *end == '\0') {
      return real;
    }
  }
  return text;
}

Result<json> node_json(const XmlNode& node) {
  json out = json::object();
  for (const auto& [key, value] : node.attributes) {
    out[key] = typed(key, value);
  }
  for (const auto& child : node.children) {
    if (child->name == "job") {
      auto job = node_json(*child);
      if (!job.ok()) {
        return job.error();
      }
      if (!out.contains("jobs")) {
        out["jobs"] = json::array();
      }
      out["jobs"].push_back(std::move(job.value()));
    } else if (child->name == "export") {
      const auto id = std::find_if(child->attributes.begin(), child->attributes.end(),
                                   [](const auto& a) { return a.first == "id"; });
      if (id == child->attributes.end()) {
        return Error{"xml: an <export> needs an id"};
      }
      if (!out.contains("exports")) {
        out["exports"] = json::array();
      }
      out["exports"].push_back(id->second);
    } else if (child->name == "defaults" || child->name == "tracking" || child->name == "solve") {
      auto inner = node_json(*child);
      if (!inner.ok()) {
        return inner.error();
      }
      out[child->name] = std::move(inner.value());
    } else {
      return Error{"xml: unknown element <" + child->name + "> inside <" + node.name + ">"};
    }
  }
  return out;
}

}  // namespace

Result<json> xml_to_json(const std::string& xml) {
  XmlParse parse;
  XML_Parser parser = XML_ParserCreate(nullptr);
  if (parser == nullptr) {
    return Error{"xml: out of memory"};
  }
  XML_SetUserData(parser, &parse);
  XML_SetElementHandler(parser, on_start, on_end);
  const bool good = XML_Parse(parser, xml.data(), static_cast<int>(xml.size()), 1) != XML_STATUS_ERROR;
  const std::string problem = good ? std::string()
                                   : std::string(XML_ErrorString(XML_GetErrorCode(parser))) + " at line " +
                                         std::to_string(XML_GetCurrentLineNumber(parser));
  XML_ParserFree(parser);
  if (!good) {
    return Error{"xml: " + problem};
  }
  if (!parse.root) {
    return Error{"xml: the file is empty"};
  }
  if (parse.root->name == "job") {  // a lone job
    auto job = node_json(*parse.root);
    if (!job.ok()) {
      return job.error();
    }
    json doc = json::object();
    doc["jobs"] = json::array({std::move(job.value())});
    return doc;
  }
  if (parse.root->name != "librecam_batch") {
    return Error{"xml: the root element is <" + parse.root->name + ">, expected <librecam_batch>"};
  }
  return node_json(*parse.root);
}

std::filesystem::path plate_directory(const std::string& images) {
  const fs::path p(images);
  std::error_code ec;
  if (fs::is_directory(p, ec)) {
    return p;
  }
  return p.has_parent_path() ? p.parent_path() : fs::path(".");
}

std::string derive_name(const std::string& images) {
  const fs::path p(images);
  std::error_code ec;
  if (fs::is_directory(p, ec)) {
    const std::string folder = p.filename().string();
    return safe_name(folder.empty() ? p.parent_path().filename().string() : folder);
  }
  std::string stem = p.stem().string();  // shot.%04d  shot.####  shot_0001  shot0001
  const auto separator = [](char c) { return c == '.' || c == '_' || c == '-' || c == ' '; };
  // Strip a frame-number part at the end: digits, #s, or a printf pattern like %04d.
  const auto percent = stem.rfind('%');
  if (percent != std::string::npos && stem.find('d', percent) != std::string::npos) {
    stem.erase(percent);
  } else {
    while (!stem.empty() && (std::isdigit(static_cast<unsigned char>(stem.back())) != 0 || stem.back() == '#')) {
      stem.pop_back();
    }
  }
  while (!stem.empty() && separator(stem.back())) {
    stem.pop_back();
  }
  if (stem.empty()) {
    stem = p.parent_path().filename().string();
  }
  return safe_name(stem);
}

Result<BatchFile> parse_batch(const json& document, const fs::path& base_dir) {
  if (!document.is_object()) {
    return Error{"a run file holds one object: {\"defaults\": .., \"jobs\": [..]}"};
  }
  BatchFile out;
  json defaults = document.value("defaults", json::object());
  if (!defaults.is_object()) {
    return Error{"\"defaults\" must be an object"};
  }
  json jobs = json::array();
  if (document.contains("jobs")) {
    if (!document["jobs"].is_array()) {
      return Error{"\"jobs\" must be a list"};
    }
    jobs = document["jobs"];
  } else if (document.contains("images")) {
    json single = document;
    single.erase("defaults");
    jobs.push_back(single);
  }
  if (jobs.empty()) {
    return Error{"the run file lists no jobs"};
  }
  for (const auto& [key, value] : document.items()) {
    if (key != "defaults" && key != "jobs" && key != "version" && key != "librecam_batch" && !job_keys().count(key) &&
        key != "tracking" && key != "solve") {
      out.warnings.push_back("unknown key \"" + key + "\" at the top of the file is ignored");
    }
  }
  const std::set<std::string> nested = {"tracking", "solve"};
  if (auto ok = check_object(defaults, job_keys(), "defaults", out.warnings, nested); !ok.ok()) {
    return ok.error();
  }
  std::set<std::string> written;
  int index = 0;
  for (const json& raw : jobs) {
    ++index;
    const std::string label = "job " + std::to_string(index);
    if (!raw.is_object()) {
      return Error{label + " must be an object"};
    }
    json settings = merged(defaults, raw);
    if (!settings.contains("images") || !settings["images"].is_string() || settings["images"].get<std::string>().empty()) {
      return Error{label + " has no images (a folder, a pattern like shot.%04d.exr, or one file)"};
    }
    if (auto ok = check_object(settings, job_keys(), label, out.warnings, nested); !ok.ok()) {
      return ok.error();
    }
    const std::pair<std::string, const std::map<std::string, char>*> groups[] = {{"tracking", &tracking_keys()},
                                                                                 {"solve", &solve_keys()}};
    for (const auto& [group, table] : groups) {
      if (!settings.contains(group)) {
        settings[group] = json::object();
      }
      if (!settings[group].is_object()) {
        return Error{label + ": \"" + group + "\" must be an object"};
      }
      if (auto ok = check_object(settings[group], *table, label + " " + group, out.warnings); !ok.ok()) {
        return ok.error();
      }
    }
    if (settings.contains("first") && settings.contains("last") && settings["first"] > settings["last"]) {
      return Error{label + ": first is after last"};
    }
    if (settings.contains("focal_mm") && !(settings.contains("sensor_width_mm") && settings["sensor_width_mm"] > 0)) {
      return Error{label + ": focal_mm needs sensor_width_mm (the sensor width in millimetres)"};
    }
    if (settings.contains("focal_mm") && settings.contains("focal_px")) {
      return Error{label + ": give the focal length once: focal_px or focal_mm with sensor_width_mm"};
    }

    Job job;
    job.enabled = settings.value("enabled", true);
    job.overwrite = settings.value("overwrite", false);
    job.images = resolved(settings["images"].get<std::string>(), base_dir).generic_string();
    job.plate_dir = plate_directory(job.images);
    job.name = safe_name(settings.contains("name") ? settings["name"].get<std::string>() : derive_name(job.images));
    const std::string dir = job.plate_dir.generic_string();
    // The project goes beside the plate, in a hidden folder, unless the file says where.
    fs::path output_dir =
        fs::path(expand(settings.value("output_dir", std::string(".autotracking")), dir, job.name));
    if (output_dir.is_relative()) {
      output_dir = job.plate_dir / output_dir;
    }
    const std::string file = expand(settings.value("output_name", std::string("{name}.librecam.json")), dir, job.name);
    job.output_path = (output_dir / file).lexically_normal();
    job.log_path = (output_dir / (job.name + ".log")).lexically_normal();
    if (settings.contains("lens_profile")) {
      settings["lens_profile"] = resolved(settings["lens_profile"].get<std::string>(), base_dir).generic_string();
    }
    if (settings.contains("matte")) {
      settings["matte"] = resolved(settings["matte"].get<std::string>(), base_dir).generic_string();
    }
    if (settings.contains("exports")) {
      job.exports = settings["exports"].get<std::vector<std::string>>();
    }
    if (job.enabled && !written.insert(job.output_path.generic_string()).second) {
      return Error{label + " (" + job.name + ") would write " + job.output_path.generic_string() +
                   ", which an earlier job writes too: give one a different name or output_name"};
    }
    job.settings = std::move(settings);
    out.jobs.push_back(std::move(job));
  }
  return out;
}

Result<BatchFile> load_batch_file(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return Error{"cannot read " + path.string()};
  }
  std::ostringstream text;
  text << in.rdbuf();
  std::string body = text.str();
  if (body.size() >= 3 && body.compare(0, 3, "\xEF\xBB\xBF") == 0) {
    body.erase(0, 3);  // a byte order mark
  }
  const auto first = body.find_first_not_of(" \t\r\n");
  const bool is_xml = path.extension() == ".xml" || (first != std::string::npos && body[first] == '<');
  json document;
  if (is_xml) {
    auto converted = xml_to_json(body);
    if (!converted.ok()) {
      return Error{path.string() + ": " + converted.error().message};
    }
    document = std::move(converted.value());
  } else {
    document = json::parse(body, nullptr, /*allow_exceptions=*/false, /*ignore_comments=*/true);
    if (document.is_discarded()) {
      return Error{path.string() + ": not valid JSON"};
    }
  }
  std::error_code ec;
  const fs::path base = fs::absolute(path, ec).parent_path();
  auto parsed = parse_batch(document, base);
  if (!parsed.ok()) {
    return Error{path.string() + ": " + parsed.error().message};
  }
  parsed.value().path = path;
  return parsed;
}

bool job_solves(const Job& job) {
  return job.settings.contains("solve") ? job.settings["solve"].value("enabled", true) : true;
}

std::vector<std::string> job_arguments(const Job& job) {
  const json& s = job.settings;
  const json& t = s.at("tracking");
  const json& v = s.at("solve");
  std::vector<std::string> a;
  const auto number = [](double x) {
    std::ostringstream o;
    o << x;
    return o.str();
  };
  const auto option = [&](const json& object, const char* key, const char* flag) {
    if (object.contains(key)) {
      a.emplace_back(flag);
      a.push_back(object[key].is_string() ? object[key].get<std::string>() : number(object[key].get<double>()));
    }
  };
  const auto toggle = [&](const char* key, const char* on, const char* off) {
    if (t.contains(key)) {
      a.emplace_back(t[key].get<bool>() ? on : off);
    }
  };
  a.push_back(job.images);
  a.emplace_back("-o");
  a.push_back(job.output_path.generic_string());
  option(s, "first", "--first");
  option(s, "last", "--last");
  option(s, "focal_px", "--focal-px");
  option(s, "focal_mm", "--focal-mm");
  option(s, "sensor_width_mm", "--sensor-mm");
  option(t, "target_points", "--target");
  option(t, "sensitivity", "--sensitivity");
  option(t, "min_distance_px", "--min-distance");
  option(t, "min_track_length", "--min-length");
  option(t, "pattern_half", "--pattern");
  option(t, "search_half", "--search");
  option(t, "image_scale", "--image-scale");
  option(t, "search_interval", "--search-interval");
  option(t, "seed", "--seed");
  // Robust is the default of a batch: the occlusion pickup, the backward pass with vetting, and the
  // moving-object check, each of which can be turned off on its own.
  if (t.value("robust", true)) {
    a.emplace_back("--robust");
  }
  toggle("reacquire", "--reacquire", "--no-reacquire");
  toggle("back_pass", "--back-pass", "--no-back-pass");
  toggle("moving", "--moving", "--no-moving");
  option(t, "vet_px", "--vet");
  if (s.contains("matte")) {
    a.emplace_back("--matte");
    a.push_back(s["matte"].get<std::string>());
  }
  if (job_solves(job)) {
    option(s, "lens_profile", "--lens-profile");
    if (!s.value("fit_lens", true)) {
      a.emplace_back("--no-lens");
    }
    option(v, "loss", "--loss");
    option(v, "loss_scale", "--loss-scale");
    option(v, "max_iterations", "--max-iterations");
    option(v, "threads", "--threads");
    // A camera that is known is held: the solve does not re-estimate it, unless the file says to.
    const bool known = s.contains("focal_px") || s.contains("focal_mm");
    if (v.contains("fix_intrinsics") ? v["fix_intrinsics"].get<bool>() : known) {
      a.emplace_back("--fix-intrinsics");
    }
    if (v.value("remove_bad", false)) {
      a.emplace_back("--remove-bad");
    }
  }
  return a;
}

}  // namespace librecam::batch
