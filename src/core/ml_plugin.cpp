#include "librecam/ml_plugin.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <fstream>
#include <set>
#include <sstream>

#include "librecam/output_guard.hpp"
#include "librecam/project.hpp"

namespace librecam {

namespace {

/// Permissive licences (SPDX identifiers): code and weights under these may be used, also commercially.
const std::set<std::string>& permissive() {
  static const std::set<std::string> list = {
      "MIT",         "MIT-0",        "Apache-2.0", "BSD-2-Clause", "BSD-3-Clause", "ISC",
      "Zlib",        "0BSD",         "CC0-1.0",    "CC-BY-4.0",    "CC-BY-3.0",    "Unlicense",
      "MPL-2.0",     "BSL-1.0",      "PSF-2.0",    "Python-2.0",   "OpenSSL",      "BlueOak-1.0.0"};
  return list;
}

std::string trim(std::string s) {
  while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front())) != 0) {
    s.erase(s.begin());
  }
  while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back())) != 0) {
    s.pop_back();
  }
  while (!s.empty() && s.front() == '(' && s.back() == ')') {
    s = trim(s.substr(1, s.size() - 2));
  }
  return s;
}

/// Splits on a keyword at the top level (outside brackets).
std::vector<std::string> split_top(const std::string& s, const std::string& word) {
  std::vector<std::string> out;
  int depth = 0;
  std::size_t start = 0;
  const std::string pat = " " + word + " ";
  for (std::size_t i = 0; i < s.size(); ++i) {
    if (s[i] == '(') {
      ++depth;
    } else if (s[i] == ')') {
      --depth;
    } else if (depth == 0 && s.compare(i, pat.size(), pat) == 0) {
      out.push_back(s.substr(start, i - start));
      start = i + pat.size();
      i += pat.size() - 1;
    }
  }
  out.push_back(s.substr(start));
  return out;
}

std::string upper(std::string s) {
  for (char& c : s) {
    c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  }
  return s;
}

LicenceVerdict check_one(const std::string& id) {
  const std::string u = upper(id);
  if (u.empty() || u == "NOASSERTION" || u == "NONE" || u == "UNKNOWN") {
    return {false, "no licence is given"};
  }
  if (u.find("-NC") != std::string::npos || u.find("NONCOMMERCIAL") != std::string::npos ||
      u.find("NON-COMMERCIAL") != std::string::npos) {
    return {false, id + " forbids commercial use"};
  }
  if (u.find("-ND") != std::string::npos) {
    return {false, id + " forbids derivatives"};
  }
  if (u.find("RESEARCH") != std::string::npos || u.find("ACADEMIC") != std::string::npos) {
    return {false, id + " is for research only"};
  }
  if (u.starts_with("LICENSEREF-")) {
    return {false, id + " is a custom licence: have it reviewed, it is not on the list"};
  }
  if (!permissive().contains(id)) {
    return {false, id + " is not on the list of permissive licences (docs/ml/plugins.md)"};
  }
  return {true, {}};
}

std::string read_file(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}

bool plain_name(const std::string& s) {
  return !s.empty() && std::ranges::all_of(s, [](char c) {
    return std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '_' || c == '.' || c == '-';
  });
}

}  // namespace

LicenceVerdict check_licence(const std::string& spdx) {
  const std::string expr = trim(spdx);
  if (expr.empty()) {
    return {false, "no licence is given"};
  }
  const auto ors = split_top(expr, "OR");
  if (ors.size() > 1) {
    std::string why;
    for (const std::string& branch : ors) {
      const LicenceVerdict v = check_licence(branch);
      if (v.allowed) {
        return v;
      }
      why += (why.empty() ? "" : "; ") + v.reason;
    }
    return {false, why};
  }
  const auto ands = split_top(expr, "AND");
  if (ands.size() > 1) {
    for (const std::string& part : ands) {
      const LicenceVerdict v = check_licence(part);
      if (!v.allowed) {
        return v;
      }
    }
    return {true, {}};
  }
  // "X WITH exception": the exception adds permissions; the base licence decides.
  const auto with = split_top(expr, "WITH");
  return check_one(trim(with.front()));
}

Result<MlPlugin> parse_ml_manifest(const nlohmann::json& m, const std::filesystem::path& folder) {
  if (!m.is_object()) {
    return Error{"the manifest is not a JSON object"};
  }
  if (m.value("protocol", 0) != kMlProtocol) {
    return Error{"the manifest is for protocol " + std::to_string(m.value("protocol", 0)) + "; this LibreCam speaks " +
                 std::to_string(kMlProtocol)};
  }
  MlPlugin p;
  p.folder = folder;
  p.id = m.value("id", std::string());
  p.name = m.value("name", p.id);
  p.kind = m.value("kind", std::string());
  if (!plain_name(p.id) || p.id.find('.') == std::string::npos) {
    return Error{"the id must be namespaced, letters, digits, '.', '-' and '_' (\"vendor.tool\")"};
  }
  if (p.kind != "landmarks") {
    return Error{"kind \"" + p.kind + "\" is not one this LibreCam runs (\"landmarks\")"};
  }
  if (!m.contains("command") || !m["command"].is_array() || m["command"].empty()) {
    return Error{"the command must be a list: the program, then its arguments"};
  }
  for (const auto& c : m["command"]) {
    if (!c.is_string()) {
      return Error{"every part of the command must be a string"};
    }
    p.command.push_back(c.get<std::string>());
  }
  p.code_licence = m.value("code_licence", std::string());
  if (const LicenceVerdict v = check_licence(p.code_licence); !v.allowed) {
    return Error{"the plugin's code: " + v.reason};
  }
  const nlohmann::json model = m.value("model", nlohmann::json::object());
  if (!model.is_object()) {
    return Error{"\"model\" must be an object"};
  }
  p.model_name = model.value("name", std::string());
  p.model_licence = model.value("licence", std::string());
  p.model_source = model.value("source", std::string());
  p.model_sha256 = model.value("sha256", std::string());
  if (p.model_name.empty()) {
    return Error{"the model is not named"};
  }
  if (const LicenceVerdict v = check_licence(p.model_licence); !v.allowed) {
    return Error{"the model's weights: " + v.reason};
  }
  if (const std::string file = model.value("file", std::string()); !file.empty()) {
    const std::filesystem::path rel(file);
    if (rel.is_absolute() || file.find("..") != std::string::npos) {
      return Error{"the model file must be inside the plugin's folder"};
    }
    p.model_file = folder / rel;
    std::error_code ec;
    if (!std::filesystem::is_regular_file(p.model_file, ec)) {
      return Error{"the model file " + p.model_file.string() + " is missing (weights are never bundled: fetch them "
                   "from " + (p.model_source.empty() ? std::string("their source") : p.model_source) + ")"};
    }
    if (!p.model_sha256.empty() && content_sha256(read_file(p.model_file)) != p.model_sha256) {
      return Error{"the model file does not match the manifest's SHA-256"};
    }
  }
  std::set<std::string> names;
  for (const auto& l : m.value("landmarks", nlohmann::json::array())) {
    if (!l.is_object()) {
      return Error{"every landmark is an object with a name"};
    }
    MlLandmark lm;
    lm.name = l.value("name", std::string());
    lm.rigid = l.value("rigid", false);
    if (!plain_name(lm.name) || !names.insert(lm.name).second) {
      return Error{"landmark names must be plain and unique (\"" + lm.name + "\")"};
    }
    if (l.contains("template")) {
      const auto& t = l["template"];
      if (!t.is_array() || t.size() != 3 || !t[0].is_number() || !t[1].is_number() || !t[2].is_number()) {
        return Error{"the template of " + lm.name + " must be three numbers"};
      }
      lm.template_position = Vec3(t[0].get<double>(), t[1].get<double>(), t[2].get<double>());
    }
    p.landmarks.push_back(std::move(lm));
  }
  if (p.landmarks.empty()) {
    return Error{"the manifest lists no landmarks"};
  }
  p.template_units = m.value("template_units", std::string("m"));
  if (!(meters_per_unit(p.template_units) > 0.0)) {
    return Error{"template_units \"" + p.template_units + "\" is not m, cm, mm, ft or in"};
  }
  return p;
}

MlDiscovery discover_ml_plugins(const std::filesystem::path& root) {
  MlDiscovery out;
  std::error_code ec;
  if (!std::filesystem::is_directory(root, ec)) {
    return out;
  }
  for (const auto& entry : std::filesystem::directory_iterator(root, ec)) {
    const std::filesystem::path manifest = entry.path() / kMlManifestName;
    if (!entry.is_directory(ec) || !std::filesystem::is_regular_file(manifest, ec)) {
      continue;
    }
    nlohmann::json j;
    try {
      j = nlohmann::json::parse(read_file(manifest));
    } catch (const nlohmann::json::exception& e) {
      out.refused.emplace_back(manifest, std::string("not JSON: ") + e.what());
      continue;
    }
    auto p = parse_ml_manifest(j, entry.path());
    if (p.ok()) {
      out.plugins.push_back(std::move(p.value()));
    } else {
      out.refused.emplace_back(manifest, p.error().message);
    }
  }
  std::ranges::sort(out.plugins, {}, &MlPlugin::name);
  return out;
}

nlohmann::json ml_request(const std::vector<MlFrame>& frames, int image_width, int image_height,
                          const std::optional<std::array<double, 4>>& region) {
  nlohmann::json list = nlohmann::json::array();
  for (const MlFrame& f : frames) {
    list.push_back({{"frame", f.frame}, {"path", f.path.generic_string()}});
  }
  return {{"protocol", kMlProtocol},
          {"image_width", image_width},
          {"image_height", image_height},
          {"region", region ? nlohmann::json(*region) : nlohmann::json(nullptr)},
          {"frames", list}};
}

Result<LandmarkResult> parse_landmark_answer(const nlohmann::json& answer, const MlPlugin& plugin, int image_width,
                                             int image_height) {
  if (!answer.is_object() || answer.value("protocol", 0) != kMlProtocol) {
    return Error{"the plugin's answer is not a protocol " + std::to_string(kMlProtocol) + " document"};
  }
  std::set<std::string> known;
  for (const MlLandmark& l : plugin.landmarks) {
    known.insert(l.name);
  }
  LandmarkResult out;
  for (const auto& f : answer.value("frames", nlohmann::json::array())) {
    if (!f.is_object() || !f.contains("frame") || !f["frame"].is_number_integer()) {
      return Error{"every frame of the answer needs a whole frame number"};
    }
    const int frame = f["frame"].get<int>();
    for (const auto& l : f.value("landmarks", nlohmann::json::array())) {
      const std::string name = l.value("name", std::string());
      if (!known.contains(name)) {
        return Error{"the plugin answered a landmark its manifest does not list: \"" + name + "\""};
      }
      if (!l.contains("x") || !l.contains("y") || !l["x"].is_number() || !l["y"].is_number()) {
        return Error{"landmark " + name + " on frame " + std::to_string(frame) + " has no position"};
      }
      LandmarkSample s{.position = Vec2(l["x"].get<double>(), l["y"].get<double>()),
                       .confidence = l.value("confidence", 1.0)};
      if (!s.position.allFinite() || !std::isfinite(s.confidence)) {
        return Error{"landmark " + name + " on frame " + std::to_string(frame) + " is not a finite number"};
      }
      if (s.position.x() < -0.5 || s.position.y() < -0.5 || s.position.x() > image_width - 0.5 ||
          s.position.y() > image_height - 0.5) {
        continue;  // off the picture: not a measurement
      }
      out.tracks[name][frame] = s;
    }
  }
  return out;
}

std::vector<Tracker> landmark_trackers(const LandmarkResult& result, const MlPlugin& plugin, int first_id, int group,
                                       const LandmarkTrackerOptions& options) {
  std::vector<Tracker> out;
  int id = first_id;
  for (const MlLandmark& l : plugin.landmarks) {
    if (options.rigid_only && !l.rigid) {
      continue;
    }
    const auto it = result.tracks.find(l.name);
    if (it == result.tracks.end()) {
      continue;
    }
    std::map<int, TrackerSample> samples;
    for (const auto& [frame, s] : it->second) {
      if (s.confidence >= options.min_confidence) {
        samples[frame] = TrackerSample{.position = s.position, .state = TrackerState::kTracked};
      }
    }
    if (static_cast<int>(samples.size()) < options.min_samples) {
      continue;
    }
    Tracker t;
    t.id = id++;
    t.name = l.name + " (" + plugin.name + ")";
    t.point_group = group;
    t.assign_samples(std::move(samples));
    out.push_back(std::move(t));
  }
  return out;
}

std::map<std::string, Vec3> landmark_template(const MlPlugin& plugin, const std::string& scene_units) {
  std::map<std::string, Vec3> out;
  const double from = meters_per_unit(plugin.template_units);
  const double to = meters_per_unit(scene_units);
  if (!(from > 0.0) || !(to > 0.0)) {
    return out;
  }
  for (const MlLandmark& l : plugin.landmarks) {
    if (l.rigid && l.template_position) {
      out[l.name] = *l.template_position * (from / to);
    }
  }
  return out;
}

}  // namespace librecam
