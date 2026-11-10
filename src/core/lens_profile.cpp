#include "librecam/lens_profile.hpp"

#include <charconv>
#include <fstream>
#include <initializer_list>
#include <memory>
#include <optional>
#include <sstream>
#include <system_error>
#include <utility>

#include "lens/brown_conrady.hpp"
#include "lens/division.hpp"

namespace librecam {

namespace {

Error fail(const std::string& message) {
  return Error{message};
}

// Collect every key of obj that is not in `known`.
nlohmann::json take_unknown(const nlohmann::json& obj, std::initializer_list<const char*> known) {
  nlohmann::json extra = nlohmann::json::object();
  for (auto it = obj.begin(); it != obj.end(); ++it) {
    bool is_known = false;
    for (const char* k : known) {
      if (it.key() == k) {
        is_known = true;
        break;
      }
    }
    if (!is_known) {
      extra[it.key()] = it.value();
    }
  }
  return extra;
}

// True when `count` is a possible parameter count of the model `id`@`version`. Variable-order
// families accept every order they can build; an id the registry does not know is accepted as is,
// because a profile may name a model from a newer build or a plugin.
bool parameter_count_plausible(const std::string& id, int version, std::size_t count) {
  const LensModelRegistry& registry = builtin_lens_registry();
  if (!registry.contains(id, version)) {
    return true;
  }
  const auto accepts = [count](const Result<std::unique_ptr<LensModel>>& created) {
    return created.ok() && std::cmp_equal(created.value()->parameter_count(), count);
  };
  if (id == "brown_conrady") {
    for (int order = kBrownConradyMinRadialOrder; order <= kBrownConradyMaxRadialOrder; ++order) {
      if (accepts(make_brown_conrady_lens_model(order))) {
        return true;
      }
    }
    return false;
  }
  if (id == "division") {
    for (int order = kDivisionMinRadialOrder; order <= kDivisionMaxRadialOrder; ++order) {
      if (accepts(make_division_lens_model(order))) {
        return true;
      }
    }
    return false;
  }
  return accepts(registry.create(id, version));
}

// Parses "MAJOR.MINOR" (MINOR optional) without exceptions or locale dependence.
bool parse_schema_version(const std::string& text, int& major) {
  const char* begin = text.data();
  const char* end = begin + text.size();
  const auto [ptr, ec] = std::from_chars(begin, end, major);
  if (ec != std::errc() || major < 0) {
    return false;
  }
  if (ptr == end) {
    return true;
  }
  int minor = 0;
  if (*ptr != '.') {
    return false;
  }
  const auto [ptr2, ec2] = std::from_chars(ptr + 1, end, minor);
  return ec2 == std::errc() && ptr2 == end && minor >= 0;
}

}  // namespace

const char* to_string(Provenance provenance) {
  switch (provenance) {
    case Provenance::kMeasured:
      return "measured";
    case Provenance::kCommunity:
      return "community";
    case Provenance::kFamily:
      return "family";
    case Provenance::kGeneric:
      return "generic";
    case Provenance::kSolved:
      return "solved";
    case Provenance::kEstimated:
      return "estimated";
  }
  return "estimated";
}

Result<Provenance> parse_provenance(std::string_view text) {
  for (const Provenance s : {Provenance::kMeasured, Provenance::kCommunity, Provenance::kFamily,
                             Provenance::kGeneric, Provenance::kSolved, Provenance::kEstimated}) {
    if (text == to_string(s)) {
      return s;
    }
  }
  return Error{"provenance must be one of measured, community, family, generic, solved, estimated"};
}

LensProfile make_lens_profile(const std::shared_ptr<const LensModel>& model,
                              Provenance provenance) {
  LensProfile profile;
  profile.provenance = provenance;
  if (model == nullptr) {
    return profile;
  }
  profile.model_id = std::string(model->id());
  profile.model_version = model->version();
  profile.parameters = model->default_parameters();
  return profile;
}

Result<LensProfile> parse_lens_profile(std::string_view json_text) {
  nlohmann::json j = nlohmann::json::parse(json_text.begin(), json_text.end(), nullptr,
                                           /*allow_exceptions=*/false);
  if (j.is_discarded() || !j.is_object()) {
    return fail("lens profile is not valid JSON");
  }
  if (!j.contains("schema_version") || !j["schema_version"].is_string()) {
    return fail("lens profile has no schema_version");
  }
  const std::string version = j["schema_version"].get<std::string>();
  int major = -1;
  if (!parse_schema_version(version, major)) {
    return fail("lens profile schema_version \"" + version + "\" is not of the form MAJOR.MINOR");
  }
  if (major != kProfileSchemaMajor) {
    return fail("unsupported lens profile schema_version " + version + " (this build reads " +
                std::to_string(kProfileSchemaMajor) + ".x)");
  }

  if (!j.contains("model") || !j["model"].is_object()) {
    return fail("lens profile has no model object");
  }
  const nlohmann::json& model = j["model"];
  if (!model.contains("id") || !model["id"].is_string() || model["id"].get<std::string>().empty()) {
    return fail("lens profile model is missing a non-empty id");
  }

  LensProfile profile;
  profile.model_id = model["id"].get<std::string>();
  if (model.contains("version")) {
    if (!model["version"].is_number_integer() || model["version"].get<int>() < 1) {
      return fail("lens profile model version must be an integer >= 1");
    }
    profile.model_version = model["version"].get<int>();
  }

  const nlohmann::json params = j.value("parameters", nlohmann::json::array());
  if (!params.is_array()) {
    return fail("lens profile parameters must be an array");
  }
  for (const nlohmann::json& item : params) {
    if (!item.is_number()) {
      return fail("lens profile parameters must all be numbers");
    }
    profile.parameters.push_back(item.get<double>());
  }

  const nlohmann::json covariance = j.value("covariance", nlohmann::json::array());
  if (!covariance.is_array()) {
    return fail("lens profile covariance must be an array of rows");
  }
  for (const nlohmann::json& row : covariance) {
    if (!row.is_array()) {
      return fail("lens profile covariance must be an array of rows");
    }
    std::vector<double> line;
    for (const nlohmann::json& cell : row) {
      if (!cell.is_number()) {
        return fail("lens profile covariance entries must be numbers");
      }
      line.push_back(cell.get<double>());
    }
    profile.covariance.push_back(std::move(line));
  }
  if (!parameter_count_plausible(profile.model_id, profile.model_version,
                                 profile.parameters.size())) {
    return fail("lens profile model '" + profile.model_id + "@v" +
                std::to_string(profile.model_version) + "' does not take " +
                std::to_string(profile.parameters.size()) + " parameters");
  }
  if (!profile.covariance.empty() && profile.covariance.size() != profile.parameters.size()) {
    return fail("lens profile covariance must be an N x N matrix matching the parameter count");
  }
  for (const std::vector<double>& row : profile.covariance) {
    if (row.size() != profile.parameters.size()) {
      return fail("lens profile covariance must be an N x N matrix matching the parameter count");
    }
  }

  if (j.contains("provenance")) {
    if (!j["provenance"].is_string()) {
      return fail("lens profile provenance must be a string");
    }
    const Result<Provenance> parsed = parse_provenance(j["provenance"].get<std::string>());
    if (!parsed.ok()) {
      return fail(parsed.error().message);
    }
    profile.provenance = parsed.value();
  }

  profile.extra =
      take_unknown(j, {"schema_version", "model", "parameters", "covariance", "provenance"});
  const nlohmann::json model_extra = take_unknown(model, {"id", "version"});
  if (!model_extra.empty()) {
    profile.extra["model"] = model_extra;
  }
  return profile;
}

std::string serialize_lens_profile(const LensProfile& profile) {
  nlohmann::json j = profile.extra.is_object() ? profile.extra : nlohmann::json::object();

  nlohmann::json model =
      j.contains("model") && j["model"].is_object() ? j["model"] : nlohmann::json::object();
  model["id"] = profile.model_id;
  model["version"] = profile.model_version;
  j["model"] = model;
  j["schema_version"] =
      std::to_string(kProfileSchemaMajor) + "." + std::to_string(kProfileSchemaMinor);
  j["parameters"] = profile.parameters;

  if (!profile.covariance.empty()) {
    j["covariance"] = profile.covariance;
  }
  j["provenance"] = to_string(profile.provenance);
  return j.dump(2);
}

Result<LensProfile> load_lens_profile(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return fail("cannot open lens profile: " + path.string());
  }
  std::ostringstream buffer;
  buffer << in.rdbuf();
  return parse_lens_profile(buffer.str());
}

Status save_lens_profile(const std::filesystem::path& path, const LensProfile& profile) {
  const std::filesystem::path tmp = path.string() + ".tmp";
  {
    std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
    if (!out) {
      return fail("cannot open for lens profile writing: " + tmp.string());
    }
    out << serialize_lens_profile(profile);
    if (!out) {
      return fail("failed while writing lens profile: " + tmp.string());
    }
  }
  std::error_code ec;
  std::filesystem::rename(tmp, path, ec);
  if (ec) {
    const std::string reason = ec.message();
    std::filesystem::remove(tmp, ec);
    return fail("cannot replace lens profile " + path.string() + ": " + reason);
  }
  return ok_status();
}

}  // namespace librecam
