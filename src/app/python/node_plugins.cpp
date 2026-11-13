#include "python/node_plugins.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <set>
#include <utility>

namespace librecam {

namespace {

using ErrorLog = std::shared_ptr<std::vector<NodePluginError>>;

bool is_number_type(ParamType t) {
  return t == ParamType::kFloat || t == ParamType::kInt;
}

nlohmann::json neutral_default(const ParamSchema& p) {
  switch (p.type) {
    case ParamType::kFloat:
    case ParamType::kInt: {
      double v = 0.0;
      if (p.min && v < *p.min) {
        v = *p.min;
      }
      if (p.max && v > *p.max) {
        v = *p.max;
      }
      return p.type == ParamType::kInt ? nlohmann::json(static_cast<long long>(v))
                                       : nlohmann::json(v);
    }
    case ParamType::kBool:
      return false;
    case ParamType::kString:
      return std::string();
    case ParamType::kChoice:
      return p.choices.empty() ? std::string() : p.choices.front();
  }
  return nullptr;
}

/// Empty when `value` is acceptable for `p`, otherwise why not.
std::string check_value(const ParamSchema& p, const nlohmann::json& value) {
  switch (p.type) {
    case ParamType::kFloat:
      if (!value.is_number()) {
        return "must be a number";
      }
      break;
    case ParamType::kInt:
      if (!value.is_number_integer()) {
        return "must be a whole number";
      }
      break;
    case ParamType::kBool:
      return value.is_boolean() ? std::string() : "must be true or false";
    case ParamType::kString:
      return value.is_string() ? std::string() : "must be text";
    case ParamType::kChoice:
      if (!value.is_string() ||
          std::ranges::find(p.choices, value.get<std::string>()) == p.choices.end()) {
        return "must be one of the listed choices";
      }
      return {};
  }
  const double v = value.get<double>();
  if (!std::isfinite(v)) {
    return "must be finite";
  }
  if (p.min && v < *p.min) {
    return "must be at least " + nlohmann::json(*p.min).dump();
  }
  if (p.max && v > *p.max) {
    return "must be at most " + nlohmann::json(*p.max).dump();
  }
  return {};
}

Result<nlohmann::json> complete(const PluginNodeSpec& spec, const nlohmann::json& given) {
  if (!given.is_null() && !given.is_object()) {
    return Error{"Parameters of '" + spec.name + "' must be an object."};
  }
  nlohmann::json out = nlohmann::json::object();
  for (const ParamSchema& p : spec.params) {
    const bool set = given.is_object() && given.contains(p.name);
    const nlohmann::json& value = set ? given[p.name] : p.default_value;
    if (const std::string why = check_value(p, value); !why.empty()) {
      return Error{"Parameter '" + p.name + "' of '" + spec.name + "' " + why + "."};
    }
    out[p.name] = value;
  }
  if (given.is_object()) {
    for (const auto& item : given.items()) {
      const bool known = std::ranges::any_of(
          spec.params, [&](const ParamSchema& p) { return p.name == item.key(); });
      if (!known) {
        return Error{"'" + spec.name + "' has no parameter '" + item.key() + "'."};
      }
    }
  }
  return out;
}

std::string validate_spec(PluginNodeSpec& spec) {
  if (spec.name.empty() || spec.name.find_first_of(" \t\n") != std::string::npos) {
    return "The node name must be text without spaces.";
  }
  if (spec.name.find('.') == std::string::npos) {
    return "The node name '" + spec.name +
           "' needs a namespace, such as 'myplugin.gamma', so it cannot clash with built-in nodes.";
  }
  if (!spec.op) {
    return "Node '" + spec.name + "' has no image operation.";
  }
  if (spec.output_names.empty()) {
    return "Node '" + spec.name + "' needs at least one output.";
  }
  std::set<std::string> ports;
  for (const std::vector<std::string>* names : {&spec.input_names, &spec.output_names}) {
    for (const std::string& n : *names) {
      if (n.empty() || !ports.insert(n).second) {
        return "Node '" + spec.name + "' has an empty or repeated port name.";
      }
    }
  }
  std::set<std::string> seen;
  for (ParamSchema& p : spec.params) {
    if (p.name.empty() || !seen.insert(p.name).second) {
      return "Node '" + spec.name + "' has an empty or repeated parameter name.";
    }
    if (p.type == ParamType::kChoice && p.choices.empty()) {
      return "Parameter '" + p.name + "' is a choice with no choices.";
    }
    if (!is_number_type(p.type) && (p.min || p.max)) {
      return "Parameter '" + p.name + "' has a range but is not a number.";
    }
    if (p.min && p.max && *p.min > *p.max) {
      return "Parameter '" + p.name + "' has a minimum above its maximum.";
    }
    if (p.default_value.is_null()) {
      p.default_value = neutral_default(p);
    }
    if (const std::string why = check_value(p, p.default_value); !why.empty()) {
      return "The default of parameter '" + p.name + "' " + why + ".";
    }
  }
  return {};
}

std::string check_image(const ImageFrame& f) {
  if (f.width <= 0 || f.height <= 0 ||
      f.rgba.size() != static_cast<std::size_t>(f.width) * static_cast<std::size_t>(f.height) * 4) {
    return "returned an image whose size does not match its pixels";
  }
  if (!std::ranges::all_of(f.rgba, [](float v) { return std::isfinite(v); })) {
    return "returned an image with non-finite pixels";
  }
  return {};
}

}  // namespace

const char* to_string(ParamType type) {
  switch (type) {
    case ParamType::kFloat:
      return "float";
    case ParamType::kInt:
      return "int";
    case ParamType::kBool:
      return "bool";
    case ParamType::kString:
      return "string";
    case ParamType::kChoice:
      return "choice";
  }
  return "unknown";
}

void NodePluginHost::record_error(const std::string& source, const std::string& message) {
  errors_->push_back(NodePluginError{.source = source, .message = message});
}

Status NodePluginHost::register_node(PluginNodeSpec spec) {
  if (const std::string why = validate_spec(spec); !why.empty()) {
    record_error(spec.source, why);
    return Error{why};
  }
  NodeType type;
  type.name = spec.name;
  type.version = spec.version;
  for (const std::string& n : spec.input_names) {
    type.inputs.push_back(PortSpec{.name = n, .type = "image"});
  }
  for (const std::string& n : spec.output_names) {
    type.outputs.push_back(PortSpec{.name = n, .type = "image"});
  }
  type.eval = [spec, log = errors_](const nlohmann::json& params,
                                    const std::map<std::string, GraphValue>& inputs)
      -> Result<std::map<std::string, GraphValue>> {
    const auto fail = [&](const std::string& message) {
      log->push_back(NodePluginError{.source = spec.source, .message = spec.name + ": " + message});
      return Result<std::map<std::string, GraphValue>>(Error{spec.name + ": " + message});
    };
    auto checked = complete(spec, params);
    if (!checked.ok()) {
      return fail(checked.error().message);
    }
    std::vector<ImageFrame> in;
    in.reserve(spec.input_names.size());
    for (const std::string& n : spec.input_names) {
      in.push_back(*std::any_cast<ImagePtr>(inputs.at(n).data));
    }
    std::vector<ImageFrame> out;
    try {
      out = spec.op(checked.value(), in);
    } catch (const std::exception& e) {
      return fail(std::string("the plugin raised: ") + e.what());
    } catch (...) {
      return fail("the plugin raised an unknown error");
    }
    if (out.size() != spec.output_names.size()) {
      return fail("the plugin returned " + std::to_string(out.size()) + " image(s), expected " +
                  std::to_string(spec.output_names.size()));
    }
    std::map<std::string, GraphValue> result;
    for (std::size_t i = 0; i < out.size(); ++i) {
      if (const std::string why = check_image(out[i]); !why.empty()) {
        return fail(why);
      }
      result[spec.output_names[i]] = image_value(std::move(out[i]));
    }
    return result;
  };
  if (!registry_->add(std::move(type))) {
    const std::string why = "A node named '" + spec.name + "' is already registered.";
    record_error(spec.source, why);
    return Error{why};
  }
  const std::string name = spec.name;
  specs_.emplace(name, std::move(spec));
  return ok_status();
}

nlohmann::json NodePluginHost::schema_of(const std::string& name) const {
  const auto it = specs_.find(name);
  if (it == specs_.end()) {
    return nullptr;
  }
  const PluginNodeSpec& s = it->second;
  nlohmann::json params = nlohmann::json::array();
  for (const ParamSchema& p : s.params) {
    nlohmann::json j = {{"name", p.name},
                        {"type", to_string(p.type)},
                        {"default", p.default_value},
                        {"doc", p.doc}};
    if (p.min) {
      j["min"] = *p.min;
    }
    if (p.max) {
      j["max"] = *p.max;
    }
    if (p.type == ParamType::kChoice) {
      j["choices"] = p.choices;
    }
    params.push_back(std::move(j));
  }
  return {{"name", s.name},          {"version", s.version},
          {"inputs", s.input_names}, {"outputs", s.output_names},
          {"params", params},        {"source", s.source}};
}

std::vector<std::string> NodePluginHost::node_names() const {
  std::vector<std::string> names;
  names.reserve(specs_.size());
  for (const auto& entry : specs_) {
    names.push_back(entry.first);
  }
  return names;
}

Result<nlohmann::json> NodePluginHost::complete_params(const std::string& name,
                                                       const nlohmann::json& params) const {
  const auto it = specs_.find(name);
  if (it == specs_.end()) {
    return Error{"'" + name + "' is not a plugin node."};
  }
  return complete(it->second, params);
}

}  // namespace librecam
