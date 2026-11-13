#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <stdexcept>
#include <string>

#include "python/node_plugins.hpp"

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;
using nlohmann::json;

namespace {

ImageFrame flat(int w, int h, float v) {
  ImageFrame f;
  f.width = w;
  f.height = h;
  f.rgba.assign(static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 4, v);
  return f;
}

PluginNodeSpec gamma_spec() {
  PluginNodeSpec s;
  s.name = "sample.gamma";
  s.input_names = {"in"};
  s.output_names = {"out"};
  s.source = "sample_node.py";
  s.params = {ParamSchema{.name = "gamma",
                          .type = ParamType::kFloat,
                          .default_value = 1.0,
                          .min = 0.1,
                          .max = 5.0,
                          .choices = {},
                          .doc = "Display gamma."}};
  s.op = [](const json& p, const std::vector<ImageFrame>& in) {
    ImageFrame out = in.at(0);
    const double inv = 1.0 / p.at("gamma").get<double>();
    for (float& v : out.rgba) {
      v = static_cast<float>(std::pow(v, inv));
    }
    return std::vector<ImageFrame>{out};
  };
  return s;
}

/// A graph of one plugin node fed by a stand-in source image.
Result<std::map<std::string, GraphValue>> run(NodeRegistry& reg, const std::string& node,
                                              const json& params, const ImageFrame& source) {
  NodeType src;
  src.name = "test_source";
  src.outputs = {PortSpec{.name = "out", .type = "image"}};
  src.eval = [source](const json&, const std::map<std::string, GraphValue>&) {
    return Result<std::map<std::string, GraphValue>>(
        std::map<std::string, GraphValue>{{"out", image_value(source)}});
  };
  reg.add(src);
  Graph g(reg);
  REQUIRE(g.add_node({.id = "s", .type = "test_source", .params = {}}).ok());
  REQUIRE(g.add_node({.id = "n", .type = node, .params = params}).ok());
  REQUIRE(g.connect({.from_node = "s", .from_port = "out", .to_node = "n", .to_port = "in"}).ok());
  return g.evaluate("n");
}

}  // namespace

TEST_CASE("node_plugin_host: a registered node runs inside a graph", "[node_plugin_host]") {
  NodeRegistry reg;
  NodePluginHost host(reg);
  REQUIRE(host.register_node(gamma_spec()).ok());
  CHECK(host.node_names() == std::vector<std::string>{"sample.gamma"});

  const auto out = run(reg, "sample.gamma", json{{"gamma", 2.0}}, flat(4, 3, 0.25F));
  REQUIRE(out.ok());
  const auto image = std::any_cast<ImagePtr>(out.value().at("out").data);
  CHECK(image->rgba[0] == Approx(0.5F));  // sqrt(0.25)
  CHECK(host.errors().empty());
}

TEST_CASE("node_plugin_host: parameters are defaulted and checked", "[node_plugin_host]") {
  NodeRegistry reg;
  NodePluginHost host(reg);
  REQUIRE(host.register_node(gamma_spec()).ok());

  CHECK(host.complete_params("sample.gamma", json::object()).value()["gamma"] == 1.0);
  CHECK(host.complete_params("sample.gamma", nullptr).value()["gamma"] == 1.0);
  CHECK_FALSE(host.complete_params("sample.gamma", json{{"gamma", 9.0}}).ok());  // above max
  CHECK_FALSE(host.complete_params("sample.gamma", json{{"gamma", 0.0}}).ok());  // below min
  CHECK_FALSE(host.complete_params("sample.gamma", json{{"gamma", "x"}}).ok());  // wrong type
  CHECK_FALSE(host.complete_params("sample.gamma", json{{"gama", 2.0}}).ok());   // unknown name
  CHECK_FALSE(host.complete_params("sample.gamma", json::array()).ok());
  CHECK_FALSE(host.complete_params("nope.node", json::object()).ok());

  // The same checks guard a run: nothing reaches the op unchecked.
  const auto bad = run(reg, "sample.gamma", json{{"gamma", 9.0}}, flat(2, 2, 0.5F));
  REQUIRE_FALSE(bad.ok());
  CHECK(bad.error().message.find("at most") != std::string::npos);
  CHECK(host.errors().size() == 1);
}

TEST_CASE("node_plugin_host: every parameter type is checked", "[node_plugin_host]") {
  NodeRegistry reg;
  NodePluginHost host(reg);
  PluginNodeSpec s = gamma_spec();
  s.name = "sample.kinds";
  s.params = {ParamSchema{.name = "n", .type = ParamType::kInt, .min = 1.0, .max = 8.0},
              ParamSchema{.name = "on", .type = ParamType::kBool},
              ParamSchema{.name = "label", .type = ParamType::kString},
              ParamSchema{.name = "mode", .type = ParamType::kChoice, .choices = {"soft", "hard"}}};
  REQUIRE(host.register_node(s).ok());
  const json defaults = host.complete_params("sample.kinds", json::object()).value();
  CHECK(defaults["n"] == 1);  // clamped to the minimum
  CHECK(defaults["on"] == false);
  CHECK(defaults["label"] == "");
  CHECK(defaults["mode"] == "soft");
  CHECK_FALSE(host.complete_params("sample.kinds", json{{"n", 2.5}}).ok());
  CHECK_FALSE(host.complete_params("sample.kinds", json{{"on", 1}}).ok());
  CHECK_FALSE(host.complete_params("sample.kinds", json{{"label", 5}}).ok());
  CHECK_FALSE(host.complete_params("sample.kinds", json{{"mode", "medium"}}).ok());
  CHECK(host.complete_params("sample.kinds", json{{"mode", "hard"}, {"n", 8}}).ok());
}

TEST_CASE("node_plugin_host: the schema is exported for the inspector", "[node_plugin_host]") {
  NodeRegistry reg;
  NodePluginHost host(reg);
  REQUIRE(host.register_node(gamma_spec()).ok());
  const json schema = host.schema_of("sample.gamma");
  CHECK(schema["name"] == "sample.gamma");
  CHECK(schema["inputs"] == json::array({"in"}));
  CHECK(schema["params"][0]["name"] == "gamma");
  CHECK(schema["params"][0]["type"] == "float");
  CHECK(schema["params"][0]["min"] == 0.1);
  CHECK(schema["params"][0]["doc"] == "Display gamma.");
  CHECK(schema["source"] == "sample_node.py");
  CHECK(host.schema_of("read").is_null());  // built-in nodes are not plugin nodes
}

TEST_CASE("node_plugin_host: a plugin that raises is contained", "[node_plugin_host]") {
  NodeRegistry reg;
  NodePluginHost host(reg);
  PluginNodeSpec s = gamma_spec();
  s.name = "sample.explode";
  s.op = [](const json&, const std::vector<ImageFrame>&) -> std::vector<ImageFrame> {
    throw std::runtime_error("division by zero in plugin");
  };
  REQUIRE(host.register_node(s).ok());
  REQUIRE(host.register_node(gamma_spec()).ok());

  const auto out = run(reg, "sample.explode", json::object(), flat(2, 2, 0.5F));
  REQUIRE_FALSE(out.ok());
  CHECK(out.error().message.find("division by zero") != std::string::npos);
  REQUIRE(host.errors().size() == 1);
  CHECK(host.errors()[0].source == "sample_node.py");

  // The other plugin node still works.
  CHECK(run(reg, "sample.gamma", json::object(), flat(2, 2, 0.5F)).ok());

  PluginNodeSpec odd = gamma_spec();
  odd.name = "sample.odd";
  odd.op = [](const json&, const std::vector<ImageFrame>&) -> std::vector<ImageFrame> {
    throw 42;  // NOLINT(hicpp-exception-baseclass,bugprone-std-exception-baseclass)
  };
  REQUIRE(host.register_node(odd).ok());
  CHECK_FALSE(run(reg, "sample.odd", json::object(), flat(2, 2, 0.5F)).ok());
}

TEST_CASE("node_plugin_host: malformed results are errors", "[node_plugin_host]") {
  NodeRegistry reg;
  NodePluginHost host(reg);
  const auto make = [&](const char* name, ImageOpFn op) {
    PluginNodeSpec s = gamma_spec();
    s.name = name;
    s.op = std::move(op);
    REQUIRE(host.register_node(s).ok());
  };
  make("sample.none",
       [](const json&, const std::vector<ImageFrame>&) { return std::vector<ImageFrame>{}; });
  make("sample.torn", [](const json&, const std::vector<ImageFrame>&) {
    ImageFrame f = flat(2, 2, 0.5F);
    f.rgba.pop_back();
    return std::vector<ImageFrame>{f};
  });
  make("sample.nan", [](const json&, const std::vector<ImageFrame>&) {
    ImageFrame f = flat(2, 2, 0.5F);
    f.rgba[3] = std::nanf("");
    return std::vector<ImageFrame>{f};
  });
  CHECK_FALSE(run(reg, "sample.none", json::object(), flat(2, 2, 0.5F)).ok());
  CHECK_FALSE(run(reg, "sample.torn", json::object(), flat(2, 2, 0.5F)).ok());
  const auto nan = run(reg, "sample.nan", json::object(), flat(2, 2, 0.5F));
  REQUIRE_FALSE(nan.ok());
  CHECK(nan.error().message.find("non-finite") != std::string::npos);
  CHECK(host.errors().size() == 3);
}

TEST_CASE("node_plugin_host: bad descriptions are refused and recorded", "[node_plugin_host]") {
  NodeRegistry reg;
  NodePluginHost host(reg);
  const auto refuse = [&](const std::function<void(PluginNodeSpec&)>& mutate) {
    PluginNodeSpec s = gamma_spec();
    mutate(s);
    CHECK_FALSE(host.register_node(s).ok());
  };
  refuse([](PluginNodeSpec& s) { s.name = ""; });
  refuse([](PluginNodeSpec& s) { s.name = "has space.x"; });
  refuse([](PluginNodeSpec& s) { s.name = "gamma"; });  // no namespace
  refuse([](PluginNodeSpec& s) { s.op = nullptr; });
  refuse([](PluginNodeSpec& s) { s.output_names.clear(); });
  refuse([](PluginNodeSpec& s) { s.input_names = {"a", "a"}; });
  refuse([](PluginNodeSpec& s) { s.output_names = {"in"}; });  // clashes with the input
  refuse([](PluginNodeSpec& s) { s.params.push_back(s.params[0]); });
  refuse([](PluginNodeSpec& s) { s.params[0].min = 9.0; });  // above max
  refuse([](PluginNodeSpec& s) { s.params[0].default_value = 99.0; });
  refuse(
      [](PluginNodeSpec& s) { s.params = {ParamSchema{.name = "m", .type = ParamType::kChoice}}; });
  refuse([](PluginNodeSpec& s) {
    s.params = {ParamSchema{.name = "t", .type = ParamType::kString, .min = 1.0}};
  });
  CHECK(host.errors().size() == 12);
  CHECK(host.node_names().empty());

  REQUIRE(host.register_node(gamma_spec()).ok());
  CHECK_FALSE(host.register_node(gamma_spec()).ok());  // duplicate
  host.record_error("broken.py", "SyntaxError: invalid syntax");
  CHECK(host.errors().back().source == "broken.py");
}

TEST_CASE("node_plugin_host: a built-in name cannot be taken over", "[node_plugin_host]") {
  NodeRegistry reg;
  register_v1_nodes(reg);
  NodePluginHost host(reg);
  PluginNodeSpec s = gamma_spec();
  s.name = "read";
  CHECK_FALSE(host.register_node(s).ok());
  s.name = "undistort";
  CHECK_FALSE(host.register_node(s).ok());
  REQUIRE(host.register_node(gamma_spec()).ok());
  CHECK(reg.find("read") != nullptr);
  CHECK(reg.find("sample.gamma") != nullptr);
}
