// Processing graph core (chunk 11A).

#include "librecam/graph.hpp"

#include <catch2/catch_test_macros.hpp>

using namespace librecam;
using nlohmann::json;

namespace {

GraphValue number(double v) {
  return GraphValue{.type = "number", .data = v};
}

PortSpec port(const char* name, const char* type) {
  return PortSpec{.name = name, .type = type};
}

double as_number(const GraphValue& v) {
  return std::any_cast<double>(v.data);
}

/// source(value) -> add(delta) -> out; "mix" takes two numbers.
NodeRegistry make_registry(int add_version = 1) {
  NodeRegistry reg;
  NodeType src;
  src.name = "source";
  src.outputs = {port("out", "number")};
  src.eval = [](const json& p, const std::map<std::string, GraphValue>&) {
    return Result<std::map<std::string, GraphValue>>(
        std::map<std::string, GraphValue>{{"out", number(p.value("value", 0.0))}});
  };
  reg.add(src);

  NodeType add;
  add.name = "add";
  add.version = add_version;
  add.inputs = {port("in", "number")};
  add.outputs = {port("out", "number")};
  add.eval = [](const json& p, const std::map<std::string, GraphValue>& in) {
    return Result<std::map<std::string, GraphValue>>(std::map<std::string, GraphValue>{
        {"out", number(as_number(in.at("in")) + p.value("delta", 1.0))}});
  };
  reg.add(add);

  NodeType mix;
  mix.name = "mix";
  mix.inputs = {port("a", "number"), port("b", "number")};
  mix.outputs = {port("out", "number")};
  mix.eval = [](const json&, const std::map<std::string, GraphValue>& in) {
    return Result<std::map<std::string, GraphValue>>(std::map<std::string, GraphValue>{
        {"out", number(as_number(in.at("a")) * 10 + as_number(in.at("b")))}});
  };
  reg.add(mix);

  NodeType img;
  img.name = "image_source";
  img.outputs = {port("out", "image")};
  img.eval = [](const json&, const std::map<std::string, GraphValue>&) {
    return Result<std::map<std::string, GraphValue>>(
        std::map<std::string, GraphValue>{{"out", GraphValue{.type = "image", .data = 0}}});
  };
  reg.add(img);

  NodeType boom;
  boom.name = "boom";
  boom.outputs = {port("out", "number")};
  boom.eval = [](const json&, const std::map<std::string, GraphValue>&) {
    return Result<std::map<std::string, GraphValue>>(Error{"boom failed"});
  };
  reg.add(boom);
  return reg;
}

Graph chain(const NodeRegistry& reg) {
  Graph g(reg);
  REQUIRE(g.add_node({"s", "source", json{{"value", 2.0}}}).ok());
  REQUIRE(g.add_node({"a1", "add", json{{"delta", 1.0}}}).ok());
  REQUIRE(g.add_node({"a2", "add", json{{"delta", 10.0}}}).ok());
  REQUIRE(g.connect({"s", "out", "a1", "in"}).ok());
  REQUIRE(g.connect({"a1", "out", "a2", "in"}).ok());
  return g;
}

}  // namespace

TEST_CASE("graph: nodes and edges are validated", "[graph]") {
  const NodeRegistry reg = make_registry();
  Graph g(reg);
  REQUIRE(g.add_node({"s", "source", {}}).ok());
  CHECK_FALSE(g.add_node({"s", "source", {}}).ok());
  CHECK_FALSE(g.add_node({"x", "no_such_type", {}}).ok());
  REQUIRE(g.add_node({"a", "add", {}}).ok());
  REQUIRE(g.add_node({"im", "image_source", {}}).ok());
  CHECK_FALSE(g.connect({"im", "out", "a", "in"}).ok());     // image into number
  CHECK_FALSE(g.connect({"s", "nope", "a", "in"}).ok());     // unknown port
  CHECK_FALSE(g.connect({"s", "out", "ghost", "in"}).ok());  // unknown node
  REQUIRE(g.connect({"s", "out", "a", "in"}).ok());
  CHECK_FALSE(g.connect({"s", "out", "a", "in"}).ok());  // input already fed
  CHECK(g.edges().size() == 1);
}

TEST_CASE("graph: a cycle is rejected and leaves the graph unchanged", "[graph]") {
  const NodeRegistry reg = make_registry();
  Graph g(reg);
  REQUIRE(g.add_node({"a", "add", {}}).ok());
  REQUIRE(g.add_node({"b", "add", {}}).ok());
  REQUIRE(g.connect({"a", "out", "b", "in"}).ok());
  const Status closing =
      g.connect({.from_node = "b", .from_port = "out", .to_node = "a", .to_port = "in"});
  CHECK_FALSE(closing.ok());
  CHECK(g.edges().size() == 1);
  CHECK_FALSE(g.connect({"a", "out", "a", "in"}).ok());  // self loop
}

TEST_CASE("graph: topological order is deterministic and respects edges", "[graph]") {
  const NodeRegistry reg = make_registry();
  Graph g(reg);
  for (const char* id : {"z", "m", "a"}) {
    REQUIRE(g.add_node({id, "source", {}}).ok());
  }
  REQUIRE(g.add_node({"mix", "mix", {}}).ok());
  REQUIRE(g.connect({"z", "out", "mix", "a"}).ok());
  REQUIRE(g.connect({"a", "out", "mix", "b"}).ok());
  const std::vector<std::string> order = g.topological_order();
  CHECK(order == std::vector<std::string>{"a", "m", "z", "mix"});
}

TEST_CASE("graph: evaluation runs the chain", "[graph]") {
  const NodeRegistry reg = make_registry();
  Graph g = chain(reg);
  const auto out = g.evaluate("a2");
  REQUIRE(out.ok());
  CHECK(as_number(out.value().at("out")) == 13.0);
  CHECK(g.stats().evaluated == 3);
}

TEST_CASE("graph: an unchanged subgraph is not run again", "[graph]") {
  const NodeRegistry reg = make_registry();
  Graph g = chain(reg);
  REQUIRE(g.evaluate("a2").ok());
  REQUIRE(g.evaluate("a2").ok());
  CHECK(g.stats().evaluated == 3);
  CHECK(g.stats().cache_hits >= 1);

  // Changing the last node's params reruns only that node.
  REQUIRE(g.set_params("a2", json{{"delta", 20.0}}).ok());
  const auto out = g.evaluate("a2");
  REQUIRE(out.ok());
  CHECK(as_number(out.value().at("out")) == 23.0);
  CHECK(g.stats().evaluated == 4);

  // Changing the source reruns everything downstream.
  REQUIRE(g.set_params("s", json{{"value", 5.0}}).ok());
  REQUIRE(g.evaluate("a2").ok());
  CHECK(g.stats().evaluated == 7);
}

TEST_CASE("graph: a node version change is a different digest", "[graph]") {
  const NodeRegistry v1 = make_registry(1);
  const NodeRegistry v2 = make_registry(2);
  const Graph g1 = chain(v1);
  const Graph g2 = chain(v2);
  CHECK(g1.digest("s").value() == g2.digest("s").value());
  CHECK(g1.digest("a2").value() != g2.digest("a2").value());
  CHECK_FALSE(g1.digest("ghost").ok());
}

TEST_CASE("graph: equal graphs have equal digests regardless of build order", "[graph]") {
  const NodeRegistry reg = make_registry();
  Graph a = chain(reg);
  Graph b(reg);
  REQUIRE(b.add_node({"a2", "add", json{{"delta", 10.0}}}).ok());
  REQUIRE(b.add_node({"a1", "add", json{{"delta", 1.0}}}).ok());
  REQUIRE(b.add_node({"s", "source", json{{"value", 2.0}}}).ok());
  REQUIRE(b.connect({"a1", "out", "a2", "in"}).ok());
  REQUIRE(b.connect({"s", "out", "a1", "in"}).ok());
  CHECK(a.digest("a2").value() == b.digest("a2").value());
  CHECK(a.to_json() == b.to_json());
}

TEST_CASE("graph: errors and missing inputs surface", "[graph]") {
  const NodeRegistry reg = make_registry();
  Graph g(reg);
  REQUIRE(g.add_node({"b", "boom", {}}).ok());
  REQUIRE(g.add_node({"a", "add", {}}).ok());
  const auto unfed = g.evaluate("a");
  REQUIRE_FALSE(unfed.ok());
  CHECK(unfed.error().message.find("in") != std::string::npos);
  REQUIRE(g.connect({"b", "out", "a", "in"}).ok());
  const auto failed = g.evaluate("a");
  REQUIRE_FALSE(failed.ok());
  CHECK(failed.error().message.find("boom failed") != std::string::npos);
  CHECK_FALSE(g.evaluate("ghost").ok());
}

TEST_CASE("graph: json round trip", "[graph]") {
  const NodeRegistry reg = make_registry();
  const Graph g = chain(reg);
  const json j = g.to_json();
  const auto back = Graph::from_json(reg, j);
  REQUIRE(back.ok());
  CHECK(back.value().to_json() == j);
  Graph copy = back.value();
  CHECK(as_number(copy.evaluate("a2").value().at("out")) == 13.0);
}

TEST_CASE("graph: from_json rejects bad input", "[graph]") {
  const NodeRegistry reg = make_registry();
  const json good = chain(reg).to_json();

  json unknown = good;
  unknown["nodes"][0]["type"] = "no_such_type";
  CHECK_FALSE(Graph::from_json(reg, unknown).ok());

  json newer = good;
  for (auto& n : newer["nodes"]) {
    if (n["type"] == "add") n["version"] = 99;
  }
  const auto too_new = Graph::from_json(reg, newer);
  REQUIRE_FALSE(too_new.ok());
  CHECK(too_new.error().message.find("newer") != std::string::npos);

  json cyclic = {
      {"nodes",
       {{{"id", "x"}, {"type", "add"}, {"version", 1}, {"params", json::object()}},
        {{"id", "y"}, {"type", "add"}, {"version", 1}, {"params", json::object()}}}},
      {"edges",
       {{{"from_node", "x"}, {"from_port", "out"}, {"to_node", "y"}, {"to_port", "in"}},
        {{"from_node", "y"}, {"from_port", "out"}, {"to_node", "x"}, {"to_port", "in"}}}}};
  const auto looped = Graph::from_json(reg, cyclic);
  REQUIRE_FALSE(looped.ok());
  CHECK(looped.error().message.find("cycle") != std::string::npos);

  CHECK_FALSE(Graph::from_json(reg, json::array()).ok());
}

TEST_CASE("graph: disconnect and remove_node edit the graph", "[graph]") {
  const NodeRegistry reg = make_registry();
  Graph g = chain(reg);
  CHECK_FALSE(g.disconnect("a2", "nope").ok());
  REQUIRE(g.disconnect("a2", "in").ok());
  CHECK(g.edges().size() == 1);
  CHECK_FALSE(g.evaluate("a2").ok());  // unfed again
  REQUIRE(
      g.connect({.from_node = "a1", .from_port = "out", .to_node = "a2", .to_port = "in"}).ok());

  REQUIRE(g.remove_node("a1").ok());
  CHECK(g.nodes().size() == 2);
  CHECK(g.edges().empty());  // both edges touched a1
  CHECK_FALSE(g.remove_node("a1").ok());
  // The id can be used again and the cycle check forgets the removed node.
  REQUIRE(g.add_node({.id = "a1", .type = "add", .params = {}}).ok());
  REQUIRE(
      g.connect({.from_node = "a2", .from_port = "out", .to_node = "a1", .to_port = "in"}).ok());
}

TEST_CASE("graph: a node version that is not a whole number is an error, not a throw", "[graph]") {
  const NodeRegistry reg = make_registry();
  json j = chain(reg).to_json();
  for (const json bad : {json::object(), json::array(), json("one"), json(1.5), json(nullptr)}) {
    j["nodes"][0]["version"] = bad;
    Result<Graph> r = Graph::from_json(reg, j);
    CHECK_FALSE(r.ok());
  }
}
