#include "graph/graph_editor.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <string>
#include <vector>

using namespace librecam;  // NOLINT(google-build-using-namespace)
using nlohmann::json;

namespace {

NodeRegistry make_registry() {
  NodeRegistry reg;
  register_v1_nodes(reg);
  NodeType src;
  src.name = "test_source";
  src.outputs = {PortSpec{.name = "out", .type = "image"}};
  src.eval = [](const json& params, const std::map<std::string, GraphValue>&) {
    ImageFrame f;
    f.width = params.value("w", 8);
    f.height = params.value("h", 4);
    f.rgba.assign(static_cast<std::size_t>(f.width) * f.height * 4, 0.5F);
    return Result<std::map<std::string, GraphValue>>(
        std::map<std::string, GraphValue>{{"out", image_value(std::move(f))}});
  };
  reg.add(src);
  return reg;
}

double px(const GraphEditorModel& m, const std::string& id) {
  return m.position(id).value_or(NodePosition{.x = -1e9, .y = -1e9}).x;
}

double py(const GraphEditorModel& m, const std::string& id) {
  return m.position(id).value_or(NodePosition{.x = -1e9, .y = -1e9}).y;
}

GraphEdge edge(const char* a, const char* b) {
  return GraphEdge{.from_node = a, .from_port = "out", .to_node = b, .to_port = "in"};
}

}  // namespace

TEST_CASE("graph_editor: keyboard-first node creation", "[graph_editor]") {
  const NodeRegistry reg = make_registry();
  GraphEditorModel m(reg);

  const auto hits = m.search_types("st");
  REQUIRE_FALSE(hits.empty());
  CHECK(hits.front().name == "stabilize");  // prefix beats the later matches
  CHECK(m.search_types("STAB").front().name == "stabilize");
  CHECK(m.search_types("uds").front().name == "undistort");  // subsequence
  CHECK(m.search_types("zzz").empty());
  CHECK(m.search_types("").size() >= 6);  // everything, alphabetical
  CHECK(m.search_types("").front().name == "proxy");

  const auto id = m.create_from_query("wri", 40, 50);
  REQUIRE(id.ok());
  CHECK(m.graph().nodes().size() == 1);
  CHECK(m.graph().nodes()[0].type == "write");
  CHECK(px(m, id.value()) == 40.0);
  CHECK_FALSE(m.create_from_query("zzz", 0, 0).ok());
  CHECK_FALSE(m.create_node("nope", 0, 0).ok());

  const auto id2 = m.create_node("write", 0, 0);
  REQUIRE(id2.ok());
  CHECK(id2.value() != id.value());  // ids stay unique
}

TEST_CASE("graph_editor: connect, disconnect, remove with undo", "[graph_editor]") {
  const NodeRegistry reg = make_registry();
  GraphEditorModel m(reg);
  const std::string a = m.create_node("test_source", 0, 0).value();
  const std::string b = m.create_node("stabilize", 200, 0).value();
  REQUIRE(m.connect(edge(a.c_str(), b.c_str())).ok());
  CHECK_FALSE(m.connect(edge(a.c_str(), b.c_str())).ok());  // already fed
  CHECK(m.graph().edges().size() == 1);

  REQUIRE(m.disconnect(b, "in").ok());
  CHECK(m.graph().edges().empty());
  REQUIRE(m.undo());
  CHECK(m.graph().edges().size() == 1);
  REQUIRE(m.redo());
  CHECK(m.graph().edges().empty());
  REQUIRE(m.undo());

  REQUIRE(m.remove_node(a).ok());
  CHECK(m.graph().nodes().size() == 1);
  CHECK(m.graph().edges().empty());
  REQUIRE(m.undo());
  CHECK(m.graph().nodes().size() == 2);
  CHECK(m.graph().edges().size() == 1);
  CHECK(m.position(a).has_value());  // layout comes back with the node
}

TEST_CASE("graph_editor: a failed edit is not an undo step", "[graph_editor]") {
  const NodeRegistry reg = make_registry();
  GraphEditorModel m(reg);
  const std::string a = m.create_node("test_source", 0, 0).value();
  REQUIRE(m.undo());  // the create
  CHECK_FALSE(m.can_undo());
  CHECK_FALSE(m.connect(edge("ghost", "ghost2")).ok());
  CHECK_FALSE(m.can_undo());
  CHECK_FALSE(m.remove_node(a).ok());
  CHECK_FALSE(m.can_undo());
}

TEST_CASE("graph_editor: a new edit clears redo and the history is bounded", "[graph_editor]") {
  const NodeRegistry reg = make_registry();
  GraphEditorModel m(reg);
  REQUIRE(m.create_node("write", 0, 0).ok());
  REQUIRE(m.undo());
  CHECK(m.can_redo());
  REQUIRE(m.create_node("write", 0, 0).ok());
  CHECK_FALSE(m.can_redo());

  for (int i = 0; i < 150; ++i) {
    REQUIRE(m.create_node("write", i, i).ok());
  }
  int steps = 0;
  while (m.undo()) {
    ++steps;
  }
  CHECK(steps == static_cast<int>(GraphEditorModel::kUndoLimit));
}

TEST_CASE("graph_editor: dragging is one undo step per node", "[graph_editor]") {
  const NodeRegistry reg = make_registry();
  GraphEditorModel m(reg);
  const std::string a = m.create_node("write", 10, 10).value();
  for (int i = 1; i <= 20; ++i) {
    REQUIRE(m.move_node(a, 10 + i, 10).ok());
  }
  CHECK(px(m, a) == 30.0);
  REQUIRE(m.undo());
  CHECK(px(m, a) == 10.0);  // back to before the drag
  REQUIRE(m.undo());        // the create
  CHECK_FALSE(m.can_undo());
  CHECK_FALSE(m.move_node("ghost", 0, 0).ok());
}

TEST_CASE("graph_editor: parameter edits merge per parameter", "[graph_editor]") {
  const NodeRegistry reg = make_registry();
  GraphEditorModel m(reg);
  const std::string s = m.create_node("stabilize", 0, 0).value();
  for (int i = 1; i <= 10; ++i) {
    REQUIRE(m.set_param(s, "dx", i).ok());
  }
  REQUIRE(m.set_param(s, "dy", 2).ok());
  const auto info = m.inspect(s);
  REQUIRE(info.ok());
  CHECK(info.value().params["dx"] == 10);
  CHECK(info.value().params["dy"] == 2);
  REQUIRE(m.undo());  // dy
  CHECK_FALSE(m.inspect(s).value().params.contains("dy"));
  REQUIRE(m.undo());  // the dx drag, whole
  CHECK_FALSE(m.inspect(s).value().params.contains("dx"));
  CHECK_FALSE(m.set_param("ghost", "dx", 1).ok());
}

TEST_CASE("graph_editor: inspector lists ports and what feeds them", "[graph_editor]") {
  const NodeRegistry reg = make_registry();
  GraphEditorModel m(reg);
  const std::string a = m.create_node("test_source", 0, 0).value();
  const std::string b = m.create_node("stabilize", 0, 0).value();
  REQUIRE(m.connect(edge(a.c_str(), b.c_str())).ok());
  const NodeInfo info = m.inspect(b).value();
  CHECK(info.type == "stabilize");
  CHECK(info.version == 1);
  REQUIRE(info.inputs.size() == 1);
  CHECK(info.inputs[0].type == "image");
  CHECK(info.fed_by.at("in") == a + ".out");
  CHECK_FALSE(m.inspect("ghost").ok());
}

TEST_CASE("graph_editor: selection by click and rubber band", "[graph_editor]") {
  const NodeRegistry reg = make_registry();
  GraphEditorModel m(reg);
  const std::string a = m.create_node("write", 0, 0).value();
  const std::string b = m.create_node("write", 300, 0).value();
  const std::string c = m.create_node("write", 0, 300).value();

  m.select(a);
  m.select(b, true);
  CHECK(m.selection() == std::set<std::string>{a, b});
  m.select(c);
  CHECK(m.selection() == std::set<std::string>{c});

  m.select_in_rect({-10, -10, 400, 100});
  CHECK(m.selection() == std::set<std::string>{a, b});
  m.select_in_rect({-10, 290, 50, 50}, true);
  CHECK(m.selection().size() == 3);
  m.clear_selection();
  CHECK(m.selection().empty());

  const NodeRect r = m.node_rect(a).value_or(NodeRect{});
  CHECK(r.width == GraphEditorModel::kNodeWidth);
  CHECK(r.height > GraphEditorModel::kNodeHeaderHeight);
  CHECK_FALSE(m.node_rect("ghost").has_value());
}

TEST_CASE("graph_editor: remove_selected drops nodes and their edges", "[graph_editor]") {
  const NodeRegistry reg = make_registry();
  GraphEditorModel m(reg);
  const std::string a = m.create_node("test_source", 0, 0).value();
  const std::string b = m.create_node("stabilize", 0, 0).value();
  const std::string c = m.create_node("write", 0, 0).value();
  REQUIRE(m.connect(edge(a.c_str(), b.c_str())).ok());
  REQUIRE(m.connect(edge(b.c_str(), c.c_str())).ok());
  m.select(a);
  m.select(b, true);
  REQUIRE(m.remove_selected().ok());
  CHECK(m.graph().nodes().size() == 1);
  CHECK(m.graph().edges().empty());
  CHECK(m.selection().empty());
  REQUIRE(m.undo());  // one step for the whole removal
  CHECK(m.graph().nodes().size() == 3);
  CHECK(m.graph().edges().size() == 2);
  m.clear_selection();
  CHECK_FALSE(m.remove_selected().ok());  // nothing selected
}

TEST_CASE("graph_editor: copy and paste keeps inner edges and remaps ids", "[graph_editor]") {
  const NodeRegistry reg = make_registry();
  GraphEditorModel m(reg);
  const std::string a = m.create_node("test_source", 0, 0).value();
  const std::string b = m.create_node("stabilize", 200, 0).value();
  const std::string c = m.create_node("write", 400, 0).value();
  REQUIRE(m.connect(edge(a.c_str(), b.c_str())).ok());
  REQUIRE(m.connect(edge(b.c_str(), c.c_str())).ok());
  REQUIRE(m.set_param(b, "dx", 3).ok());

  m.select(a);
  m.select(b, true);
  const std::string clip = m.copy_selection();
  const auto pasted = m.paste(clip, 0, 150);
  REQUIRE(pasted.ok());
  REQUIRE(pasted.value().size() == 2);
  CHECK(m.graph().nodes().size() == 5);
  CHECK(m.graph().edges().size() == 3);  // a->b copied, b->c (leaves the selection) is not
  CHECK(m.selection() == std::set<std::string>(pasted.value().begin(), pasted.value().end()));

  const NodeInfo copy_b = m.inspect(pasted.value()[1]).value();
  CHECK(copy_b.params["dx"] == 3);
  CHECK(copy_b.fed_by.at("in") == pasted.value()[0] + ".out");
  CHECK(py(m, pasted.value()[0]) == 150.0);
  REQUIRE(m.undo());  // one step for the paste
  CHECK(m.graph().nodes().size() == 3);

  CHECK_FALSE(m.paste("not json", 0, 0).ok());
  CHECK_FALSE(
      m.paste("{\"nodes\": [{\"id\": \"x\", \"type\": \"nope\"}], \"edges\": []}", 0, 0).ok());
  CHECK(m.graph().nodes().size() == 3);  // a bad paste changes nothing
  m.clear_selection();
  CHECK(m.copy_selection().find("\"nodes\":[]") != std::string::npos);
}

TEST_CASE("graph_editor: previews are shrunk images, only for image outputs", "[graph_editor]") {
  const NodeRegistry reg = make_registry();
  GraphEditorModel m(reg);
  const std::string a = m.create_node("test_source", 0, 0).value();
  REQUIRE(m.set_param(a, "w", 64).ok());
  REQUIRE(m.set_param(a, "h", 32).ok());

  REQUIRE(m.preview(a, 16).has_value());
  const ImageFrame small = m.preview(a, 16).value_or(ImageFrame{});
  CHECK(small.width == 16);
  CHECK(small.height == 8);  // aspect kept
  REQUIRE(small.rgba.size() == 16U * 8U * 4U);
  CHECK(small.pixel(3, 3)[0] == Catch::Approx(0.5F));

  const ImageFrame big = m.preview(a, 1000).value_or(ImageFrame{});
  CHECK(big.width == 64);  // never enlarged

  const std::string w = m.create_node("write", 0, 0).value();  // outputs a path, not an image
  CHECK_FALSE(m.preview(w, 16).has_value());
  const std::string s = m.create_node("stabilize", 0, 0).value();  // unfed: does not evaluate
  CHECK_FALSE(m.preview(s, 16).has_value());
  CHECK_FALSE(m.preview_error().empty());
  CHECK_FALSE(m.preview("ghost", 16).has_value());
}

TEST_CASE("graph_editor: pan and zoom keep the point under the cursor", "[graph_editor]") {
  const NodeRegistry reg = make_registry();
  GraphEditorModel m(reg);
  m.pan(30, -20);
  CHECK(m.to_screen(0, 0).x == 30.0);
  const NodePosition before = m.to_scene(100, 100);
  m.zoom_at(2.0, 100, 100);
  const NodePosition after = m.to_scene(100, 100);
  CHECK(after.x == Catch::Approx(before.x));
  CHECK(after.y == Catch::Approx(before.y));
  CHECK(m.view().zoom == 2.0);
  m.zoom_at(1e6, 0, 0);
  CHECK(m.view().zoom == EditorView::kMaxZoom);
  m.zoom_at(1e-6, 0, 0);
  CHECK(m.view().zoom == EditorView::kMinZoom);
}

TEST_CASE("graph_editor: save and load keeps graph, positions and view", "[graph_editor]") {
  const NodeRegistry reg = make_registry();
  GraphEditorModel m(reg);
  const std::string a = m.create_node("test_source", 12, 34).value();
  const std::string b = m.create_node("stabilize", 56, 78).value();
  REQUIRE(m.connect(edge(a.c_str(), b.c_str())).ok());
  m.pan(5, 6);
  m.zoom_at(1.5, 0, 0);

  const json saved = m.to_json();
  const auto loaded = GraphEditorModel::from_json(reg, saved);
  REQUIRE(loaded.ok());
  CHECK(loaded.value().to_json() == saved);
  CHECK(px(loaded.value(), b) == 56.0);
  CHECK(loaded.value().view().zoom == 1.5);
  CHECK_FALSE(loaded.value().can_undo());  // loading starts a fresh history

  // Layout alone applies to a graph edited elsewhere; unknown ids are ignored.
  GraphEditorModel other(reg);
  const std::string o = other.create_node("test_source", 0, 0).value();
  json layout = m.layout_json();
  layout["positions"]["ghost"] = {{"x", 1}, {"y", 2}};
  other.load_layout(layout);
  CHECK(px(other, o) == 12.0);  // same id as `a`: ids are generated the same way
  CHECK_FALSE(other.position("ghost").has_value());

  CHECK_FALSE(GraphEditorModel::from_json(reg, json::array()).ok());
  json bad = saved;
  bad["graph"]["nodes"][0]["type"] = "nope";
  CHECK_FALSE(GraphEditorModel::from_json(reg, bad).ok());
}
