#include "graph/tracking_bridge.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cstdio>
#include <filesystem>
#include <string>

using namespace librecam;  // NOLINT(google-build-using-namespace)
using nlohmann::json;

namespace {

NodeRegistry make_registry() {
  NodeRegistry reg;
  register_v1_nodes(reg);
  return reg;
}

/// Writes shot.0001.exr .. shot.0003.exr; every pixel of frame n is (n, n, n, 1) / 10.
std::string make_shot(const char* dir_name) {
  const auto dir = std::filesystem::temp_directory_path() / dir_name;
  std::filesystem::remove_all(dir);  // files left by an earlier run are not ours to overwrite (the output guard)
  std::filesystem::create_directories(dir);
  for (int frame = 1; frame <= 3; ++frame) {
    ImageFrame image;
    image.width = 6;
    image.height = 4;
    image.rgba.assign(std::size_t{6} * 4 * 4, static_cast<float>(frame) / 10.0F);
    for (std::size_t i = 3; i < image.rgba.size(); i += 4) {
      image.rgba[i] = 1.0F;
    }
    NodeRegistry with_src = make_registry();
    NodeType src;
    src.name = "mem";
    src.outputs = {PortSpec{.name = "out", .type = "image"}};
    src.eval = [image](const json&, const std::map<std::string, GraphValue>&) {
      return Result<std::map<std::string, GraphValue>>(
          std::map<std::string, GraphValue>{{"out", image_value(image)}});
    };
    with_src.add(src);
    Graph g(with_src);
    char name[32];
    std::snprintf(name, sizeof name, "shot.%04d.exr", frame);
    REQUIRE(g.add_node({.id = "m", .type = "mem", .params = {}}).ok());
    REQUIRE(
        g.add_node({.id = "w", .type = "write", .params = json{{"path", (dir / name).string()}}})
            .ok());
    REQUIRE(
        g.connect({.from_node = "m", .from_port = "out", .to_node = "w", .to_port = "in"}).ok());
    REQUIRE(g.evaluate("w").ok());
  }
  return (dir / "shot.%04d.exr").string();
}

/// read -> proxy (red channel) -> [stabilize on a side branch].
json shot_graph(const std::string& pattern, double red_weight_mix = 0.0) {
  const NodeRegistry reg = make_registry();
  Graph g(reg);
  REQUIRE(g.add_node({.id = "read", .type = "read", .params = json{{"path", pattern}}}).ok());
  ProxySpec spec;
  spec.mix = MixKind::kRed;
  spec.saturation = 1.0 + red_weight_mix;
  REQUIRE(g.add_node({.id = "proxy", .type = "proxy", .params = spec.to_json()}).ok());
  REQUIRE(g.add_node({.id = "side", .type = "stabilize", .params = json::object()}).ok());
  REQUIRE(g.connect({.from_node = "read", .from_port = "out", .to_node = "proxy", .to_port = "in"})
              .ok());
  REQUIRE(g.connect({.from_node = "read", .from_port = "out", .to_node = "side", .to_port = "in"})
              .ok());
  return g.to_json();
}

}  // namespace

TEST_CASE("tracking_bridge: frames come from the chosen graph output", "[tracking_bridge]") {
  const NodeRegistry reg = make_registry();
  const std::string pattern = make_shot("librecam_bridge_a");
  TrackingBridge bridge(reg);
  REQUIRE(bridge.set_graph(shot_graph(pattern)).ok());
  REQUIRE(bridge.set_source("proxy").ok());

  for (int frame = 1; frame <= 3; ++frame) {
    const auto proxy = bridge.proxy_for_frame(frame);
    REQUIRE(proxy.ok());
    CHECK(proxy.value().width == 6);
    CHECK(proxy.value().at(2, 2) == Catch::Approx(frame / 10.0F).margin(1e-5));
  }
  CHECK_FALSE(bridge.proxy_for_frame(9).ok());  // no such frame
}

TEST_CASE("tracking_bridge: an image output goes through the default proxy", "[tracking_bridge]") {
  const NodeRegistry reg = make_registry();
  const std::string pattern = make_shot("librecam_bridge_b");
  TrackingBridge bridge(reg);
  REQUIRE(bridge.set_graph(shot_graph(pattern)).ok());
  REQUIRE(bridge.set_source("side").ok());  // image output
  const auto proxy = bridge.proxy_for_frame(2);
  REQUIRE(proxy.ok());
  CHECK(proxy.value().at(3, 1) == Catch::Approx(0.2F).margin(1e-4));  // luma of grey 0.2
}

TEST_CASE("tracking_bridge: frames are cached", "[tracking_bridge]") {
  const NodeRegistry reg = make_registry();
  const std::string pattern = make_shot("librecam_bridge_c");
  TrackingBridge bridge(reg);
  REQUIRE(bridge.set_graph(shot_graph(pattern)).ok());
  REQUIRE(bridge.set_source("proxy").ok());
  REQUIRE(bridge.proxy_for_frame(1).ok());
  const std::size_t after_first = bridge.stats().evaluated;
  REQUIRE(bridge.proxy_for_frame(1).ok());
  CHECK(bridge.stats().evaluated == after_first);
  REQUIRE(bridge.proxy_for_frame(2).ok());
  CHECK(bridge.stats().evaluated > after_first);
}

TEST_CASE("tracking_bridge: source is validated", "[tracking_bridge]") {
  const NodeRegistry reg = make_registry();
  const std::string pattern = make_shot("librecam_bridge_d");
  TrackingBridge bridge(reg);
  CHECK_FALSE(bridge.proxy_for_frame(1).ok());  // nothing chosen
  REQUIRE(bridge.set_graph(shot_graph(pattern)).ok());
  CHECK_FALSE(bridge.set_source("ghost").ok());
  REQUIRE(bridge.set_graph(json::array()).ok() == false);
  json with_write = shot_graph(pattern);
  with_write["nodes"].push_back(
      {{"id", "w"}, {"type", "write"}, {"version", 1}, {"params", {{"path", "/tmp/x.exr"}}}});
  REQUIRE(bridge.set_graph(with_write).ok());
  CHECK_FALSE(bridge.set_source("w").ok());  // outputs a path
  CHECK(bridge.source().empty());
}

TEST_CASE("tracking_bridge: digest ignores the frame, follows the pipeline", "[tracking_bridge]") {
  const NodeRegistry reg = make_registry();
  const std::string pattern = make_shot("librecam_bridge_e");
  TrackingBridge bridge(reg);
  CHECK(bridge.source_digest().empty());
  REQUIRE(bridge.set_graph(shot_graph(pattern)).ok());
  REQUIRE(bridge.set_source("proxy").ok());
  const std::string before = bridge.source_digest();
  REQUIRE_FALSE(before.empty());
  REQUIRE(bridge.proxy_for_frame(3).ok());
  CHECK(bridge.source_digest() == before);  // reading a frame does not change it
  REQUIRE(bridge.set_graph(shot_graph(pattern, 0.5)).ok());
  CHECK(bridge.source_digest() != before);
}

TEST_CASE("tracking_bridge: a graph change prompts for the trackers that used the old output",
          "[tracking_bridge]") {
  const NodeRegistry reg = make_registry();
  const std::string pattern = make_shot("librecam_bridge_f");
  TrackingBridge bridge(reg);
  REQUIRE(bridge.set_graph(shot_graph(pattern)).ok());
  REQUIRE(bridge.set_source("proxy").ok());
  bridge.record_tracked(7);
  bridge.record_tracked(3);
  CHECK_FALSE(bridge.pending_prompt().has_value());

  // Same graph again: nothing changed, no prompt.
  REQUIRE(bridge.set_graph(shot_graph(pattern)).ok());
  CHECK_FALSE(bridge.pending_prompt().has_value());

  REQUIRE(bridge.set_graph(shot_graph(pattern, 0.5)).ok());
  const auto prompt = bridge.pending_prompt();
  REQUIRE(prompt.has_value());
  CHECK(prompt.value_or(InvalidationPrompt{}).tracker_ids == std::vector<int>{3, 7});
  CHECK(prompt.value_or(InvalidationPrompt{}).message.find("2 trackers") != std::string::npos);

  // A tracker re-tracked on the new output is no longer stale.
  bridge.record_tracked(3);
  CHECK(bridge.pending_prompt().value_or(InvalidationPrompt{}).tracker_ids == std::vector<int>{7});

  const std::vector<int> dropped = bridge.invalidate_stale();
  CHECK(dropped == std::vector<int>{7});
  CHECK_FALSE(bridge.pending_prompt().has_value());
  CHECK(bridge.invalidate_stale().empty());
}

TEST_CASE("tracking_bridge: keeping stale results silences the prompt", "[tracking_bridge]") {
  const NodeRegistry reg = make_registry();
  const std::string pattern = make_shot("librecam_bridge_g");
  TrackingBridge bridge(reg);
  REQUIRE(bridge.set_graph(shot_graph(pattern)).ok());
  REQUIRE(bridge.set_source("proxy").ok());
  bridge.record_tracked(1);
  REQUIRE(bridge.set_graph(shot_graph(pattern, 0.5)).ok());
  REQUIRE(bridge.pending_prompt().has_value());
  bridge.accept_changes();
  CHECK_FALSE(bridge.pending_prompt().has_value());
  // ...and the next change prompts again.
  REQUIRE(bridge.set_graph(shot_graph(pattern, 0.25)).ok());
  CHECK(bridge.pending_prompt().has_value());
}

TEST_CASE("tracking_bridge: edits off the source's branch do not prompt", "[tracking_bridge]") {
  const NodeRegistry reg = make_registry();
  const std::string pattern = make_shot("librecam_bridge_h");
  TrackingBridge bridge(reg);
  REQUIRE(bridge.set_graph(shot_graph(pattern)).ok());
  REQUIRE(bridge.set_source("proxy").ok());
  bridge.record_tracked(1);
  json edited = shot_graph(pattern);
  for (auto& n : edited["nodes"]) {
    if (n["id"] == "side") {
      n["params"] = {{"dx", 5.0}};
    }
  }
  REQUIRE(bridge.set_graph(edited).ok());
  CHECK_FALSE(bridge.pending_prompt().has_value());
}

TEST_CASE("tracking_bridge: a deleted source prompts and stops serving frames",
          "[tracking_bridge]") {
  const NodeRegistry reg = make_registry();
  const std::string pattern = make_shot("librecam_bridge_i");
  TrackingBridge bridge(reg);
  REQUIRE(bridge.set_graph(shot_graph(pattern)).ok());
  REQUIRE(bridge.set_source("proxy").ok());
  bridge.record_tracked(4);
  json without = shot_graph(pattern);
  std::erase_if(without["nodes"].get_ref<json::array_t&>(),
                [](const json& n) { return n["id"] == "proxy"; });
  std::erase_if(without["edges"].get_ref<json::array_t&>(),
                [](const json& e) { return e["to_node"] == "proxy"; });
  REQUIRE(bridge.set_graph(without).ok());
  CHECK(bridge.source_digest().empty());
  CHECK_FALSE(bridge.proxy_for_frame(1).ok());
  const auto prompt = bridge.pending_prompt();
  REQUIRE(prompt.has_value());
  CHECK(prompt.value_or(InvalidationPrompt{}).tracker_ids == std::vector<int>{4});
}
