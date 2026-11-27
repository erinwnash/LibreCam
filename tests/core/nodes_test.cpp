// Node library v1 (chunk 11B).

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <filesystem>

#include "librecam/graph_nodes.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/stmap.hpp"

using namespace librecam;
using nlohmann::json;

namespace {

NodeRegistry registry() {
  NodeRegistry reg;
  register_v1_nodes(reg);
  return reg;
}

/// R = x, G = y, B = 0.25, A = 1: bilinear sampling of this is exact away from the edges.
ImageFrame ramp(int w, int h) {
  ImageFrame f;
  f.width = w;
  f.height = h;
  f.rgba.resize(static_cast<std::size_t>(w) * h * 4);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      float* p = f.rgba.data() + 4 * (static_cast<std::size_t>(y) * w + x);
      p[0] = static_cast<float>(x);
      p[1] = static_cast<float>(y);
      p[2] = 0.25F;
      p[3] = 1.0F;
    }
  }
  return f;
}

ImagePtr run_image(Graph& g, const std::string& node) {
  const auto out = g.evaluate(node);
  REQUIRE(out.ok());
  return std::any_cast<ImagePtr>(out.value().at("out").data);
}

NodeRegistry registry_with_source(const ImageFrame& frame) {
  NodeRegistry reg = registry();
  NodeType src;
  src.name = "test_source";
  src.outputs = {PortSpec{.name = "out", .type = "image"}};
  src.eval = [frame](const json&, const std::map<std::string, GraphValue>&) {
    return Result<std::map<std::string, GraphValue>>(
        std::map<std::string, GraphValue>{{"out", image_value(frame)}});
  };
  reg.add(src);
  return reg;
}

Graph with_source(const NodeRegistry& reg, const std::string& node, const json& params) {
  Graph g(reg);
  REQUIRE(g.add_node({.id = "src", .type = "test_source", .params = {}}).ok());
  REQUIRE(g.add_node({.id = "n", .type = node, .params = params}).ok());
  REQUIRE(
      g.connect({.from_node = "src", .from_port = "out", .to_node = "n", .to_port = "in"}).ok());
  return g;
}

std::filesystem::path temp_dir(const char* name) {
  const auto dir = std::filesystem::temp_directory_path() / name;
  std::filesystem::remove_all(dir);  // files left by an earlier run are not ours to overwrite (the output guard)
  std::filesystem::create_directories(dir);
  return dir;
}

}  // namespace

TEST_CASE("nodes: the library registers every v1 node once", "[nodes]") {
  NodeRegistry reg;
  register_v1_nodes(reg);
  for (const char* name : {"read", "proxy", "undistort", "stabilize", "write"}) {
    REQUIRE(reg.find(name) != nullptr);
    CHECK(reg.find(name)->version == 1);
  }
}

TEST_CASE("nodes: write then read gives back the pixels", "[nodes]") {
  const ImageFrame frame = ramp(6, 4);
  const NodeRegistry reg = registry_with_source(frame);
  const std::string file = (temp_dir("librecam_nodes_rw") / "ramp.exr").string();

  Graph w = with_source(reg, "write", json{{"path", file}});
  const auto written = w.evaluate("n");
  REQUIRE(written.ok());
  CHECK(std::any_cast<std::string>(written.value().at("out").data) == file);

  Graph r(reg);
  REQUIRE(r.add_node({.id = "r", .type = "read", .params = json{{"path", file}}}).ok());
  const ImagePtr back = run_image(r, "r");
  REQUIRE(back->width == 6);
  REQUIRE(back->height == 4);
  for (std::size_t i = 0; i < frame.rgba.size(); ++i) {
    REQUIRE(back->rgba[i] == Catch::Approx(frame.rgba[i]).margin(1e-6));
  }
}

TEST_CASE("nodes: read and write report bad params", "[nodes]") {
  const NodeRegistry reg = registry_with_source(ramp(2, 2));
  Graph r(reg);
  REQUIRE(r.add_node({.id = "r", .type = "read", .params = json::object()}).ok());
  CHECK_FALSE(r.evaluate("r").ok());  // no path
  REQUIRE(r.set_params("r", json{{"path", "/no/such/file.exr"}}).ok());
  CHECK_FALSE(r.evaluate("r").ok());

  Graph w = with_source(reg, "write", json::object());
  CHECK_FALSE(w.evaluate("n").ok());  // no path
}

TEST_CASE("nodes: proxy matches ProxyMaker", "[nodes]") {
  ImageFrame frame = ramp(5, 5);
  for (std::size_t i = 0; i < frame.rgba.size(); i += 4) {
    frame.rgba[i + 2] = 1.0F;
  }
  const NodeRegistry reg = registry_with_source(frame);
  ProxySpec spec;
  spec.mix = MixKind::kRed;
  Graph g = with_source(reg, "proxy", spec.to_json());
  const auto out = g.evaluate("n");
  REQUIRE(out.ok());
  const auto proxy = std::any_cast<ProxyPtr>(out.value().at("out").data);
  const ProxyImage expected = ProxyMaker::create(spec).value().make(frame);
  REQUIRE(proxy->width == expected.width);
  REQUIRE(proxy->pixels == expected.pixels);
  CHECK(proxy->at(3, 2) == Catch::Approx(3.0F));

  spec.low_sigma_px = -1.0;
  spec.filter = FilterKind::kBandPass;
  REQUIRE(g.set_params("n", spec.to_json()).ok());
  CHECK_FALSE(g.evaluate("n").ok());
}

TEST_CASE("nodes: undistort with no distortion returns the input", "[nodes]") {
  const ImageFrame frame = ramp(8, 6);
  const NodeRegistry reg = registry_with_source(frame);
  const json k = {{"fx", 8.0}, {"fy", 8.0}, {"cx", 4.0}, {"cy", 3.0}};
  Graph g = with_source(reg, "undistort",
                        json{{"lens_model", "identity"}, {"params", json::array()}, {"source", k}});
  const ImagePtr out = run_image(g, "n");
  REQUIRE(out->width == 8);
  for (std::size_t i = 0; i < frame.rgba.size(); ++i) {
    REQUIRE(out->rgba[i] == Catch::Approx(frame.rgba[i]).margin(1e-4));
  }
}

TEST_CASE("nodes: undistort samples where the STMap says", "[nodes]") {
  const int w = 32;
  const int h = 24;
  const ImageFrame frame = ramp(w, h);
  const NodeRegistry reg = registry_with_source(frame);
  const json k = {{"fx", 30.0}, {"fy", 30.0}, {"cx", 16.0}, {"cy", 12.0}};
  const json lens = {
      {"lens_model", "brown_conrady"}, {"params", {0.08, -0.01, 0.0, 0.0}}, {"source", k}};
  Graph g = with_source(reg, "undistort", lens);
  const ImagePtr out = run_image(g, "n");

  const auto model = make_lens_model("brown_conrady", 1);
  REQUIRE(model.ok());
  StmapRequest rq;
  rq.model = model.value().get();
  rq.params = lens["params"].get<std::vector<double>>();
  rq.width = w;
  rq.height = h;
  rq.source_width = w;
  rq.source_height = h;
  rq.source_intrinsics = Intrinsics{.fx = 30.0, .fy = 30.0, .cx = 16.0, .cy = 12.0};
  rq.output_intrinsics = rq.source_intrinsics;
  const auto map = build_stmap(rq);
  REQUIRE(map.ok());

  int checked = 0;
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const float* m = &map.value().rgba[(static_cast<std::size_t>(y) * w + x) * 4];
      const float* p = out->pixel(x, y);
      const double sx = m[0] * w - 0.5;
      const double sy = m[1] * h - 0.5;
      const bool interior = m[3] > 0.5F && sx >= 0 && sy >= 0 && sx <= w - 1 && sy <= h - 1;
      if (!interior) {
        continue;
      }
      REQUIRE(p[0] == Catch::Approx(sx).margin(2e-3));  // R of the ramp is x
      REQUIRE(p[1] == Catch::Approx(sy).margin(2e-3));
      ++checked;
    }
  }
  CHECK(checked > w * h / 2);
  // The distortion is real: some pixel moved.
  CHECK(out->rgba != frame.rgba);
}

TEST_CASE("nodes: undistort leaves out-of-range samples transparent", "[nodes]") {
  const NodeRegistry reg = registry_with_source(ramp(16, 16));
  const json k = {{"fx", 8.0}, {"fy", 8.0}, {"cx", 8.0}, {"cy", 8.0}};
  // Strong barrel distortion pulls the corners' samples outside the source.
  Graph g = with_source(
      reg, "undistort",
      json{{"lens_model", "brown_conrady"}, {"params", {0.6, 0.0, 0.0, 0.0}}, {"source", k}});
  const ImagePtr out = run_image(g, "n");
  const float* corner = out->pixel(0, 0);
  CHECK(corner[3] == 0.0F);
  CHECK(corner[0] == 0.0F);
}

TEST_CASE("nodes: undistort rejects bad params", "[nodes]") {
  const NodeRegistry reg = registry_with_source(ramp(4, 4));
  const json k = {{"fx", 4.0}, {"fy", 4.0}, {"cx", 2.0}, {"cy", 2.0}};
  Graph g =
      with_source(reg, "undistort",
                  json{{"lens_model", "no_such_lens"}, {"params", json::array()}, {"source", k}});
  CHECK_FALSE(g.evaluate("n").ok());
  REQUIRE(g.set_params("n", json{{"lens_model", "brown_conrady"}, {"params", {0.1}}, {"source", k}})
              .ok());
  CHECK_FALSE(g.evaluate("n").ok());  // wrong parameter count
  REQUIRE(g.set_params("n", json{{"lens_model", "identity"}, {"params", json::array()}}).ok());
  CHECK_FALSE(g.evaluate("n").ok());  // no intrinsics
}

TEST_CASE("nodes: stabilize with zero motion returns the input", "[nodes]") {
  const ImageFrame frame = ramp(7, 5);
  const NodeRegistry reg = registry_with_source(frame);
  Graph g = with_source(reg, "stabilize", json::object());
  CHECK(run_image(g, "n")->rgba == frame.rgba);
}

TEST_CASE("nodes: stabilize shifts by whole pixels", "[nodes]") {
  const ImageFrame frame = ramp(6, 4);
  const NodeRegistry reg = registry_with_source(frame);
  Graph g = with_source(reg, "stabilize", json{{"dx", 2.0}, {"dy", 1.0}});
  const ImagePtr out = run_image(g, "n");
  for (int y = 0; y < 4; ++y) {
    for (int x = 0; x < 6; ++x) {
      const float* p = out->pixel(x, y);
      if (x < 2 || y < 1) {
        REQUIRE(p[3] == 0.0F);
      } else {
        REQUIRE(p[0] == Catch::Approx(x - 2).margin(1e-5));
        REQUIRE(p[1] == Catch::Approx(y - 1).margin(1e-5));
      }
    }
  }
}

TEST_CASE("nodes: stabilize rolls about the centre", "[nodes]") {
  const ImageFrame frame = ramp(4, 4);
  const NodeRegistry reg = registry_with_source(frame);
  Graph g = with_source(reg, "stabilize", json{{"roll_deg", 90.0}});
  const ImagePtr out = run_image(g, "n");
  // A quarter turn maps source pixel (x, y) to output (3 - y, x).
  for (int y = 0; y < 4; ++y) {
    for (int x = 0; x < 4; ++x) {
      const float* o = out->pixel(3 - y, x);
      REQUIRE(o[0] == Catch::Approx(x).margin(1e-4));
      REQUIRE(o[1] == Catch::Approx(y).margin(1e-4));
    }
  }
}

TEST_CASE("nodes: stabilize rejects non-finite motion", "[nodes]") {
  const NodeRegistry reg = registry_with_source(ramp(4, 4));
  Graph g = with_source(reg, "stabilize", json{{"dx", "left"}});
  CHECK_FALSE(g.evaluate("n").ok());
}

TEST_CASE("nodes: a read -> undistort -> stabilize -> write graph runs and caches", "[nodes]") {
  const NodeRegistry reg = registry();
  const auto dir = temp_dir("librecam_nodes_chain");
  const std::string in_file = (dir / "in.exr").string();
  const std::string out_file = (dir / "out.exr").string();
  {
    const NodeRegistry seed_reg = registry_with_source(ramp(16, 12));
    Graph seed = with_source(seed_reg, "write", json{{"path", in_file}});
    REQUIRE(seed.evaluate("n").ok());
  }
  Graph g(reg);
  const json k = {{"fx", 14.0}, {"fy", 14.0}, {"cx", 8.0}, {"cy", 6.0}};
  REQUIRE(g.add_node({.id = "r", .type = "read", .params = json{{"path", in_file}}}).ok());
  REQUIRE(
      g.add_node(
           {.id = "u",
            .type = "undistort",
            .params = json{{"lens_model", "identity"}, {"params", json::array()}, {"source", k}}})
          .ok());
  REQUIRE(g.add_node({.id = "s", .type = "stabilize", .params = json{{"dx", 1.0}}}).ok());
  REQUIRE(g.add_node({.id = "w", .type = "write", .params = json{{"path", out_file}}}).ok());
  REQUIRE(g.connect({.from_node = "r", .from_port = "out", .to_node = "u", .to_port = "in"}).ok());
  REQUIRE(g.connect({.from_node = "u", .from_port = "out", .to_node = "s", .to_port = "in"}).ok());
  REQUIRE(g.connect({.from_node = "s", .from_port = "out", .to_node = "w", .to_port = "in"}).ok());
  REQUIRE(g.evaluate("w").ok());
  CHECK(g.stats().evaluated == 4);
  CHECK(std::filesystem::exists(out_file));
  REQUIRE(g.evaluate("w").ok());
  CHECK(g.stats().evaluated == 4);

  // Round trip through the project file form.
  const auto back = Graph::from_json(reg, g.to_json());
  REQUIRE(back.ok());
  CHECK(back.value().to_json() == g.to_json());
}
