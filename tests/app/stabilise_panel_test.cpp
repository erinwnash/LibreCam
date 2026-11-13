#include "graph/stabilise_panel.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <filesystem>
#include <string>

#include "support/synth_scene.hpp"

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;
namespace fs = std::filesystem;

namespace {

constexpr int kFrames = 16;

Project handheld_project() {
  synth::SceneSpec spec;
  spec.path = synth::PathKind::kHandheld;
  spec.frames = kFrames;
  spec.points = 60;
  spec.noise_px = 0.0;
  spec.width = 192;
  spec.height = 108;
  spec.focal_px = 150.0;
  const synth::Scene scene = synth::make_scene(spec);
  Project p = scene.project;
  for (const auto& [frame, pose] : scene.truth.poses) {
    p.poses.push_back(FramePose{frame, pose});
  }
  for (const auto& [id, x] : scene.truth.points) {
    p.points.push_back(PointEntry{id, x});
  }
  return p;
}

ImageFrame ramp(int w, int h) {
  ImageFrame f;
  f.width = w;
  f.height = h;
  f.rgba.resize(static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 4);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      float* p = f.rgba.data() + 4 * (static_cast<std::size_t>(y) * static_cast<std::size_t>(w) +
                                      static_cast<std::size_t>(x));
      p[0] = static_cast<float>(x) / static_cast<float>(w);
      p[1] = static_cast<float>(y) / static_cast<float>(h);
      p[2] = 0.5F;
      p[3] = 1.0F;
    }
  }
  return f;
}

PathFilterStrengths smooth() {
  return PathFilterStrengths{.position = 0.7, .orientation = 0.7, .zoom = 0.0};
}

Result<StabilisePanelModel> make_panel(const PathFilterStrengths& s = smooth()) {
  return StabilisePanelModel::create(handheld_project(), s);
}

}  // namespace

TEST_CASE("stabilise_panel: no smoothing means no correction", "[stabilise_panel]") {
  const auto panel = make_panel(PathFilterStrengths{});
  REQUIRE(panel.ok());
  CHECK(panel.value().frames().size() == kFrames);
  for (const int f : panel.value().frames()) {
    const StabiliseParams p = panel.value().params_for_frame(f);
    REQUIRE(p.valid);
    CHECK(p.dx == Approx(0.0).margin(1e-6));
    CHECK(p.dy == Approx(0.0).margin(1e-6));
    CHECK(p.roll_deg == Approx(0.0).margin(1e-6));
  }
}

TEST_CASE("stabilise_panel: smoothing a handheld path corrects the stabilising points",
          "[stabilise_panel]") {
  const auto panel = make_panel();
  REQUIRE(panel.ok());
  const StabilisePanelModel& m = panel.value();
  CHECK_FALSE(m.stabilising_ids().empty());

  double moved = 0.0;
  double before_total = 0.0;
  double after_total = 0.0;
  for (const int f : m.frames()) {
    const StabiliseParams p = m.params_for_frame(f);
    moved += std::abs(p.dx) + std::abs(p.dy) + std::abs(p.roll_deg);
    before_total += m.residual_px(f, false);
    after_total += m.residual_px(f, true);
  }
  CHECK(moved > 1.0);                       // the handheld shake needed correcting
  CHECK(before_total > 1.0);                // the points really were off the smooth path
  CHECK(after_total < 0.5 * before_total);  // and the correction brings them most of the way
}

TEST_CASE("stabilise_panel: the preview is the stabilize node's output", "[stabilise_panel]") {
  const auto panel = make_panel();
  REQUIRE(panel.ok());
  const ImageFrame source = ramp(192, 108);
  const int frame = panel.value().frames()[5];

  const auto preview = panel.value().preview(source, frame);
  REQUIRE(preview.ok());

  // The same thing done by hand with the node.
  NodeRegistry reg;
  register_v1_nodes(reg);
  NodeType src;
  src.name = "src";
  src.outputs = {PortSpec{.name = "out", .type = "image"}};
  src.eval = [&](const nlohmann::json&, const std::map<std::string, GraphValue>&) {
    return Result<std::map<std::string, GraphValue>>(
        std::map<std::string, GraphValue>{{"out", image_value(source)}});
  };
  reg.add(src);
  Graph g(reg);
  REQUIRE(g.add_node({.id = "s", .type = "src", .params = {}}).ok());
  REQUIRE(g.add_node({.id = "n", .type = "stabilize", .params = panel.value().node_params(frame)})
              .ok());
  REQUIRE(g.connect({.from_node = "s", .from_port = "out", .to_node = "n", .to_port = "in"}).ok());
  const auto direct = g.evaluate("n");
  REQUIRE(direct.ok());
  const auto expected = std::any_cast<ImagePtr>(direct.value().at("out").data);
  REQUIRE(preview.value().rgba.size() == expected->rgba.size());
  CHECK(preview.value().rgba == expected->rgba);
  CHECK(preview.value().rgba != source.rgba);  // and it did something
}

TEST_CASE("stabilise_panel: frames off the path are reported", "[stabilise_panel]") {
  const auto panel = make_panel();
  REQUIRE(panel.ok());
  CHECK_FALSE(panel.value().params_for_frame(999).valid);
  CHECK_FALSE(panel.value().preview(ramp(8, 8), 999).ok());
}

TEST_CASE("stabilise_panel: changing the strengths recomputes", "[stabilise_panel]") {
  auto panel = make_panel(PathFilterStrengths{});
  REQUIRE(panel.ok());
  const int frame = panel.value().frames()[4];
  CHECK(std::abs(panel.value().params_for_frame(frame).dx) < 1e-6);
  panel.value().set_strengths(smooth());
  CHECK(panel.value().strengths().position == 0.7);
  CHECK(std::abs(panel.value().params_for_frame(frame).dx) +
            std::abs(panel.value().params_for_frame(frame).dy) >
        1e-3);
}

TEST_CASE("stabilise_panel: heavy smoothing is flagged as oversmoothed", "[stabilise_panel]") {
  const auto light = make_panel(PathFilterStrengths{.position = 0.05, .orientation = 0.05});
  const auto heavy = make_panel(PathFilterStrengths{.position = 1.0, .orientation = 1.0});
  REQUIRE(light.ok());
  REQUIRE(heavy.ok());
  CHECK_FALSE(light.value().oversmoothed());
  CHECK(heavy.value().oversmoothed());
}

TEST_CASE("stabilise_panel: a project without a solve is refused", "[stabilise_panel]") {
  Project empty;
  empty.camera.image_width = 64;
  empty.camera.image_height = 48;
  empty.camera.fx = 50.0;
  empty.camera.fy = 50.0;
  empty.camera.cx = 32.0;
  empty.camera.cy = 24.0;
  const auto none = StabilisePanelModel::create(empty, smooth());
  REQUIRE_FALSE(none.ok());
  CHECK(none.error().message.find("solved") != std::string::npos);

  const auto bad_ids = StabilisePanelModel::create(handheld_project(), smooth(), {-5, -6});
  CHECK_FALSE(bad_ids.ok());
}

TEST_CASE("stabilise_panel: export writes the same frames the preview shows", "[stabilise_panel]") {
  const auto panel = make_panel();
  REQUIRE(panel.ok());
  const fs::path dir = fs::temp_directory_path() / "librecam_stabilise_export";
  std::error_code ec;
  fs::remove_all(dir, ec);
  fs::create_directories(dir);

  // Source plates: a ramp whose blue channel tells the frame apart.
  const int first = panel.value().frames().front();
  const int last = first + 3;
  NodeRegistry reg;
  register_v1_nodes(reg);
  std::map<int, ImageFrame> sources;
  for (int f = first; f <= last; ++f) {
    ImageFrame img = ramp(192, 108);
    for (std::size_t i = 2; i < img.rgba.size(); i += 4) {
      img.rgba[i] = static_cast<float>(f - first) / 10.0F;
    }
    sources[f] = img;
    NodeRegistry w = reg;  // NodeRegistry copies: the node functions are values
    NodeType src;
    src.name = "src";
    src.outputs = {PortSpec{.name = "out", .type = "image"}};
    src.eval = [img](const nlohmann::json&, const std::map<std::string, GraphValue>&) {
      return Result<std::map<std::string, GraphValue>>(
          std::map<std::string, GraphValue>{{"out", image_value(img)}});
    };
    w.add(src);
    Graph g(w);
    char name[64];
    std::snprintf(name, sizeof name, "in.%04d.exr", f);
    REQUIRE(g.add_node({.id = "s", .type = "src", .params = {}}).ok());
    REQUIRE(
        g.add_node({.id = "w", .type = "write", .params = {{"path", (dir / name).string()}}}).ok());
    REQUIRE(
        g.connect({.from_node = "s", .from_port = "out", .to_node = "w", .to_port = "in"}).ok());
    REQUIRE(g.evaluate("w").ok());
  }

  const auto written = panel.value().export_plates(
      (dir / "in.%04d.exr").string(), (dir / "out" / "stab.%04d.exr").string(), first, last);
  REQUIRE(written.ok());
  CHECK(written.value() == 4);
  CHECK_FALSE(panel.value()
                  .export_plates((dir / "in.%04d.exr").string(), "no_frame_number.exr", first, last)
                  .ok());
  CHECK_FALSE(panel.value()
                  .export_plates((dir / "in.%04d.exr").string(),
                                 (dir / "out" / "x.%04d.exr").string(), first, 9999)
                  .ok());
  fs::remove_all(dir, ec);
}
