// S11 gate (chunk 11J): what the UI layer produces equals what the core produces for the same
// input, which is what a CLI or script calling the core gets.

#include "graph/tracking_bridge.hpp"
#include "lens/lens_panel.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <filesystem>
#include <numbers>
#include <ranges>
#include <string>
#include <vector>

#include "librecam/lens_model.hpp"

using namespace librecam;  // NOLINT(google-build-using-namespace)
using nlohmann::json;

namespace {

constexpr int kWidth = 960;
constexpr int kHeight = 720;

GridSpec spec() {
  GridSpec s;
  s.columns = 9;
  s.rows = 6;
  return s;
}

Intrinsics truth() {
  return Intrinsics{.fx = 900.0, .fy = 900.0, .cx = kWidth / 2.0, .cy = kHeight / 2.0};
}

std::shared_ptr<const LensModel> brown() {
  auto made = make_lens_model("brown_conrady");
  REQUIRE(made.ok());
  return {std::move(made.value())};
}

std::vector<double> lens_params(const LensModel& m) {
  std::vector<double> p = m.default_parameters();
  p[0] = -0.10;
  p[1] = 0.01;
  return p;
}

Vec2 distort_px(const LensModel& m, const std::vector<double>& p, const Vec2& u_px) {
  Vec2 d;
  REQUIRE(m.distort(p.data(), pixel_to_normalized(truth(), u_px), d));
  return normalized_to_pixel(truth(), d);
}

GridDetection tilted(double tx, double ty, double roll, double dx, double dy) {
  const auto model = brown();
  const auto p = lens_params(*model);
  const double rad = std::numbers::pi / 180.0;
  const Eigen::Quaterniond q = Eigen::AngleAxisd(roll * rad, Vec3::UnitZ()) *
                               Eigen::AngleAxisd(ty * rad, Vec3::UnitY()) *
                               Eigen::AngleAxisd(tx * rad, Vec3::UnitX());
  const GridSpec s = spec();
  const int last = grid_point_count(s) - 1;
  const Vec2 c = 0.5 * (grid_point(s, 0) + grid_point(s, last));
  const Vec3 t = Vec3(dx, dy, 14.0) - q * Vec3(c.x(), c.y(), 0.0);
  GridDetection det;
  det.found = true;
  for (int id = 0; id <= last; ++id) {
    const Vec2 g = grid_point(s, id);
    const Vec3 cam = q * Vec3(g.x(), g.y(), 0.0) + t;
    const Vec2 u =
        truth().fx * Vec2(cam.x() / cam.z(), cam.y() / cam.z()) + Vec2(truth().cx, truth().cy);
    det.ids.push_back(id);
    det.corners.push_back(distort_px(*model, p, u));
  }
  return det;
}

LensPanelModel make_panel() {
  auto panel = LensPanelModel::create(spec(), kWidth, kHeight);
  REQUIRE(panel.ok());
  return std::move(panel.value());
}

/// The core's iterative fits agree between runs to rounding (about 1e-14), not bit for bit, so
/// parity is held to a tolerance far below any visible effect.
constexpr double kParityTol = 1e-9;

bool near(double a, double b) {
  return std::abs(a - b) <= kParityTol * (1.0 + std::abs(a));
}

bool near(const std::vector<double>& a, const std::vector<double>& b) {
  return a.size() == b.size() &&
         std::ranges::all_of(std::views::iota(std::size_t{0}, a.size()),
                             [&](std::size_t i) { return near(a[i], b[i]); });
}

bool near(const std::vector<std::vector<double>>& a, const std::vector<std::vector<double>>& b) {
  return a.size() == b.size() &&
         std::ranges::all_of(std::views::iota(std::size_t{0}, a.size()),
                             [&](std::size_t i) { return near(a[i], b[i]); });
}

}  // namespace

TEST_CASE("s11_parity: grid calibration through the UI model equals the core call",
          "[s11_parity]") {
  const std::vector<GridDetection> views = {tilted(25, 0, 0, 0, 0), tilted(-20, 15, 5, 1, 0.5),
                                            tilted(10, -25, -8, -1, -0.5)};
  GridCalibOptions options;
  options.model_id = "brown_conrady";
  const auto direct = calibrate_grid(views, spec(), kWidth, kHeight, options);
  REQUIRE(direct.ok());

  LensPanelModel panel = make_panel();
  panel.set_mode(LensMode::kAuto);
  for (const GridDetection& v : views) {
    panel.add_view(v);
  }
  const auto ui = panel.calibrate_grid_views();
  REQUIRE(ui.ok());

  const LensProfile& a = direct.value().profile;
  const LensProfile& b = ui.value().profile;
  CHECK(b.model_id == a.model_id);
  CHECK(near(b.parameters, a.parameters));
  CHECK(near(b.covariance, a.covariance));
  CHECK(b.provenance == a.provenance);
  CHECK(near(panel.intrinsics().fx, direct.value().intrinsics.fx));
  CHECK(near(panel.intrinsics().cx, direct.value().intrinsics.cx));
  CHECK(panel.params() == b.parameters);  // the handles show exactly what was returned
  CHECK(b.extra["calibration"]["views_used"] == direct.value().views_used);
}

TEST_CASE("s11_parity: a manual refine of one view equals the core call on that view",
          "[s11_parity]") {
  const GridDetection view = tilted(25, 5, 0, 0, 0);
  GridCalibOptions options;
  options.model_id = "brown_conrady";
  const auto direct = calibrate_grid({view}, spec(), kWidth, kHeight, options);
  REQUIRE(direct.ok());

  LensPanelModel panel = make_panel();
  panel.add_view(view);
  const auto ui = panel.refine_manual();
  REQUIRE(ui.ok());
  CHECK(near(ui.value().profile.parameters, direct.value().profile.parameters));
  CHECK(ui.value().profile.extra["calibration"]["mode"] == "manual");
}

TEST_CASE("s11_parity: line calibration through the UI model equals the core call",
          "[s11_parity]") {
  const auto model = brown();
  const auto p = lens_params(*model);
  const auto line = [&](const Vec2& a, const Vec2& b) {
    LineConstraint l;
    for (int i = 0; i < 9; ++i) {
      l.points.push_back(distort_px(*model, p, a + (b - a) * (i / 8.0)));
    }
    return l;
  };
  const std::vector<LineConstraint> lines = {
      line({80, 90}, {880, 110}), line({70, 640}, {890, 620}), line({100, 100}, {120, 630}),
      line({860, 90}, {840, 640})};

  LensBlock start = make_lens_block(model);
  const Intrinsics guess{.fx = kWidth, .fy = kWidth, .cx = kWidth / 2.0, .cy = kHeight / 2.0};
  const auto direct = calibrate_lens_from_lines(lines, guess, start);
  REQUIRE(direct.ok());

  LensPanelModel panel = make_panel();
  for (const LineConstraint& l : lines) {
    panel.add_line(l);
  }
  const auto ui = panel.calibrate_lines();
  REQUIRE(ui.ok());
  CHECK(near(ui.value().profile.parameters, direct.value().lens.parameters.values));
}

TEST_CASE("s11_parity: a graph-driven proxy equals the proxy made straight from the plate",
          "[s11_parity]") {
  // The tracker consumes a ProxyImage, so equal proxies mean equal tracking.
  const auto dir = std::filesystem::temp_directory_path() / "librecam_s11_parity";
  std::filesystem::create_directories(dir);
  NodeRegistry reg;
  register_v1_nodes(reg);

  std::vector<ImageFrame> plate;
  for (int f = 1; f <= 3; ++f) {
    ImageFrame image;
    image.width = 24;
    image.height = 16;
    image.rgba.resize(std::size_t{24} * 16 * 4);
    for (int y = 0; y < 16; ++y) {
      for (int x = 0; x < 24; ++x) {
        float* px = image.rgba.data() + 4 * (static_cast<std::size_t>(y) * 24 + x);
        px[0] = static_cast<float>((x * 7 + y * 3 + f) % 11) / 11.0F;
        px[1] = static_cast<float>((x * 5 + y * 2 + 2 * f) % 13) / 13.0F;
        px[2] = static_cast<float>((x + y * 9 + 3 * f) % 7) / 7.0F;
        px[3] = 1.0F;
      }
    }
    plate.push_back(image);

    NodeRegistry w = reg;
    NodeType src;
    src.name = "mem";
    src.outputs = {PortSpec{.name = "out", .type = "image"}};
    src.eval = [image](const json&, const std::map<std::string, GraphValue>&) {
      return Result<std::map<std::string, GraphValue>>(
          std::map<std::string, GraphValue>{{"out", image_value(image)}});
    };
    w.add(src);
    Graph g(w);
    std::array<char, 32> name{};
    std::snprintf(name.data(), name.size(), "plate.%04d.exr", f);
    REQUIRE(g.add_node({.id = "m", .type = "mem", .params = {}}).ok());
    REQUIRE(
        g.add_node({.id = "w", .type = "write", .params = {{"path", (dir / name.data()).string()}}})
            .ok());
    REQUIRE(
        g.connect({.from_node = "m", .from_port = "out", .to_node = "w", .to_port = "in"}).ok());
    REQUIRE(g.evaluate("w").ok());
  }

  ProxySpec proxy;
  proxy.mix = MixKind::kLuma;
  proxy.filter = FilterKind::kBandPass;
  proxy.low_sigma_px = 1.0;
  proxy.high_sigma_px = 3.0;

  Graph shot(reg);
  REQUIRE(shot.add_node({.id = "read",
                         .type = "read",
                         .params = {{"path", (dir / "plate.%04d.exr").string()}}})
              .ok());
  REQUIRE(shot.add_node({.id = "proxy", .type = "proxy", .params = proxy.to_json()}).ok());
  REQUIRE(
      shot.connect({.from_node = "read", .from_port = "out", .to_node = "proxy", .to_port = "in"})
          .ok());

  TrackingBridge bridge(reg);
  REQUIRE(bridge.set_graph(shot.to_json()).ok());
  REQUIRE(bridge.set_source("proxy").ok());

  const auto maker = ProxyMaker::create(proxy);
  REQUIRE(maker.ok());
  for (int f = 1; f <= 3; ++f) {
    std::array<char, 32> name{};
    std::snprintf(name.data(), name.size(), "plate.%04d.exr", f);
    const auto frame = read_image_file(dir / name.data());
    REQUIRE(frame.ok());
    const ProxyImage expected = maker.value().make(frame.value());
    const auto got = bridge.proxy_for_frame(f);
    REQUIRE(got.ok());
    CHECK(got.value().width == expected.width);
    CHECK(got.value().pixels == expected.pixels);
  }
  std::error_code ec;
  std::filesystem::remove_all(dir, ec);
}
