#include "render.hpp"

#include "librecam/export/lens_export.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <string>

#include "librecam/stmap.hpp"

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;
using nlohmann::json;

namespace {

constexpr int kW = 64;
constexpr int kH = 48;

Project make_project(int frames = 3) {
  Project p;
  p.camera.image_width = kW;
  p.camera.image_height = kH;
  p.camera.fx = 60.0;
  p.camera.fy = 60.0;
  p.camera.cx = kW / 2.0;
  p.camera.cy = kH / 2.0;
  for (int f = 1; f <= frames; ++f) {
    p.poses.push_back(FramePose{.frame = f, .camera_from_world = Sophus::SE3d()});
  }
  return p;
}

ExportInput make_input(const Project& p) {
  ExportInput in;
  in.project = &p;
  in.filmback = Filmback::user(36.0, 24.0);
  auto made = make_lens_model("brown_conrady", 1);
  REQUIRE(made.ok());
  in.lens = std::shared_ptr<const LensModel>(std::move(made.value()));
  in.lens_params = {-0.10, 0.01, 0.0, 0.0};
  in.lens_estimated = {false, false, true, true};
  in.lens_provenance = Provenance::kMeasured;
  return in;
}

std::string ofx_text(const ExportInput& in) {
  const LensExporter exporter;
  auto made = exporter.run(in, json::object());
  REQUIRE(made.ok());
  for (const ExportFile& f : made.value().files) {
    if (f.name == "lens.ofx.json") {
      return f.bytes;
    }
  }
  FAIL("no lens.ofx.json");
  return {};
}

/// A smooth picture, so that resampling error shows up as small numbers.
ImageFrame gradient(int w, int h) {
  ImageFrame img;
  img.width = w;
  img.height = h;
  img.rgba.resize(static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 4U);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      float* p = img.rgba.data() + 4 * (static_cast<std::size_t>(y) * w + x);
      p[0] = static_cast<float>(x) / static_cast<float>(w);
      p[1] = static_cast<float>(y) / static_cast<float>(h);
      p[2] = 0.5F;
      p[3] = 1.0F;
    }
  }
  return img;
}

/// The resample the STMap describes, done here from the map itself, independent of the plugin.
ImageFrame resample_with_map(const ImageFrame& src, const StmapGrid& grid) {
  ImageFrame out = gradient(src.width, src.height);
  std::fill(out.rgba.begin(), out.rgba.end(), 0.0F);
  for (int y = 0; y < out.height; ++y) {
    for (int x = 0; x < out.width; ++x) {
      const float* m = &grid.rgba[(static_cast<std::size_t>(y) * grid.width + x) * 4];
      if (m[3] < 0.5F) {
        continue;
      }
      const double fx = static_cast<double>(m[0]) * src.width - 0.5;
      const double fy = static_cast<double>(m[1]) * src.height - 0.5;
      const int x0 = static_cast<int>(std::floor(fx));
      const int y0 = static_cast<int>(std::floor(fy));
      float* o = out.rgba.data() + 4 * (static_cast<std::size_t>(y) * out.width + x);
      for (int j = 0; j < 2; ++j) {
        for (int i = 0; i < 2; ++i) {
          const int px = x0 + i;
          const int py = y0 + j;
          if (px < 0 || py < 0 || px >= src.width || py >= src.height) {
            continue;
          }
          const double w =
              (i == 0 ? 1.0 - (fx - x0) : fx - x0) * (j == 0 ? 1.0 - (fy - y0) : fy - y0);
          for (int c = 0; c < 4; ++c) {
            o[c] += static_cast<float>(w * src.pixel(px, py)[c]);
          }
        }
      }
    }
  }
  return out;
}

double max_difference(const ImageFrame& a, const ImageFrame& b) {
  double worst = 0.0;
  for (std::size_t i = 0; i < a.rgba.size(); ++i) {
    worst = std::max(worst, static_cast<double>(std::abs(a.rgba[i] - b.rgba[i])));
  }
  return worst;
}

}  // namespace

TEST_CASE("ofx: the exporter's parameter file reads back", "[ofx]") {
  const Project p = make_project();
  const auto file = ofx::parse_lens_file(ofx_text(make_input(p)));
  REQUIRE(file.ok());
  CHECK(file.value().model_id == "brown_conrady");
  CHECK(file.value().width == kW);
  CHECK_FALSE(file.value().animated);
  REQUIRE(file.value().frames.size() == 1);
  CHECK(file.value().frames[0].k.fx == Approx(60.0));
  REQUIRE(file.value().frames[0].params.size() == 4);
  CHECK(file.value().frames[0].params[0] == Approx(-0.10));
  // The two guessed parameters stay flagged.
  CHECK(file.value().estimated_names == std::vector<std::string>{"p1", "p2"});
}

TEST_CASE("ofx: the render matches the STMap resample within 1e-3, both directions", "[ofx]") {
  const Project p = make_project();
  const ExportInput in = make_input(p);
  const auto file = ofx::parse_lens_file(ofx_text(in));
  REQUIRE(file.ok());
  const ImageFrame src = gradient(kW, kH);
  const Intrinsics k{.fx = 60.0, .fy = 60.0, .cx = kW / 2.0, .cy = kH / 2.0};
  for (const auto& [direction, kind] :
       {std::pair{ofx::Direction::kUndistort, StmapKind::kUndistort},
        std::pair{ofx::Direction::kRedistort, StmapKind::kRedistort}}) {
    StmapRequest rq;
    rq.model = in.lens.get();
    rq.params = in.lens_params;
    rq.kind = kind;
    rq.width = kW;
    rq.height = kH;
    rq.source_intrinsics = k;
    rq.output_intrinsics = k;
    rq.source_width = kW;
    rq.source_height = kH;
    rq.output_width = kW;
    rq.output_height = kH;
    const auto grid = build_stmap(rq);
    REQUIRE(grid.ok());
    const auto got = ofx::render(file.value(), 1.0, direction, src);
    REQUIRE(got.ok());
    CHECK(max_difference(got.value(), resample_with_map(src, grid.value())) < 1e-3);
  }
}

TEST_CASE("ofx: removing and putting back the lens returns the picture", "[ofx]") {
  const Project p = make_project();
  const auto file = ofx::parse_lens_file(ofx_text(make_input(p)));
  REQUIRE(file.ok());
  const ImageFrame src = gradient(kW, kH);
  const auto flat = ofx::render(file.value(), 1.0, ofx::Direction::kUndistort, src);
  REQUIRE(flat.ok());
  const auto back = ofx::render(file.value(), 1.0, ofx::Direction::kRedistort, flat.value());
  REQUIRE(back.ok());
  // Compare away from the border, where one of the two warps may have no source.
  double worst = 0.0;
  for (int y = 8; y < kH - 8; ++y) {
    for (int x = 8; x < kW - 8; ++x) {
      worst = std::max(
          worst, static_cast<double>(std::abs(back.value().pixel(x, y)[0] - src.pixel(x, y)[0])));
    }
  }
  CHECK(worst < 0.02);
}

TEST_CASE("ofx: a zoom shot interpolates between listed frames and holds outside", "[ofx]") {
  const Project p = make_project(5);
  ExportInput in = make_input(p);
  for (int f = 1; f <= 5; ++f) {  // k1 runs from -0.10 to -0.30 in equal steps
    in.lens_params_by_frame[f] = {-0.10 - 0.05 * (f - 1), 0.0, 0.0, 0.0};
  }
  const auto file = ofx::parse_lens_file(ofx_text(in));
  REQUIRE(file.ok());
  CHECK(file.value().animated);
  REQUIRE(file.value().frames.size() == 5);
  CHECK(ofx::lens_at(file.value(), 3.0).params[0] == Approx(-0.20));
  CHECK(ofx::lens_at(file.value(), 2.5).params[0] == Approx(-0.175));
  CHECK(ofx::lens_at(file.value(), -10.0).params[0] == Approx(-0.10));
  CHECK(ofx::lens_at(file.value(), 99.0).params[0] == Approx(-0.30));
}

TEST_CASE("ofx: a proxy-size image scales the intrinsics with it", "[ofx]") {
  const Project p = make_project();
  const auto file = ofx::parse_lens_file(ofx_text(make_input(p)));
  REQUIRE(file.ok());
  const ImageFrame full = gradient(kW, kH);
  const ImageFrame half = gradient(kW / 2, kH / 2);
  const auto a = ofx::render(file.value(), 1.0, ofx::Direction::kUndistort, full);
  const auto b = ofx::render(file.value(), 1.0, ofx::Direction::kUndistort, half);
  REQUIRE(a.ok());
  REQUIRE(b.ok());
  // The same lens at half the size: a pixel of the half-size result is near the full-size one.
  double worst = 0.0;
  for (int y = 6; y < kH / 2 - 6; ++y) {
    for (int x = 6; x < kW / 2 - 6; ++x) {
      worst = std::max(worst, static_cast<double>(std::abs(b.value().pixel(x, y)[0] -
                                                           a.value().pixel(2 * x, 2 * y)[0])));
    }
  }
  CHECK(worst < 0.03);
}

TEST_CASE("ofx: a lens file that cannot be trusted is refused", "[ofx]") {
  const Project p = make_project();
  const json good = json::parse(ofx_text(make_input(p)));
  const auto refused = [](json j) { return !ofx::parse_lens_file(j.dump()).ok(); };
  CHECK_FALSE(ofx::parse_lens_file("not json").ok());
  CHECK_FALSE(ofx::parse_lens_file("[]").ok());
  json j = good;
  j["format"] = "something.else";
  CHECK(refused(j));
  j = good;
  j["version"] = 2;
  CHECK(refused(j));
  j = good;
  j["lens_model"]["id"] = "no_such_model";
  CHECK(refused(j));
  j = good;
  j["frames"] = json::array();
  CHECK(refused(j));
  j = good;
  j["frames"][0]["fx"] = -5.0;
  CHECK(refused(j));
  j = good;
  j["frames"][0]["parameters"].erase("k1");
  CHECK(refused(j));
  j = good;
  j["width"] = 0;
  CHECK(refused(j));
  CHECK_FALSE(ofx::parse_lens_file(std::string(5000, '[')).ok());
}

TEST_CASE("ofx: an empty image is refused rather than crashing", "[ofx]") {
  const Project p = make_project();
  const auto file = ofx::parse_lens_file(ofx_text(make_input(p)));
  REQUIRE(file.ok());
  CHECK_FALSE(ofx::render(file.value(), 1.0, ofx::Direction::kUndistort, ImageFrame{}).ok());
}
