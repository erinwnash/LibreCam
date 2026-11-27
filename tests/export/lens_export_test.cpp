#include "librecam/export/lens_export.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <catch2/catch_approx.hpp>
#include <catch2/interfaces/catch_interfaces_capture.hpp>
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>

#include "librecam/image_source.hpp"
#include "librecam/lens_profile.hpp"
#include "librecam/stmap.hpp"
#include "librecam/output_guard.hpp"

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;
using nlohmann::json;
namespace fs = std::filesystem;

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

const ExportFile* find_file(const ExportResult& r, const std::string& name) {
  for (const ExportFile& f : r.files) {
    if (f.name == name) {
      return &f;
    }
  }
  return nullptr;
}

fs::path scratch(const std::string& name) {
  // One folder per test case: CTest runs the cases in parallel processes and several write the same names.
  const fs::path dir = fs::temp_directory_path() / "librecam_lens_export_test" /
                       std::to_string(std::hash<std::string>{}(Catch::getResultCapture().getCurrentTestName()));
  fs::create_directories(dir);
  return dir / name;
}

fs::path dump(const ExportFile& f) {
  const fs::path path = scratch(f.name);
  std::ofstream(path, std::ios::binary)
      .write(f.bytes.data(), static_cast<std::streamsize>(f.bytes.size()));
  return path;
}

ExportResult run(const ExportInput& in, const json& settings = json::object()) {
  const LensExporter exporter;
  auto made = exporter.run(in, settings);
  REQUIRE(made.ok());
  return std::move(made.value());
}

std::size_t count_prefix(const ExportResult& r, const std::string& prefix) {
  return static_cast<std::size_t>(std::ranges::count_if(
      r.files, [&](const ExportFile& f) { return f.name.starts_with(prefix); }));
}

}  // namespace

TEST_CASE("lens_export: a fixed lens gives one map of each kind, the parameters and the profile",
          "[lens_export]") {
  const Project p = make_project();
  const ExportResult r = run(make_input(p));
  REQUIRE(find_file(r, "stmap_undistort.exr") != nullptr);
  REQUIRE(find_file(r, "stmap_redistort.exr") != nullptr);
  REQUIRE(find_file(r, "lens.ofx.json") != nullptr);
  REQUIRE(find_file(r, "lens_profile.json") != nullptr);
  CHECK(r.files.size() == 4);
  CHECK(LensExporter().id() == "lens");
}

TEST_CASE("lens_export: the maps are the STMaps the core builds, with the parameters embedded",
          "[lens_export]") {
  const Project p = make_project();
  const ExportInput in = make_input(p);
  const ExportResult r = run(in);
  const fs::path file = dump(*find_file(r, "stmap_undistort.exr"));

  const auto meta = read_stmap_metadata(file.string());
  REQUIRE(meta.ok());
  CHECK(meta.value().lens_model_id == "brown_conrady");
  REQUIRE(meta.value().parameters.size() == 4);
  CHECK(meta.value().parameters[0].value == -0.10);
  CHECK_FALSE(meta.value().parameters[0].estimated);
  CHECK(meta.value().parameters[2].estimated);  // guesses stay flagged in the file
  CHECK(meta.value().kind == StmapKind::kUndistort);

  StmapRequest rq;
  rq.model = in.lens.get();
  rq.params = in.lens_params;
  rq.kind = StmapKind::kUndistort;
  rq.width = kW;
  rq.height = kH;
  rq.source_width = kW;
  rq.source_height = kH;
  rq.source_intrinsics = Intrinsics{.fx = 60.0, .fy = 60.0, .cx = kW / 2.0, .cy = kH / 2.0};
  rq.output_intrinsics = rq.source_intrinsics;
  const auto expected = build_stmap(rq);
  REQUIRE(expected.ok());
  const auto back = read_image_file(file);
  REQUIRE(back.ok());
  REQUIRE(back.value().rgba.size() == expected.value().rgba.size());
  for (std::size_t i = 0; i < back.value().rgba.size(); ++i) {
    float want = expected.value().rgba[i];
    if (std::isnan(want)) {
      continue;
    }
    if (i % 4 == 1) {
      want = 1.0F - want;  // the file's green counts from the bottom, as compositors read it (stmap_io.cpp)
    }
    REQUIRE(back.value().rgba[i] == Approx(want).margin(1e-6));
  }
}

TEST_CASE("lens_export: the kind setting picks the maps", "[lens_export]") {
  const Project p = make_project();
  const ExportInput in = make_input(p);
  CHECK(find_file(run(in, json{{"kind", "undistort"}}), "stmap_redistort.exr") == nullptr);
  CHECK(find_file(run(in, json{{"kind", "redistort"}}), "stmap_undistort.exr") == nullptr);
  const LensExporter e;
  CHECK_FALSE(e.run(in, json{{"kind", "sideways"}}).ok());
  CHECK_FALSE(e.run(in, json{{"overscan", -3}}).ok());
  CHECK_FALSE(e.run(in, json{{"overscan", "lots"}}).ok());
}

TEST_CASE("lens_export: overscan grows the maps", "[lens_export]") {
  const Project p = make_project();
  const ExportResult r = run(make_input(p), json{{"overscan", 8}, {"kind", "undistort"}});
  const auto meta = read_stmap_metadata(dump(*find_file(r, "stmap_undistort.exr")).string());
  REQUIRE(meta.ok());
  CHECK(meta.value().overscan == 8);
  const auto img = read_image_file(scratch("stmap_undistort.exr"));
  REQUIRE(img.ok());
  CHECK(img.value().width == kW + 16);
  CHECK(img.value().height == kH + 16);
}

TEST_CASE("lens_export: overscan widens the undistort map only; the redistort map is the plate's size and "
          "reads the overscanned image", "[lens_export][overscan]") {
  const Project p = make_project();
  const ExportResult r = run(make_input(p), json{{"overscan", {{"mode", "percent"}, {"amount", 25.0}}}, {"kind", "both"}});
  const auto undistort = read_image_file(dump(*find_file(r, "stmap_undistort.exr")));
  const auto redistort = read_image_file(dump(*find_file(r, "stmap_redistort.exr")));
  REQUIRE(undistort.ok());
  REQUIRE(redistort.ok());
  // 25 % of 64 x 48: 8 and 6 pixels on each side.
  CHECK(undistort.value().width == kW + 16);
  CHECK(undistort.value().height == kH + 12);
  CHECK(redistort.value().width == kW);
  CHECK(redistort.value().height == kH);
  // Round trip: a plate pixel, through the redistort map into the overscanned straight image, and back
  // through the undistort map, lands where it started.
  const int W = undistort.value().width;
  const int H = undistort.value().height;
  const auto at = [](const ImageFrame& img, double x, double y, int c) {
    // Bilinear on pixel centres.
    const double fx = x - 0.5;
    const double fy = y - 0.5;
    const int x0 = static_cast<int>(std::floor(fx));
    const int y0 = static_cast<int>(std::floor(fy));
    const double tx = fx - x0;
    const double ty = fy - y0;
    const auto v = [&](int xx, int yy) {
      return static_cast<double>(img.rgba[(static_cast<std::size_t>(yy) * img.width + xx) * 4 + c]);
    };
    return (1 - ty) * ((1 - tx) * v(x0, y0) + tx * v(x0 + 1, y0)) + ty * ((1 - tx) * v(x0, y0 + 1) + tx * v(x0 + 1, y0 + 1));
  };
  double worst = 0.0;
  for (const auto& [qx, qy] : {std::pair{10, 8}, std::pair{32, 24}, std::pair{54, 40}, std::pair{5, 44}}) {
    const std::size_t i = (static_cast<std::size_t>(qy) * kW + qx) * 4;
    const double sx = redistort.value().rgba[i] * W;  // where plate pixel q is in the straight image
    const double sy = (1.0 - redistort.value().rgba[i + 1]) * H;  // files count green from the bottom
    const double bx = at(undistort.value(), sx, sy, 0) * kW;
    const double by = (1.0 - at(undistort.value(), sx, sy, 1)) * kH;
    worst = std::max({worst, std::abs(bx - (qx + 0.5)), std::abs(by - (qy + 0.5))});
  }
  CHECK(worst < 0.05);
  const auto meta = read_stmap_metadata(scratch("stmap_redistort.exr").string());
  REQUIRE(meta.ok());
  CHECK(meta.value().margins == Overscan(0));
  CHECK(meta.value().output_width == W);
  CHECK(meta.value().output_height == H);
}

TEST_CASE("lens_export: overscan as a final size, and bad overscan settings", "[lens_export][overscan]") {
  const Project p = make_project();
  const ExportResult r = run(make_input(p), json{{"overscan", {{"mode", "size"}, {"width", 71}, {"height", 50}}}, {"kind", "undistort"}});
  const auto img = read_image_file(dump(*find_file(r, "stmap_undistort.exr")));
  REQUIRE(img.ok());
  CHECK(img.value().width == 71);
  CHECK(img.value().height == 50);
  const LensExporter e;
  CHECK_FALSE(e.run(make_input(p), json{{"overscan", {{"mode", "size"}, {"width", 10}, {"height", 10}}}}).ok());
  CHECK_FALSE(e.run(make_input(p), json{{"overscan", {{"mode", "sideways"}, {"amount", 1.0}}}}).ok());
}

TEST_CASE("lens_export: a zoom and focus shot gets a map per frame and animated parameters",
          "[lens_export]") {
  const Project p = make_project(3);
  ExportInput in = make_input(p);
  in.lens_params_by_frame[2] = {-0.12, 0.01, 0.0, 0.0};
  in.lens_params_by_frame[3] = {-0.15, 0.01, 0.0, 0.0};
  const ExportResult r = run(in, json{{"kind", "undistort"}});
  CHECK(count_prefix(r, "stmap_undistort.") == 3);
  REQUIRE(find_file(r, "stmap_undistort.0001.exr") != nullptr);
  REQUIRE(find_file(r, "stmap_undistort.0003.exr") != nullptr);
  CHECK(find_file(r, "stmap_undistort.exr") == nullptr);

  // The maps differ because the lens does.
  CHECK(find_file(r, "stmap_undistort.0001.exr")->bytes !=
        find_file(r, "stmap_undistort.0003.exr")->bytes);
  const auto meta3 = read_stmap_metadata(dump(*find_file(r, "stmap_undistort.0003.exr")).string());
  REQUIRE(meta3.ok());
  CHECK(meta3.value().parameters[0].value == -0.15);

  const json ofx = json::parse(find_file(r, "lens.ofx.json")->bytes);
  CHECK(ofx["animated"] == true);
  REQUIRE(ofx["frames"].size() == 3);
  CHECK(ofx["frames"][0]["frame"] == 1);
  CHECK(ofx["frames"][2]["parameters"]["k1"] == -0.15);

  const auto profile = parse_lens_profile(find_file(r, "lens_profile.json")->bytes);
  REQUIRE(profile.ok());
  CHECK(profile.value().extra["animated"]["frames"] == json::array({1, 2, 3}));
}

TEST_CASE("lens_export: a zoom curve alone also animates", "[lens_export]") {
  const Project p = make_project(3);
  ExportInput in = make_input(p);
  in.zoom.frames = {1, 2, 3};
  in.zoom.focal = {60.0, 66.0, 72.0};
  const ExportResult r = run(in, json{{"kind", "undistort"}});
  CHECK(count_prefix(r, "stmap_undistort.") == 3);
  const json ofx = json::parse(find_file(r, "lens.ofx.json")->bytes);
  CHECK(ofx["animated"] == true);
  CHECK(ofx["frames"][1]["fx"] == 66.0);
  CHECK(ofx["frames"][1]["fy"] == 66.0);
  CHECK(ofx["frames"][0]["cx"] == kW / 2.0);
  CHECK(find_file(r, "stmap_undistort.0001.exr")->bytes !=
        find_file(r, "stmap_undistort.0003.exr")->bytes);
}

TEST_CASE("lens_export: the frame range limits a zoom shot", "[lens_export]") {
  const Project p = make_project(5);
  ExportInput in = make_input(p);
  in.lens_params_by_frame[4] = {-0.2, 0.0, 0.0, 0.0};
  const ExportResult r = run(in, json{{"kind", "undistort"}, {"frames", {3, 4}}});
  CHECK(count_prefix(r, "stmap_undistort.") == 2);
  CHECK(find_file(r, "stmap_undistort.0003.exr") != nullptr);
  CHECK(find_file(r, "stmap_undistort.0001.exr") == nullptr);
}

TEST_CASE("lens_export: the ofx file carries the lens and the intrinsics", "[lens_export]") {
  const Project p = make_project();
  const ExportResult r = run(make_input(p));
  const json ofx = json::parse(find_file(r, "lens.ofx.json")->bytes);
  CHECK(ofx["format"] == "librecam.ofx_params");
  CHECK(ofx["lens_model"]["id"] == "brown_conrady");
  CHECK(ofx["lens_model"]["version"] == 1);
  CHECK(ofx["width"] == kW);
  CHECK(ofx["animated"] == false);
  REQUIRE(ofx["frames"].size() == 1);
  CHECK(ofx["frames"][0]["fx"] == 60.0);
  CHECK(ofx["frames"][0]["parameters"]["k1"] == -0.10);
  CHECK(ofx["estimated"]["p1"] == true);
  CHECK(ofx["estimated"]["k1"] == false);
}

TEST_CASE("lens_export: the profile is a lens profile that reads back", "[lens_export]") {
  const Project p = make_project();
  const ExportResult r = run(make_input(p));
  const auto profile = parse_lens_profile(find_file(r, "lens_profile.json")->bytes);
  REQUIRE(profile.ok());
  CHECK(profile.value().model_id == "brown_conrady");
  CHECK(profile.value().parameters == std::vector<double>{-0.10, 0.01, 0.0, 0.0});
  CHECK(profile.value().provenance == Provenance::kMeasured);
  CHECK_FALSE(profile.value().extra.contains("animated"));
}

TEST_CASE("lens_export: bad input is an error", "[lens_export]") {
  const Project p = make_project();
  const LensExporter e;
  ExportInput none = make_input(p);
  none.lens = nullptr;
  CHECK_FALSE(e.run(none, json::object()).ok());

  ExportInput wrong = make_input(p);
  wrong.lens_params = {0.1};
  CHECK_FALSE(e.run(wrong, json::object()).ok());

  ExportInput bad_frame = make_input(p);
  bad_frame.lens_params_by_frame[2] = {0.1};  // wrong length
  CHECK_FALSE(e.run(bad_frame, json::object()).ok());

  Project noposes = make_project();
  noposes.poses.clear();
  ExportInput animated = make_input(noposes);
  animated.zoom.frames = {1, 2};
  animated.zoom.focal = {60.0, 70.0};
  CHECK(e.run(animated, json::object()).ok() == false);  // no frames to map
}

TEST_CASE("lens_export: it goes through run_export beside a report", "[lens_export]") {
  const fs::path dir = fs::temp_directory_path() / "librecam_lens_export_run";
  std::error_code ec;
  fs::remove_all(dir, ec);
  ExporterRegistry reg;
  REQUIRE(reg.add(std::make_unique<LensExporter>()).ok());
  const Project p = make_project();
  const auto out = run_export(reg, "lens", make_input(p), json::object(), dir);
  REQUIRE(out.ok());
  CHECK(fs::exists(dir / "stmap_undistort.exr"));
  CHECK(fs::exists(dir / kDataFolder / kReportFileName));
  CHECK(fs::exists(dir / "lens.ofx.json"));  // what the OFX plugin opens stays in the export folder
  CHECK(fs::exists(dir / kDataFolder / "lens_profile.json"));  // the profile is a sidecar
  CHECK_FALSE(fs::exists(dir / "lens_profile.json"));
  CHECK(std::ranges::find(out.value().report.files, ".data/lens_profile.json") != out.value().report.files.end());
  CHECK(out.value().report.files.size() == 4);
  fs::remove_all(dir, ec);
}

TEST_CASE("lens export: the exporter is registered under the id the panel and the menu use", "[export][lens]") {
  ExporterRegistry registry;
  REQUIRE(register_lens_exporter(registry).ok());
  CHECK(registry.ids() == std::vector<std::string>{"lens"});
  CHECK(registry.find("lens") != nullptr);
  CHECK_FALSE(register_lens_exporter(registry).ok());  // an id can be taken once
}

TEST_CASE("lens_export: a named export names its maps after it", "[lens_export]") {
  const Project p = make_project();
  ExportInput in = make_input(p);
  in.file_stem = "astro_v004";
  const ExportResult r = run(in, json{{"kind", "both"}});
  CHECK(find_file(r, "astro_v004_undistort.exr") != nullptr);
  CHECK(find_file(r, "astro_v004_redistort.exr") != nullptr);
  CHECK(find_file(r, "astro_v004_lens.ofx.json") != nullptr);
  CHECK(find_file(r, "astro_v004_lens_profile.json") != nullptr);
  CHECK(find_file(r, "stmap_undistort.exr") == nullptr);
}

TEST_CASE("lens_export: an overscan too small to keep every plate pixel is said; enough is not", "[lens_export]") {
  const Project p = make_project();
  const ExportInput in = make_input(p);
  const auto need = overscan_for_plate(*in.lens, in.lens_params,
                                       Intrinsics{.fx = 60.0, .fy = 60.0, .cx = kW / 2.0, .cy = kH / 2.0}, kW, kH);
  REQUIRE(need.ok());
  REQUIRE_FALSE(need.value().none());
  const auto warned = [](const ExportResult& r) {
    return std::ranges::any_of(r.report.warnings,
                               [](const std::string& w) { return w.find("keep every plate pixel") != std::string::npos; });
  };
  CHECK(warned(run(in, json{{"overscan", 0}, {"kind", "undistort"}})));
  const Overscan& n = need.value();
  const int enough = std::max({n.left, n.top, n.right, n.bottom});
  CHECK_FALSE(warned(run(in, json{{"overscan", enough}, {"kind", "undistort"}})));
  // Only the undistort map loses pixels: the redistort map alone says nothing.
  CHECK_FALSE(warned(run(in, json{{"overscan", 0}, {"kind", "redistort"}})));
}
