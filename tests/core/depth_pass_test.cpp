// Side-loaded depth passes: what the numbers mean is said by the user, the file is read-only input, and the pass
// answers per plate frame at the plate's resolution.

#include "librecam/depth_pass.hpp"

#include <cmath>
#include <filesystem>
#include <limits>
#include <string>

#include "librecam/image_source.hpp"
#include "librecam/output_guard.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

using namespace librecam;
namespace fs = std::filesystem;

namespace {

struct ScratchDir {
  fs::path path;
  explicit ScratchDir(const std::string& name) : path(fs::temp_directory_path() / ("librecam_depth_pass_" + name)) {
    fs::remove_all(path);
    fs::create_directories(path);
  }
  ScratchDir(const ScratchDir&) = delete;
  ScratchDir& operator=(const ScratchDir&) = delete;
  ~ScratchDir() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
};

// A depth image: one value per pixel, written as a float EXR (the value in R, G and B).
void write_depth(const fs::path& file, int w, int h, const std::vector<float>& values) {
  ImageFrame f;
  f.width = w;
  f.height = h;
  f.rgba.assign(static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 4U, 1.0F);
  for (std::size_t i = 0; i < values.size(); ++i) {
    f.rgba[i * 4] = values[i];
    f.rgba[i * 4 + 1] = values[i];
    f.rgba[i * 4 + 2] = values[i];
  }
  REQUIRE(write_image(file, f).ok());
}

}  // namespace

TEST_CASE("depth_pass: units are applied and invalid values are marked", "[core][depth]") {
  ScratchDir dir("units");
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  // 3 x 2: a good value, zero, NaN, a far sky value, infinity, a good one.
  write_depth(dir.path / "d.0001.exr", 3, 2, {250.0F, 0.0F, nan, 99999.0F, inf, 400.0F});
  DepthPassSpec spec;
  spec.path = (dir.path / "d.0001.exr").string();
  spec.meaning = DepthMeaning::kZ;
  spec.unit_in_metres = 0.01;  // the file is in centimetres
  spec.far_cutoff = 5000.0;    // in the file's own unit: the sky is past this
  auto pass = DepthPass::open(spec);
  REQUIRE(pass.ok());
  auto map = pass.value()->frame(1);
  REQUIRE(map.ok());
  const DepthMap& m = *map.value();
  REQUIRE(m.width == 3);
  REQUIRE(m.height == 2);
  CHECK(m.valid_count == 2);
  CHECK(m.valid[0] == 1);
  CHECK(m.valid[1] == 0);  // zero
  CHECK(m.valid[2] == 0);  // NaN
  CHECK(m.valid[3] == 0);  // sky
  CHECK(m.valid[4] == 0);  // infinity
  CHECK(m.valid[5] == 1);
  CHECK_THAT(m.value[0], Catch::Matchers::WithinAbs(2.5, 1e-6));  // metres
  CHECK_THAT(m.value[5], Catch::Matchers::WithinAbs(4.0, 1e-6));
}

TEST_CASE("depth_pass: a sentinel the user names is invalid, and relative depth keeps zero", "[core][depth]") {
  ScratchDir dir("sentinel");
  write_depth(dir.path / "d.0001.exr", 2, 1, {-1.0F, 0.0F});
  DepthPassSpec spec;
  spec.path = (dir.path / "d.0001.exr").string();
  spec.meaning = DepthMeaning::kRelative;
  spec.invalid_value = -1.0;
  auto pass = DepthPass::open(spec);
  REQUIRE(pass.ok());
  const auto map = pass.value()->frame(1);
  REQUIRE(map.ok());
  CHECK(map.value()->valid[0] == 0);  // the sentinel
  CHECK(map.value()->valid[1] == 1);  // zero is a real relative depth
}

TEST_CASE("depth_pass: frames match plate frames through the offset", "[core][depth]") {
  ScratchDir dir("offset");
  for (int f = 1001; f <= 1003; ++f) {
    write_depth(dir.path / ("d." + std::to_string(f) + ".exr"), 1, 1, {static_cast<float>(f - 1000)});
  }
  DepthPassSpec spec;
  spec.path = (dir.path / "d.1001.exr").string();
  spec.frame_offset = 1000;  // plate frame 1 is depth file 1001
  auto pass = DepthPass::open(spec);
  REQUIRE(pass.ok());
  CHECK(pass.value()->has_frame(1));
  CHECK(pass.value()->has_frame(3));
  CHECK_FALSE(pass.value()->has_frame(4));
  CHECK_FALSE(pass.value()->has_frame(0));
  const auto map = pass.value()->frame(2);
  REQUIRE(map.ok());
  CHECK_THAT(map.value()->value[0], Catch::Matchers::WithinAbs(2.0, 1e-6));
  CHECK_FALSE(pass.value()->frame(9).ok());
}

TEST_CASE("depth_pass: a pass of another size answers at plate pixels, nearest and never blended", "[core][depth]") {
  ScratchDir dir("sample");
  // 2 x 1: near on the left, far on the right. A blended answer would land between them.
  write_depth(dir.path / "d.0001.exr", 2, 1, {1.0F, 9.0F});
  DepthPassSpec spec;
  spec.path = (dir.path / "d.0001.exr").string();
  auto pass = DepthPass::open(spec);
  REQUIRE(pass.ok());
  const auto map = pass.value()->frame(1);
  REQUIRE(map.ok());
  float v = 0.0F;
  // The plate is 1920 x 1080: its left half is the pass's left pixel, its right half the right one.
  REQUIRE(map.value()->sample(10.0, 500.0, 1920, 1080, v));
  CHECK(v == 1.0F);
  REQUIRE(map.value()->sample(1900.0, 500.0, 1920, 1080, v));
  CHECK(v == 9.0F);
  CHECK_FALSE(map.value()->sample(-5.0, 10.0, 1920, 1080, v));  // off the picture
  CHECK_FALSE(map.value()->sample(10.0, 1080.5, 1920, 1080, v));
}

TEST_CASE("depth_pass: a smaller pass of the plate's shape is upscaled smoothly, but never across an edge",
          "[core][depth]") {
  ScratchDir dir("upscale");
  // 2 x 1 with nearly the same depth: between the two pixel centres the answer is blended.
  write_depth(dir.path / "d.0001.exr", 2, 1, {4.0F, 4.1F});
  DepthPassSpec spec;
  spec.path = (dir.path / "d.0001.exr").string();
  auto pass = DepthPass::open(spec);
  REQUIRE(pass.ok());
  const auto map = pass.value()->frame(1);
  REQUIRE(map.ok());
  float v = 0.0F;
  REQUIRE(map.value()->sample(960.0, 540.0, 1920, 1080, v));  // half way between the centres
  CHECK(std::abs(v - 4.05F) < 1e-4F);
  REQUIRE(map.value()->sample(240.0, 540.0, 1920, 1080, v));  // on the left pixel's centre
  CHECK(std::abs(v - 4.0F) < 1e-4F);
}

TEST_CASE("depth_pass: a pass set to work out its meaning keeps that through json", "[core][depth]") {
  DepthPassSpec spec;
  spec.path = "shots/model.####.png";
  spec.detect = true;
  const nlohmann::json j = depth_spec_to_json(spec);
  CHECK(j.at("meaning") == "auto");
  const auto back = depth_spec_from_json(j);
  REQUIRE(back.ok());
  CHECK(back.value().detect);
  spec.detect = false;
  const auto plain = depth_spec_from_json(depth_spec_to_json(spec));
  REQUIRE(plain.ok());
  CHECK_FALSE(plain.value().detect);
}

TEST_CASE("depth_pass: the setup round trips through json, and a bad one is refused", "[core][depth]") {
  DepthPassSpec spec;
  spec.path = "shots/d.####.exr";
  spec.meaning = DepthMeaning::kInverse;
  spec.unit_in_metres = 0.001;
  spec.invalid_value = -9.0;
  spec.far_cutoff = 1e6;
  spec.frame_offset = -3;
  const auto back = depth_spec_from_json(depth_spec_to_json(spec));
  REQUIRE(back.ok());
  CHECK(back.value().path == spec.path);
  CHECK(back.value().meaning == DepthMeaning::kInverse);
  CHECK(back.value().unit_in_metres == 0.001);
  CHECK(back.value().invalid_value == std::optional<double>(-9.0));
  CHECK(back.value().far_cutoff == std::optional<double>(1e6));
  CHECK(back.value().frame_offset == -3);

  nlohmann::json bad = depth_spec_to_json(spec);
  bad["meaning"] = "wobbly";
  CHECK_FALSE(depth_spec_from_json(bad).ok());
  bad = depth_spec_to_json(spec);
  bad["unit_in_metres"] = -1.0;
  CHECK_FALSE(depth_spec_from_json(bad).ok());
  CHECK_FALSE(depth_spec_from_json(nlohmann::json::object()).ok());  // no path
}

TEST_CASE("depth_pass: the pass files are inputs and are never written", "[core][depth][security]") {
  ScratchDir dir("guard");
  const fs::path file = dir.path / "d.0001.exr";
  write_depth(file, 1, 1, {3.0F});
  {
    DepthPassSpec spec;
    spec.path = file.string();
    auto pass = DepthPass::open(spec);
    REQUIRE(pass.ok());
    CHECK(is_protected_input(file));
    ImageFrame f;
    f.width = 1;
    f.height = 1;
    f.rgba = {0.0F, 0.0F, 0.0F, 1.0F};
    CHECK_FALSE(write_image(file, f).ok());  // refused while the pass is open
  }
  CHECK_FALSE(is_protected_input(file));  // released when the pass is closed
}

TEST_CASE("depth_pass: a missing or empty setup is an error", "[core][depth]") {
  DepthPassSpec spec;
  CHECK_FALSE(DepthPass::open(spec).ok());  // no path
  spec.path = (fs::temp_directory_path() / "librecam_depth_pass_nothing_here" / "d.0001.exr").string();
  CHECK_FALSE(DepthPass::open(spec).ok());
}
