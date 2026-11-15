#include "librecam/image_source.hpp"

#include <OpenImageIO/imageio.h>

#include <array>
#include <atomic>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using librecam::ImageCacheStats;
using librecam::ImageFrame;
using librecam::ImageSourceOptions;
using librecam::open_image_source;

namespace {

namespace fs = std::filesystem;

constexpr int kWidth = 24;
constexpr int kHeight = 16;

// A fresh directory under the system temporary one, removed again when the test ends.
struct ScratchDir {
  fs::path path;
  explicit ScratchDir(const std::string& name)
      : path(fs::temp_directory_path() / ("librecam_image_source_" + name)) {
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

// Smooth values in 0..1 that differ per frame, channel and pixel.
float value_at(int frame, int x, int y, int channel) {
  return 0.5F +
         0.4F * std::sin(0.21F * static_cast<float>(x) + 0.13F * static_cast<float>(y) +
                         0.7F * static_cast<float>(channel) + 0.37F * static_cast<float>(frame));
}

std::string numbered(const std::string& prefix, int frame, const std::string& extension) {
  char digits[16];
  std::snprintf(digits, sizeof(digits), "%04d", frame);
  return prefix + digits + extension;
}

void write_frame(const fs::path& path, int frame, int channels, OIIO::TypeDesc format,
                 bool with_metadata = false) {
  std::vector<float> pixels(static_cast<std::size_t>(kWidth) * kHeight *
                            static_cast<std::size_t>(channels));
  std::size_t k = 0;
  for (int y = 0; y < kHeight; ++y) {
    for (int x = 0; x < kWidth; ++x) {
      for (int c = 0; c < channels; ++c) {
        // Colour is stored premultiplied by the alpha of one quarter.
        pixels[k++] = c == 3 ? 0.25F : (channels == 4 ? 0.25F : 1.0F) * value_at(frame, x, y, c);
      }
    }
  }
  OIIO::ImageSpec spec(kWidth, kHeight, channels, format);
  if (with_metadata) {
    spec.attribute("Exif:FocalLength", 35.0F);
    spec.attribute("FNumber", 2.8F);
    spec.attribute("Exif:SubjectDistance", 4.5F);
    // SMPTE 12M: binary coded decimal hours, minutes, seconds, frames; then the user bits.
    const std::array<unsigned int, 2> timecode = {0x01020304U, 0U};
    spec.attribute("smpte:TimeCode", OIIO::TypeTimeCode, timecode.data());
    spec.attribute("Make", "Synthetic");
  }
  const std::unique_ptr<OIIO::ImageOutput> out = OIIO::ImageOutput::create(path.string());
  REQUIRE(out);
  REQUIRE(out->open(path.string(), spec));
  REQUIRE(out->write_image(OIIO::TypeDesc::FLOAT, pixels.data()));
  REQUIRE(out->close());
}

double worst_difference(const ImageFrame& image, int frame, int channels) {
  double worst = 0.0;
  for (int y = 0; y < kHeight; ++y) {
    for (int x = 0; x < kWidth; ++x) {
      for (int c = 0; c < 3; ++c) {
        const float expected =
            (channels == 4 ? 0.25F : 1.0F) * value_at(frame, x, y, channels >= 3 ? c : 0);
        worst = std::max(worst, static_cast<double>(std::abs(image.pixel(x, y)[c] - expected)));
      }
    }
  }
  return worst;
}

}  // namespace

TEST_CASE("image_source: reads each sequence format as float RGBA", "[core][image_source]") {
  const ScratchDir dir("formats");
  struct Format {
    std::string extension;
    OIIO::TypeDesc type;
    int channels;
    double tolerance;
  };
  const std::vector<Format> formats = {
      {.extension = ".exr", .type = OIIO::TypeDesc::HALF, .channels = 4, .tolerance = 1e-3},
      {.extension = ".dpx", .type = OIIO::TypeDesc::UINT16, .channels = 3, .tolerance = 1e-3},
      {.extension = ".tif", .type = OIIO::TypeDesc::UINT16, .channels = 3, .tolerance = 1e-3},
      {.extension = ".png", .type = OIIO::TypeDesc::UINT8, .channels = 4, .tolerance = 3e-3},
      {.extension = ".jpg", .type = OIIO::TypeDesc::UINT8, .channels = 3, .tolerance = 0.08},
      {.extension = ".tiff", .type = OIIO::TypeDesc::FLOAT, .channels = 1, .tolerance = 1e-6},
  };
  for (const Format& format : formats) {
    CAPTURE(format.extension);
    const std::string prefix = "shot_" + format.extension.substr(1) + ".";
    for (int frame = 7; frame <= 9; ++frame) {
      write_frame(dir.path / numbered(prefix, frame, format.extension), frame, format.channels,
                  format.type);
    }
    // Opened by one of its files.
    const auto source = open_image_source(dir.path / numbered(prefix, 8, format.extension));
    REQUIRE(source.ok());
    CHECK(source.value()->first_frame() == 7);
    CHECK(source.value()->last_frame() == 9);
    CHECK(source.value()->frame_count() == 3);
    for (int frame = 9; frame >= 7; --frame) {
      const auto image = source.value()->frame(frame);
      REQUIRE(image.ok());
      REQUIRE(image.value()->width == kWidth);
      REQUIRE(image.value()->height == kHeight);
      REQUIRE(image.value()->rgba.size() == static_cast<std::size_t>(kWidth) * kHeight * 4);
      CHECK(worst_difference(*image.value(), frame, format.channels) < format.tolerance);
      const float alpha = image.value()->pixel(3, 2)[3];
      CHECK(std::abs(alpha - (format.channels == 4 ? 0.25F : 1.0F)) < 3e-3F);
    }
  }
}

TEST_CASE("image_source: sequences open from a pattern, a directory or a lone file",
          "[core][image_source]") {
  const ScratchDir dir("naming");
  for (const int frame : {101, 102, 104}) {
    write_frame(dir.path / numbered("plate.", frame, ".png"), frame, 3, OIIO::TypeDesc::UINT8);
  }
  for (const char* pattern : {"plate.%04d.png", "plate.%d.png", "plate.####.png"}) {
    CAPTURE(pattern);
    const auto source = open_image_source(dir.path / pattern);
    REQUIRE(source.ok());
    CHECK(source.value()->first_frame() == 101);
    CHECK(source.value()->last_frame() == 104);
    CHECK(source.value()->frame_count() == 3);
    CHECK(source.value()->has_frame(102));
    CHECK_FALSE(source.value()->has_frame(103));
    CHECK(source.value()->path_of(104).filename() == "plate.0104.png");
    CHECK(source.value()->path_of(103).empty());
    const auto missing = source.value()->frame(103);
    REQUIRE_FALSE(missing.ok());
    CHECK_THAT(missing.error().message, ContainsSubstring("103"));
  }
  const auto by_directory = open_image_source(dir.path);
  REQUIRE(by_directory.ok());
  CHECK(by_directory.value()->frame_count() == 3);

  // A second run in the directory makes the directory ambiguous, not its files.
  write_frame(dir.path / "other.0001.png", 1, 3, OIIO::TypeDesc::UINT8);
  CHECK_FALSE(open_image_source(dir.path).ok());
  CHECK(open_image_source(dir.path / "plate.0101.png").ok());

  write_frame(dir.path / "still.png", 0, 3, OIIO::TypeDesc::UINT8);
  const auto still = open_image_source(dir.path / "still.png");
  REQUIRE(still.ok());
  CHECK(still.value()->frame_count() == 1);
  CHECK(still.value()->first_frame() == 0);
  CHECK(still.value()->frame(0).ok());

  CHECK_FALSE(open_image_source(dir.path / "absent.%04d.png").ok());
  CHECK_FALSE(open_image_source(dir.path / "absent.png").ok());
  const auto movie = open_image_source(dir.path / "clip.mov");
  REQUIRE_FALSE(movie.ok());
  CHECK_THAT(movie.error().message, ContainsSubstring("movie"));

  // A file that is not an image is an error on read, not on open.
  std::ofstream(dir.path / "broken.0001.png") << "not an image";
  const auto broken = open_image_source(dir.path / "broken.0001.png");
  REQUIRE(broken.ok());
  CHECK_FALSE(broken.value()->frame(1).ok());
}

TEST_CASE("image_source: a frame range keeps only those frames of the run", "[core][image_source]") {
  const ScratchDir dir("range");
  for (int frame = 1024; frame <= 1030; ++frame) {
    write_frame(dir.path / numbered("plate.", frame, ".png"), frame, 3, OIIO::TypeDesc::UINT8);
  }
  ImageSourceOptions options;
  options.frame_range = std::make_pair(1025, 1028);  // the first frame is a slate
  for (const auto& spec : {dir.path / "plate.%04d.png", dir.path / "plate.1026.png", dir.path}) {
    CAPTURE(spec.string());
    const auto source = open_image_source(spec, options);
    REQUIRE(source.ok());
    CHECK(source.value()->first_frame() == 1025);
    CHECK(source.value()->last_frame() == 1028);
    CHECK(source.value()->frame_count() == 4);
    CHECK_FALSE(source.value()->has_frame(1024));
    CHECK_FALSE(source.value()->has_frame(1029));
    CHECK(source.value()->has_frame(1027));
  }
  // A range may reach past the run: only what exists is kept.
  options.frame_range = std::make_pair(1029, 5000);
  const auto tail = open_image_source(dir.path / "plate.%04d.png", options);
  REQUIRE(tail.ok());
  CHECK(tail.value()->first_frame() == 1029);
  CHECK(tail.value()->last_frame() == 1030);
  // A range with nothing in it, or backwards, is an error that says so.
  options.frame_range = std::make_pair(2000, 2010);
  const auto none = open_image_source(dir.path / "plate.%04d.png", options);
  REQUIRE_FALSE(none.ok());
  CHECK_THAT(none.error().message, ContainsSubstring("2000"));
  options.frame_range = std::make_pair(1030, 1025);
  CHECK_FALSE(open_image_source(dir.path / "plate.%04d.png", options).ok());
}

TEST_CASE("image_source: frames carry their metadata", "[core][image_source]") {
  const ScratchDir dir("metadata");
  write_frame(dir.path / "meta.0001.exr", 1, 3, OIIO::TypeDesc::HALF, true);
  write_frame(dir.path / "bare.0001.png", 1, 3, OIIO::TypeDesc::UINT8);
  const auto source = open_image_source(dir.path / "meta.0001.exr");
  REQUIRE(source.ok());
  const auto image = source.value()->frame(1);
  REQUIRE(image.ok());
  const ImageFrame& frame = *image.value();
  CHECK(frame.focal_length_mm.value_or(0.0) == 35.0);
  CHECK(std::abs(frame.aperture_f_number.value_or(0.0) - 2.8) < 1e-6);
  CHECK(frame.focus_distance_m.value_or(0.0) == 4.5);
  CHECK(frame.timecode.value_or("") == "01:02:03:04");
  CHECK(frame.metadata.value("Make", "") == "Synthetic");
  CHECK(frame.metadata.at("Exif:FocalLength").is_number());

  const auto bare = librecam::read_image_file(dir.path / "bare.0001.png");
  REQUIRE(bare.ok());
  CHECK_FALSE(bare.value().focal_length_mm.has_value());
  CHECK_FALSE(bare.value().timecode.has_value());
}

TEST_CASE("image_source: the cache keeps the most recently used frames", "[core][image_source]") {
  const ScratchDir dir("cache");
  for (int frame = 0; frame < 6; ++frame) {
    write_frame(dir.path / numbered("c.", frame, ".png"), frame, 3, OIIO::TypeDesc::UINT8);
  }
  const auto opened =
      open_image_source(dir.path / "c.%04d.png", ImageSourceOptions{.cache_frames = 3});
  REQUIRE(opened.ok());
  const librecam::ImageSource& source = *opened.value();
  const auto first = source.frame(0);
  REQUIRE(first.ok());
  REQUIRE(source.frame(1).ok());
  REQUIRE(source.frame(2).ok());
  ImageCacheStats stats = source.stats();
  CHECK(stats.misses == 3);
  CHECK(stats.hits == 0);
  CHECK(stats.held == 3);

  // Frame 0 is touched, so frame 1 is the one to go when frame 3 arrives.
  const auto again = source.frame(0);
  REQUIRE(again.ok());
  CHECK(again.value().get() == first.value().get());
  REQUIRE(source.frame(3).ok());
  stats = source.stats();
  CHECK(stats.hits == 1);
  CHECK(stats.evictions == 1);
  CHECK(stats.held == 3);
  REQUIRE(source.frame(0).ok());
  CHECK(source.stats().hits == 2);
  REQUIRE(source.frame(1).ok());
  CHECK(source.stats().misses == 5);
  // A frame handed out stays valid after it leaves the cache.
  CHECK(first.value()->width == kWidth);

  const auto uncached =
      open_image_source(dir.path / "c.%04d.png", ImageSourceOptions{.cache_frames = 0});
  REQUIRE(uncached.ok());
  REQUIRE(uncached.value()->frame(2).ok());
  REQUIRE(uncached.value()->frame(2).ok());
  CHECK(uncached.value()->stats().misses == 2);
  CHECK(uncached.value()->stats().held == 0);
}

TEST_CASE("image_source: frames can be read from several threads at once", "[core][image_source]") {
  const ScratchDir dir("threads");
  for (int frame = 0; frame < 8; ++frame) {
    write_frame(dir.path / numbered("t.", frame, ".png"), frame, 3, OIIO::TypeDesc::UINT8);
  }
  const auto opened =
      open_image_source(dir.path / "t.%04d.png", ImageSourceOptions{.cache_frames = 3});
  REQUIRE(opened.ok());
  const librecam::ImageSource& source = *opened.value();
  std::atomic<int> wrong{0};
  std::vector<std::thread> workers;
  for (int worker = 0; worker < 4; ++worker) {
    workers.emplace_back([&source, &wrong, worker] {
      for (int i = 0; i < 40; ++i) {
        const int frame = (i * (worker + 3) + worker) % 8;
        const auto image = source.frame(frame);
        if (!image.ok() || worst_difference(*image.value(), frame, 3) > 3e-3) {
          ++wrong;
        }
      }
    });
  }
  for (std::thread& worker : workers) {
    worker.join();
  }
  CHECK(wrong.load() == 0);
  const ImageCacheStats stats = source.stats();
  CHECK(stats.hits + stats.misses == 160);
  CHECK(stats.held <= 3);
}

TEST_CASE("image_source: write_image keeps float values and makes the folder", "[core][image_source]") {
  ScratchDir dir("write");
  ImageFrame frame;
  frame.width = 5;
  frame.height = 3;
  frame.rgba.assign(std::size_t{60}, 0.0F);
  for (std::size_t i = 0; i < 15; ++i) {
    frame.rgba[i * 4 + 0] = 0.25F * static_cast<float>(i);  // goes past 1
    frame.rgba[i * 4 + 1] = 0.5F;
    frame.rgba[i * 4 + 2] = static_cast<float>(i) / 15.0F;
    frame.rgba[i * 4 + 3] = 1.0F;
  }
  const fs::path file = dir.path / "deep" / "er" / "out.0007.exr";
  REQUIRE(librecam::write_image(file, frame).ok());
  auto source = open_image_source(file);
  REQUIRE(source.ok());
  auto back = source.value()->frame(source.value()->first_frame());
  REQUIRE(back.ok());
  REQUIRE(back.value()->width == 5);
  REQUIRE(back.value()->height == 3);
  for (std::size_t i = 0; i < frame.rgba.size(); ++i) {
    CHECK(back.value()->rgba[i] == Catch::Approx(frame.rgba[i]).margin(1e-3));
  }

  ImageFrame empty;
  CHECK_FALSE(librecam::write_image(dir.path / "none.exr", empty).ok());
  ImageFrame wrong = frame;
  wrong.rgba.pop_back();
  CHECK_FALSE(librecam::write_image(dir.path / "wrong.exr", wrong).ok());
}

TEST_CASE("image_source: a stray file with a huge frame number is not part of the run", "[core][image_source][security]") {
  ScratchDir dir("huge_frame");
  ImageFrame frame;
  frame.width = 2;
  frame.height = 2;
  frame.rgba.assign(std::size_t{16}, 0.5F);
  REQUIRE(librecam::write_image(dir.path / "f.0001.exr", frame).ok());
  REQUIRE(librecam::write_image(dir.path / "f.0002.exr", frame).ok());
  REQUIRE(librecam::write_image(dir.path / "f.999999999.exr", frame).ok());
  auto source = open_image_source(dir.path / "f.0001.exr");
  REQUIRE(source.ok());
  CHECK(source.value()->last_frame() == 2);
  CHECK(source.value()->frame_count() == 2);
}
