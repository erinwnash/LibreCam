// Camera metadata from a clip: Apple's QuickTime keys (focal length 35 mm equivalent, lens model with the real focal
// length) and the sensor size of the recorded picture that follows from them.
#include "librecam/clip_metadata.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

using namespace librecam;

namespace {

std::string u32(std::uint32_t v) {
  return {static_cast<char>(v >> 24), static_cast<char>(v >> 16), static_cast<char>(v >> 8), static_cast<char>(v)};
}

std::string box(const std::string& type, const std::string& body) {
  return u32(static_cast<std::uint32_t>(8 + body.size())) + type + body;
}

std::string data(std::uint32_t kind, const std::string& value) {
  return box("data", u32(kind) + u32(0) + value);
}

// A moov box as an iPhone writes it: meta with hdlr, keys and ilst (QuickTime style: no version and flags).
std::string iphone_moov(bool iso_meta) {
  const std::vector<std::string> keys = {"com.apple.quicktime.make", "com.apple.quicktime.model",
                                         "com.apple.quicktime.camera.focal_length.35mm_equivalent",
                                         "com.apple.quicktime.camera.lens_model"};
  std::string key_entries;
  for (const std::string& k : keys) {
    key_entries += u32(static_cast<std::uint32_t>(8 + k.size())) + "mdta" + k;
  }
  const std::string keys_box = box("keys", u32(0) + u32(static_cast<std::uint32_t>(keys.size())) + key_entries);
  const std::string ilst = box("ilst", box(u32(1), data(1, "Apple")) + box(u32(2), data(1, "iPhone 15 Pro")) +
                                           box(u32(3), data(21, std::string("\x00\x00\x00\x18", 4))) +
                                           box(u32(4), data(1, "iPhone 15 Pro back triple camera 6.765mm f/1.78")));
  const std::string hdlr = box("hdlr", std::string(24, '\0'));
  const std::string meta = box("meta", (iso_meta ? u32(0) : std::string()) + hdlr + keys_box + ilst);
  return box("moov", box("mvhd", std::string(100, '\0')) + meta);
}

}  // namespace

TEST_CASE("clip metadata: an iPhone movie's QuickTime keys are read", "[core][clip_metadata]") {
  for (const bool iso : {false, true}) {
    const ClipCameraMetadata m = parse_quicktime_camera_metadata(iphone_moov(iso));
    REQUIRE(m.make.has_value());
    CHECK(*m.make == "Apple");
    CHECK(*m.model == "iPhone 15 Pro");
    REQUIRE(m.focal_length_35mm_equivalent.has_value());
    CHECK(*m.focal_length_35mm_equivalent == Catch::Approx(24.0));
    REQUIRE(m.focal_length_mm.has_value());
    CHECK(*m.focal_length_mm == Catch::Approx(6.765));
    CHECK(*m.f_number == Catch::Approx(1.78));
  }
}

TEST_CASE("clip metadata: the sensor size of the recorded picture follows from the two focal lengths",
          "[core][clip_metadata]") {
  ClipCameraMetadata m;
  m.read_from = "test";
  m.focal_length_mm = 6.765;
  m.focal_length_35mm_equivalent = 24.0;
  const auto fb = m.filmback(3840, 2160);
  REQUIRE(fb.has_value());
  // Crop 24 / 6.765 = 3.548: diagonal 43.27 / 3.548 = 12.20 mm, over a 16:9 picture.
  CHECK(std::hypot(fb->width_mm(), fb->height_mm()) == Catch::Approx(43.2666 * 6.765 / 24.0).epsilon(1e-6));
  CHECK(fb->width_mm() / fb->height_mm() == Catch::Approx(16.0 / 9.0));
  CHECK_FALSE(ClipCameraMetadata{}.filmback(3840, 2160).has_value());
}

TEST_CASE("clip metadata: the lens text gives the focal length and f-number", "[core][clip_metadata]") {
  ClipCameraMetadata m;
  parse_lens_model_text("iPhone 13 back dual wide camera 5.1mm f/1.6", m);
  CHECK(*m.focal_length_mm == Catch::Approx(5.1));
  CHECK(*m.f_number == Catch::Approx(1.6));
  ClipCameraMetadata none;
  parse_lens_model_text("no numbers here", none);
  CHECK_FALSE(none.focal_length_mm.has_value());
}
