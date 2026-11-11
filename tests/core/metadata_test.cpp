#include "librecam/metadata.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>

using Catch::Approx;
using namespace librecam;

namespace {

// A directory unique to this process, so reruns and parallel test processes never see each
// other's files. It is removed when the process ends.
struct ScratchRoot {
  std::filesystem::path path;
  ScratchRoot()
      : path(std::filesystem::temp_directory_path() /
             ("librecam_metadata_test_" +
              std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()))) {
    std::filesystem::create_directories(path);
  }
  ~ScratchRoot() {
    std::error_code ignored;
    std::filesystem::remove_all(path, ignored);
  }
};

std::filesystem::path scratch(const std::string& name) {
  static const ScratchRoot root;
  return root.path / name;
}

std::filesystem::path write(const std::string& name, const std::string& text) {
  const std::filesystem::path path = scratch(name);
  std::ofstream(path, std::ios::binary) << text;
  return path;
}

}  // namespace

TEST_CASE("metadata: an empty frame gives empty fields and never fails", "[metadata]") {
  const CameraMetadata m = metadata_from_frame(ImageFrame{});
  CHECK_FALSE(m.focal_length_mm.has_value());
  CHECK_FALSE(m.timecode.has_value());
  CHECK(m.focal_length_mm.confidence == 0.0);
  CHECK(m.device_motion.empty());
  CHECK(m.to_json()["focal_length_mm"].is_null());
}

TEST_CASE("metadata: header fields carry their source and confidence", "[metadata]") {
  ImageFrame frame;
  frame.focal_length_mm = 35.0;
  frame.aperture_f_number = 2.8;
  frame.focus_distance_m = 3.0;
  frame.timecode = "01:02:03:04";
  frame.metadata = {{"Make", "Acme"},
                    {"Model", "C1"},
                    {"Exif:LensModel", "35mm f/2.8"},
                    {"ExposureTime", "1/48"},
                    {"Exif:ISOSpeedRatings", 800}};
  const CameraMetadata m = metadata_from_frame(frame);
  CHECK(m.focal_length_mm.value.value_or(0.0) == Approx(35.0));
  CHECK(m.focal_length_mm.source == MetadataSource::kFile);
  CHECK(m.focal_length_mm.confidence == kHeaderConfidence);
  CHECK(m.focus_distance_m.confidence == kHeaderFocusConfidence);
  CHECK(m.exposure_time_s.value.value_or(0.0) == Approx(1.0 / 48.0));
  CHECK(m.iso.value.value_or(0.0) == Approx(800.0));
  CHECK(m.camera_make.value.value_or("") == "Acme");
  CHECK(m.lens_model.value.value_or("") == "35mm f/2.8");
  CHECK(m.timecode.value.value_or("") == "01:02:03:04");
  CHECK(m.to_json()["focal_length_mm"]["source"] == "file");
}

TEST_CASE("metadata: a sidecar is found next to the plate and overrides the header", "[metadata]") {
  const std::filesystem::path image = scratch("shot.0001.exr");
  CHECK_FALSE(find_sidecar(image).has_value());
  const std::filesystem::path sidecar = write("shot.0001.exr.json", R"({
    "focal_length_mm": 50.0, "camera_model": "Rig", "unknown_key": 1,
    "device_motion": [
      {"frame": 3, "gravity": [0, -9.81, 0], "rotation_rate": [0.1, 0, 0]},
      {"frame": 1, "gravity": [0, -9.81, 0.5]},
      {"frame": 2, "gravity": "up"},
      {"frame": 4, "gravity": [0, 0, 0]}
    ]})");
  REQUIRE(find_sidecar(image).has_value());
  CHECK(find_sidecar(image).value_or(std::filesystem::path{}) == sidecar);

  const auto read = read_sidecar(sidecar);
  REQUIRE(read.ok());
  CHECK(read.value().focal_length_mm.source == MetadataSource::kSidecar);
  CHECK(read.value().focal_length_mm.confidence == kSidecarConfidence);
  REQUIRE(read.value().device_motion.size() == 2);  // The two unusable samples are left out.
  CHECK(read.value().device_motion.front().frame == 1);
  CHECK(read.value().device_motion.back().rotation_rate.has_value());

  ImageFrame frame;
  frame.focal_length_mm = 35.0;
  frame.aperture_f_number = 2.8;
  const CameraMetadata merged = merge_metadata(metadata_from_frame(frame), read.value());
  CHECK(merged.focal_length_mm.value.value_or(0.0) == Approx(50.0));   // Sidecar wins.
  CHECK(merged.aperture_f_number.value.value_or(0.0) == Approx(2.8));  // Header fills the gap.
  CHECK(merged.aperture_f_number.source == MetadataSource::kFile);
  CHECK(merged.camera_model.value.value_or("") == "Rig");
  CHECK(merged.device_motion.size() == 2);
}

TEST_CASE("metadata: a directory's sidecar is camera.json and bad JSON is an error", "[metadata]") {
  const std::filesystem::path dir = scratch("plate_dir");
  std::filesystem::create_directories(dir);
  CHECK_FALSE(find_sidecar(dir).has_value());
  std::ofstream(dir / "camera.json") << "{}";
  CHECK(find_sidecar(dir).has_value());
  CHECK(read_sidecar(dir / "camera.json").ok());
  CHECK_FALSE(read_sidecar(write("broken.json", "{not json")).ok());
  CHECK_FALSE(read_sidecar(scratch("absent.json")).ok());
}

TEST_CASE("metadata: device motion becomes soft gravity priors", "[metadata]") {
  CameraMetadata m;
  m.device_motion.push_back(DeviceMotionSample{.frame = 7, .gravity = Vec3(0.0, -9.81, 0.0)});
  const PriorMap priors = gravity_priors(m, 0.1);
  REQUIRE(priors.contains("gravity_7"));
  const Prior& prior = priors.at("gravity_7");
  CHECK(validate_prior(prior).ok());
  CHECK(prior.value.norm() == Approx(1.0));
  CHECK(prior.value(1) == Approx(-1.0));
  CHECK(prior.covariance(0, 0) == Approx(0.01));
  CHECK(prior.provenance == Provenance::kMeasured);
  CHECK(gravity_priors(m, 0.0).empty());
  CHECK(gravity_priors(CameraMetadata{}).empty());
}
