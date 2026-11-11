#include "librecam/metadata.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <initializer_list>
#include <sstream>

namespace librecam {

namespace {

using nlohmann::json;

std::optional<double> number_of(const json& metadata, std::initializer_list<const char*> names) {
  for (const char* name : names) {
    const auto it = metadata.find(name);
    if (it == metadata.end()) {
      continue;
    }
    if (it->is_number()) {
      return it->get<double>();
    }
    if (it->is_string()) {
      // Rational text such as "1/48" or a plain number.
      const std::string text = it->get<std::string>();
      const std::size_t slash = text.find('/');
      try {
        if (slash != std::string::npos) {
          const double denominator = std::stod(text.substr(slash + 1));
          if (denominator != 0.0) {
            return std::stod(text.substr(0, slash)) / denominator;
          }
        } else if (!text.empty()) {
          return std::stod(text);
        }
      } catch (const std::exception&) {
        continue;
      }
    }
  }
  return std::nullopt;
}

std::optional<std::string> text_of(const json& metadata, std::initializer_list<const char*> names) {
  for (const char* name : names) {
    const auto it = metadata.find(name);
    if (it != metadata.end() && it->is_string() && !it->get<std::string>().empty()) {
      return it->get<std::string>();
    }
  }
  return std::nullopt;
}

template <typename T>
void fill(MetadataField<T>& field, std::optional<T> value, MetadataSource source,
          double confidence) {
  if (value) {
    field.value = std::move(value);
    field.source = source;
    field.confidence = confidence;
  }
}

std::optional<Vec3> vec3_of(const json& j, const char* key) {
  const auto it = j.find(key);
  if (it == j.end() || !it->is_array() || it->size() != 3) {
    return std::nullopt;
  }
  for (const json& v : *it) {
    if (!v.is_number()) {
      return std::nullopt;
    }
  }
  return Vec3((*it)[0].get<double>(), (*it)[1].get<double>(), (*it)[2].get<double>());
}

template <typename T>
json field_json(const MetadataField<T>& field) {
  if (!field.value) {
    return nullptr;
  }
  return {{"value", *field.value},
          {"source", to_string(field.source)},
          {"confidence", field.confidence}};
}

template <typename T>
void prefer(MetadataField<T>& out, const MetadataField<T>& file, const MetadataField<T>& sidecar) {
  out = sidecar.has_value() ? sidecar : file;
}

}  // namespace

const char* to_string(MetadataSource source) {
  return source == MetadataSource::kSidecar ? "sidecar" : "file";
}

json CameraMetadata::to_json() const {
  json motion = json::array();
  for (const DeviceMotionSample& s : device_motion) {
    json sample = {{"frame", s.frame}, {"gravity", {s.gravity.x(), s.gravity.y(), s.gravity.z()}}};
    if (s.rotation_rate) {
      sample["rotation_rate"] = {s.rotation_rate->x(), s.rotation_rate->y(), s.rotation_rate->z()};
    }
    motion.push_back(sample);
  }
  return {{"camera_make", field_json(camera_make)},
          {"camera_model", field_json(camera_model)},
          {"lens_model", field_json(lens_model)},
          {"timecode", field_json(timecode)},
          {"focal_length_mm", field_json(focal_length_mm)},
          {"aperture_f_number", field_json(aperture_f_number)},
          {"focus_distance_m", field_json(focus_distance_m)},
          {"exposure_time_s", field_json(exposure_time_s)},
          {"iso", field_json(iso)},
          {"device_motion", motion}};
}

CameraMetadata metadata_from_frame(const ImageFrame& frame) {
  CameraMetadata out;
  const json& m = frame.metadata;
  const auto source = MetadataSource::kFile;
  fill(out.camera_make, text_of(m, {"Make", "Exif:Make"}), source, kHeaderConfidence);
  fill(out.camera_model, text_of(m, {"Model", "Exif:Model"}), source, kHeaderConfidence);
  fill(out.lens_model, text_of(m, {"Exif:LensModel", "LensModel"}), source, kHeaderConfidence);
  fill(out.timecode, frame.timecode, source, kHeaderConfidence);
  fill(out.focal_length_mm, frame.focal_length_mm, source, kHeaderConfidence);
  fill(out.aperture_f_number, frame.aperture_f_number, source, kHeaderConfidence);
  fill(out.focus_distance_m, frame.focus_distance_m, source, kHeaderFocusConfidence);
  fill(out.exposure_time_s, number_of(m, {"ExposureTime", "Exif:ExposureTime"}), source,
       kHeaderConfidence);
  fill(out.iso,
       number_of(m, {"Exif:ISOSpeedRatings", "ISOSpeedRatings", "Exif:PhotographicSensitivity"}),
       source, kHeaderConfidence);
  return out;
}

std::optional<std::filesystem::path> find_sidecar(const std::filesystem::path& plate) {
  std::error_code ec;
  std::filesystem::path candidate;
  if (std::filesystem::is_directory(plate, ec)) {
    candidate = plate / "camera.json";
  } else {
    candidate = plate;
    candidate += ".json";
  }
  if (std::filesystem::is_regular_file(candidate, ec)) {
    return candidate;
  }
  return std::nullopt;
}

Result<CameraMetadata> read_sidecar(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return Error{"cannot open sidecar: " + path.string()};
  }
  std::ostringstream text;
  text << in.rdbuf();
  const json j = json::parse(text.str(), nullptr, /*allow_exceptions=*/false);
  if (j.is_discarded() || !j.is_object()) {
    return Error{"sidecar is not a JSON object: " + path.string()};
  }
  CameraMetadata out;
  const auto source = MetadataSource::kSidecar;
  fill(out.camera_make, text_of(j, {"camera_make"}), source, kSidecarConfidence);
  fill(out.camera_model, text_of(j, {"camera_model"}), source, kSidecarConfidence);
  fill(out.lens_model, text_of(j, {"lens_model"}), source, kSidecarConfidence);
  fill(out.timecode, text_of(j, {"timecode"}), source, kSidecarConfidence);
  fill(out.focal_length_mm, number_of(j, {"focal_length_mm"}), source, kSidecarConfidence);
  fill(out.aperture_f_number, number_of(j, {"aperture_f_number"}), source, kSidecarConfidence);
  fill(out.focus_distance_m, number_of(j, {"focus_distance_m"}), source, kSidecarConfidence);
  fill(out.exposure_time_s, number_of(j, {"exposure_time_s"}), source, kSidecarConfidence);
  fill(out.iso, number_of(j, {"iso"}), source, kSidecarConfidence);
  const auto motion = j.find("device_motion");
  if (motion != j.end() && motion->is_array()) {
    for (const json& entry : *motion) {
      const auto frame = entry.is_object() ? entry.find("frame") : entry.end();
      const std::optional<Vec3> gravity =
          entry.is_object() ? vec3_of(entry, "gravity") : std::nullopt;
      if (!entry.is_object() || frame == entry.end() || !frame->is_number_integer() || !gravity ||
          !gravity->allFinite() || gravity->norm() <= 0.0) {
        continue;  // A sample that cannot be used is left out, not an error.
      }
      out.device_motion.push_back(
          DeviceMotionSample{frame->get<int>(), *gravity, vec3_of(entry, "rotation_rate")});
    }
    std::sort(
        out.device_motion.begin(), out.device_motion.end(),
        [](const DeviceMotionSample& a, const DeviceMotionSample& b) { return a.frame < b.frame; });
  }
  return out;
}

CameraMetadata merge_metadata(const CameraMetadata& file, const CameraMetadata& sidecar) {
  CameraMetadata out;
  prefer(out.camera_make, file.camera_make, sidecar.camera_make);
  prefer(out.camera_model, file.camera_model, sidecar.camera_model);
  prefer(out.lens_model, file.lens_model, sidecar.lens_model);
  prefer(out.timecode, file.timecode, sidecar.timecode);
  prefer(out.focal_length_mm, file.focal_length_mm, sidecar.focal_length_mm);
  prefer(out.aperture_f_number, file.aperture_f_number, sidecar.aperture_f_number);
  prefer(out.focus_distance_m, file.focus_distance_m, sidecar.focus_distance_m);
  prefer(out.exposure_time_s, file.exposure_time_s, sidecar.exposure_time_s);
  prefer(out.iso, file.iso, sidecar.iso);
  out.device_motion = sidecar.device_motion.empty() ? file.device_motion : sidecar.device_motion;
  return out;
}

PriorMap gravity_priors(const CameraMetadata& metadata, double sigma_rad) {
  PriorMap priors;
  if (!(sigma_rad > 0.0)) {
    return priors;
  }
  for (const DeviceMotionSample& s : metadata.device_motion) {
    Prior prior;
    prior.value = s.gravity.normalized();
    prior.covariance = Eigen::Matrix3d::Identity() * (sigma_rad * sigma_rad);
    prior.provenance = Provenance::kMeasured;
    priors["gravity_" + std::to_string(s.frame)] = std::move(prior);
  }
  return priors;
}

}  // namespace librecam
