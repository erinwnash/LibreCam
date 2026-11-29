#include "librecam/depth_pass.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace librecam {

const char* depth_meaning_name(DepthMeaning m) {
  switch (m) {
    case DepthMeaning::kZ:
      return "z";
    case DepthMeaning::kRayDistance:
      return "ray_distance";
    case DepthMeaning::kInverse:
      return "inverse";
    case DepthMeaning::kRelative:
      return "relative";
  }
  return "z";
}

std::optional<DepthMeaning> depth_meaning_from_name(const std::string& name) {
  for (const DepthMeaning m :
       {DepthMeaning::kZ, DepthMeaning::kRayDistance, DepthMeaning::kInverse, DepthMeaning::kRelative}) {
    if (name == depth_meaning_name(m)) {
      return m;
    }
  }
  return std::nullopt;
}

nlohmann::json depth_spec_to_json(const DepthPassSpec& spec) {
  nlohmann::json j = {{"path", spec.path},
                      {"meaning", spec.detect ? "auto" : depth_meaning_name(spec.meaning)},
                      {"unit_in_metres", spec.unit_in_metres},
                      {"frame_offset", spec.frame_offset}};
  if (spec.invalid_value) {
    j["invalid_value"] = *spec.invalid_value;
  }
  if (spec.far_cutoff) {
    j["far_cutoff"] = *spec.far_cutoff;
  }
  return j;
}

Result<DepthPassSpec> depth_spec_from_json(const nlohmann::json& j) {
  if (!j.is_object() || !j.contains("path") || !j["path"].is_string() || j["path"].get<std::string>().empty()) {
    return Error{"a depth pass needs a path"};
  }
  DepthPassSpec spec;
  spec.path = j["path"].get<std::string>();
  if (j.contains("meaning") && j["meaning"].is_string() && j["meaning"].get<std::string>() == "auto") {
    spec.detect = true;
  } else if (j.contains("meaning")) {
    const auto m = j["meaning"].is_string() ? depth_meaning_from_name(j["meaning"].get<std::string>()) : std::nullopt;
    if (!m) {
      return Error{"the depth pass says what its numbers mean in a way that is not known"};
    }
    spec.meaning = *m;
  }
  if (j.contains("unit_in_metres")) {
    if (!j["unit_in_metres"].is_number() || !(j["unit_in_metres"].get<double>() > 0.0)) {
      return Error{"the depth pass's unit must be a positive number of metres"};
    }
    spec.unit_in_metres = j["unit_in_metres"].get<double>();
  }
  if (j.contains("invalid_value") && j["invalid_value"].is_number()) {
    spec.invalid_value = j["invalid_value"].get<double>();
  }
  if (j.contains("far_cutoff") && j["far_cutoff"].is_number()) {
    spec.far_cutoff = j["far_cutoff"].get<double>();
  }
  if (j.contains("frame_offset") && j["frame_offset"].is_number_integer()) {
    spec.frame_offset = j["frame_offset"].get<int>();
  }
  return spec;
}

bool DepthMap::sample(double plate_x, double plate_y, int plate_width, int plate_height, float& out) const {
  if (width <= 0 || height <= 0 || plate_width <= 0 || plate_height <= 0 || !(plate_x >= 0.0) || !(plate_y >= 0.0) ||
      plate_x >= plate_width || plate_y >= plate_height) {
    return false;
  }
  const int x = std::min(width - 1, static_cast<int>(plate_x / plate_width * width));
  const int y = std::min(height - 1, static_cast<int>(plate_y / plate_height * height));
  const std::size_t i = static_cast<std::size_t>(y) * static_cast<std::size_t>(width) + static_cast<std::size_t>(x);
  if (valid[i] == 0) {
    return false;
  }
  out = value[i];
  if (width >= plate_width && height >= plate_height) {
    return true;  // at the plate's size (or larger): the pixel itself
  }
  // Upscaling: blend the four pixels around the position (pixel centres) when they all carry a depth and agree.
  const double fx = std::clamp(plate_x / plate_width * width - 0.5, 0.0, static_cast<double>(width - 1));
  const double fy = std::clamp(plate_y / plate_height * height - 0.5, 0.0, static_cast<double>(height - 1));
  const int x0 = static_cast<int>(fx);
  const int y0 = static_cast<int>(fy);
  const int x1 = std::min(width - 1, x0 + 1);
  const int y1 = std::min(height - 1, y0 + 1);
  const auto at = [&](int px, int py) {
    return static_cast<std::size_t>(py) * static_cast<std::size_t>(width) + static_cast<std::size_t>(px);
  };
  const std::size_t c[4] = {at(x0, y0), at(x1, y0), at(x0, y1), at(x1, y1)};
  double low = std::numeric_limits<double>::infinity();
  double high = -low;
  for (const std::size_t k : c) {
    if (valid[k] == 0) {
      return true;  // a missing neighbour: the nearest pixel
    }
    low = std::min(low, static_cast<double>(value[k]));
    high = std::max(high, static_cast<double>(value[k]));
  }
  if (high - low > 0.05 * std::max(std::abs(high), std::abs(low))) {
    return true;  // a depth edge between them: the nearest pixel, never a value from neither side
  }
  const double ax = fx - x0;
  const double ay = fy - y0;
  const double top = value[c[0]] * (1.0 - ax) + value[c[1]] * ax;
  const double bottom = value[c[2]] * (1.0 - ax) + value[c[3]] * ax;
  out = static_cast<float>(top * (1.0 - ay) + bottom * ay);
  return true;
}

Result<std::unique_ptr<DepthPass>> DepthPass::open(const DepthPassSpec& spec) {
  if (spec.path.empty()) {
    return Error{"no depth pass was given"};
  }
  if (!(spec.unit_in_metres > 0.0)) {
    return Error{"the depth pass's unit must be a positive number of metres"};
  }
  auto source = open_image_source(spec.path);
  if (!source.ok()) {
    return Error{"cannot open the depth pass: " + source.error().message};
  }
  return std::unique_ptr<DepthPass>(new DepthPass(spec, std::move(source.value())));
}

bool DepthPass::has_frame(int plate_frame) const {
  return source_->has_frame(plate_frame + spec_.frame_offset);
}

int DepthPass::first_plate_frame() const {
  return source_->first_frame() - spec_.frame_offset;
}

int DepthPass::last_plate_frame() const {
  return source_->last_frame() - spec_.frame_offset;
}

Result<std::shared_ptr<const DepthMap>> DepthPass::frame(int plate_frame) const {
  if (!has_frame(plate_frame)) {
    return Error{"the depth pass has no frame for plate frame " + std::to_string(plate_frame)};
  }
  auto image = source_->frame(plate_frame + spec_.frame_offset);
  if (!image.ok()) {
    return Error{image.error().message};
  }
  const ImageFrame& img = *image.value();
  auto map = std::make_shared<DepthMap>();
  map->width = img.width;
  map->height = img.height;
  const std::size_t n = static_cast<std::size_t>(img.width) * static_cast<std::size_t>(img.height);
  map->value.assign(n, 0.0F);
  map->valid.assign(n, 0);
  // Detecting the meaning: the values as stored (any scale is fitted later), zero as "no depth".
  const bool absolute = !spec_.detect && (spec_.meaning == DepthMeaning::kZ || spec_.meaning == DepthMeaning::kRayDistance);
  const bool zero_means_none = spec_.detect || spec_.meaning != DepthMeaning::kRelative;
  for (std::size_t i = 0; i < n; ++i) {
    const double raw = static_cast<double>(img.rgba[i * 4]);  // the value is in the first channel
    if (!std::isfinite(raw) || (zero_means_none && raw == 0.0) || (absolute && raw < 0.0) ||
        (spec_.invalid_value && raw == *spec_.invalid_value) || (spec_.far_cutoff && raw > *spec_.far_cutoff)) {
      continue;
    }
    map->value[i] = static_cast<float>(absolute ? raw * spec_.unit_in_metres : raw);
    map->valid[i] = 1;
    ++map->valid_count;
  }
  return std::shared_ptr<const DepthMap>(std::move(map));
}

}  // namespace librecam
