#include "render.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>

#include "librecam/json_guard.hpp"
#include "librecam/lens_warp.hpp"

namespace librecam::ofx {

namespace {

constexpr const char* kFormat = "librecam.ofx_params";
constexpr int kSupportedVersion = 1;
constexpr int kMaxFrames = 1000000;

using nlohmann::json;

Result<double> number(const json& j, const char* key) {
  if (!j.is_object() || !j.contains(key) || !j[key].is_number()) {
    return Error{std::string("The lens file is missing the number \"") + key + "\"."};
  }
  const double v = j[key].get<double>();
  if (!std::isfinite(v)) {
    return Error{std::string("The lens file has a non-finite value for \"") + key + "\"."};
  }
  return v;
}

double lerp(double a, double b, double t) {
  return a + (b - a) * t;
}

}  // namespace

Result<LensFile> parse_lens_file(std::string_view text) {
  if (!json_depth_ok(text)) {
    return Error{"The lens file is nested too deeply."};
  }
  const json j = json::parse(text.begin(), text.end(), nullptr, false);
  if (j.is_discarded() || !j.is_object()) {
    return Error{"The lens file is not valid JSON."};
  }
  if (!j.contains("format") || j["format"] != kFormat) {
    return Error{"This is not a LibreCam lens file (format must be \"librecam.ofx_params\")."};
  }
  if (!j.contains("version") || !j["version"].is_number_integer() ||
      j["version"].get<int>() != kSupportedVersion) {
    return Error{"The lens file version is not supported (this plugin reads version 1)."};
  }
  LensFile file;
  if (!j.contains("lens_model") || !j["lens_model"].is_object() ||
      !j["lens_model"].contains("id") || !j["lens_model"]["id"].is_string()) {
    return Error{"The lens file names no lens model."};
  }
  file.model_id = j["lens_model"]["id"].get<std::string>();
  file.model_version = j["lens_model"].value("version", 1);
  auto model = make_lens_model(file.model_id, file.model_version);
  if (!model.ok()) {
    return Error{"The lens model \"" + file.model_id + "\" version " +
                 std::to_string(file.model_version) + " is not one this plugin knows."};
  }
  const auto w = number(j, "width");
  const auto h = number(j, "height");
  if (!w.ok()) {
    return Error{w.error().message};
  }
  if (!h.ok()) {
    return Error{h.error().message};
  }
  file.width = static_cast<int>(w.value());
  file.height = static_cast<int>(h.value());
  if (file.width <= 0 || file.height <= 0) {
    return Error{"The lens file has no image size."};
  }
  file.animated = j.value("animated", false);
  if (!j.contains("frames") || !j["frames"].is_array() || j["frames"].empty() ||
      j["frames"].size() > static_cast<std::size_t>(kMaxFrames)) {
    return Error{"The lens file lists no frames."};
  }
  const LensModel& m = *model.value();
  for (const json& f : j["frames"]) {
    LensFrame lf;
    const auto frame = number(f, "frame");
    const auto fx = number(f, "fx");
    const auto fy = number(f, "fy");
    const auto cx = number(f, "cx");
    const auto cy = number(f, "cy");
    for (const auto* r : {&frame, &fx, &fy, &cx, &cy}) {
      if (!r->ok()) {
        return Error{r->error().message};
      }
    }
    lf.frame = static_cast<int>(frame.value());
    lf.k = Intrinsics{.fx = fx.value(), .fy = fy.value(), .cx = cx.value(), .cy = cy.value()};
    if (!(lf.k.fx > 0.0) || !(lf.k.fy > 0.0)) {
      return Error{"The lens file has a focal length that is not positive."};
    }
    if (!f.contains("parameters") || !f["parameters"].is_object()) {
      return Error{"A frame in the lens file has no parameters."};
    }
    for (int i = 0; i < m.parameter_count(); ++i) {
      const std::string name(m.parameter_name(i));
      const auto v = number(f["parameters"], name.c_str());
      if (!v.ok()) {
        return Error{v.error().message};
      }
      lf.params.push_back(v.value());
    }
    file.frames.push_back(std::move(lf));
  }
  std::ranges::sort(file.frames, {}, &LensFrame::frame);
  if (j.contains("estimated") && j["estimated"].is_object()) {
    for (const auto& [name, flag] : j["estimated"].items()) {
      if (flag.is_boolean() && flag.get<bool>()) {
        file.estimated_names.push_back(name);
      }
    }
  }
  return file;
}

LensFrame lens_at(const LensFile& file, double frame) {
  const std::vector<LensFrame>& fs = file.frames;
  if (fs.size() == 1 || frame <= fs.front().frame) {
    return fs.front();
  }
  if (frame >= fs.back().frame) {
    return fs.back();
  }
  const auto hi = std::ranges::upper_bound(
      fs, frame, {}, [](const LensFrame& f) { return static_cast<double>(f.frame); });
  const LensFrame& b = *hi;
  const LensFrame& a = *(hi - 1);
  const double t = (frame - a.frame) / static_cast<double>(b.frame - a.frame);
  LensFrame out;
  out.frame = static_cast<int>(std::lround(frame));
  out.k = Intrinsics{.fx = lerp(a.k.fx, b.k.fx, t),
                     .fy = lerp(a.k.fy, b.k.fy, t),
                     .cx = lerp(a.k.cx, b.k.cx, t),
                     .cy = lerp(a.k.cy, b.k.cy, t)};
  for (std::size_t i = 0; i < a.params.size(); ++i) {
    out.params.push_back(lerp(a.params[i], b.params[i], t));
  }
  return out;
}

Result<ImageFrame> render(const LensFile& file, double frame, Direction direction,
                          const ImageFrame& image) {
  if (image.width <= 0 || image.height <= 0 ||
      image.rgba.size() !=
          static_cast<std::size_t>(image.width) * static_cast<std::size_t>(image.height) * 4U) {
    return Error{"The image has no usable size."};
  }
  auto model = make_lens_model(file.model_id, file.model_version);
  if (!model.ok()) {
    return Error{model.error().message};
  }
  const LensFrame lens = lens_at(file, frame);
  const double sx = static_cast<double>(image.width) / file.width;
  const double sy = static_cast<double>(image.height) / file.height;
  const Intrinsics k{
      .fx = lens.k.fx * sx, .fy = lens.k.fy * sy, .cx = lens.k.cx * sx, .cy = lens.k.cy * sy};
  LensWarp warp;
  warp.model = model.value().get();
  warp.params = lens.params;
  warp.kind = direction == Direction::kUndistort ? StmapKind::kUndistort : StmapKind::kRedistort;
  warp.source = k;
  warp.output = k;
  return warp_with_lens(image, warp);
}

}  // namespace librecam::ofx
