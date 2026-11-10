#include "librecam/stmap.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>

#ifdef LIBRECAM_HAVE_OPENIMAGEIO
#include <OpenImageIO/imagebuf.h>
#include <OpenImageIO/imageio.h>
#else
#error "OpenImageIO must be available (vcpkg openimageio) to build librecam stmap"
#endif

namespace librecam {

namespace {

constexpr const char* kStmapChannelU = "stU";
constexpr const char* kStmapChannelV = "stV";

[[nodiscard]] double centred(int n) {
  return static_cast<double>(n > 0 ? n : 1) * 0.5;
}

// Canonical normalised coordinate of a full grid of dimension `size`: fx = fy =
// size/2, cx = cy = size/2, so the corners map to (-1,-1).
[[nodiscard]] double norm_component(int coord, int size) {
  const double half = centred(size);
  return (static_cast<double>(coord) - half) / half;
}

[[nodiscard]] Vec2 norm_at(int c, int r, int tw, int th) {
  return {norm_component(c, tw), norm_component(r, th)};
}

// Pixel offset obtained by intrinsics `k` for a normalised point.
[[nodiscard]] Vec2 apply_intrinsics(const Intrinsics& k, const Vec2& norm) {
  return {k.fx * norm.x() + k.cx, k.fy * norm.y() + k.cy};
}

// Intrinsic describing a logical grid of the given size.
[[nodiscard]] Intrinsics canonical(int size) {
  Intrinsics k;
  k.fx = centred(size);
  k.fy = centred(size);
  k.cx = centred(size);
  k.cy = centred(size);
  return k;
}

// Serialises the metadata into a JSON blob attached as an attribute string.
std::string serialise_metadata(const StmapMetadata& m) {
  nlohmann::json j;
  j["schema"] = std::string("librecam.stmap.") + std::to_string(m.stmap_version);
  j["lens_model_id"] = m.lens_model_id;
  j["version"] = m.version;
  j["overscan"] = m.overscan;
  j["parameters"] = nlohmann::json::array();
  for (const auto& p : m.parameters) {
    j["parameters"].push_back({{"name", p.name}, {"value", p.value}, {"estimated", p.estimated}});
  }
  return j.dump();
}

void embed_attributes(ImageSpec& spec, const StmapMetadata& meta) {
  spec.attribute("LensModelID", std::string(meta.lens_model_id));
  spec.attribute("LensModelVersion", meta.version);
  spec.attribute("LensEstimatedFlags", meta.is_fully_estimated() ? "all_estimated" : "mixed");
  spec.attribute("LibreCam:Metadata", serialise_metadata(meta));
  for (std::size_t i = 0; i < meta.parameters.size(); ++i) {
    const auto& p = meta.parameters[i];
    spec.attribute(("LensParam:" + p.name + ":Value").c_str(), p.value);
    spec.attribute(("LensParam:" + p.name + ":Estimated").c_str(), p.estimated ? 1 : 0);
  }
}

[[nodiscard]] Status fill_metadata(const StmapWriteConfig& config, StmapMetadata& meta) {
  const LensModel* model = config.model;
  const int np = model ? model->parameter_count() : 0;
  if (!model || np <= 0) {
    return Err{"stmap: null model or no parameters"};
  }
  if (config.params.size() != static_cast<std::size_t>(np)) {
    return Err{"stmap: parameter vector length does not match parameter_count()"};
  }
  meta.lens_model_id = std::string(model->id());
  meta.version = model->version();
  meta.stmap_version = 1;
  meta.parameters.clear();
  for (int i = 0; i < np; ++i) {
    const bool estimated = model->parameters_within_bounds(&config.params[i]);
    meta.parameters.push_back({model->parameter_name(i), config.params[i], estimated});
  }
  meta.overscan = config.geometry.overscan;
  return Ok{};
}

}  // namespace

const char* stmap_kind_name(StmapKind kind) {
  return kind == StmapKind::Redistort ? "redistort" : "undistort";
}

// ---------------------------------------------------------------------------
Result<StmapMetadata> read_stmap_metadata(const std::string& path) {
  std::unique_ptr<ImageInput> in(ImageInput::open(path.c_str()));
  if (!in) {
    return Err{StrCat("read_stmap_metadata: cannot open '", path, "'")};
  }
  ImageSpec spec;
  in->read_native_spec(spec);

  StmapMetadata out;
  out.lens_model_id =
      spec.find_attribute("LensModelID") ? spec.get_string_attribute("LensModelID") : "";
  out.version = static_cast<int>(spec.get_int_attribute("LensModelVersion", 1));
  out.overscan = static_cast<int>(spec.get_int_attribute("stmap:overscan", 0));

  const std::string blob = spec.get_string_attribute("LibreCam:Metadata", "");
  if (!blob.empty()) {
    try {
      const nlohmann::json j = nlohmann::json::parse(blob);
      out.lens_model_id = j.value("lens_model_id", out.lens_model_id);
      out.version = j.value("version", out.version);
      out.overscan = j.value("overscan", out.overscan);
      for (const auto& pj : j["parameters"]) {
        StmapParam sp{pj.value("name", std::string()), pj.value("value", 0.0),
                      pj.value("estimated", false)};
        out.parameters.push_back(sp);
      }
    } catch (const std::exception&) {
      // Fall back to the scalar attributes parsed above.
    }
  }
  return Ok{std::move(out)};
}

// ---------------------------------------------------------------------------
Result<void> write_undistort_stmap(const StmapWriteConfig& config, const std::string& path) {
  StmapWriteConfig c = config;
  c.kind = StmapKind::Undistort;
  return write_stmap(c, path);
}

Result<void> write_redistort_stmap(const StmapWriteConfig& config, const std::string& path) {
  StmapWriteConfig c = config;
  c.kind = StmapKind::Redistort;
  return write_stmap(c, path);
}

Result<void> write_stmap(const StmapWriteConfig& cfg, const std::string& path) {
  const LensModel* model = cfg.model;
  const int np = model ? model->parameter_count() : 0;
  if (!model || np <= 0) {
    return Err{"write_stmap: invalid lens model"};
  }
  if (cfg.params.size() != static_cast<std::size_t>(np)) {
    return Err{"write_stmap: params length mismatch"};
  }
  if (cfg.geometry.width <= 0 || cfg.geometry.height <= 0) {
    return Err{"write_stmap: grid dimensions must be positive"};
  }
  if (cfg.geometry.overscan < 0) {
    return Err{"write_stmap: overscan must be non-negative"};
  }

  const int ow = cfg.geometry.width + 2 * cfg.geometry.overscan;
  const int oh = cfg.geometry.height + 2 * cfg.geometry.overscan;

  StmapMetadata meta;
  auto st = fill_metadata(cfg, meta);
  if (!st) {
    return st;
  }
  meta.source_intrinsics = cfg.framing.source_intrinsics;
  meta.output_intrinsics = cfg.framing.output_intrinsics;
  const int srcW = cfg.framing.source_width > 0 ? cfg.framing.source_width : ow;
  const int srcH = cfg.framing.source_height > 0 ? cfg.framing.source_height : oh;
  if (meta.source_intrinsics.fx <= 0.0) meta.source_intrinsics = canonical(srcW);
  if (meta.output_intrinsics.fx <= 0.0) meta.output_intrinsics = canonical(ow);

  ImageSpec spec(ow, oh, 4, TypeDesc::TypeFloat);  // 32-bit float RGBA
  spec.channelnames[0] = kStmapChannelU;
  spec.channelnames[1] = kStmapChannelV;
  spec.channelnames[2] = "B";  // redundant channel kept handy for shaders
  spec.channelnames[3] = "A";  // coverage left unused (always 0)
  spec.attribute("stmap:kind", std::string(stmap_kind_name(cfg.kind)));
  spec.attribute("stmap:base_width", cfg.geometry.width);
  spec.attribute("stmap:base_height", cfg.geometry.height);
  spec.attribute("stmap:overscan", cfg.geometry.overscan);
  spec.attribute("PixelAspectRatio", 1.0);
  embed_attributes(spec, meta);

  std::vector<float> buf(static_cast<std::size_t>(ow) * oh * 4u, 0.f);
  for (int r = 0; r < oh; ++r) {
    for (int c = 0; c < ow; ++c) {
      float* dst = buf.data() + (static_cast<std::size_t>(r) * ow + c) * 4u;
      dst[2] = 0.f;
      dst[3] = 0.f;

      // The outer overscan ring is clamped onto the nearest valid base entry so
      // neighbouring taps in post can be reused without recomputing the map.
      const int bc = std::clamp(c - cfg.geometry.overscan, 0, cfg.geometry.width - 1);
      const int br = std::clamp(r - cfg.geometry.overscan, 0, cfg.geometry.height - 1);
      const int fc = cfg.geometry.overscan + bc;
      const int fr = cfg.geometry.overscan + br;
      const Vec2 q = norm_at(fc, fr, ow, oh);

      Vec2 entry(NAN, NAN);
      bool ok = false;
      switch (cfg.kind) {
        case StmapKind::Undistort:
          if (model->is_valid_undistorted(cfg.params.data(), q)) {
            Vec2 d;
            if (model->distort(cfg.params.data(), q, d)) {
              entry = apply_intrinsics(meta.source_intrinsics, d);
              ok = true;
            }
          }
          break;
        case StmapKind::Redistort:
          if (model->is_valid_distorted(cfg.params.data(), q)) {
            Vec2 u;
            if (model->undistort(cfg.params.data(), q, u)) {
              entry = apply_intrinsics(meta.output_intrinsics, u);
              ok = true;
            }
          }
          break;
      }
      dst[0] = ok ? static_cast<float>(entry.x()) : NAN;
      dst[1] = ok ? static_cast<float>(entry.y()) : NAN;
    }
  }
  ImageBuf img(spec);
  ROI roi{0, ow, 0, oh};
  if (!img.set_pixels(roi, reinterpret_cast<unsigned char*>(buf.data()))) {
    return Err{StrCat("write_stmap: OIIO rejected pixels: ", img.geterror())};
  }
  if (!img.write(path.c_str(), OpenMode::Create)) {
    return Err{StrCat("write_stmap: EXR write failed for '", path, "': ", img.geterror())};
  }
  return Ok{};
}

}  // namespace librecam
