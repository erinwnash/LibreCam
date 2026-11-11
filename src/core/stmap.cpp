#include "librecam/stmap.hpp"

#include <OpenImageIO/imageio.h>

#include <cmath>
#include <limits>
#include <memory>
#include <nlohmann/json.hpp>
#include <utility>

namespace librecam {

namespace {

constexpr const char* kMetaAttr = "librecam:stmap";

Error fail(const std::string& msg) {
  return Error{"stmap: " + msg};
}

nlohmann::json intrinsics_json(const Intrinsics& k) {
  return {{"fx", k.fx}, {"fy", k.fy}, {"cx", k.cx}, {"cy", k.cy}};
}

Intrinsics intrinsics_from(const nlohmann::json& j) {
  return Intrinsics{.fx = j.at("fx").get<double>(),
                    .fy = j.at("fy").get<double>(),
                    .cx = j.at("cx").get<double>(),
                    .cy = j.at("cy").get<double>()};
}

std::string to_json(const StmapMetadata& m) {
  nlohmann::json j;
  j["lens_model_id"] = m.lens_model_id;
  j["lens_model_version"] = m.lens_model_version;
  j["kind"] = m.kind == StmapKind::kUndistort ? "undistort" : "redistort";
  j["base_width"] = m.base_width;
  j["base_height"] = m.base_height;
  j["overscan"] = m.overscan;
  j["source_intrinsics"] = intrinsics_json(m.source_intrinsics);
  j["output_intrinsics"] = intrinsics_json(m.output_intrinsics);
  j["source_size"] = {m.source_width, m.source_height};
  j["output_size"] = {m.output_width, m.output_height};
  j["parameters"] = nlohmann::json::array();
  for (const StmapParam& p : m.parameters) {
    j["parameters"].push_back({{"name", p.name}, {"value", p.value}, {"estimated", p.estimated}});
  }
  return j.dump();
}

Result<StmapMetadata> from_json(const std::string& text) {
  try {
    const nlohmann::json j = nlohmann::json::parse(text);
    StmapMetadata m;
    m.lens_model_id = j.at("lens_model_id").get<std::string>();
    m.lens_model_version = j.at("lens_model_version").get<int>();
    m.kind = j.at("kind").get<std::string>() == "redistort" ? StmapKind::kRedistort
                                                            : StmapKind::kUndistort;
    m.base_width = j.at("base_width").get<int>();
    m.base_height = j.at("base_height").get<int>();
    m.overscan = j.at("overscan").get<int>();
    m.source_intrinsics = intrinsics_from(j.at("source_intrinsics"));
    m.output_intrinsics = intrinsics_from(j.at("output_intrinsics"));
    m.source_width = j.at("source_size").at(0).get<int>();
    m.source_height = j.at("source_size").at(1).get<int>();
    m.output_width = j.at("output_size").at(0).get<int>();
    m.output_height = j.at("output_size").at(1).get<int>();
    for (const auto& p : j.at("parameters")) {
      m.parameters.push_back(StmapParam{p.at("name").get<std::string>(),
                                        p.at("value").get<double>(),
                                        p.at("estimated").get<bool>()});
    }
    return m;
  } catch (const nlohmann::json::exception& e) {
    return fail(std::string("malformed metadata: ") + e.what());
  }
}

bool valid_intrinsics(const Intrinsics& k) {
  return std::isfinite(k.fx) && std::isfinite(k.fy) && std::isfinite(k.cx) && std::isfinite(k.cy) &&
         k.fx > 0.0 && k.fy > 0.0;
}

}  // namespace

Result<StmapGrid> build_stmap(const StmapRequest& rq) {
  if (rq.model == nullptr) return fail("no lens model");
  const int np = rq.model->parameter_count();
  if (rq.params.size() != static_cast<std::size_t>(np)) {
    return fail("parameter vector length does not match the lens model");
  }
  if (!rq.estimated.empty() && rq.estimated.size() != rq.params.size()) {
    return fail("estimated flags length does not match the parameter vector");
  }
  if (rq.width <= 0 || rq.height <= 0) return fail("grid size must be positive");
  if (rq.overscan < 0) return fail("overscan must be non-negative");
  if (!valid_intrinsics(rq.source_intrinsics) || !valid_intrinsics(rq.output_intrinsics)) {
    return fail("source and output intrinsics must be provided (finite, positive focal length)");
  }

  StmapMetadata meta;
  meta.lens_model_id = std::string(rq.model->id());
  meta.lens_model_version = rq.model->version();
  meta.kind = rq.kind;
  meta.base_width = rq.width;
  meta.base_height = rq.height;
  meta.overscan = rq.overscan;
  meta.source_intrinsics = rq.source_intrinsics;
  meta.output_intrinsics = rq.output_intrinsics;
  const bool undistort = rq.kind == StmapKind::kUndistort;
  meta.source_width = rq.source_width > 0 ? rq.source_width : (undistort ? 0 : rq.width);
  meta.source_height = rq.source_height > 0 ? rq.source_height : (undistort ? 0 : rq.height);
  meta.output_width = rq.output_width > 0 ? rq.output_width : (undistort ? rq.width : 0);
  meta.output_height = rq.output_height > 0 ? rq.output_height : (undistort ? rq.height : 0);
  const int sample_w = undistort ? meta.source_width : meta.output_width;
  const int sample_h = undistort ? meta.source_height : meta.output_height;
  if (sample_w <= 0 || sample_h <= 0) return fail("size of the sampled image is required");
  for (int i = 0; i < np; ++i) {
    const bool est = rq.estimated.empty() ? true : static_cast<bool>(rq.estimated[i]);
    meta.parameters.push_back(StmapParam{
        .name = std::string(rq.model->parameter_name(i)), .value = rq.params[i], .estimated = est});
  }

  const int w = rq.width + 2 * rq.overscan;
  const int h = rq.height + 2 * rq.overscan;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  std::vector<float> pixels(static_cast<std::size_t>(w) * h * 4);
  for (int r = 0; r < h; ++r) {
    for (int c = 0; c < w; ++c) {
      // Continuous pixel-centre coordinate relative to the base frame.
      const Vec2 p(c - rq.overscan + 0.5, r - rq.overscan + 0.5);
      Vec2 target;
      bool ok = false;
      if (undistort) {
        const Vec2 u = pixel_to_normalized(rq.output_intrinsics, p);
        Vec2 d;
        if (rq.model->distort(rq.params.data(), u, d)) {
          target = normalized_to_pixel(rq.source_intrinsics, d);
          ok = true;
        }
      } else {
        const Vec2 d = pixel_to_normalized(rq.source_intrinsics, p);
        Vec2 u;
        if (rq.model->undistort(rq.params.data(), d, u)) {
          target = normalized_to_pixel(rq.output_intrinsics, u);
          ok = true;
        }
      }
      ok = ok && target.allFinite();
      float* px = &pixels[(static_cast<std::size_t>(r) * w + c) * 4];
      px[0] = ok ? static_cast<float>(target.x() / sample_w) : nan;
      px[1] = ok ? static_cast<float>(target.y() / sample_h) : nan;
      px[2] = 0.0F;
      px[3] = ok ? 1.0F : 0.0F;
    }
  }

  return StmapGrid{.metadata = std::move(meta), .width = w, .height = h, .rgba = std::move(pixels)};
}

Status write_stmap(const StmapRequest& rq, const std::string& path) {
  Result<StmapGrid> built = build_stmap(rq);
  if (!built.ok()) {
    return built.error();
  }
  const StmapGrid& grid = built.value();
  const StmapMetadata& meta = grid.metadata;
  const int w = grid.width;
  const int h = grid.height;
  const std::vector<float>& pixels = grid.rgba;
  OIIO::ImageSpec spec(w, h, 4, OIIO::TypeDesc::FLOAT);
  spec.channelnames = {"R", "G", "B", "A"};
  spec.alpha_channel = 3;
  spec.attribute("compression", "zip");
  spec.attribute(kMetaAttr, to_json(meta));
  spec.attribute("librecam:lens_model", meta.lens_model_id);

  std::unique_ptr<OIIO::ImageOutput> out = OIIO::ImageOutput::create(path);
  if (!out) return fail("cannot create writer for '" + path + "': " + OIIO::geterror());
  if (!out->open(path, spec)) return fail("cannot open '" + path + "': " + out->geterror());
  if (!out->write_image(OIIO::TypeDesc::FLOAT, pixels.data())) {
    const std::string err = out->geterror();
    out->close();
    return fail("write failed for '" + path + "': " + err);
  }
  if (!out->close()) return fail("close failed for '" + path + "': " + out->geterror());
  return ok_status();
}

Result<StmapMetadata> read_stmap_metadata(const std::string& path) {
  std::unique_ptr<OIIO::ImageInput> in = OIIO::ImageInput::open(path);
  if (!in) return fail("cannot open '" + path + "': " + OIIO::geterror());
  const std::string text = in->spec().get_string_attribute(kMetaAttr, "");
  in->close();
  if (text.empty()) return fail("'" + path + "' carries no librecam STMap metadata");
  return from_json(text);
}

}  // namespace librecam
