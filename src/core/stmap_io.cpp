#include <OpenImageIO/imageio.h>

#include <memory>
#include <nlohmann/json.hpp>

#include "librecam/stmap.hpp"

// The file side of the STMaps: the pixels and metadata written to and read from an EXR. Split from
// stmap.cpp so the lens warp (and the OFX plugin built on it) does not need OpenImageIO.

namespace librecam {

namespace {

Error fail(const std::string& msg) {
  return Error{"stmap: " + msg};
}

constexpr const char* kMetaAttr = "librecam:stmap";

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

}  // namespace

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
