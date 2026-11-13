#include <vector>

#include "librecam/lens_model.hpp"
#include "librecam/stmap.hpp"
#include "nodes/node_util.hpp"

namespace librecam::nodes {

namespace {

bool intrinsics_param(const nlohmann::json& params, const char* key, Intrinsics& out) {
  if (!params.contains(key) || !params[key].is_object()) {
    return false;
  }
  const nlohmann::json& k = params[key];
  return number_param(k, "fx", 0.0, out.fx) && number_param(k, "fy", 0.0, out.fy) &&
         number_param(k, "cx", 0.0, out.cx) && number_param(k, "cy", 0.0, out.cy) && out.fx > 0.0 &&
         out.fy > 0.0;
}

}  // namespace

void add_undistort_node(NodeRegistry& registry) {
  NodeType type;
  type.name = "undistort";
  type.inputs = {port("in", "image")};
  type.outputs = {port("out", "image")};
  type.eval = [](const nlohmann::json& params, const Inputs& inputs) -> Result<Outputs> {
    if (!params.contains("lens_model") || !params["lens_model"].is_string()) {
      return fail("undistort", "params.lens_model is required");
    }
    auto model = make_lens_model(params["lens_model"].get<std::string>());
    if (!model.ok()) {
      return fail("undistort", model.error().message);
    }
    std::vector<double> lens_params;
    if (params.contains("params")) {
      if (!params["params"].is_array()) {
        return fail("undistort", "params.params must be an array of numbers");
      }
      for (const auto& v : params["params"]) {
        if (!v.is_number()) {
          return fail("undistort", "params.params must be an array of numbers");
        }
        lens_params.push_back(v.get<double>());
      }
    }
    Intrinsics source;
    if (!intrinsics_param(params, "source", source)) {
      return fail("undistort", "params.source needs positive fx, fy and finite cx, cy");
    }
    Intrinsics output = source;
    if (params.contains("output") && !intrinsics_param(params, "output", output)) {
      return fail("undistort", "params.output needs positive fx, fy and finite cx, cy");
    }
    const std::string kind = params.value("kind", std::string("undistort"));
    if (kind != "undistort" && kind != "redistort") {
      return fail("undistort", "params.kind must be 'undistort' or 'redistort'");
    }

    const ImagePtr in = input_image(inputs);
    StmapRequest request;
    request.model = model.value().get();
    request.params = std::move(lens_params);
    request.kind = kind == "undistort" ? StmapKind::kUndistort : StmapKind::kRedistort;
    request.width = in->width;
    request.height = in->height;
    request.source_intrinsics = source;
    request.output_intrinsics = output;
    request.source_width = in->width;
    request.source_height = in->height;
    request.output_width = in->width;
    request.output_height = in->height;
    const auto map = build_stmap(request);
    if (!map.ok()) {
      return fail("undistort", map.error().message);
    }

    ImageFrame out = blank_like(*in);
    const StmapGrid& grid = map.value();
    for (int y = 0; y < out.height; ++y) {
      for (int x = 0; x < out.width; ++x) {
        const float* m = &grid.rgba[(static_cast<std::size_t>(y) * grid.width + x) * 4];
        if (m[3] < 0.5F) {
          continue;  // no valid sample: transparent black
        }
        sample_bilinear(*in, static_cast<double>(m[0]) * in->width,
                        static_cast<double>(m[1]) * in->height,
                        out.rgba.data() + 4 * (static_cast<std::size_t>(y) * out.width + x));
      }
    }
    return single("image", ImagePtr(std::make_shared<const ImageFrame>(std::move(out))));
  };
  registry.add(std::move(type));
}

}  // namespace librecam::nodes
