#include <vector>

#include "librecam/lens_model.hpp"
#include "librecam/lens_warp.hpp"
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
    // An explicit lens_version, or the version the number of parameters was made with.
    auto model = params.contains("lens_version") && params["lens_version"].is_number_integer()
                     ? make_lens_model(params["lens_model"].get<std::string>(), params["lens_version"].get<int>())
                     : make_lens_model_for_count(params["lens_model"].get<std::string>(), lens_params.size());
    if (!model.ok()) {
      return fail("undistort", model.error().message);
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
    LensWarp warp;
    warp.model = model.value().get();
    warp.params = std::move(lens_params);
    warp.kind = kind == "undistort" ? StmapKind::kUndistort : StmapKind::kRedistort;
    warp.source = source;
    warp.output = output;
    auto warped = warp_with_lens(*in, warp);
    if (!warped.ok()) {
      return fail("undistort", warped.error().message);
    }
    ImageFrame out = std::move(warped.value());
    return single("image", ImagePtr(std::make_shared<const ImageFrame>(std::move(out))));
  };
  registry.add(std::move(type));
}

}  // namespace librecam::nodes
