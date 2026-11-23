#pragma once

// Shot lens export (chunk 12I): STMaps, the parameter file for the OFX distortion plugin, and the
// lens profile, in one go.
//
// Files, for a lens that is the same on every frame:
//   stmap_undistort.exr / stmap_redistort.exr   one map each (see librecam/stmap.hpp)
//   lens.ofx.json                               parameters for the OFX plugin
//   lens_profile.json                           the lens profile (librecam/lens_profile.hpp)
// For a zoom or focus shot (the parameters differ between frames, or a zoom curve is given) the
// maps are written per frame, "stmap_undistort.0001.exr", the OFX file lists every frame with
// "animated": true, and the profile carries the per-frame values under extra["animated"].
//
// lens.ofx.json: {format: "librecam.ofx_params", version: 1, lens_model: {id, version}, width,
// height, animated, frames: [{frame, fx, fy, cx, cy, parameters: {name: value}}], estimated:
// {name: bool}}. Values that were guessed are marked in "estimated", and in the STMap files'
// own metadata.
//
// Settings: "kind": "undistort" | "redistort" | "both" (default both); "overscan": a whole number of
// pixels on every side, or {"mode": "pixels" | "percent", "amount": x} (percent of the plate, half on each
// side) or {"mode": "size", "width": w, "height": h} (the final size of the straight image); default none;
// "frames": [first, last] for per-frame output. The overscan widens the undistort map only: the redistort
// map is always the plate's size and reads the overscanned straight image (see librecam/stmap.hpp).

#include <string>
#include <vector>

#include "librecam/export/exporter.hpp"

namespace librecam {

class LensExporter final : public Exporter {
 public:
  [[nodiscard]] std::string id() const override {
    return "lens";
  }
  [[nodiscard]] std::string title() const override {
    return "Lens: STMaps, OFX parameters and profile";
  }
  [[nodiscard]] std::vector<std::string> extensions() const override {
    return {"exr", "json"};
  }
  [[nodiscard]] Result<ExportResult> run(const ExportInput& input,
                                         const nlohmann::json& settings) const override;
};

/// Adds the "lens" exporter (STMaps, OFX parameters and the lens profile).
[[nodiscard]] Status register_lens_exporter(ExporterRegistry& registry);

}  // namespace librecam
