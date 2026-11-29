// A depth pass the user brings beside the plate. How it was made is the user's business (a render's depth, a model run
// elsewhere, stereo, time of flight, a game engine); LibreCam reads it, and the user says once what the numbers mean.
// The files are read-only input: they are registered with the output guard for as long as the pass is open.
// Everything taken from a pass is an estimate (docs/future/depth-passes.md).

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

#include "librecam/image_source.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// What the numbers in the file are. The file cannot say.
enum class DepthMeaning {
  kZ,            ///< Depth along the optical axis.
  kRayDistance,  ///< Distance along each pixel's ray.
  kInverse,      ///< Inverse depth or disparity (larger is nearer).
  kRelative,     ///< Depth with an unknown scale and shift.
};

[[nodiscard]] const char* depth_meaning_name(DepthMeaning m);
[[nodiscard]] std::optional<DepthMeaning> depth_meaning_from_name(const std::string& name);

struct DepthPassSpec {
  /// Anything `open_image_source` takes: a folder, a pattern (`d.####.exr`), one file of a run.
  std::string path;
  DepthMeaning meaning = DepthMeaning::kZ;
  /// Work out what the numbers mean from how they fit the solve ("auto" in a project file): every meaning is tried and
  /// the simplest one that fits is used (see detect_depth_meaning). `meaning` is then only the starting guess. The
  /// values are kept as stored (a scale is fitted anyway), and zero counts as "no depth".
  bool detect = false;
  /// How many metres one unit of the file is (1 for metres, 0.01 for centimetres). Applied to the absolute
  /// meanings (Z, ray distance); inverse and relative values are kept as stored.
  double unit_in_metres = 1.0;
  /// A value that means "no depth" (besides zero, NaN and infinity).
  std::optional<double> invalid_value;
  /// Values past this, in the file's own unit, are the sky or "infinite": invalid.
  std::optional<double> far_cutoff;
  /// Plate frame + offset = the pass's frame number.
  int frame_offset = 0;
};

[[nodiscard]] nlohmann::json depth_spec_to_json(const DepthPassSpec& spec);
[[nodiscard]] Result<DepthPassSpec> depth_spec_from_json(const nlohmann::json& j);

/// One frame of a pass, in the pass's own resolution.
struct DepthMap {
  int width = 0;
  int height = 0;
  std::vector<float> value;          ///< Per pixel (metres for the absolute meanings); meaningless where invalid.
  std::vector<std::uint8_t> valid;   ///< 1 where the pixel carries a depth.
  std::size_t valid_count = 0;

  /// The pass's value under a plate position. A pass smaller than the plate (the same shape, lower resolution) is
  /// upscaled as it is read: the four nearest pixels are blended where they agree (within 5 %), and the nearest one is
  /// taken across a depth edge, so the edge is never smeared. A pass at the plate's size gives its pixel. False when
  /// the position is off the picture or the pixel is invalid.
  [[nodiscard]] bool sample(double plate_x, double plate_y, int plate_width, int plate_height, float& out) const;
};

class DepthPass {
 public:
  [[nodiscard]] static Result<std::unique_ptr<DepthPass>> open(const DepthPassSpec& spec);

  [[nodiscard]] const DepthPassSpec& spec() const {
    return spec_;
  }
  /// Whether the pass has a frame for this plate frame.
  [[nodiscard]] bool has_frame(int plate_frame) const;
  [[nodiscard]] int first_plate_frame() const;
  [[nodiscard]] int last_plate_frame() const;
  [[nodiscard]] Result<std::shared_ptr<const DepthMap>> frame(int plate_frame) const;

 private:
  DepthPass(DepthPassSpec spec, std::unique_ptr<ImageSource> source) : spec_(std::move(spec)), source_(std::move(source)) {}

  DepthPassSpec spec_;
  std::unique_ptr<ImageSource> source_;  ///< Registers the files as inputs while it lives.
};

}  // namespace librecam
