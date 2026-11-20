#pragma once

#include <array>
#include <functional>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "librecam/image_source.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// Which single channel the tracker sees. HSV/HSL hues and Cb/Cr are scaled to 0..1 (Cb and Cr
/// have 0.5 for no colour difference); Cb and Cr use the Rec. 709 luma weights.
enum class MixKind {
  kWeights,  ///< `ProxySpec::weights` applied to R, G, B.
  kLuma,     ///< Rec. 709 luma.
  kRed,
  kGreen,
  kBlue,
  kCb,
  kCr,
  kHsvHue,
  kHsvSaturation,
  kHsvValue,
  kHslHue,
  kHslSaturation,
  kHslLightness,
};

enum class FilterKind {
  kNone,
  kBandPass,  ///< Difference of Gaussians: `low_sigma_px` minus `high_sigma_px`.
  kEdge,      ///< Gradient magnitude (Sobel) of the image blurred by `low_sigma_px`.
};

const char* to_string(MixKind kind);
const char* to_string(FilterKind kind);

/// How a frame becomes the single-channel float image the trackers work on: an optional colour
/// transform into a working space, a saturation change, a channel mix and a filter. Part of the
/// project; identical specs give identical images.
struct ProxySpec {
  /// Colour spaces of the built-in colour configuration. Both empty: pixels are used as they are.
  std::string input_space;
  std::string working_space;
  double saturation = 1.0;  ///< 0 desaturates to luma, above 1 saturates.
  MixKind mix = MixKind::kLuma;
  std::array<double, 3> weights = {0.2126, 0.7152, 0.0722};
  /// Levels on the mixed channel, before the filter, so what is tracked is what was set up by eye:
  /// black and white points (values at or under `black` go to 0, at or over `white` to 1), a gamma
  /// (above 1 brightens the mid-tones) and a contrast about the middle grey. All at their defaults
  /// the mix passes through untouched, and nothing is clipped.
  double black = 0.0;
  double white = 1.0;
  double gamma = 1.0;
  double contrast = 1.0;
  FilterKind filter = FilterKind::kNone;
  /// Band-pass: the image softened by `low_sigma_px` (0: not at all) minus the image softened by
  /// `high_sigma_px`, i.e. the plate minus a blurred copy of itself. Edge: the blur before the gradient.
  double low_sigma_px = 1.0;
  double high_sigma_px = 4.0;

  [[nodiscard]] bool has_levels() const {
    return black != 0.0 || white != 1.0 || gamma != 1.0 || contrast != 1.0;
  }

  [[nodiscard]] nlohmann::json to_json() const;
  [[nodiscard]] static Result<ProxySpec> from_json(const nlohmann::json& j);
  /// Text that is equal exactly when two specs produce the same proxy; a cache key.
  [[nodiscard]] std::string cache_key() const;
  /// Empty when the spec is usable, otherwise why not.
  [[nodiscard]] std::string validate() const;
};

/// The plate minus a blurred copy of itself (`low_sigma_px` 0: no softening first), on a plain pixel
/// array. For pictures made from an image already reduced to one channel.
/// Runs `body(first_row, last_row)` over [start, end) split across a pool of threads that stays alive
/// between calls (starting and joining fresh threads for every pass costs more than the pass itself on a
/// machine with many cores). Returns when every part is done.
void parallel_rows(int start, int end, const std::function<void(int, int)>& body);

[[nodiscard]] std::vector<float> band_pass_pixels(const std::vector<float>& pixels, int width, int height,
                                                  double low_sigma_px, double high_sigma_px);
/// Gradient magnitude of the pixels blurred by `sigma_px`.
[[nodiscard]] std::vector<float> edge_pixels(const std::vector<float>& pixels, int width, int height,
                                             double sigma_px);

struct ProxyImage {
  int width = 0;
  int height = 0;
  std::vector<float> pixels;

  [[nodiscard]] float at(int x, int y) const {
    return pixels[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                  static_cast<std::size_t>(x)];
  }
};

/// Builds proxies for one spec. The colour transform is set up once; calls are thread-safe.
class ProxyMaker {
 public:
  [[nodiscard]] static Result<ProxyMaker> create(const ProxySpec& spec);

  [[nodiscard]] const ProxySpec& spec() const {
    return spec_;
  }
  [[nodiscard]] ProxyImage make(const ImageFrame& frame) const;

 private:
  struct Transform;
  ProxySpec spec_;
  std::shared_ptr<const Transform> transform_;
};

}  // namespace librecam
