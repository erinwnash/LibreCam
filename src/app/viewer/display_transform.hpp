#pragma once

// Display colour management for the plate viewer: what the image is encoded as, which display it
// is being shown on, and the look of the picture on that display (exposure, one channel).
// The transforms come from OpenColorIO's built-in configuration, so nothing is read from disk and
// the same names exist on every machine. When the library cannot build its configuration the
// pipeline says so and falls back to plain sRGB handling of the three common encodings; the
// picture is never silently left unconverted.

#include <memory>
#include <string>
#include <vector>

#include "viewer_panel.hpp"

namespace LibreCam {

struct DisplaySettings {
  std::string input_space;  ///< What the pixel values are encoded as; empty for the default.
  std::string display;      ///< Empty for the default display.
  std::string view;         ///< Empty for the default view of the display.
  double exposure_stops = 0.0;
  DisplayChannel channel = DisplayChannel::kWeights;  ///< kWeights shows the colour picture.
};

class DisplayPipeline {
 public:
  DisplayPipeline();
  ~DisplayPipeline();
  DisplayPipeline(const DisplayPipeline&) = delete;
  DisplayPipeline& operator=(const DisplayPipeline&) = delete;

  /// True when the colour configuration loaded; false when only the plain sRGB fallback is there.
  [[nodiscard]] bool colour_managed() const noexcept {
    return managed_;
  }
  /// Short text for the status line: what the picture is being shown through.
  [[nodiscard]] std::string describe(const DisplaySettings& settings) const;

  /// The input space for a file's own colour-space ID (OpenEXR "colorInteropID" / OIIO "oiio:ColorSpace", such as
  /// "lin_ap1_scene" for ACEScg), or a space's own name; empty when this configuration has no match.
  [[nodiscard]] std::string input_space_for_interop(const std::string& id) const;
  [[nodiscard]] const std::vector<std::string>& input_spaces() const noexcept {
    return spaces_;
  }
  [[nodiscard]] const std::vector<std::string>& displays() const noexcept {
    return displays_;
  }
  [[nodiscard]] std::vector<std::string> views(const std::string& display) const;
  /// What a plate read from an 8 or 16 bit image file is taken to be encoded as.
  [[nodiscard]] std::string default_input_space() const;
  /// The scene-referred space, for plates that hold linear light (float images).
  [[nodiscard]] std::string linear_input_space() const;
  [[nodiscard]] std::string default_display() const;
  [[nodiscard]] std::string default_view(const std::string& display) const;

  /// Picture for the screen: RGBA bytes, row-major, `width * height * 4`. `rgba` is float RGBA
  /// in the input space. False (and `out` empty) when the names are not in the configuration.
  [[nodiscard]] bool render(const float* rgba, int width, int height, const DisplaySettings& settings,
                            std::vector<unsigned char>& out) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  bool managed_ = false;
  std::vector<std::string> spaces_;
  std::vector<std::string> displays_;
};

}  // namespace LibreCam
