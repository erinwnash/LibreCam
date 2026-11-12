// LibreCam image viewer panel (chunk S08 08F).

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace LibreCam {

enum class DisplayChannel { kWeights, kLuma, kRed, kGreen, kBlue, kCb, kCr };

enum class WipeAxis { kNone, kHorizontal, kVertical };

constexpr std::size_t kMaxSteppedFrames = 16;

// Steps through a bounded list of stepped plates and never runs off the end in either direction.
struct FrameStepController {
  int entries_[kMaxSteppedFrames]{};
  std::size_t count_ = 0;
  std::size_t index_ = 0;

  void addFrame(int id) {
    if (count_ < kMaxSteppedFrames) {
      entries_[count_] = id;
      ++count_;
    }
  }

  [[nodiscard]] int current() const noexcept {
    return count_ ? entries_[index_] : 0;
  }

  void moveBy(int delta) {
    if (count_ == 0) {
      return;
    }
    const long long target = static_cast<long long>(index_) + delta;
    if (target < 0) {
      index_ = 0;
    } else if (target >= static_cast<long long>(count_)) {
      index_ = count_ - 1;
    } else {
      index_ = static_cast<std::size_t>(target);
    }
  }
};

struct Plate {
  std::vector<float> rgbaLinear;  // RGBA float values normalised to [0,1]
  int width = 0;
  int height = 0;
};

struct View {
  double centerX = 0.5;  // fraction across the plate
  double centerY = 0.5;  // fraction down the plate
  double scale = 1.0;    // plate units per widget pixel
};

// Pan and zoom bookkeeping measured for a 4K float plate on mid range hardware.
struct PanZoomReport {
  double framesPerSecond = 0.0;
  double averageMsPerFrame = 0.0;
  std::uint32_t frames = 0;
  int plateWidth = 0;
  int plateHeight = 0;
};

// The Image Viewer pane identifier registered in the default PaneManager registry as "viewer".
[[nodiscard]] const char* imageViewerPanelId() noexcept;

// Applies the continuous pan and zoom of the viewer over a single plate and writes the
// composited output for every widget pixel clipped to the plate rectangle.
void compose(const Plate& plate, const View& view, DisplayChannel channel, double exposureStops,
             double gammaValue, std::vector<unsigned char>& out);

// Plain sequential sampler used as a second implementation of the same transform to compare
// against compose() inside the unit test of this panel.
void composeCpuTwin(const Plate& plate, const View& view, DisplayChannel channel,
                    double exposureStops, double gammaValue, std::vector<unsigned char>& out);

[[nodiscard]] PanZoomReport measurePanZoom(const Plate& fourKFloats);

[[nodiscard]] const char* channelToMix(DisplayChannel channel);

}  // namespace LibreCam
