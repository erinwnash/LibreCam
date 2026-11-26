#pragma once

// Undistorted display frames held in memory, for the 3D view's Camera view (a pinhole camera drawn over the
// plate needs the plate without its lens distortion). Qt-free and safe to use from several threads.
//
// The lens is sampled once into a coarse grid of source positions (distortion is smooth, so a grid every few
// pixels, interpolated, is exact to a small fraction of a pixel); each frame is then one interpolated lookup per
// pixel from the display frame already decoded and colour managed, at the size it will be shown, not the plate's.
// Frames are kept until the budget is reached, the ones farthest from the playhead dropped first. A new lens, a
// new size or a new look starts the cache again.

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "playback/frame_store.hpp"

namespace LibreCam {

class UndistortCache {
 public:
  /// For a position on the undistorted plate (plate pixel-index units: pixel i is centred on i), where it lies
  /// on the plate as shot. False where the lens cannot say.
  using DistortFn = std::function<bool(double x, double y, double& source_x, double& source_y)>;

  explicit UndistortCache(std::uint64_t budget_bytes);

  /// Makes the map for output frames of `out_width` x `out_height` that cover a plate of `plate_width` x
  /// `plate_height`. `key` names the lens, camera and look: the same key keeps the map and every frame held,
  /// another one drops them. Returns true when the map was rebuilt.
  /// With margins, the output covers the undistorted plate plus that many plate pixels outside it on each side
  /// (the overscan): what lies there comes from the plate's edges pulled in by the lens, or is transparent.
  bool prepare(const std::string& key, int plate_width, int plate_height, int out_width, int out_height,
               const DistortFn& distort, int left = 0, int top = 0, int right = 0, int bottom = 0);
  [[nodiscard]] bool ready() const;

  /// The undistorted frame when it is held, else null.
  [[nodiscard]] std::shared_ptr<const DisplayFrame> get(int frame) const;
  /// Undistorts `source` (the plate as shot, RGBA8, at any size) with the map, keeps it for `frame`, and returns
  /// it. Null when no map is ready. Samples with nothing behind them are transparent black.
  /// `keep` false: only warps (the caller keeps the frame elsewhere).
  std::shared_ptr<const DisplayFrame> make(int frame, const unsigned char* source, int source_width,
                                           int source_height, int source_stride, int current, bool keep = true);

  /// Keeps a frame undistorted elsewhere (read back from the disk cache), when it is the map's output size.
  void keep(int frame, std::shared_ptr<const DisplayFrame> image, int current);

  void clear();
  [[nodiscard]] std::size_t held() const;
  [[nodiscard]] std::uint64_t bytes() const;

  /// Grid spacing of the map, in output pixels.
  static constexpr int kGridStep = 8;

 private:
  void evict_locked(int current);

  mutable std::mutex mutex_;
  std::uint64_t budget_ = 0;
  std::string key_;
  int plate_w_ = 0;
  int plate_h_ = 0;
  int out_w_ = 0;
  int out_h_ = 0;
  int margins_[4] = {0, 0, 0, 0};  ///< left, top, right, bottom
  int grid_w_ = 0;  ///< Grid nodes across (the last one at or past the right edge).
  int grid_h_ = 0;
  std::vector<float> grid_;  ///< Per node: source x, y in plate pixel-index units (NaN: none).
  std::map<int, std::shared_ptr<const DisplayFrame>> frames_;
  std::uint64_t bytes_ = 0;
};

}  // namespace LibreCam
