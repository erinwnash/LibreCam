#pragma once

// Display-ready frames held in memory so scrubbing and playback only copy pixels. Qt-free and safe
// to use from several threads: a background worker fills it while the window reads it.
//
// The store is bounded by bytes. When it is full the frames farthest from the playhead go first, so
// the frames just ahead of and behind the playhead are always the ones kept. Anything that changes
// how a frame looks (colour space, display, exposure, channel, undistort) calls `invalidate`, which
// drops every frame and starts a new generation; a frame rendered for an older generation that
// arrives late is refused, so the window never shows a stale picture.

#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

namespace LibreCam {

/// RGBA8, row-major, `width * height * 4` bytes.
struct DisplayFrame {
  int width = 0;
  int height = 0;
  std::vector<unsigned char> rgba;
};

/// The machine's physical memory in bytes (8 GiB when the system will not say).
[[nodiscard]] std::uint64_t physical_memory_bytes();

/// Half of the machine's physical memory, never under 2 GiB: what the display cache may hold unless
/// the user sets a size. There is no upper cap; the user can raise or lower it.
[[nodiscard]] std::uint64_t default_frame_budget();

class FrameStore {
 public:
  explicit FrameStore(std::uint64_t budget_bytes);

  /// Changes the budget; frames over it are dropped, farthest from `current` first.
  void set_budget(std::uint64_t budget_bytes, int current);
  [[nodiscard]] std::uint64_t budget() const;

  /// Drops every frame and starts a new generation, which it returns.
  std::uint64_t invalidate();
  [[nodiscard]] std::uint64_t generation() const;

  /// The frame, or null when it is not held.
  [[nodiscard]] std::shared_ptr<const DisplayFrame> get(int frame) const;
  [[nodiscard]] bool has(int frame) const;

  /// Stores `image` for `frame` unless `generation` is not the current one (then false). When the
  /// store is over budget the frames farthest from `current` are dropped, which can include this
  /// one: false is returned too if it did not stay.
  bool put(int frame, std::uint64_t generation, std::shared_ptr<const DisplayFrame> image,
           int current);

  /// The next frame worth rendering for a playhead at `current` in [first, last]: the nearest
  /// missing one, looking ahead first (three quarters of what fits) and then behind. Nothing when
  /// everything that fits around the playhead is held. Before any frame has been stored the size of
  /// a frame is unknown, so `window_hint` frames are considered.
  [[nodiscard]] std::optional<int> next_wanted(int current, int first, int last,
                                               std::size_t window_hint = 16) const;

  [[nodiscard]] std::size_t held() const;
  [[nodiscard]] std::uint64_t bytes() const;
  /// Frames currently held, ascending, for drawing a cache bar.
  [[nodiscard]] std::vector<int> held_frames() const;

 private:
  void evict_locked(int current);
  [[nodiscard]] std::size_t capacity_frames_locked(std::size_t window_hint) const;

  mutable std::mutex mutex_;
  std::uint64_t budget_ = 0;
  std::uint64_t generation_ = 1;
  std::uint64_t bytes_ = 0;
  std::map<int, std::shared_ptr<const DisplayFrame>> frames_;
};

}  // namespace LibreCam
