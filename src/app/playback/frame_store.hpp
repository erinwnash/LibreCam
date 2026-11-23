#pragma once

// Display-ready frames held in memory so scrubbing and playback only copy pixels. Qt-free and safe
// to use from several threads: a background worker fills it while the window reads it.
//
// Two layers. The primary layer holds the frames in the look they were first cached with (the plate as
// opened); it is never dropped by anything but `clear`, which the user asks for. When it is full it simply
// stops taking frames. Any other look (exposure, channel, colour, the tracker's picture) rides on top in
// the memory the primary leaves free; those frames are dropped farthest from the playhead first, and
// all of them when the look changes again. Coming back to the primary look shows its frames at once.
//
// Every change of look starts a new generation; a frame rendered for an older one that arrives late is
// refused, so the window never shows a stale picture.

#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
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

  /// Changes the budget. Frames of other looks over it are dropped, farthest from `current` first; the
  /// primary frames are kept even when they are over it (the primary layer then takes no more).
  void set_budget(std::uint64_t budget_bytes, int current);
  [[nodiscard]] std::uint64_t budget() const;

  /// The look frames are rendered in from now on (any text equal exactly for equal pictures); returns
  /// the new generation. The first look, or the first after `clear`, is the primary one. Another look
  /// starts its own empty layer on top; the primary frames are kept.
  std::uint64_t set_look(const std::string& look);
  /// Drops every frame, primary ones included: only when the user asks. The look in use becomes the
  /// primary one. Returns the new generation.
  std::uint64_t clear();
  /// A new generation for the same look, keeping every frame: for when what a frame in flight was
  /// rendered from is about to change (the session is being switched).
  std::uint64_t retire_in_flight();
  [[nodiscard]] std::uint64_t generation() const;

  /// The frame in the look in use, or null when it is not held.
  [[nodiscard]] std::shared_ptr<const DisplayFrame> get(int frame) const;
  [[nodiscard]] bool has(int frame) const;

  /// Stores `image` for `frame` in the look in use unless `generation` is not the current one, or no
  /// look has been set yet (then false). A primary frame is stored while there is room (other looks' frames make way for it); other
  /// looks drop their frames farthest from `current`, which can include this one. False when it did not stay.
  bool put(int frame, std::uint64_t generation, std::shared_ptr<const DisplayFrame> image,
           int current);

  /// The next frame worth rendering for a playhead at `current` in [first, last]: the nearest
  /// missing one, looking ahead first (three quarters of what fits) and then behind. Nothing when
  /// everything that fits around the playhead is held, or the primary layer is full. Before any frame
  /// has been stored the size of a frame is unknown, so `window_hint` frames are considered.
  [[nodiscard]] std::optional<int> next_wanted(int current, int first, int last,
                                               std::size_t window_hint = 16) const;

  /// Frames held in the look in use.
  [[nodiscard]] std::size_t held() const;
  /// True while the look in use is the primary one (or none is set yet).
  [[nodiscard]] bool primary_in_use() const;
  /// Frames held in the primary look, whatever the look in use.
  [[nodiscard]] std::size_t primary_held() const;
  /// Memory of every frame held, both layers.
  [[nodiscard]] std::uint64_t bytes() const;
  /// Frames held in the look in use, ascending, for drawing a cache bar.
  [[nodiscard]] std::vector<int> held_frames() const;

 private:
  using Frames = std::map<int, std::shared_ptr<const DisplayFrame>>;
  [[nodiscard]] bool primary_active_locked() const;
  /// Drops other-look frames farthest from `current` until they fit beside `primary_bytes` of primary
  /// frames in the budget (or none is left).
  void evict_overlay_locked(int current, std::uint64_t primary_bytes);
  [[nodiscard]] std::uint64_t average_frame_locked() const;

  mutable std::mutex mutex_;
  std::uint64_t budget_ = 0;
  std::uint64_t generation_ = 1;
  std::string look_;                         ///< the look in use
  bool look_set_ = false;                    ///< no frame is kept before the first look is set
  std::optional<std::string> primary_look_;  ///< unset until the first frame is cached (or after clear)
  Frames primary_;
  std::uint64_t primary_bytes_ = 0;
  std::string overlay_look_;
  Frames overlay_;
  std::uint64_t overlay_bytes_ = 0;
};

}  // namespace LibreCam
