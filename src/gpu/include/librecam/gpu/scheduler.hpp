// Batch tracker pipeline: frames are loaded ahead on one thread while the tracking thread matches
// every active tracker against the current frame in a single device batch, with a bounded queue
// between them. Equivalent, for translation-only tracking against the first frame's pattern, to
// running `track_sequence` on each tracker.
#pragma once

#include <atomic>
#include <functional>
#include <memory>
#include <optional>
#include <stop_token>
#include <vector>

#include "librecam/gpu/device.hpp"
#include "librecam/result.hpp"
#include "librecam/track/template_update.hpp"

namespace librecam::gpu {

/// Supplies frame `index` (a whole image), or nothing past the last frame. Called from the loader
/// thread, one frame at a time in tracking order.
using FrameProvider = std::function<std::optional<track::GrayImage>(int index)>;

struct SchedulerOptions {
  track::ZnccOptions matcher;
  int first_frame = 0;  ///< Every tracker starts here; its pattern comes from this frame.
  int last_frame = 0;   ///< Inclusive. May be before `first_frame` to track backwards.
  /// Match each result back into the previous frame and report the distance to where it came from.
  bool forward_backward = true;
  /// Frames the loader may hold ahead of the tracker. The loader blocks when it is full.
  int queue_depth = 2;
  /// Called on the tracking thread after each frame: the frame and the trackers still active.
  std::function<void(int frame, int active)> progress;
};

struct SchedulerResult {
  /// Per start, in order, in the form `track_sequence` returns.
  std::vector<std::vector<track::SequenceFrame>> tracks;
  bool cancelled = false;
  int frames_processed = 0;
  int peak_queue_depth = 0;  ///< Most frames ever waiting between loader and tracker.
};

class BatchScheduler {
 public:
  explicit BatchScheduler(Device& device) : device_(device) {}

  /// Track every start through the frames. Stops early, with `cancelled` set, when `stop` is
  /// requested; the tracks so far are returned. An error only for unusable options.
  [[nodiscard]] Result<SchedulerResult> run(const std::vector<Vec2>& starts,
                                            const FrameProvider& provider,
                                            const SchedulerOptions& options,
                                            std::stop_token stop = {});

 private:
  Device& device_;
};

}  // namespace librecam::gpu
