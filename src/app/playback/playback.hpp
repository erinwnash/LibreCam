#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "model/selection.hpp"
#include "theme/tokens.hpp"

namespace librecam {

/// Playback repeat mode.
enum class PlaybackMode : std::uint8_t {
  kOnce = 0,      ///< Play until range boundary then stop.
  kLoop = 1,      ///< Wrap around to start of range and continue.
  kPingPong = 2,  ///< Bounce back and forth between range boundaries.
};

/// Playback transport status.
enum class PlaybackState : std::uint8_t {
  kStopped = 0,  ///< Not playing; playhead idle.
  kPlaying = 1,  ///< Actively running in real time.
  kPaused = 2,   ///< Temporarily paused at current frame.
};

/// Direction of playback.
enum class PlaybackDirection : std::int8_t {
  kForward = 1,    ///< Advancing frames forward (+1).
  kBackward = -1,  ///< Advancing frames backward (-1).
};

/// Frame cache status in the timeline cache bar.
enum class FrameCacheStatus : std::uint8_t {
  kUncached = 0,  ///< Not cached in RAM/GPU.
  kCached = 1,    ///< Ready in RAM for immediate display.
  kLoading = 2,   ///< Background fetch or decode in flight.
};

/// High-level cache fill state across an interval or sequence.
enum class CacheFillState : std::uint8_t {
  kEmpty = 0,    ///< Zero frames cached.
  kPartial = 1,  ///< Some frames cached.
  kFull = 2,     ///< All frames in range cached.
};

/// Colour hex string for a cache status.
[[nodiscard]] constexpr const char* cache_status_color_hex(FrameCacheStatus status) noexcept {
  switch (status) {
    case FrameCacheStatus::kUncached:
      return LibreCam::Theme::kSurfaceAlt;
    case FrameCacheStatus::kCached:
      return LibreCam::Theme::kStateTracked;
    case FrameCacheStatus::kLoading:
      return LibreCam::Theme::kStateWarning;
  }
  return LibreCam::Theme::kSurfaceAlt;
}

/// Contiguous interval of frames sharing the same cache status.
struct CacheBarSegment {
  int first = 0;
  int last = 0;
  FrameCacheStatus status = FrameCacheStatus::kUncached;
  const char* color_hex = LibreCam::Theme::kSurfaceAlt;
};

/// Virtualised rectangle for painting the cache bar in the timeline view.
struct CacheBarDrawRect {
  double x = 0.0;
  double width = 0.0;
  int first_frame = 0;
  int last_frame = 0;
  FrameCacheStatus status = FrameCacheStatus::kUncached;
  const char* color_hex = LibreCam::Theme::kSurfaceAlt;
};

/// Cache bar model tracking frame readiness and rendering fill state in the timeline.
class CacheBar {
 public:
  CacheBar(int first_frame, int last_frame, std::size_t capacity = 0);

  // Range and capacity
  void set_sequence_range(int first_frame, int last_frame);
  [[nodiscard]] int sequence_first() const noexcept {
    return first_;
  }
  [[nodiscard]] int sequence_last() const noexcept {
    return last_;
  }
  [[nodiscard]] std::size_t sequence_length() const noexcept;

  void set_capacity(std::size_t max_frames) noexcept;
  [[nodiscard]] std::size_t capacity() const noexcept {
    return capacity_;
  }

  // Frame cache updates
  void mark_cached(int frame);
  void mark_uncached(int frame);
  void mark_loading(int frame);
  void mark_range_cached(int first, int last);
  void mark_range_uncached(int first, int last);
  void clear();

  // Queries
  [[nodiscard]] bool is_cached(int frame) const noexcept;
  [[nodiscard]] FrameCacheStatus status_at(int frame) const noexcept;
  [[nodiscard]] std::size_t cached_frames_count() const noexcept;
  [[nodiscard]] std::size_t cached_frames_count_in_range(int first, int last) const noexcept;

  [[nodiscard]] double fill_ratio() const noexcept;
  [[nodiscard]] double fill_ratio_in_range(int first, int last) const noexcept;
  [[nodiscard]] double fill_percentage() const noexcept {
    return fill_ratio() * 100.0;
  }

  [[nodiscard]] CacheFillState fill_state() const noexcept;
  [[nodiscard]] CacheFillState fill_state_in_range(int first, int last) const noexcept;

  [[nodiscard]] std::size_t eviction_count() const noexcept {
    return evictions_;
  }

  /// Summary description (e.g. "45/100 frames (45.0%) cached").
  [[nodiscard]] std::string fill_summary() const;

  // Timeline visualisation
  /// Contiguous segments across the entire sequence.
  [[nodiscard]] std::vector<CacheBarSegment> segments() const;

  /// Contiguous segments within a sub-range [first, last].
  [[nodiscard]] std::vector<CacheBarSegment> segments_in_range(int first, int last) const;

  /// Compute virtualised draw rects for timeline rendering.
  /// first_visible_frame is placed at x = 0; each frame has pixels_per_frame width.
  /// Rectangles completely outside [0, view_width] are excluded; overlapping ones are clipped.
  [[nodiscard]] std::vector<CacheBarDrawRect> draw_rects(double first_visible_frame,
                                                         double pixels_per_frame,
                                                         double view_width) const;

 private:
  void touch_lru(int frame);
  void remove_from_lru(int frame);
  void evict_if_needed();

  int first_{0};
  int last_{0};
  std::size_t capacity_{0};  // 0 means unbounded
  std::size_t evictions_{0};
  std::vector<FrameCacheStatus> status_;
  std::vector<int> lru_order_;  // frames in access order (oldest at front)
};

/// Playback degradation and performance metrics.
struct PlaybackMetrics {
  std::size_t displayed_frames = 0;
  std::size_t dropped_frames = 0;
  double total_time_sec = 0.0;

  [[nodiscard]] double effective_fps() const noexcept {
    return total_time_sec > 0.0 ? static_cast<double>(displayed_frames) / total_time_sec : 0.0;
  }

  [[nodiscard]] double drop_rate() const noexcept {
    const std::size_t total = displayed_frames + dropped_frames;
    return total > 0 ? static_cast<double>(dropped_frames) / static_cast<double>(total) : 0.0;
  }

  void reset() noexcept {
    displayed_frames = 0;
    dropped_frames = 0;
    total_time_sec = 0.0;
  }
};

/// Real-time playback engine. Audio-free, supports loop, ping-pong, in/out range,
/// and degrades gracefully by dropping frames instead of stalling.
class PlaybackController {
 public:
  explicit PlaybackController(int first_frame = 0, int last_frame = 100, double target_fps = 24.0);

  // Range and boundaries
  void set_sequence_range(int first, int last);
  [[nodiscard]] int sequence_first() const noexcept {
    return seq_first_;
  }
  [[nodiscard]] int sequence_last() const noexcept {
    return seq_last_;
  }

  void set_in_point(int frame);
  void set_out_point(int frame);
  void set_range(int in_frame, int out_frame);
  void reset_range();
  [[nodiscard]] int in_point() const noexcept {
    return in_point_;
  }
  [[nodiscard]] int out_point() const noexcept {
    return out_point_;
  }
  [[nodiscard]] int range_length() const noexcept;
  [[nodiscard]] bool is_in_range(int frame) const noexcept;

  // Playhead and transport
  [[nodiscard]] int current_frame() const noexcept {
    return current_frame_;
  }
  void set_current_frame(int frame);

  void play();
  void play_forward();
  void play_backward();
  void pause();
  void stop();
  void toggle_play();

  [[nodiscard]] PlaybackState state() const noexcept {
    return state_;
  }
  [[nodiscard]] bool is_playing() const noexcept {
    return state_ == PlaybackState::kPlaying;
  }
  [[nodiscard]] bool is_paused() const noexcept {
    return state_ == PlaybackState::kPaused;
  }
  [[nodiscard]] bool is_stopped() const noexcept {
    return state_ == PlaybackState::kStopped;
  }

  [[nodiscard]] PlaybackMode mode() const noexcept {
    return mode_;
  }
  void set_mode(PlaybackMode mode) noexcept {
    mode_ = mode;
  }

  [[nodiscard]] PlaybackDirection direction() const noexcept {
    return direction_;
  }
  void set_direction(PlaybackDirection dir) noexcept {
    direction_ = dir;
  }

  // Speed and framerate (audio-free clock)
  [[nodiscard]] double fps() const noexcept {
    return fps_;
  }
  void set_fps(double fps);

  [[nodiscard]] double speed() const noexcept {
    return speed_;
  }
  void set_speed(double speed) noexcept {
    speed_ = speed;
  }

  [[nodiscard]] double frame_duration() const noexcept;

  // Step and navigation
  void step_forward(int frames = 1);
  void step_backward(int frames = 1);
  void jump_to_in();
  void jump_to_out();
  void jump_to_start();
  void jump_to_end();

  // Real-time tick / degradation
  /// Advances playback clock by dt seconds.
  /// If dt exceeds one frame interval, intermediate frames are dropped to stay in sync with real
  /// time. If frame_is_ready is provided and returns false for a frame, and drop_uncached_frames is
  /// true, that frame is counted as dropped instead of stalling the clock.
  void tick(double dt_seconds, const std::function<bool(int frame)>& frame_is_ready = nullptr);

  /// Convenient overload using CacheBar directly.
  void tick(double dt_seconds, const CacheBar& cache);

  void set_drop_uncached_frames(bool drop) noexcept {
    drop_uncached_ = drop;
  }
  [[nodiscard]] bool drop_uncached_frames() const noexcept {
    return drop_uncached_;
  }

  // Metrics
  [[nodiscard]] const PlaybackMetrics& metrics() const noexcept {
    return metrics_;
  }
  void reset_metrics() noexcept {
    metrics_.reset();
  }
  [[nodiscard]] std::size_t dropped_frames_count() const noexcept {
    return metrics_.dropped_frames;
  }
  [[nodiscard]] std::size_t displayed_frames_count() const noexcept {
    return metrics_.displayed_frames;
  }

  // Selection and observers
  void set_selection_model(SelectionModel* selection) noexcept {
    selection_ = selection;
  }
  void add_frame_observer(std::function<void(int frame)> observer);

 private:
  void clamp_current_frame();
  void notify_frame(int frame);
  void advance_frames(int steps);

  int seq_first_{0};
  int seq_last_{100};
  int in_point_{0};
  int out_point_{100};
  int current_frame_{0};

  PlaybackState state_{PlaybackState::kStopped};
  PlaybackMode mode_{PlaybackMode::kLoop};
  PlaybackDirection direction_{PlaybackDirection::kForward};

  double fps_{24.0};
  double speed_{1.0};
  double accumulated_time_{0.0};
  bool drop_uncached_{false};

  PlaybackMetrics metrics_;
  SelectionModel* selection_{nullptr};
  std::vector<std::function<void(int frame)>> observers_;
};

}  // namespace librecam

namespace LibreCam {  // NOLINT(readability-identifier-naming)
using librecam::cache_status_color_hex;
using librecam::CacheBar;
using librecam::CacheBarDrawRect;
using librecam::CacheBarSegment;
using librecam::CacheFillState;
using librecam::FrameCacheStatus;
using librecam::PlaybackController;
using librecam::PlaybackDirection;
using librecam::PlaybackMetrics;
using librecam::PlaybackMode;
using librecam::PlaybackState;
}  // namespace LibreCam
