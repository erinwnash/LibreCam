#include "playback/playback.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace librecam {

// ============================================================================
// CacheBar
// ============================================================================

CacheBar::CacheBar(int first_frame, int last_frame, std::size_t capacity)
    : first_(std::min(first_frame, last_frame)),
      last_(std::max(first_frame, last_frame)),
      capacity_(capacity),
      status_(static_cast<std::size_t>(last_ - first_) + 1, FrameCacheStatus::kUncached) {}

void CacheBar::set_sequence_range(int first_frame, int last_frame) {
  const int new_first = std::min(first_frame, last_frame);
  const int new_last = std::max(first_frame, last_frame);

  if (new_first == first_ && new_last == last_) {
    return;
  }

  std::vector<FrameCacheStatus> new_status(static_cast<std::size_t>(new_last - new_first) + 1,
                                           FrameCacheStatus::kUncached);

  for (int f = std::max(first_, new_first); f <= std::min(last_, new_last); ++f) {
    new_status[static_cast<std::size_t>(f - new_first)] =
        status_[static_cast<std::size_t>(f - first_)];
  }

  first_ = new_first;
  last_ = new_last;
  status_ = std::move(new_status);

  // Remove LRU entries outside the new range.
  const auto [first_rem, last_rem] =
      std::ranges::remove_if(lru_order_, [this](int f) { return f < first_ || f > last_; });
  lru_order_.erase(first_rem, last_rem);

  evict_if_needed();
}

std::size_t CacheBar::sequence_length() const noexcept {
  return static_cast<std::size_t>(last_ - first_) + 1;
}

void CacheBar::set_capacity(std::size_t max_frames) noexcept {
  capacity_ = max_frames;
  evict_if_needed();
}

void CacheBar::mark_cached(int frame) {
  if (frame < first_ || frame > last_) {
    return;
  }
  const auto idx = static_cast<std::size_t>(frame - first_);
  status_[idx] = FrameCacheStatus::kCached;
  touch_lru(frame);
  evict_if_needed();
}

void CacheBar::mark_uncached(int frame) {
  if (frame < first_ || frame > last_) {
    return;
  }
  const auto idx = static_cast<std::size_t>(frame - first_);
  status_[idx] = FrameCacheStatus::kUncached;
  remove_from_lru(frame);
}

void CacheBar::mark_loading(int frame) {
  if (frame < first_ || frame > last_) {
    return;
  }
  const auto idx = static_cast<std::size_t>(frame - first_);
  status_[idx] = FrameCacheStatus::kLoading;
  remove_from_lru(frame);
}

void CacheBar::mark_range_cached(int first, int last) {
  const int start = std::max(first_, std::min(first, last));
  const int end = std::min(last_, std::max(first, last));
  for (int f = start; f <= end; ++f) {
    mark_cached(f);
  }
}

void CacheBar::mark_range_uncached(int first, int last) {
  const int start = std::max(first_, std::min(first, last));
  const int end = std::min(last_, std::max(first, last));
  for (int f = start; f <= end; ++f) {
    mark_uncached(f);
  }
}

void CacheBar::clear() {
  std::ranges::fill(status_, FrameCacheStatus::kUncached);
  lru_order_.clear();
}

bool CacheBar::is_cached(int frame) const noexcept {
  return status_at(frame) == FrameCacheStatus::kCached;
}

FrameCacheStatus CacheBar::status_at(int frame) const noexcept {
  if (frame < first_ || frame > last_) {
    return FrameCacheStatus::kUncached;
  }
  return status_[static_cast<std::size_t>(frame - first_)];
}

std::size_t CacheBar::cached_frames_count() const noexcept {
  return static_cast<std::size_t>(
      std::count(status_.begin(), status_.end(), FrameCacheStatus::kCached));
}

std::size_t CacheBar::cached_frames_count_in_range(int first, int last) const noexcept {
  const int start = std::max(first_, std::min(first, last));
  const int end = std::min(last_, std::max(first, last));
  if (start > end) {
    return 0;
  }

  std::size_t count = 0;
  for (int f = start; f <= end; ++f) {
    if (status_[static_cast<std::size_t>(f - first_)] == FrameCacheStatus::kCached) {
      ++count;
    }
  }
  return count;
}

double CacheBar::fill_ratio() const noexcept {
  const std::size_t len = sequence_length();
  return len > 0 ? static_cast<double>(cached_frames_count()) / static_cast<double>(len) : 0.0;
}

double CacheBar::fill_ratio_in_range(int first, int last) const noexcept {
  const int start = std::max(first_, std::min(first, last));
  const int end = std::min(last_, std::max(first, last));
  if (start > end) {
    return 0.0;
  }
  const auto len = static_cast<std::size_t>(end - start) + 1;
  return static_cast<double>(cached_frames_count_in_range(start, end)) / static_cast<double>(len);
}

CacheFillState CacheBar::fill_state() const noexcept {
  const std::size_t cached = cached_frames_count();
  if (cached == 0) {
    return CacheFillState::kEmpty;
  }
  if (cached == sequence_length()) {
    return CacheFillState::kFull;
  }
  return CacheFillState::kPartial;
}

CacheFillState CacheBar::fill_state_in_range(int first, int last) const noexcept {
  const int start = std::max(first_, std::min(first, last));
  const int end = std::min(last_, std::max(first, last));
  if (start > end) {
    return CacheFillState::kEmpty;
  }
  const auto len = static_cast<std::size_t>(end - start) + 1;
  const std::size_t cached = cached_frames_count_in_range(start, end);
  if (cached == 0) {
    return CacheFillState::kEmpty;
  }
  if (cached == len) {
    return CacheFillState::kFull;
  }
  return CacheFillState::kPartial;
}

std::string CacheBar::fill_summary() const {
  std::ostringstream oss;
  const std::size_t cached = cached_frames_count();
  const std::size_t total = sequence_length();
  const double pct =
      total > 0 ? (static_cast<double>(cached) * 100.0 / static_cast<double>(total)) : 0.0;
  oss << cached << "/" << total << " frames (" << std::fixed;
  oss.precision(1);
  oss << pct << "%) cached";
  return oss.str();
}

std::vector<CacheBarSegment> CacheBar::segments() const {
  return segments_in_range(first_, last_);
}

std::vector<CacheBarSegment> CacheBar::segments_in_range(int first, int last) const {
  const int start = std::max(first_, std::min(first, last));
  const int end = std::min(last_, std::max(first, last));
  if (start > end) {
    return {};
  }

  std::vector<CacheBarSegment> result;
  int seg_start = start;
  FrameCacheStatus cur_status = status_at(start);

  for (int f = start + 1; f <= end; ++f) {
    const FrameCacheStatus s = status_at(f);
    if (s != cur_status) {
      result.push_back(CacheBarSegment{.first = seg_start,
                                       .last = f - 1,
                                       .status = cur_status,
                                       .color_hex = cache_status_color_hex(cur_status)});
      seg_start = f;
      cur_status = s;
    }
  }

  result.push_back(CacheBarSegment{.first = seg_start,
                                   .last = end,
                                   .status = cur_status,
                                   .color_hex = cache_status_color_hex(cur_status)});
  return result;
}

std::vector<CacheBarDrawRect> CacheBar::draw_rects(double first_visible_frame,
                                                   double pixels_per_frame,
                                                   double view_width) const {
  if (pixels_per_frame <= 0.0 || view_width <= 0.0) {
    return {};
  }

  // Calculate visible frame bounds to virtualise segment calculation.
  const int vis_first = std::max(first_, static_cast<int>(std::floor(first_visible_frame)));
  const int vis_last = std::min(
      last_, static_cast<int>(std::ceil(first_visible_frame + view_width / pixels_per_frame)));

  if (vis_first > vis_last) {
    return {};
  }

  const auto segs = segments_in_range(vis_first, vis_last);
  std::vector<CacheBarDrawRect> rects;
  rects.reserve(segs.size());

  for (const auto& seg : segs) {
    const double x0 = (static_cast<double>(seg.first) - first_visible_frame) * pixels_per_frame;
    const double x1 = (static_cast<double>(seg.last + 1) - first_visible_frame) * pixels_per_frame;

    if (x1 <= 0.0 || x0 >= view_width) {
      continue;
    }

    const double draw_x = std::max(0.0, x0);
    const double draw_w = std::min(view_width, x1) - draw_x;

    if (draw_w > 0.0) {
      rects.push_back(CacheBarDrawRect{.x = draw_x,
                                       .width = draw_w,
                                       .first_frame = seg.first,
                                       .last_frame = seg.last,
                                       .status = seg.status,
                                       .color_hex = seg.color_hex});
    }
  }

  return rects;
}

void CacheBar::touch_lru(int frame) {
  remove_from_lru(frame);
  lru_order_.push_back(frame);
}

void CacheBar::remove_from_lru(int frame) {
  const auto it = std::ranges::find(lru_order_, frame);
  if (it != lru_order_.end()) {
    lru_order_.erase(it);
  }
}

void CacheBar::evict_if_needed() {
  if (capacity_ == 0) {
    return;
  }
  while (lru_order_.size() > capacity_) {
    const int victim = lru_order_.front();
    lru_order_.erase(lru_order_.begin());
    if (victim >= first_ && victim <= last_) {
      status_[static_cast<std::size_t>(victim - first_)] = FrameCacheStatus::kUncached;
      ++evictions_;
    }
  }
}

// ============================================================================
// PlaybackController
// ============================================================================

PlaybackController::PlaybackController(int first_frame, int last_frame, double target_fps)
    : seq_first_(std::min(first_frame, last_frame)),
      seq_last_(std::max(first_frame, last_frame)),
      in_point_(seq_first_),
      out_point_(seq_last_),
      current_frame_(seq_first_),
      fps_(target_fps > 0.0 ? target_fps : 24.0) {}

void PlaybackController::set_sequence_range(int first, int last) {
  seq_first_ = std::min(first, last);
  seq_last_ = std::max(first, last);
  in_point_ = std::clamp(in_point_, seq_first_, seq_last_);
  out_point_ = std::clamp(out_point_, in_point_, seq_last_);
  clamp_current_frame();
}

void PlaybackController::set_in_point(int frame) {
  in_point_ = std::clamp(frame, seq_first_, out_point_);
  clamp_current_frame();
}

void PlaybackController::set_out_point(int frame) {
  out_point_ = std::clamp(frame, in_point_, seq_last_);
  clamp_current_frame();
}

void PlaybackController::set_range(int in_frame, int out_frame) {
  const int lower = std::min(in_frame, out_frame);
  const int upper = std::max(in_frame, out_frame);
  const int clamped_in = std::clamp(lower, seq_first_, seq_last_);
  const int clamped_out = std::clamp(upper, clamped_in, seq_last_);
  in_point_ = clamped_in;
  out_point_ = clamped_out;
  clamp_current_frame();
}

void PlaybackController::reset_range() {
  in_point_ = seq_first_;
  out_point_ = seq_last_;
  clamp_current_frame();
}

int PlaybackController::range_length() const noexcept {
  return out_point_ - in_point_ + 1;
}

bool PlaybackController::is_in_range(int frame) const noexcept {
  return frame >= in_point_ && frame <= out_point_;
}

void PlaybackController::set_current_frame(int frame) {
  accumulated_time_ = 0.0;
  current_frame_ = std::clamp(frame, seq_first_, seq_last_);
  notify_frame(current_frame_);
}

void PlaybackController::play() {
  if (state_ == PlaybackState::kPlaying) {
    return;
  }

  // If at out_point and playing forward in Once mode, restart at in_point.
  if (direction_ == PlaybackDirection::kForward && current_frame_ >= out_point_) {
    current_frame_ = in_point_;
  } else if (direction_ == PlaybackDirection::kBackward && current_frame_ <= in_point_) {
    current_frame_ = out_point_;
  }

  state_ = PlaybackState::kPlaying;
  accumulated_time_ = 0.0;
  notify_frame(current_frame_);
}

void PlaybackController::play_forward() {
  direction_ = PlaybackDirection::kForward;
  play();
}

void PlaybackController::play_backward() {
  direction_ = PlaybackDirection::kBackward;
  play();
}

void PlaybackController::pause() {
  state_ = PlaybackState::kPaused;
}

void PlaybackController::stop() {
  state_ = PlaybackState::kStopped;
  accumulated_time_ = 0.0;
  current_frame_ = in_point_;
  notify_frame(current_frame_);
}

void PlaybackController::toggle_play() {
  if (is_playing()) {
    pause();
  } else {
    play();
  }
}

void PlaybackController::set_fps(double fps) {
  if (fps > 0.0) {
    fps_ = fps;
  }
}

double PlaybackController::frame_duration() const noexcept {
  const double eff_speed = std::abs(speed_) > 1e-6 ? std::abs(speed_) : 1.0;
  return 1.0 / (fps_ * eff_speed);
}

void PlaybackController::step_forward(int frames) {
  if (frames <= 0) {
    return;
  }
  set_current_frame(std::min(out_point_, current_frame_ + frames));
}

void PlaybackController::step_backward(int frames) {
  if (frames <= 0) {
    return;
  }
  set_current_frame(std::max(in_point_, current_frame_ - frames));
}

void PlaybackController::jump_to_in() {
  set_current_frame(in_point_);
}

void PlaybackController::jump_to_out() {
  set_current_frame(out_point_);
}

void PlaybackController::jump_to_start() {
  set_current_frame(seq_first_);
}

void PlaybackController::jump_to_end() {
  set_current_frame(seq_last_);
}

void PlaybackController::tick(double dt_seconds,
                              const std::function<bool(int frame)>& frame_is_ready) {
  if (state_ != PlaybackState::kPlaying || dt_seconds <= 0.0) {
    return;
  }

  metrics_.total_time_sec += dt_seconds;
  accumulated_time_ += dt_seconds;
  const double duration = frame_duration();

  if (accumulated_time_ < duration) {
    return;
  }

  const int steps = static_cast<int>(accumulated_time_ / duration);
  accumulated_time_ -= static_cast<double>(steps) * duration;

  if (steps <= 0) {
    return;
  }

  // Requirement 2: Playback degrades by dropping frames rather than stalling.
  // When steps > 1, intermediate frames are dropped to preserve real-time sync.
  if (steps > 1) {
    metrics_.dropped_frames += static_cast<std::size_t>(steps - 1);
  }

  advance_frames(steps);

  // If uncached frames should be dropped rather than stalled:
  if (frame_is_ready && drop_uncached_ && !frame_is_ready(current_frame_)) {
    ++metrics_.dropped_frames;
  } else {
    ++metrics_.displayed_frames;
  }
}

void PlaybackController::tick(double dt_seconds, const CacheBar& cache) {
  tick(dt_seconds, [&cache](int frame) { return cache.is_cached(frame); });
}

void PlaybackController::advance_frames(int steps) {
  if (steps <= 0) {
    return;
  }

  const int span = out_point_ - in_point_;
  if (span <= 0) {
    current_frame_ = in_point_;
    notify_frame(current_frame_);
    return;
  }

  switch (mode_) {
    case PlaybackMode::kOnce: {
      if (direction_ == PlaybackDirection::kForward) {
        if (current_frame_ + steps >= out_point_) {
          current_frame_ = out_point_;
          state_ = PlaybackState::kPaused;
        } else {
          current_frame_ += steps;
        }
      } else {
        if (current_frame_ - steps <= in_point_) {
          current_frame_ = in_point_;
          state_ = PlaybackState::kPaused;
        } else {
          current_frame_ -= steps;
        }
      }
      break;
    }

    case PlaybackMode::kLoop: {
      const int len = span + 1;
      if (direction_ == PlaybackDirection::kForward) {
        const int offset = (current_frame_ - in_point_ + steps) % len;
        current_frame_ = in_point_ + offset;
      } else {
        int offset = (current_frame_ - in_point_ - (steps % len)) % len;
        if (offset < 0) {
          offset += len;
        }
        current_frame_ = in_point_ + offset;
      }
      break;
    }

    case PlaybackMode::kPingPong: {
      const int period = 2 * span;
      const int current_pos = (direction_ == PlaybackDirection::kForward)
                                  ? (current_frame_ - in_point_)
                                  : (period - (current_frame_ - in_point_));
      const int next_pos = (current_pos + steps) % period;

      if (next_pos <= span) {
        current_frame_ = in_point_ + next_pos;
        direction_ =
            (next_pos == span) ? PlaybackDirection::kBackward : PlaybackDirection::kForward;
      } else {
        current_frame_ = out_point_ - (next_pos - span);
        direction_ = PlaybackDirection::kBackward;
      }
      break;
    }
  }

  notify_frame(current_frame_);
}

void PlaybackController::clamp_current_frame() {
  current_frame_ = std::clamp(current_frame_, in_point_, out_point_);
  notify_frame(current_frame_);
}

void PlaybackController::notify_frame(int frame) {
  if (selection_ != nullptr) {
    selection_->select_frame(frame);
  }
  for (const auto& observer : observers_) {
    observer(frame);
  }
}

void PlaybackController::add_frame_observer(std::function<void(int frame)> observer) {
  if (observer) {
    observers_.push_back(std::move(observer));
  }
}

}  // namespace librecam
