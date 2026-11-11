#include "librecam/gpu/scheduler.hpp"

#include <algorithm>
#include <condition_variable>
#include <deque>
#include <limits>
#include <mutex>
#include <thread>
#include <utility>

#include "librecam/gpu/zncc_batch.hpp"

namespace librecam::gpu {

namespace {

using FramePtr = std::shared_ptr<const track::GrayImage>;

// A bounded hand-off between the loader and the tracker. push blocks while full; both ends give
// up when the queue is closed or the token is stopped.
class FrameQueue {
 public:
  explicit FrameQueue(std::size_t capacity) : capacity_(capacity) {}

  bool push(std::pair<int, FramePtr> item, std::stop_token stop) {
    std::unique_lock lock(mutex_);
    not_full_.wait(lock, stop, [&] { return closed_ || items_.size() < capacity_; });
    if (closed_ || stop.stop_requested()) {
      return false;
    }
    items_.push_back(std::move(item));
    peak_ = std::max(peak_, items_.size());
    not_empty_.notify_one();
    return true;
  }

  // False when the queue is closed and drained, or the token was stopped.
  bool pop(std::pair<int, FramePtr>& out, std::stop_token stop) {
    std::unique_lock lock(mutex_);
    not_empty_.wait(lock, stop, [&] { return closed_ || !items_.empty(); });
    if (items_.empty()) {
      return false;
    }
    out = std::move(items_.front());
    items_.pop_front();
    not_full_.notify_one();
    return true;
  }

  void close() {
    {
      const std::scoped_lock lock(mutex_);
      closed_ = true;
    }
    not_full_.notify_all();
    not_empty_.notify_all();
  }

  std::size_t peak() {
    const std::scoped_lock lock(mutex_);
    return peak_;
  }

 private:
  std::mutex mutex_;
  std::condition_variable_any not_full_;
  std::condition_variable_any not_empty_;
  std::deque<std::pair<int, FramePtr>> items_;
  std::size_t capacity_;
  std::size_t peak_ = 0;
  bool closed_ = false;
};

struct Active {
  std::size_t index;
  Vec2 previous;
  Vec2 velocity;
};

}  // namespace

Result<SchedulerResult> BatchScheduler::run(const std::vector<Vec2>& starts,
                                            const FrameProvider& provider,
                                            const SchedulerOptions& options, std::stop_token stop) {
  if (!provider || options.queue_depth < 1) {
    return Error{"scheduler: a frame provider and a queue depth of at least 1 are required"};
  }
  const int step = options.last_frame >= options.first_frame ? 1 : -1;
  SchedulerResult result;
  result.tracks.resize(starts.size());

  const std::optional<track::GrayImage> first = provider(options.first_frame);
  if (!first) {
    return Error{"scheduler: the provider has no frame " + std::to_string(options.first_frame)};
  }
  const FramePtr reference = std::make_shared<const track::GrayImage>(*first);

  // Trackers whose pattern is usable start; the others stay empty, as in track_sequence.
  std::vector<Active> active;
  const int hw = options.matcher.pattern_half_width;
  const int hh = options.matcher.pattern_half_height;
  for (std::size_t i = 0; i < starts.size(); ++i) {
    std::vector<float> pattern;
    if (!track::normalised_zncc_pattern(*reference, starts[i], hw, hh, pattern)) {
      continue;
    }
    track::SequenceFrame head;
    head.frame = options.first_frame;
    head.found = true;
    head.position = starts[i];
    head.score = 1.0;
    head.forward_backward_px = 0.0;
    result.tracks[i].push_back(head);
    active.push_back(Active{i, starts[i], Vec2::Zero()});
  }

  FrameQueue queue(static_cast<std::size_t>(options.queue_depth));
  std::stop_source internal;
  std::jthread loader([&](std::stop_token token) {
    for (int f = options.first_frame + step; f != options.last_frame + step; f += step) {
      if (token.stop_requested()) {
        break;
      }
      std::optional<track::GrayImage> image = provider(f);
      if (!image) {
        break;
      }
      if (!queue.push({f, std::make_shared<const track::GrayImage>(std::move(*image))}, token)) {
        break;
      }
    }
    queue.close();
  });
  const auto shutdown = [&] {
    loader.request_stop();
    queue.close();
  };

  std::pair<int, FramePtr> item;
  FramePtr previous_frame = reference;
  while (!active.empty()) {
    if (stop.stop_requested()) {
      result.cancelled = true;
      break;
    }
    if (!queue.pop(item, stop)) {
      result.cancelled = stop.stop_requested();
      break;
    }
    const int f = item.first;
    const track::GrayImage& frame = *item.second;

    std::vector<ZnccQuery> queries;
    queries.reserve(active.size());
    for (const Active& a : active) {
      queries.push_back(ZnccQuery{starts[a.index], a.previous + a.velocity, options.matcher});
    }
    const std::vector<track::ZnccMatch> matches =
        match_zncc_batch(device_, *reference, frame, queries);

    // Results of this frame, then the trackers that survive it.
    std::vector<track::SequenceFrame> frames(active.size());
    std::vector<std::size_t> lost;
    std::vector<std::size_t> back;  // Positions in `active` needing a way-back match.
    for (std::size_t k = 0; k < active.size(); ++k) {
      track::SequenceFrame& s = frames[k];
      s.frame = f;
      s.score = matches[k].score;
      if (!matches[k].found) {
        lost.push_back(k);
        continue;
      }
      s.found = true;
      s.position = matches[k].position;
      if (!matches[k].refined) {
        s.found = false;  // A whole-pixel position is not a measurement worth keeping.
        lost.push_back(k);
        continue;
      }
      if (options.forward_backward) {
        back.push_back(k);
      }
    }
    if (!back.empty()) {
      std::vector<ZnccQuery> back_queries;
      back_queries.reserve(back.size());
      for (const std::size_t k : back) {
        back_queries.push_back(ZnccQuery{frames[k].position,
                                         frames[k].position - active[k].velocity, options.matcher});
      }
      const std::vector<track::ZnccMatch> returned =
          match_zncc_batch(device_, frame, *previous_frame, back_queries);
      for (std::size_t b = 0; b < back.size(); ++b) {
        const std::size_t k = back[b];
        frames[k].forward_backward_px = returned[b].found
                                            ? (returned[b].position - active[k].previous).norm()
                                            : std::numeric_limits<double>::infinity();
      }
    }

    std::vector<Active> next;
    for (std::size_t k = 0; k < active.size(); ++k) {
      result.tracks[active[k].index].push_back(frames[k]);
      if (frames[k].found) {
        Active a = active[k];
        a.velocity = frames[k].position - a.previous;
        a.previous = frames[k].position;
        next.push_back(a);
      }
    }
    active = std::move(next);
    previous_frame = item.second;
    ++result.frames_processed;
    if (options.progress) {
      options.progress(f, static_cast<int>(active.size()));
    }
    if (f == options.last_frame) {
      break;
    }
  }
  shutdown();
  loader.join();
  result.peak_queue_depth = static_cast<int>(queue.peak());
  return result;
}

}  // namespace librecam::gpu
