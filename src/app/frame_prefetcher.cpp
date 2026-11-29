#include "frame_prefetcher.hpp"

#include <QMetaObject>
#include <chrono>
#include <optional>

namespace LibreCam {

FramePrefetcher::FramePrefetcher(FrameStore& store, QObject* parent)
    : QObject(parent), store_(store) {
  thread_ = std::thread([this] { run(); });
}

FramePrefetcher::~FramePrefetcher() {
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    quit_ = true;
  }
  wake_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
}

void FramePrefetcher::configure(int first, int last, Renderer renderer, int current, const std::string& look) {
  {
    // The look is changed under the same lock the worker reads its generation and renderer under, so a
    // frame in flight for the old look can never be stored for the new one. Nothing held is dropped.
    const std::lock_guard<std::mutex> lock(mutex_);
    renderer_ = std::move(renderer);
    first_ = first;
    last_ = last;
    current_ = current;
    store_.set_look(look);
  }
  wake_.notify_all();
}

void FramePrefetcher::setCurrent(int frame) {
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    current_ = frame;
  }
  wake_.notify_all();
}

void FramePrefetcher::stop() {
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    renderer_ = nullptr;
    store_.retire_in_flight();
  }
  wake_.notify_all();
  // The worker may be inside a render; taking the lock after it finishes is the wait. A render
  // runs without the lock, so acquire it through a short cycle until the worker is idle.
  std::unique_lock<std::mutex> lock(mutex_);
  idle_.wait(lock, [this] { return !working_; });
}

void FramePrefetcher::run() {
  std::unique_lock<std::mutex> lock(mutex_);
  while (!quit_) {
    std::optional<int> wanted;
    if (renderer_ && last_ >= first_) {
      wanted = store_.next_wanted(current_, first_, last_);
    }
    if (!wanted.has_value()) {
      if (working_) {
        QMetaObject::invokeMethod(this, [this] { emit idle(); }, Qt::QueuedConnection);
      }
      working_ = false;
      idle_.notify_all();
      wake_.wait(lock);
      continue;
    }
    const std::uint64_t generation = store_.generation();
    const Renderer renderer = renderer_;
    const int current = current_;
    working_ = true;
    lock.unlock();
    const std::shared_ptr<const DisplayFrame> image = renderer(*wanted);
    lock.lock();
    if (image == nullptr) {
      // A frame that cannot be read is not retried in a tight loop; wait for the playhead to move.
      working_ = false;
      idle_.notify_all();
      wake_.wait_for(lock, std::chrono::seconds(1));
      continue;
    }
    if (store_.put(*wanted, generation, image, current)) {
      const int frame = *wanted;
      QMetaObject::invokeMethod(this, [this, frame] { emit frameReady(frame); },
                                Qt::QueuedConnection);
    }
  }
  working_ = false;
  idle_.notify_all();
}

bool FramePrefetcher::active() {
  const std::lock_guard<std::mutex> lock(mutex_);
  return working_;
}

}  // namespace LibreCam
