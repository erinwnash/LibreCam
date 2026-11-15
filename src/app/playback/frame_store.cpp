#include "playback/frame_store.hpp"

#include <algorithm>
#include <cstdlib>

#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace LibreCam {

std::uint64_t default_frame_budget() {
  constexpr std::uint64_t kGiB = std::uint64_t{1} << 30;
  return std::max(physical_memory_bytes() / 2, 2 * kGiB);
}

std::uint64_t physical_memory_bytes() {
  constexpr std::uint64_t kGiB = std::uint64_t{1} << 30;
  std::uint64_t physical = 8 * kGiB;  // assumed when the system will not say
#ifdef _WIN32
  MEMORYSTATUSEX status = {};
  status.dwLength = sizeof(status);
  if (GlobalMemoryStatusEx(&status) != 0) {
    physical = status.ullTotalPhys;
  }
#else
  const long pages = sysconf(_SC_PHYS_PAGES);
  const long page_size = sysconf(_SC_PAGE_SIZE);
  if (pages > 0 && page_size > 0) {
    physical = static_cast<std::uint64_t>(pages) * static_cast<std::uint64_t>(page_size);
  }
#endif
  return physical;
}

namespace {

std::uint64_t size_of(const DisplayFrame& f) {
  return static_cast<std::uint64_t>(f.rgba.size());
}

}  // namespace

FrameStore::FrameStore(std::uint64_t budget_bytes) : budget_(budget_bytes) {}

void FrameStore::set_budget(std::uint64_t budget_bytes, int current) {
  const std::lock_guard<std::mutex> lock(mutex_);
  budget_ = budget_bytes;
  evict_locked(current);
}

std::uint64_t FrameStore::budget() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return budget_;
}

std::uint64_t FrameStore::invalidate() {
  const std::lock_guard<std::mutex> lock(mutex_);
  frames_.clear();
  bytes_ = 0;
  return ++generation_;
}

std::uint64_t FrameStore::generation() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return generation_;
}

std::shared_ptr<const DisplayFrame> FrameStore::get(int frame) const {
  const std::lock_guard<std::mutex> lock(mutex_);
  const auto it = frames_.find(frame);
  return it == frames_.end() ? nullptr : it->second;
}

bool FrameStore::has(int frame) const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return frames_.count(frame) != 0;
}

bool FrameStore::put(int frame, std::uint64_t generation, std::shared_ptr<const DisplayFrame> image,
                     int current) {
  if (image == nullptr) {
    return false;
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  if (generation != generation_) {
    return false;
  }
  if (const auto old = frames_.find(frame); old != frames_.end()) {
    bytes_ -= size_of(*old->second);
    frames_.erase(old);
  }
  bytes_ += size_of(*image);
  frames_[frame] = std::move(image);
  evict_locked(current);
  return frames_.count(frame) != 0;
}

void FrameStore::evict_locked(int current) {
  while (bytes_ > budget_ && !frames_.empty()) {
    // The frame farthest from the playhead; the one behind loses a tie so playback keeps its lead.
    auto farthest = frames_.begin();
    long long worst = -1;
    for (auto it = frames_.begin(); it != frames_.end(); ++it) {
      const long long d = std::llabs(static_cast<long long>(it->first) - current) * 2 +
                          (it->first < current ? 1 : 0);
      if (d > worst) {
        worst = d;
        farthest = it;
      }
    }
    bytes_ -= size_of(*farthest->second);
    frames_.erase(farthest);
  }
}

std::size_t FrameStore::capacity_frames_locked(std::size_t window_hint) const {
  if (frames_.empty()) {
    return window_hint;
  }
  const std::uint64_t average = bytes_ / frames_.size();
  return average == 0 ? window_hint : static_cast<std::size_t>(budget_ / average);
}

std::optional<int> FrameStore::next_wanted(int current, int first, int last,
                                           std::size_t window_hint) const {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (last < first) {
    return std::nullopt;
  }
  current = std::clamp(current, first, last);
  const std::size_t capacity = capacity_frames_locked(window_hint);
  if (capacity == 0) {
    return std::nullopt;
  }
  const int ahead = static_cast<int>(std::max<std::size_t>(1, capacity * 3 / 4));
  const int behind = static_cast<int>(capacity) - ahead;
  const int window_last = std::min<long long>(last, static_cast<long long>(current) + ahead - 1);
  for (int f = current; f <= window_last; ++f) {
    if (frames_.count(f) == 0) {
      return f;
    }
  }
  const int window_first = std::max<long long>(first, static_cast<long long>(current) - behind);
  for (int f = current - 1; f >= window_first; --f) {
    if (frames_.count(f) == 0) {
      return f;
    }
  }
  return std::nullopt;
}

std::size_t FrameStore::held() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return frames_.size();
}

std::uint64_t FrameStore::bytes() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return bytes_;
}

std::vector<int> FrameStore::held_frames() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  std::vector<int> out;
  out.reserve(frames_.size());
  for (const auto& entry : frames_) {
    out.push_back(entry.first);
  }
  return out;
}

}  // namespace LibreCam
