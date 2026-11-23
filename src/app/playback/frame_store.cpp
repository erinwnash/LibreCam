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
  evict_overlay_locked(current, primary_bytes_);
}

std::uint64_t FrameStore::budget() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return budget_;
}

bool FrameStore::primary_active_locked() const {
  return !primary_look_.has_value() || *primary_look_ == look_;
}

std::uint64_t FrameStore::set_look(const std::string& look) {
  const std::lock_guard<std::mutex> lock(mutex_);
  look_ = look;
  look_set_ = true;
  if (!primary_active_locked() && overlay_look_ != look) {
    overlay_.clear();  // another look than the one on top: its frames are of no use now
    overlay_bytes_ = 0;
    overlay_look_ = look;
  }
  return ++generation_;
}

std::uint64_t FrameStore::clear() {
  const std::lock_guard<std::mutex> lock(mutex_);
  primary_.clear();
  primary_bytes_ = 0;
  primary_look_.reset();
  overlay_.clear();
  overlay_bytes_ = 0;
  overlay_look_.clear();
  return ++generation_;
}

std::uint64_t FrameStore::retire_in_flight() {
  const std::lock_guard<std::mutex> lock(mutex_);
  return ++generation_;
}

std::uint64_t FrameStore::generation() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return generation_;
}

std::shared_ptr<const DisplayFrame> FrameStore::get(int frame) const {
  const std::lock_guard<std::mutex> lock(mutex_);
  const Frames& frames = primary_active_locked() ? primary_ : overlay_;
  const auto it = frames.find(frame);
  return it == frames.end() ? nullptr : it->second;
}

bool FrameStore::has(int frame) const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return (primary_active_locked() ? primary_ : overlay_).count(frame) != 0;
}

bool FrameStore::put(int frame, std::uint64_t generation, std::shared_ptr<const DisplayFrame> image,
                     int current) {
  if (image == nullptr) {
    return false;
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  if (generation != generation_ || !look_set_) {
    return false;  // before any look is set nothing is kept: it would claim the primary layer for no look
  }
  const std::uint64_t size = size_of(*image);
  if (primary_active_locked()) {
    const auto old = primary_.find(frame);
    const std::uint64_t without = primary_bytes_ - (old != primary_.end() ? size_of(*old->second) : 0);
    // Other looks make way for a primary frame; primary frames never do.
    evict_overlay_locked(current, without + size);
    if (without + size + overlay_bytes_ > budget_) {
      return false;  // full: the primary layer takes no more, and drops nothing to make room
    }
    if (old != primary_.end()) {
      primary_.erase(old);
    }
    primary_bytes_ = without + size;
    primary_[frame] = std::move(image);
    if (!primary_look_.has_value()) {
      primary_look_ = look_;
    }
    return true;
  }
  if (const auto old = overlay_.find(frame); old != overlay_.end()) {
    overlay_bytes_ -= size_of(*old->second);
    overlay_.erase(old);
  }
  overlay_bytes_ += size;
  overlay_[frame] = std::move(image);
  evict_overlay_locked(current, primary_bytes_);
  return overlay_.count(frame) != 0;
}

void FrameStore::evict_overlay_locked(int current, std::uint64_t primary_bytes) {
  while (primary_bytes + overlay_bytes_ > budget_ && !overlay_.empty()) {
    // The frame farthest from the playhead; the one behind loses a tie so playback keeps its lead.
    auto farthest = overlay_.begin();
    long long worst = -1;
    for (auto it = overlay_.begin(); it != overlay_.end(); ++it) {
      const long long d = std::llabs(static_cast<long long>(it->first) - current) * 2 +
                          (it->first < current ? 1 : 0);
      if (d > worst) {
        worst = d;
        farthest = it;
      }
    }
    overlay_bytes_ -= size_of(*farthest->second);
    overlay_.erase(farthest);
  }
}

std::uint64_t FrameStore::average_frame_locked() const {
  if (!primary_.empty()) {
    return primary_bytes_ / primary_.size();
  }
  if (!overlay_.empty()) {
    return overlay_bytes_ / overlay_.size();
  }
  return 0;
}

std::optional<int> FrameStore::next_wanted(int current, int first, int last,
                                           std::size_t window_hint) const {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (last < first) {
    return std::nullopt;
  }
  current = std::clamp(current, first, last);
  const bool primary = primary_active_locked();
  const Frames& frames = primary ? primary_ : overlay_;
  const std::uint64_t average = average_frame_locked();
  std::size_t capacity = window_hint;
  if (average > 0) {
    // What the look in use may hold: the primary layer all the budget (other looks make way), another
    // look what the primary leaves.
    const std::uint64_t room = budget_ > primary_bytes_ ? budget_ - primary_bytes_ : 0;
    if (primary) {
      if (room < average) {
        return std::nullopt;  // full: the primary layer takes no more
      }
      capacity = primary_.size() + static_cast<std::size_t>(room / average);
    } else {
      capacity = static_cast<std::size_t>(room / average);
    }
  }
  if (capacity == 0) {
    return std::nullopt;
  }
  const int ahead = static_cast<int>(std::max<std::size_t>(1, capacity * 3 / 4));
  const int behind = static_cast<int>(capacity) - ahead;
  const int window_last = std::min<long long>(last, static_cast<long long>(current) + ahead - 1);
  for (int f = current; f <= window_last; ++f) {
    if (frames.count(f) == 0) {
      return f;
    }
  }
  const int window_first = std::max<long long>(first, static_cast<long long>(current) - behind);
  for (int f = current - 1; f >= window_first; --f) {
    if (frames.count(f) == 0) {
      return f;
    }
  }
  return std::nullopt;
}

std::size_t FrameStore::held() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return (primary_active_locked() ? primary_ : overlay_).size();
}

bool FrameStore::primary_in_use() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return primary_active_locked();
}

std::size_t FrameStore::primary_held() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return primary_.size();
}

std::uint64_t FrameStore::bytes() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return primary_bytes_ + overlay_bytes_;
}

std::vector<int> FrameStore::held_frames() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  const Frames& frames = primary_active_locked() ? primary_ : overlay_;
  std::vector<int> out;
  out.reserve(frames.size());
  for (const auto& entry : frames) {
    out.push_back(entry.first);
  }
  return out;
}

}  // namespace LibreCam
