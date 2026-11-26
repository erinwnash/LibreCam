#include "playback/undistort_cache.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <thread>

namespace LibreCam {

UndistortCache::UndistortCache(std::uint64_t budget_bytes) : budget_(budget_bytes) {}

bool UndistortCache::prepare(const std::string& key, int plate_width, int plate_height, int out_width,
                             int out_height, const DistortFn& distort, int left, int top, int right, int bottom) {
  std::lock_guard lock(mutex_);
  const bool same_margins =
      margins_[0] == left && margins_[1] == top && margins_[2] == right && margins_[3] == bottom;
  if (!grid_.empty() && key == key_ && plate_width == plate_w_ && plate_height == plate_h_ && out_width == out_w_ &&
      out_height == out_h_ && same_margins) {
    return false;
  }
  margins_[0] = left;
  margins_[1] = top;
  margins_[2] = right;
  margins_[3] = bottom;
  frames_.clear();
  bytes_ = 0;
  grid_.clear();
  key_ = key;
  plate_w_ = plate_width;
  plate_h_ = plate_height;
  out_w_ = out_width;
  out_h_ = out_height;
  if (plate_width <= 0 || plate_height <= 0 || out_width <= 0 || out_height <= 0 || !distort) {
    return true;
  }
  grid_w_ = (out_width - 1) / kGridStep + 2;  // a node at or past the last pixel on each side
  grid_h_ = (out_height - 1) / kGridStep + 2;
  grid_.assign(static_cast<std::size_t>(grid_w_) * grid_h_ * 2, std::numeric_limits<float>::quiet_NaN());
  // The output covers the plate and its margins: plate pixel-index units per output pixel.
  const double sx = static_cast<double>(plate_width + left + right) / out_width;
  const double sy = static_cast<double>(plate_height + top + bottom) / out_height;
  for (int gy = 0; gy < grid_h_; ++gy) {
    for (int gx = 0; gx < grid_w_; ++gx) {
      // The output pixel's centre on the (undistorted) plate, pixel-index units; negative in the left margin.
      const double u = (gx * kGridStep + 0.5) * sx - 0.5 - left;
      const double v = (gy * kGridStep + 0.5) * sy - 0.5 - top;
      double px = 0.0;
      double py = 0.0;
      if (distort(u, v, px, py) && std::isfinite(px) && std::isfinite(py)) {
        const std::size_t at = (static_cast<std::size_t>(gy) * grid_w_ + gx) * 2;
        grid_[at] = static_cast<float>(px);
        grid_[at + 1] = static_cast<float>(py);
      }
    }
  }
  return true;
}

bool UndistortCache::ready() const {
  std::lock_guard lock(mutex_);
  return !grid_.empty();
}

std::shared_ptr<const DisplayFrame> UndistortCache::get(int frame) const {
  std::lock_guard lock(mutex_);
  const auto it = frames_.find(frame);
  return it == frames_.end() ? nullptr : it->second;
}

std::shared_ptr<const DisplayFrame> UndistortCache::make(int frame, const unsigned char* source, int source_width,
                                                         int source_height, int source_stride, int current,
                                                         bool keep) {
  std::vector<float> grid;
  std::string key;
  int out_w = 0;
  int out_h = 0;
  int grid_w = 0;
  int plate_w = 0;
  int plate_h = 0;
  {
    std::lock_guard lock(mutex_);
    if (grid_.empty() || source == nullptr || source_width <= 0 || source_height <= 0) {
      return nullptr;
    }
    grid = grid_;  // the warp runs unlocked; a new map meanwhile is caught by the key below
    key = key_;
    out_w = out_w_;
    out_h = out_h_;
    grid_w = grid_w_;
    plate_w = plate_w_;
    plate_h = plate_h_;
  }
  auto out = std::make_shared<DisplayFrame>();
  out->width = out_w;
  out->height = out_h;
  out->rgba.assign(static_cast<std::size_t>(out_w) * out_h * 4, 0);
  // Plate pixel-index units to source pixel-index units (the source can be a smaller proxy of the plate).
  const double kx = static_cast<double>(source_width) / plate_w;
  const double ky = static_cast<double>(source_height) / plate_h;
  const auto rows = [&](int first, int last) {
    for (int y = first; y < last; ++y) {
      const int gy = y / kGridStep;
      const double fy = static_cast<double>(y - gy * kGridStep) / kGridStep;
      unsigned char* row = out->rgba.data() + static_cast<std::size_t>(y) * out_w * 4;
      for (int x = 0; x < out_w; ++x) {
        const int gx = x / kGridStep;
        const double fx = static_cast<double>(x - gx * kGridStep) / kGridStep;
        const std::size_t n00 = (static_cast<std::size_t>(gy) * grid_w + gx) * 2;
        const std::size_t n10 = n00 + 2;
        const std::size_t n01 = n00 + static_cast<std::size_t>(grid_w) * 2;
        const std::size_t n11 = n01 + 2;
        if (std::isnan(grid[n00]) || std::isnan(grid[n10]) || std::isnan(grid[n01]) || std::isnan(grid[n11])) {
          continue;
        }
        const double px = (1 - fy) * ((1 - fx) * grid[n00] + fx * grid[n10]) + fy * ((1 - fx) * grid[n01] + fx * grid[n11]);
        const double py = (1 - fy) * ((1 - fx) * grid[n00 + 1] + fx * grid[n10 + 1]) +
                          fy * ((1 - fx) * grid[n01 + 1] + fx * grid[n11 + 1]);
        const double sx = (px + 0.5) * kx - 0.5;
        const double sy = (py + 0.5) * ky - 0.5;
        if (!(sx >= -0.5 && sy >= -0.5 && sx <= source_width - 0.5 && sy <= source_height - 0.5)) {
          continue;  // nothing behind it on the plate
        }
        const int x0 = std::clamp(static_cast<int>(std::floor(sx)), 0, source_width - 1);
        const int y0 = std::clamp(static_cast<int>(std::floor(sy)), 0, source_height - 1);
        const int x1 = std::min(x0 + 1, source_width - 1);
        const int y1 = std::min(y0 + 1, source_height - 1);
        const double ax = std::clamp(sx - x0, 0.0, 1.0);
        const double ay = std::clamp(sy - y0, 0.0, 1.0);
        const unsigned char* r0 = source + static_cast<std::size_t>(y0) * source_stride;
        const unsigned char* r1 = source + static_cast<std::size_t>(y1) * source_stride;
        for (int c = 0; c < 4; ++c) {
          const double top = (1 - ax) * r0[x0 * 4 + c] + ax * r0[x1 * 4 + c];
          const double bottom = (1 - ax) * r1[x0 * 4 + c] + ax * r1[x1 * 4 + c];
          row[x * 4 + c] = static_cast<unsigned char>(std::clamp((1 - ay) * top + ay * bottom + 0.5, 0.0, 255.0));
        }
      }
    }
  };
  const int workers = std::clamp(static_cast<int>(std::thread::hardware_concurrency()), 1, 16);
  std::vector<std::thread> pool;
  const int chunk = (out_h + workers - 1) / workers;
  for (int w = 0; w < workers; ++w) {
    const int first = w * chunk;
    const int last = std::min(out_h, first + chunk);
    if (first < last) {
      pool.emplace_back(rows, first, last);
    }
  }
  for (std::thread& t : pool) {
    t.join();
  }
  if (!keep) {
    return out;
  }
  std::lock_guard lock(mutex_);
  if (key != key_ || out_w != out_w_ || out_h != out_h_) {
    return out;  // the map changed meanwhile: shown once, not kept
  }
  if (const auto it = frames_.find(frame); it != frames_.end()) {
    bytes_ -= it->second->rgba.size();
  }
  frames_[frame] = out;
  bytes_ += out->rgba.size();
  evict_locked(current);
  return out;
}

void UndistortCache::keep(int frame, std::shared_ptr<const DisplayFrame> image, int current) {
  std::lock_guard lock(mutex_);
  if (!image || image->width != out_w_ || image->height != out_h_) {
    return;
  }
  if (const auto it = frames_.find(frame); it != frames_.end()) {
    bytes_ -= it->second->rgba.size();
  }
  bytes_ += image->rgba.size();
  frames_[frame] = std::move(image);
  evict_locked(current);
}

void UndistortCache::evict_locked(int current) {
  while (bytes_ > budget_ && frames_.size() > 1) {
    auto first = frames_.begin();
    auto last = std::prev(frames_.end());
    auto drop = std::abs(first->first - current) >= std::abs(last->first - current) ? first : last;
    bytes_ -= drop->second->rgba.size();
    frames_.erase(drop);
  }
}

void UndistortCache::clear() {
  std::lock_guard lock(mutex_);
  frames_.clear();
  bytes_ = 0;
}

std::size_t UndistortCache::held() const {
  std::lock_guard lock(mutex_);
  return frames_.size();
}

std::uint64_t UndistortCache::bytes() const {
  std::lock_guard lock(mutex_);
  return bytes_;
}

}  // namespace LibreCam
