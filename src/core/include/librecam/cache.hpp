#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/proxy.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// Half-size copy: each pixel is the mean of a 2 x 2 block (an odd last row or column repeats).
/// Sizes round up, never below one pixel.
[[nodiscard]] ProxyImage downsample_half(const ProxyImage& image);

/// `levels` images, level 0 the input and each next one half the size of the one before; stops
/// early when an image is one pixel. At least one level is always returned.
[[nodiscard]] std::vector<ProxyImage> build_pyramid(const ProxyImage& image, int levels);

/// SHA-256 of a file's bytes as lower case hex.
[[nodiscard]] Result<std::string> hash_file(const std::filesystem::path& path);

/// What a cached proxy depends on. Any change in any part is a different entry, so a changed
/// source, proxy definition or colour configuration never serves stale pixels.
struct CacheKey {
  std::string source_hash;  ///< `hash_file` of the source image.
  std::string proxy;        ///< `ProxySpec::cache_key()`.
  std::string colour;       ///< Identifies the colour configuration in use (name and version).
  int level = 0;            ///< Pyramid level.

  /// Lower case hex SHA-256 of the four parts, which is also the entry's file name.
  [[nodiscard]] std::string digest() const;
};

struct CacheStats {
  std::size_t hits = 0;
  std::size_t misses = 0;
  std::size_t evictions = 0;
  std::uint64_t bytes = 0;  ///< Held on disk now.
  std::size_t entries = 0;
};

/// Proxy images stored one file each in a directory, kept under a size budget by dropping the
/// least recently used first. Safe to use from several threads; entries are written to a
/// temporary name and renamed, so a reader (or another process) never sees a partial file.
class DiskCache {
 public:
  /// Creates `directory` if needed and adopts entries already in it, oldest first. A budget of 0
  /// keeps nothing.
  [[nodiscard]] static Result<std::unique_ptr<DiskCache>> open(
      const std::filesystem::path& directory, std::uint64_t budget_bytes);

  DiskCache(const DiskCache&) = delete;
  DiskCache& operator=(const DiskCache&) = delete;

  /// The stored image, or nothing on a miss. A damaged entry is a miss and is removed.
  [[nodiscard]] std::optional<ProxyImage> get(const CacheKey& key);

  /// Stores an image, then drops least recently used entries until the budget holds. An image
  /// larger than the whole budget is not kept.
  [[nodiscard]] Status put(const CacheKey& key, const ProxyImage& image);

  /// `get`, and on a miss `make` followed by `put`. Two threads missing at once may both make;
  /// the results are identical so the second write is harmless.
  [[nodiscard]] Result<ProxyImage> get_or_make(const CacheKey& key,
                                               const std::function<Result<ProxyImage>()>& make);

  [[nodiscard]] CacheStats stats() const;

 private:
  struct Entry {
    std::uint64_t bytes = 0;
    std::uint64_t used = 0;  ///< Larger is more recent.
  };

  DiskCache(std::filesystem::path directory, std::uint64_t budget_bytes)
      : directory_(std::move(directory)), budget_(budget_bytes) {}

  [[nodiscard]] std::filesystem::path path_of(const std::string& digest) const;
  void evict_locked();

  std::filesystem::path directory_;
  std::uint64_t budget_;
  mutable std::mutex mutex_;
  std::map<std::string, Entry> entries_;
  std::uint64_t clock_ = 0;
  std::uint64_t bytes_ = 0;
  CacheStats stats_;
};

}  // namespace librecam
