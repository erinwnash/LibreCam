#include "librecam/cache.hpp"

#include <picosha2.h>

#include <algorithm>
#include <cstring>
#include <fstream>
#include <iterator>
#include <vector>

namespace librecam {

namespace fs = std::filesystem;

namespace {

constexpr char kMagic[8] = {'L', 'C', 'P', 'X', '0', '0', '0', '1'};
constexpr std::uint64_t kHeaderBytes = sizeof(kMagic) + (2 * sizeof(std::int32_t));
constexpr const char* kExtension = ".lcpx";

Error fail(const std::string& message) {
  return Error{message};
}

std::string sha256_hex(const std::string& text) {
  return picosha2::hash256_hex_string(text.begin(), text.end());
}

std::uint64_t file_bytes(const ProxyImage& image) {
  return kHeaderBytes + (image.pixels.size() * sizeof(float));
}

}  // namespace

ProxyImage downsample_half(const ProxyImage& image) {
  ProxyImage out;
  out.width = std::max(1, (image.width + 1) / 2);
  out.height = std::max(1, (image.height + 1) / 2);
  out.pixels.resize(static_cast<std::size_t>(out.width) * static_cast<std::size_t>(out.height));
  for (int y = 0; y < out.height; ++y) {
    for (int x = 0; x < out.width; ++x) {
      const int x0 = std::min(2 * x, image.width - 1);
      const int x1 = std::min((2 * x) + 1, image.width - 1);
      const int y0 = std::min(2 * y, image.height - 1);
      const int y1 = std::min((2 * y) + 1, image.height - 1);
      const float sum = image.at(x0, y0) + image.at(x1, y0) + image.at(x0, y1) + image.at(x1, y1);
      out.pixels[(static_cast<std::size_t>(y) * static_cast<std::size_t>(out.width)) +
                 static_cast<std::size_t>(x)] = sum * 0.25F;
    }
  }
  return out;
}

std::vector<ProxyImage> build_pyramid(const ProxyImage& image, int levels) {
  std::vector<ProxyImage> out;
  out.push_back(image);
  while (static_cast<int>(out.size()) < levels && (out.back().width > 1 || out.back().height > 1)) {
    out.push_back(downsample_half(out.back()));
  }
  return out;
}

Result<std::string> hash_file(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return fail("cannot open for hashing: " + path.string());
  }
  picosha2::hash256_one_by_one hasher;
  std::vector<char> buffer(1048576U);
  while (in) {
    in.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
    hasher.process(buffer.begin(), buffer.begin() + in.gcount());
  }
  if (in.bad()) {
    return fail("failed while hashing: " + path.string());
  }
  hasher.finish();
  return picosha2::get_hash_hex_string(hasher);
}

std::string CacheKey::digest() const {
  // Each part is length-prefixed so that moving text between parts changes the digest.
  std::string joined;
  for (const std::string* part : {&source_hash, &proxy, &colour}) {
    joined += std::to_string(part->size()) + ":" + *part + "|";
  }
  joined += "level=" + std::to_string(level);
  return sha256_hex(joined);
}

fs::path DiskCache::path_of(const std::string& digest) const {
  return directory_ / (digest + kExtension);
}

Result<std::unique_ptr<DiskCache>> DiskCache::open(const fs::path& directory,
                                                   std::uint64_t budget_bytes) {
  std::error_code ec;
  fs::create_directories(directory, ec);
  if (ec) {
    return fail("cannot create cache directory " + directory.string() + ": " + ec.message());
  }
  std::unique_ptr<DiskCache> cache(new DiskCache(directory, budget_bytes));
  // Adopt what is there, least recently written first.
  std::vector<std::pair<fs::file_time_type, fs::path>> found;
  for (const fs::directory_entry& entry : fs::directory_iterator(directory, ec)) {
    if (entry.is_regular_file(ec) && entry.path().extension() == kExtension) {
      found.emplace_back(entry.last_write_time(ec), entry.path());
    }
  }
  std::sort(found.begin(), found.end());
  for (const auto& [time, path] : found) {
    const std::uint64_t bytes = fs::file_size(path, ec);
    if (!ec) {
      cache->entries_[path.stem().string()] = Entry{bytes, ++cache->clock_};
      cache->bytes_ += bytes;
    }
  }
  const std::lock_guard<std::mutex> lock(cache->mutex_);
  cache->evict_locked();
  return cache;
}

void DiskCache::evict_locked() {
  while (bytes_ > budget_ && !entries_.empty()) {
    const auto oldest = std::min_element(
        entries_.begin(), entries_.end(),
        [](const auto& a, const auto& b) { return a.second.used < b.second.used; });
    std::error_code ec;
    fs::remove(path_of(oldest->first), ec);
    bytes_ -= oldest->second.bytes;
    entries_.erase(oldest);
    ++stats_.evictions;
  }
}

std::optional<ProxyImage> DiskCache::get(const CacheKey& key) {
  const std::string digest = key.digest();
  const std::lock_guard<std::mutex> lock(mutex_);
  const fs::path path = path_of(digest);
  std::ifstream in(path, std::ios::binary);
  if (in) {
    char magic[sizeof(kMagic)] = {};
    std::int32_t size[2] = {0, 0};
    in.read(magic, sizeof(magic));
    in.read(reinterpret_cast<char*>(size), sizeof(size));
    ProxyImage image;
    // A header that claims more than the file holds is not trusted: check before allocating.
    std::error_code size_error;
    const std::uintmax_t on_disk = std::filesystem::file_size(path, size_error);
    const bool header_ok = in && std::memcmp(magic, kMagic, sizeof(kMagic)) == 0 && size[0] > 0 && size[1] > 0;
    const std::uintmax_t expected =
        header_ok ? sizeof(kMagic) + sizeof(size) +
                        static_cast<std::uintmax_t>(size[0]) * static_cast<std::uintmax_t>(size[1]) * sizeof(float)
                  : 0;
    if (header_ok && !size_error && on_disk == expected) {
      image.width = size[0];
      image.height = size[1];
      image.pixels.resize(static_cast<std::size_t>(size[0]) * static_cast<std::size_t>(size[1]));
      in.read(reinterpret_cast<char*>(image.pixels.data()),
              static_cast<std::streamsize>(image.pixels.size() * sizeof(float)));
      if (in && in.peek() == std::char_traits<char>::eof()) {
        const auto it = entries_.find(digest);
        if (it != entries_.end()) {
          it->second.used = ++clock_;
        } else {  // Written by another process since we looked.
          entries_[digest] = Entry{file_bytes(image), ++clock_};
          bytes_ += file_bytes(image);
        }
        ++stats_.hits;
        return image;
      }
    }
    in.close();
    std::error_code ec;  // Damaged or truncated: a miss, and out of the way.
    fs::remove(path, ec);
    const auto it = entries_.find(digest);
    if (it != entries_.end()) {
      bytes_ -= it->second.bytes;
      entries_.erase(it);
    }
  }
  ++stats_.misses;
  return std::nullopt;
}

Status DiskCache::put(const CacheKey& key, const ProxyImage& image) {
  if (image.width <= 0 || image.height <= 0 ||
      image.pixels.size() !=
          static_cast<std::size_t>(image.width) * static_cast<std::size_t>(image.height)) {
    return fail("cache: image has inconsistent dimensions");
  }
  const std::uint64_t bytes = file_bytes(image);
  if (bytes > budget_) {
    return ok_status();
  }
  const std::string digest = key.digest();
  const std::lock_guard<std::mutex> lock(mutex_);
  const fs::path final_path = path_of(digest);
  fs::path temp = final_path;
  temp += ".tmp" + std::to_string(++clock_);
  {
    std::ofstream out(temp, std::ios::binary | std::ios::trunc);
    if (!out) {
      return fail("cache: cannot write " + temp.string());
    }
    const std::int32_t size[2] = {image.width, image.height};
    out.write(kMagic, sizeof(kMagic));
    out.write(reinterpret_cast<const char*>(size), sizeof(size));
    out.write(reinterpret_cast<const char*>(image.pixels.data()),
              static_cast<std::streamsize>(image.pixels.size() * sizeof(float)));
    if (!out) {
      return fail("cache: failed while writing " + temp.string());
    }
  }
  std::error_code ec;
  fs::rename(temp, final_path, ec);
  if (ec) {
    fs::remove(temp, ec);
    return fail("cache: cannot replace " + final_path.string());
  }
  const auto it = entries_.find(digest);
  if (it != entries_.end()) {
    bytes_ -= it->second.bytes;
  }
  entries_[digest] = Entry{bytes, ++clock_};
  bytes_ += bytes;
  evict_locked();
  return ok_status();
}

Result<ProxyImage> DiskCache::get_or_make(const CacheKey& key,
                                          const std::function<Result<ProxyImage>()>& make) {
  if (std::optional<ProxyImage> hit = get(key)) {
    return std::move(*hit);
  }
  Result<ProxyImage> made = make();
  if (!made.ok()) {
    return made;
  }
  if (const Status stored = put(key, made.value()); !stored.ok()) {
    return stored.error();
  }
  return made;
}

CacheStats DiskCache::stats() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  CacheStats out = stats_;
  out.bytes = bytes_;
  out.entries = entries_.size();
  return out;
}

}  // namespace librecam
