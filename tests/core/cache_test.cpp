#include "librecam/cache.hpp"

#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <thread>
#include <vector>

using namespace librecam;

namespace {

std::filesystem::path fresh_dir(const std::string& name) {
  const std::filesystem::path dir =
      std::filesystem::temp_directory_path() / "librecam_cache_test" / name;
  std::filesystem::remove_all(dir);
  return dir;
}

ProxyImage gradient(int w, int h, float offset = 0.0F) {
  ProxyImage image;
  image.width = w;
  image.height = h;
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      image.pixels.push_back(offset + (0.013F * static_cast<float>(x)) +
                             (0.0071F * static_cast<float>(y * y)));
    }
  }
  return image;
}

bool same_bits(const ProxyImage& a, const ProxyImage& b) {
  return a.width == b.width && a.height == b.height && a.pixels.size() == b.pixels.size() &&
         std::memcmp(a.pixels.data(), b.pixels.data(), a.pixels.size() * sizeof(float)) == 0;
}

CacheKey key(const std::string& source = "abc", int level = 0) {
  return CacheKey{.source_hash = source, .proxy = "{}", .colour = "ocio 2.6", .level = level};
}

}  // namespace

TEST_CASE("cache: pyramid halves each level and keeps the mean", "[cache]") {
  const ProxyImage image = gradient(37, 20);
  const std::vector<ProxyImage> levels = build_pyramid(image, 4);
  REQUIRE(levels.size() == 4);
  CHECK(levels[1].width == 19);
  CHECK(levels[1].height == 10);
  CHECK(levels[2].width == 10);
  CHECK(levels[3].height == 3);
  CHECK(same_bits(levels[0], image));
  const auto mean = [](const ProxyImage& p) {
    double sum = 0.0;
    for (const float v : p.pixels) {
      sum += v;
    }
    return sum / static_cast<double>(p.pixels.size());
  };
  CHECK(std::abs(mean(levels[1]) - mean(image)) < 0.02);  // The odd column repeats, so not exact.
  CHECK(build_pyramid(gradient(2, 2), 10).size() == 2);   // Stops at one pixel.
  CHECK(build_pyramid(image, 0).size() == 1);
}

TEST_CASE("cache: every part of the key changes the entry", "[cache]") {
  const std::string base = key().digest();
  CHECK(base == key().digest());
  CHECK(base.size() == 64);
  CHECK(key("abd").digest() != base);
  CHECK(key("abc", 1).digest() != base);
  CacheKey proxy = key();
  proxy.proxy = "{\"mix\":\"red\"}";
  CacheKey colour = key();
  colour.colour = "ocio 2.7";
  CHECK(proxy.digest() != base);
  CHECK(colour.digest() != base);
  CacheKey shifted = key();  // The same text split differently is a different key.
  shifted.proxy = "{}|";
  shifted.colour = "ocio 2.6";
  CHECK(shifted.digest() !=
        CacheKey{.source_hash = "abc", .proxy = "{}", .colour = "|ocio 2.6"}.digest());
}

TEST_CASE("cache: a hit equals the recomputed image bit for bit", "[cache]") {
  auto opened = DiskCache::open(fresh_dir("hit"), 1048576U);
  REQUIRE(opened.ok());
  DiskCache& cache = *opened.value();
  int made = 0;
  const auto make = [&]() -> Result<ProxyImage> {
    ++made;
    return gradient(33, 21, 0.25F);
  };
  const auto first = cache.get_or_make(key(), make);
  const auto second = cache.get_or_make(key(), make);
  REQUIRE(first.ok());
  REQUIRE(second.ok());
  CHECK(made == 1);
  CHECK(same_bits(first.value(), second.value()));
  CHECK(same_bits(second.value(), gradient(33, 21, 0.25F)));
  CHECK(cache.stats().hits == 1);
  CHECK(cache.stats().misses == 1);

  // A different key recomputes; a new cache over the same directory still hits.
  CHECK(cache.get_or_make(key("other"), make).ok());
  CHECK(made == 2);
  auto again = DiskCache::open(
      std::filesystem::temp_directory_path() / "librecam_cache_test" / "hit", 1048576U);
  REQUIRE(again.ok());
  CHECK(again.value()->stats().entries == 2);
  CHECK(again.value()->get(key()).has_value());
}

TEST_CASE("cache: eviction keeps the size budget and drops the least recently used", "[cache]") {
  const ProxyImage image = gradient(16, 16);  // 1056 bytes on disk.
  const std::uint64_t one = 16 + (16 * 16 * 4);
  auto opened = DiskCache::open(fresh_dir("evict"), (3 * one) + 10);
  REQUIRE(opened.ok());
  DiskCache& cache = *opened.value();
  REQUIRE(cache.put(key("a"), image).ok());
  REQUIRE(cache.put(key("b"), image).ok());
  REQUIRE(cache.put(key("c"), image).ok());
  CHECK(cache.get(key("a")).has_value());  // "a" is now the most recently used.
  REQUIRE(cache.put(key("d"), image).ok());
  CHECK(cache.stats().entries == 3);
  CHECK(cache.stats().bytes <= (3 * one) + 10);
  CHECK(cache.stats().evictions == 1);
  CHECK_FALSE(cache.get(key("b")).has_value());  // The least recently used went.
  CHECK(cache.get(key("a")).has_value());
  CHECK(cache.get(key("d")).has_value());

  // Nothing is kept with a zero budget, and an oversized image is not stored.
  auto none = DiskCache::open(fresh_dir("zero"), 0);
  REQUIRE(none.ok());
  CHECK(none.value()->put(key(), image).ok());
  CHECK(none.value()->stats().entries == 0);
  auto small = DiskCache::open(fresh_dir("small"), one - 1);
  REQUIRE(small.ok());
  CHECK(small.value()->put(key(), image).ok());
  CHECK(small.value()->stats().entries == 0);
}

TEST_CASE("cache: a damaged entry is a miss and is recomputed", "[cache]") {
  const std::filesystem::path dir = fresh_dir("damaged");
  auto opened = DiskCache::open(dir, 1048576U);
  REQUIRE(opened.ok());
  DiskCache& cache = *opened.value();
  REQUIRE(cache.put(key(), gradient(8, 8)).ok());
  const std::filesystem::path file = dir / (key().digest() + ".lcpx");
  std::filesystem::resize_file(file, std::filesystem::file_size(file) - 5);
  CHECK_FALSE(cache.get(key()).has_value());
  CHECK_FALSE(std::filesystem::exists(file));
  CHECK(cache.get_or_make(key(), []() -> Result<ProxyImage> { return gradient(8, 8); }).ok());
  CHECK(cache.get(key()).has_value());
}

TEST_CASE("cache: concurrent readers and writers agree", "[cache]") {
  auto opened = DiskCache::open(fresh_dir("threads"), 1048576U);
  REQUIRE(opened.ok());
  DiskCache& cache = *opened.value();
  std::atomic<int> wrong{0};
  std::vector<std::thread> threads;
  for (int t = 0; t < 8; ++t) {
    threads.emplace_back([&, t] {
      for (int i = 0; i < 20; ++i) {
        const int which = (t + i) % 5;
        const auto result =
            cache.get_or_make(key("s" + std::to_string(which)), [which]() -> Result<ProxyImage> {
              return gradient(24, 24, static_cast<float>(which));
            });
        if (!result.ok() ||
            !same_bits(result.value(), gradient(24, 24, static_cast<float>(which)))) {
          ++wrong;
        }
      }
    });
  }
  for (std::thread& thread : threads) {
    thread.join();
  }
  CHECK(wrong == 0);
  CHECK(cache.stats().entries == 5);
}

TEST_CASE("cache: file hash is stable and sensitive to content", "[cache]") {
  const std::filesystem::path dir = fresh_dir("hash");
  std::filesystem::create_directories(dir);
  std::ofstream(dir / "a") << "hello";
  std::ofstream(dir / "b") << "hellp";
  const auto a = hash_file(dir / "a");
  const auto b = hash_file(dir / "b");
  REQUIRE(a.ok());
  REQUIRE(b.ok());
  CHECK(a.value() == "2cf24dba5fb0a30e26e83b2ac5b9e29e1b161e5c1fa7425e73043362938b9824");
  CHECK(a.value() != b.value());
  CHECK_FALSE(hash_file(dir / "none").ok());
}
