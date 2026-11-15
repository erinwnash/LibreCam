// The display frame store: bounded by bytes, farthest-from-playhead eviction, generations.
#include "playback/frame_store.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <memory>

using LibreCam::DisplayFrame;
using LibreCam::FrameStore;

namespace {

std::shared_ptr<const DisplayFrame> frame_of(std::size_t bytes) {
  auto f = std::make_shared<DisplayFrame>();
  f->width = 1;
  f->height = 1;
  f->rgba.assign(bytes, 7);
  return f;
}

}  // namespace

TEST_CASE("frame_store: the default budget is half of memory, at least 2 GiB, and not capped",
          "[store]") {
  const std::uint64_t physical = LibreCam::physical_memory_bytes();
  const std::uint64_t budget = LibreCam::default_frame_budget();
  CHECK(physical > 0);
  CHECK(budget >= (std::uint64_t{2} << 30));
  CHECK(budget == std::max(physical / 2, std::uint64_t{2} << 30));
}

TEST_CASE("frame_store: a stored frame is read back and a stale generation is refused", "[store]") {
  FrameStore store(1000);
  const std::uint64_t gen = store.generation();
  CHECK(store.put(5, gen, frame_of(100), 5));
  REQUIRE(store.get(5) != nullptr);
  CHECK(store.get(5)->rgba.size() == 100);
  CHECK(store.get(6) == nullptr);

  const std::uint64_t next = store.invalidate();
  CHECK(next != gen);
  CHECK(store.held() == 0);
  CHECK(store.bytes() == 0);
  CHECK_FALSE(store.put(5, gen, frame_of(100), 5));  // rendered for the old look: refused
  CHECK(store.held() == 0);
  CHECK(store.put(5, next, frame_of(100), 5));
}

TEST_CASE("frame_store: over budget the frames farthest from the playhead go first", "[store]") {
  FrameStore store(300);  // three frames of 100 bytes
  const std::uint64_t gen = store.generation();
  for (const int f : {0, 1, 2, 3, 4}) {
    store.put(f, gen, frame_of(100), 2);
  }
  CHECK(store.bytes() <= 300);
  CHECK(store.held() == 3);
  CHECK(store.has(2));  // the playhead frame stays
  CHECK(store.has(1));
  CHECK(store.has(3));
  CHECK_FALSE(store.has(0));
  CHECK_FALSE(store.has(4));

  // The playhead moves on: what is behind it is dropped before what is ahead.
  store.put(5, gen, frame_of(100), 4);
  CHECK(store.has(5));
  CHECK(store.has(3));
  CHECK_FALSE(store.has(1));
}

TEST_CASE("frame_store: a frame too far from the playhead to fit is not kept", "[store]") {
  FrameStore store(200);
  const std::uint64_t gen = store.generation();
  CHECK(store.put(10, gen, frame_of(100), 10));
  CHECK(store.put(11, gen, frame_of(100), 10));
  CHECK_FALSE(store.put(90, gen, frame_of(100), 10));  // would only push out nearer frames
  CHECK(store.has(10));
  CHECK(store.has(11));
}

TEST_CASE("frame_store: the next frame wanted is ahead of the playhead, then behind it", "[store]") {
  FrameStore store(10 * 100);  // room for ten frames
  const std::uint64_t gen = store.generation();
  // Nothing held: start at the playhead.
  CHECK(store.next_wanted(20, 0, 99) == 20);
  store.put(20, gen, frame_of(100), 20);
  CHECK(store.next_wanted(20, 0, 99) == 21);
  for (int f = 21; f < 27; ++f) {
    store.put(f, gen, frame_of(100), 20);
  }
  // Seven held (20..26); three quarters of ten is 7 ahead (20..26), so the rest goes behind.
  CHECK(store.next_wanted(20, 0, 99) == 19);
  for (int f = 19; f >= 17; --f) {
    store.put(f, gen, frame_of(100), 20);
  }
  CHECK_FALSE(store.next_wanted(20, 0, 99).has_value());  // everything that fits is held
}

TEST_CASE("frame_store: the window stops at the ends of the sequence", "[store]") {
  FrameStore store(10 * 100);
  const std::uint64_t gen = store.generation();
  store.put(0, gen, frame_of(100), 0);
  store.put(1, gen, frame_of(100), 0);
  store.put(2, gen, frame_of(100), 0);
  CHECK(store.next_wanted(0, 0, 2) == std::nullopt);   // a three frame sequence is all held
  CHECK(store.next_wanted(2, 0, 4) == 3);               // last frames still missing ahead
  CHECK(store.next_wanted(5, 0, 2) == std::nullopt);   // a playhead past the end is clamped
}
