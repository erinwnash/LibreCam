// The display frame store: a primary layer that is never dropped unless asked, a layer for other looks
// that rides on top in what memory is left, generations, and what to read next.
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

TEST_CASE("frame_store: a stored frame is read back and one rendered for an older look is refused", "[store]") {
  FrameStore store(1000);
  const std::uint64_t gen = store.set_look("plate");
  CHECK(store.put(5, gen, frame_of(100), 5));
  REQUIRE(store.get(5) != nullptr);
  CHECK(store.get(5)->rgba.size() == 100);
  CHECK(store.get(6) == nullptr);

  const std::uint64_t next = store.set_look("brighter");
  CHECK(next != gen);
  CHECK_FALSE(store.put(6, gen, frame_of(100), 5));  // rendered for the old look: refused
  CHECK(store.put(6, next, frame_of(100), 5));
}

TEST_CASE("frame_store: nothing is kept before a look is set, so no passing picture becomes the primary look",
          "[store]") {
  FrameStore store(1000);
  CHECK_FALSE(store.put(0, store.generation(), frame_of(100), 0));  // the plate shown while it opens
  const std::uint64_t gen = store.set_look("plate");
  REQUIRE(store.put(0, gen, frame_of(100), 0));
  store.set_look("brighter");
  store.set_look("plate");
  CHECK(store.held() == 1);  // "plate" is the primary look
}

TEST_CASE("frame_store: a change of look never drops the primary frames; the other look rides on top", "[store]") {
  FrameStore store(1000);
  std::uint64_t gen = store.set_look("plate");
  for (const int f : {0, 1, 2}) {
    REQUIRE(store.put(f, gen, frame_of(100), 0));
  }
  CHECK(store.primary_held() == 3);

  gen = store.set_look("exposure +1");
  CHECK(store.get(0) == nullptr);  // the other look is not the plate's
  CHECK(store.held() == 0);
  CHECK(store.primary_held() == 3);  // still there
  REQUIRE(store.put(0, gen, frame_of(100), 0));
  CHECK(store.held() == 1);
  CHECK(store.bytes() == 400);

  gen = store.set_look("plate");  // back: everything cached is shown at once, nothing read again
  CHECK(store.held() == 3);
  CHECK(store.get(2) != nullptr);
  CHECK_FALSE(store.next_wanted(0, 0, 2).has_value());

  // Another look again: the layer on top starts empty, the primary frames stay.
  store.set_look("channel red");
  CHECK(store.held() == 0);
  CHECK(store.primary_held() == 3);
}

TEST_CASE("frame_store: the primary layer is never evicted; when full it stops taking frames", "[store]") {
  FrameStore store(300);  // three frames of 100 bytes
  const std::uint64_t gen = store.set_look("plate");
  CHECK(store.put(0, gen, frame_of(100), 0));
  CHECK(store.put(1, gen, frame_of(100), 0));
  CHECK(store.put(2, gen, frame_of(100), 0));
  CHECK_FALSE(store.put(50, gen, frame_of(100), 50));  // full: refused, nothing dropped for it
  CHECK(store.has(0));
  CHECK(store.has(1));
  CHECK(store.has(2));
  CHECK_FALSE(store.next_wanted(50, 0, 99).has_value());  // nothing to read while there is no room
}

TEST_CASE("frame_store: another look uses only what the primary leaves, farthest from the playhead going first",
          "[store]") {
  FrameStore store(500);
  std::uint64_t gen = store.set_look("plate");
  for (const int f : {0, 1, 2}) {
    REQUIRE(store.put(f, gen, frame_of(100), 0));
  }
  gen = store.set_look("edges");  // room for two frames on top
  CHECK(store.put(10, gen, frame_of(100), 10));
  CHECK(store.put(11, gen, frame_of(100), 10));
  CHECK(store.put(9, gen, frame_of(100), 9));  // the playhead went back: the farthest (11) goes
  CHECK(store.bytes() <= 500);
  CHECK(store.has(9));
  CHECK(store.has(10));
  CHECK_FALSE(store.has(11));
  CHECK_FALSE(store.put(90, gen, frame_of(100), 10));  // would only push out nearer frames
  CHECK(store.primary_held() == 3);
}

TEST_CASE("frame_store: the primary layer takes room back from other looks when it needs it", "[store]") {
  FrameStore store(300);
  std::uint64_t gen = store.set_look("plate");
  REQUIRE(store.put(0, gen, frame_of(100), 0));
  gen = store.set_look("luma");
  REQUIRE(store.put(0, gen, frame_of(100), 0));
  REQUIRE(store.put(1, gen, frame_of(100), 0));
  gen = store.set_look("plate");
  CHECK(store.put(1, gen, frame_of(100), 0));  // over budget: the other look's frames make way
  CHECK(store.put(2, gen, frame_of(100), 0));
  CHECK(store.primary_held() == 3);
  CHECK(store.bytes() == 300);
}

TEST_CASE("frame_store: clearing drops everything and the look in use becomes the primary one", "[store]") {
  FrameStore store(1000);
  std::uint64_t gen = store.set_look("plate");
  REQUIRE(store.put(0, gen, frame_of(100), 0));
  gen = store.set_look("brighter");
  REQUIRE(store.put(0, gen, frame_of(100), 0));
  const std::uint64_t cleared = store.clear();
  CHECK(cleared != gen);
  CHECK(store.bytes() == 0);
  CHECK(store.primary_held() == 0);
  CHECK_FALSE(store.put(1, gen, frame_of(100), 0));  // in flight from before the clear: refused
  REQUIRE(store.put(1, cleared, frame_of(100), 0));
  CHECK(store.primary_held() == 1);  // "brighter" is the primary look now
  store.set_look("plate");
  CHECK(store.held() == 0);
  CHECK(store.primary_held() == 1);
}

TEST_CASE("frame_store: lowering the budget trims the other looks, never the primary frames", "[store]") {
  FrameStore store(1000);
  std::uint64_t gen = store.set_look("plate");
  for (const int f : {0, 1, 2, 3}) {
    REQUIRE(store.put(f, gen, frame_of(100), 0));
  }
  gen = store.set_look("edges");
  REQUIRE(store.put(0, gen, frame_of(100), 0));
  store.set_budget(200, 0);
  CHECK(store.primary_held() == 4);
  CHECK(store.held() == 0);
  CHECK(store.bytes() == 400);
}

TEST_CASE("frame_store: a new generation without a change of look keeps every frame", "[store]") {
  FrameStore store(1000);
  const std::uint64_t gen = store.set_look("plate");
  REQUIRE(store.put(0, gen, frame_of(100), 0));
  const std::uint64_t next = store.retire_in_flight();
  CHECK(next != gen);
  CHECK(store.has(0));
  CHECK_FALSE(store.put(1, gen, frame_of(100), 0));
}

TEST_CASE("frame_store: the next frame wanted is ahead of the playhead, then behind it", "[store]") {
  FrameStore store(10 * 100);  // room for ten frames
  const std::uint64_t gen = store.set_look("plate");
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
  const std::uint64_t gen = store.set_look("plate");
  store.put(0, gen, frame_of(100), 0);
  store.put(1, gen, frame_of(100), 0);
  store.put(2, gen, frame_of(100), 0);
  CHECK(store.next_wanted(0, 0, 2) == std::nullopt);   // a three frame sequence is all held
  CHECK(store.next_wanted(2, 0, 4) == 3);               // last frames still missing ahead
  CHECK(store.next_wanted(5, 0, 2) == std::nullopt);   // a playhead past the end is clamped
}
