#pragma once

// Runs independent pieces of work on the machine's threads. Each index runs exactly once and writes only its own
// result, so what comes out does not depend on how many threads there are.

#include <algorithm>
#include <cstddef>
#include <thread>
#include <vector>

namespace librecam {

/// body(i) for every i in [0, n), in contiguous blocks over up to `max_threads` threads (0: the machine's, at most
/// kParallelCap: callers often run several of these at once, and past that many threads a pixel loop gains nothing).
inline constexpr std::size_t kParallelCap = 16;
template <typename Body>
void parallel_for(std::size_t n, const Body& body, std::size_t max_threads = 0) {
  const std::size_t machine = std::min<std::size_t>(kParallelCap, std::max<std::size_t>(1, std::thread::hardware_concurrency()));
  const std::size_t workers = std::min({n, max_threads == 0 ? machine : max_threads, machine});
  if (workers <= 1) {
    for (std::size_t i = 0; i < n; ++i) {
      body(i);
    }
    return;
  }
  const std::size_t block = (n + workers - 1) / workers;
  std::vector<std::thread> pool;
  pool.reserve(workers);
  for (std::size_t w = 0; w < workers; ++w) {
    const std::size_t from = w * block;
    const std::size_t to = std::min(n, from + block);
    if (from >= to) {
      break;
    }
    pool.emplace_back([&body, from, to] {
      for (std::size_t i = from; i < to; ++i) {
        body(i);
      }
    });
  }
  for (std::thread& t : pool) {
    t.join();
  }
}

}  // namespace librecam
