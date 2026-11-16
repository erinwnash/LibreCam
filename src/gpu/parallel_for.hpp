// Internal: runs body(i) for i in [0, n) on the machine's threads. The host side of a device
// batch (building patterns and templates, refining results) is independent per tracker and would
// otherwise dominate the device time.
#pragma once

#include <algorithm>
#include <cstddef>
#include <thread>
#include <vector>

namespace librecam::gpu {

template <typename Body>
void parallel_for(std::size_t n, const Body& body) {
  const std::size_t workers =
      std::min<std::size_t>(n / 16 + 1, std::max(1U, std::thread::hardware_concurrency()));
  if (workers <= 1) {
    for (std::size_t i = 0; i < n; ++i) {
      body(i);
    }
    return;
  }
  std::vector<std::thread> pool;
  for (std::size_t w = 0; w < workers; ++w) {
    pool.emplace_back([&, w] {
      for (std::size_t i = w; i < n; i += workers) {
        body(i);
      }
    });
  }
  for (std::thread& t : pool) {
    t.join();
  }
}

}  // namespace librecam::gpu
