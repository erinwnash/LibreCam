// librecam-gpu-bench: throughput of the batch operations on the CPU twin and on the best device.
//
//   librecam-gpu-bench [--trackers N] [--cpu-trackers N] [--repeats N]
//
// Prints one JSON object: the device, and trackers/s (ZNCC scan and match, KLT), megapixels/s
// (warp) and frames/s (scheduler) for both devices. Each figure is the best of --repeats runs.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <nlohmann/json.hpp>
#include <random>
#include <string>
#include <vector>

#include "librecam/gpu/klt_batch.hpp"
#include "librecam/gpu/scheduler.hpp"
#include "librecam/gpu/warp.hpp"
#include "librecam/gpu/zncc_batch.hpp"

namespace {

using librecam::Vec2;
using librecam::gpu::Device;
using librecam::track::GrayImage;
using nlohmann::json;

constexpr int kWidth = 1920;
constexpr int kHeight = 1080;

double texture(double x, double y) {
  return 0.5 + 0.18 * std::sin(0.41 * x + 0.5) * std::cos(0.37 * y) +
         0.14 * std::sin(0.29 * x - 0.47 * y + 1.3) + 0.10 * std::cos(0.53 * x + 0.33 * y) +
         0.06 * std::sin(0.71 * y - 0.2) + 0.05 * std::sin(1.3 * x + 0.9 * y);
}

GrayImage render(int w, int h, double shift_x, double shift_y) {
  GrayImage image(w, h);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      image.at(x, y) = static_cast<float>(texture(x - shift_x, y - shift_y));
    }
  }
  return image;
}

template <typename Fn>
double best_seconds(int repeats, Fn&& fn) {
  double best = 1e30;
  for (int r = 0; r < repeats; ++r) {
    const auto t0 = std::chrono::steady_clock::now();
    fn();
    best = std::min(best,
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  }
  return best;
}

std::vector<Vec2> random_points(int count, unsigned seed, int margin) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> ux(margin, kWidth - 1 - margin);
  std::uniform_real_distribution<double> uy(margin, kHeight - 1 - margin);
  std::vector<Vec2> points;
  for (int i = 0; i < count; ++i) {
    points.emplace_back(ux(rng), uy(rng));
  }
  return points;
}

json measure(Device& device, int trackers, int repeats, const GrayImage& a, const GrayImage& b) {
  json out;
  const std::vector<Vec2> points = random_points(trackers, 5, 40);

  std::vector<librecam::gpu::ZnccQuery> zncc;
  for (const Vec2& p : points) {
    librecam::gpu::ZnccQuery q;
    q.reference_centre = p;
    q.predicted = p + Vec2(2.4, -1.6);
    q.options.pattern_half_width = 10;
    q.options.pattern_half_height = 10;
    q.options.search_half_width = 8;
    q.options.search_half_height = 8;
    zncc.push_back(q);
  }
  out["zncc_trackers_per_s"] = trackers / best_seconds(repeats, [&] {
                                 (void)librecam::gpu::match_zncc_batch(device, a, b, zncc);
                               });

  {
    // The scan alone, on prepared patterns: what the device itself does, without the host work
    // of building patterns and refining peaks that the batch call above includes.
    librecam::gpu::ZnccScanBatch scan;
    scan.image = b.pixels.data();
    scan.width = b.width;
    scan.height = b.height;
    scan.half_w = 10;
    scan.half_h = 10;
    scan.search_w = 8;
    scan.search_h = 8;
    for (const Vec2& p : points) {
      std::vector<float> pattern;
      if (librecam::track::normalised_zncc_pattern(a, p, 10, 10, pattern)) {
        scan.patterns.insert(scan.patterns.end(), pattern.begin(), pattern.end());
        scan.centres.push_back(static_cast<int>(std::lround(p.x() + 2.4)));
        scan.centres.push_back(static_cast<int>(std::lround(p.y() - 1.6)));
      }
    }
    std::vector<librecam::gpu::ZnccScanResult> results;
    out["zncc_scan_only_trackers_per_s"] =
        static_cast<double>(scan.count()) / best_seconds(repeats, [&] {
          if (!device.zncc_scan(scan, results)) {
            (void)librecam::gpu::cpu_zncc_scan(scan, results);
          }
        });
  }

  std::vector<librecam::gpu::KltQuery> klt;
  for (const Vec2& p : points) {
    librecam::gpu::KltQuery q;
    q.reference_centre = p;
    q.initial.translation = p + Vec2(2.2, -1.4);
    q.options.half_width = 8;
    q.options.half_height = 8;
    q.options.model = librecam::track::WarpModel::kAffine;
    klt.push_back(q);
  }
  out["klt_trackers_per_s"] = trackers / best_seconds(repeats, [&] {
                                (void)librecam::gpu::track_klt_batch(device, a, b, klt);
                              });

  const int ow = kWidth / 2;
  const int oh = kHeight / 2;
  std::vector<float> map(static_cast<std::size_t>(ow) * static_cast<std::size_t>(oh) * 2);
  for (int y = 0; y < oh; ++y) {
    for (int x = 0; x < ow; ++x) {
      const std::size_t i = (static_cast<std::size_t>(y) * static_cast<std::size_t>(ow) +
                             static_cast<std::size_t>(x)) *
                            2;
      map[i] = static_cast<float>((2.0 * x + 0.3) / kWidth);
      map[i + 1] = static_cast<float>((2.0 * y + 0.7) / kHeight);
    }
  }
  librecam::gpu::WarpJob job;
  job.image = a.pixels.data();
  job.width = kWidth;
  job.height = kHeight;
  job.channels = 1;
  job.map = map.data();
  job.out_width = ow;
  job.out_height = oh;
  job.filter = librecam::gpu::WarpFilter::kBicubic;
  out["warp_megapixels_per_s"] = (static_cast<double>(ow) * oh / 1e6) / best_seconds(repeats, [&] {
                                   (void)librecam::gpu::warp_image(device, job);
                                 });
  return out;
}

}  // namespace

int run(int argc, char** argv) {
  int trackers = 2000;
  int cpu_trackers = 100;
  int repeats = 3;
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string name = argv[i];
    const int value = static_cast<int>(std::strtol(argv[i + 1], nullptr, 10));
    if (name == "--trackers") {
      trackers = value;
    } else if (name == "--cpu-trackers") {
      cpu_trackers = value;
    } else if (name == "--repeats") {
      repeats = value;
    } else {
      std::cerr << "usage: librecam-gpu-bench [--trackers N] [--cpu-trackers N] [--repeats N]\n";
      return 2;
    }
  }
  const GrayImage a = render(kWidth, kHeight, 0.0, 0.0);
  const GrayImage b = render(kWidth, kHeight, 2.4, -1.6);
  auto cpu = Device::create(false);
  auto best = Device::create(true);
  json out;
#ifdef NDEBUG
  out["build"] = "release";
#else
  out["build"] = "debug";
#endif
  out["cpu"] = {{"device", cpu->description()},
                {"trackers", cpu_trackers},
                {"results", measure(*cpu, cpu_trackers, repeats, a, b)}};
  if (!best->is_cpu()) {
    out["gpu"] = {{"device", best->description()},
                  {"trackers", trackers},
                  {"results", measure(*best, trackers, repeats, a, b)}};
  }
  std::cout << out.dump(2) << "\n";
  return 0;
}

int main(int argc, char** argv) {
  try {
    return run(argc, argv);
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
