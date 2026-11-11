#include "librecam/gpu/scheduler.hpp"

#include <algorithm>
#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <random>
#include <thread>
#include <vector>

using librecam::Vec2;
using librecam::gpu::BatchScheduler;
using librecam::gpu::Device;
using librecam::gpu::SchedulerOptions;
using librecam::gpu::SchedulerResult;
using librecam::track::GrayImage;
using librecam::track::SequenceFrame;
using librecam::track::SequenceOptions;
using librecam::track::TemplateUpdate;
using librecam::track::track_sequence;
using librecam::track::WarpModel;

namespace {

constexpr int kWidth = 120;
constexpr int kHeight = 88;
constexpr int kFrames = 12;

std::mt19937 make_rng(unsigned seed) {
  return std::mt19937(seed);
}

double texture(double x, double y) {
  return 0.5 + 0.18 * std::sin(0.41 * x + 0.5) * std::cos(0.37 * y) +
         0.14 * std::sin(0.29 * x - 0.47 * y + 1.3) + 0.10 * std::cos(0.53 * x + 0.33 * y) +
         0.06 * std::sin(0.71 * y - 0.2) + 0.05 * std::sin(1.3 * x + 0.9 * y);
}

std::vector<GrayImage> render_sequence() {
  std::vector<GrayImage> frames;
  for (int f = 0; f < kFrames; ++f) {
    GrayImage image(kWidth, kHeight);
    for (int y = 0; y < kHeight; ++y) {
      for (int x = 0; x < kWidth; ++x) {
        image.at(x, y) = static_cast<float>(texture(x - 1.7 * f, y + 0.45 * f));
      }
    }
    frames.push_back(std::move(image));
  }
  return frames;
}

std::vector<Vec2> random_starts(int count, unsigned seed) {
  std::mt19937 rng = make_rng(seed);
  std::uniform_real_distribution<double> ux(14.0, kWidth - 15.0);
  std::uniform_real_distribution<double> uy(14.0, kHeight - 15.0);
  std::vector<Vec2> starts;
  for (int i = 0; i < count; ++i) {
    starts.emplace_back(ux(rng), uy(rng));
  }
  return starts;
}

SchedulerOptions scheduler_options() {
  SchedulerOptions o;
  o.matcher.pattern_half_width = 6;
  o.matcher.pattern_half_height = 6;
  o.matcher.search_half_width = 8;
  o.matcher.search_half_height = 8;
  o.first_frame = 0;
  o.last_frame = kFrames - 1;
  return o;
}

SequenceOptions equivalent_cpu_options(const SchedulerOptions& o) {
  SequenceOptions s;
  s.matcher = o.matcher;
  s.update = TemplateUpdate::kNone;
  s.warp = WarpModel::kTranslation;
  s.forward_backward = o.forward_backward;
  return s;
}

}  // namespace

TEST_CASE("scheduler: results equal the CPU sequence tracker on a synthetic shot", "[scheduler]") {
  const std::vector<GrayImage> frames = render_sequence();
  const std::vector<Vec2> starts = random_starts(40, 31);
  SchedulerOptions options = scheduler_options();
  auto device = Device::create(false);
  BatchScheduler scheduler(*device);
  const auto run = scheduler.run(
      starts,
      [&](int f) -> std::optional<GrayImage> {
        if (f < 0 || f >= kFrames) {
          return std::nullopt;
        }
        return frames[static_cast<std::size_t>(f)];
      },
      options);
  REQUIRE(run.ok());
  const SchedulerResult& result = run.value();
  REQUIRE(result.tracks.size() == starts.size());
  CHECK_FALSE(result.cancelled);

  const SequenceOptions cpu = equivalent_cpu_options(options);
  int tracked_to_the_end = 0;
  for (std::size_t i = 0; i < starts.size(); ++i) {
    const std::vector<SequenceFrame> reference =
        track_sequence(frames, 0, kFrames - 1, starts[i], cpu);
    const std::vector<SequenceFrame>& got = result.tracks[i];
    REQUIRE(got.size() == reference.size());
    for (std::size_t k = 0; k < got.size(); ++k) {
      CHECK(got[k].frame == reference[k].frame);
      CHECK(got[k].found == reference[k].found);
      if (reference[k].found) {
        CHECK((got[k].position - reference[k].position).norm() <= 1e-3);
        if (std::isfinite(reference[k].forward_backward_px)) {
          CHECK(std::abs(got[k].forward_backward_px - reference[k].forward_backward_px) <= 1e-3);
        } else {
          CHECK_FALSE(std::isfinite(got[k].forward_backward_px));
        }
      }
    }
    tracked_to_the_end += got.size() == static_cast<std::size_t>(kFrames) && got.back().found;
  }
  CHECK(tracked_to_the_end >= 10);  // Most of the shot is trackable, so the comparison bites.
}

TEST_CASE("scheduler: the loader is held back by the bounded queue", "[scheduler]") {
  const std::vector<GrayImage> frames = render_sequence();
  SchedulerOptions options = scheduler_options();
  options.queue_depth = 2;
  std::atomic<int> loaded{0};
  std::atomic<int> worst_lead{0};
  options.progress = [&](int frame, int) {
    std::this_thread::sleep_for(std::chrono::milliseconds(15));  // A slow tracker.
    worst_lead = std::max(worst_lead.load(), loaded.load() - frame);
  };
  auto device = Device::create(false);
  BatchScheduler scheduler(*device);
  const auto run = scheduler.run(
      random_starts(10, 32),
      [&](int f) -> std::optional<GrayImage> {
        if (f < 0 || f >= kFrames) {
          return std::nullopt;
        }
        loaded = std::max(loaded.load(), f);
        return frames[static_cast<std::size_t>(f)];
      },
      options);
  REQUIRE(run.ok());
  CHECK(run.value().peak_queue_depth <= options.queue_depth);
  CHECK(run.value().peak_queue_depth >= 1);  // The loader did run ahead.
  // The frame being tracked, the queued ones and the one the loader holds: nothing more.
  CHECK(worst_lead.load() <= options.queue_depth + 2);
}

TEST_CASE("scheduler: cancelling stops promptly and returns the tracks so far", "[scheduler]") {
  const std::vector<GrayImage> frames = render_sequence();
  SchedulerOptions options = scheduler_options();
  std::stop_source source;
  options.progress = [&](int frame, int) {
    if (frame == 3) {
      source.request_stop();
    }
  };
  auto device = Device::create(false);
  BatchScheduler scheduler(*device);
  const auto run = scheduler.run(
      random_starts(10, 33),
      [&](int f) -> std::optional<GrayImage> {
        if (f < 0 || f >= kFrames) {
          return std::nullopt;
        }
        return frames[static_cast<std::size_t>(f)];
      },
      options, source.get_token());
  REQUIRE(run.ok());
  CHECK(run.value().cancelled);
  CHECK(run.value().frames_processed == 3);
  for (const auto& track : run.value().tracks) {
    CHECK(track.size() <= 4);  // The anchor frame and frames 1 to 3.
  }
}

TEST_CASE("scheduler: tracks backwards and rejects unusable options", "[scheduler]") {
  const std::vector<GrayImage> frames = render_sequence();
  SchedulerOptions options = scheduler_options();
  options.first_frame = kFrames - 1;
  options.last_frame = 0;
  auto device = Device::create(false);
  BatchScheduler scheduler(*device);
  const auto provider = [&](int f) -> std::optional<GrayImage> {
    if (f < 0 || f >= kFrames) {
      return std::nullopt;
    }
    return frames[static_cast<std::size_t>(f)];
  };
  const auto backwards = scheduler.run(random_starts(5, 34), provider, options);
  REQUIRE(backwards.ok());
  CHECK(backwards.value().frames_processed >= 1);
  for (const auto& track : backwards.value().tracks) {
    if (track.size() > 1) {
      CHECK(track[1].frame == kFrames - 2);
    }
  }
  options.queue_depth = 0;
  CHECK_FALSE(scheduler.run(random_starts(5, 35), provider, options).ok());
  options = scheduler_options();
  CHECK_FALSE(scheduler.run({}, nullptr, options).ok());
}
