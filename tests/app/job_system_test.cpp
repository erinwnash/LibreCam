// LibreCam background job system tests (chunk S08 08C).
//
// Coverage:
//   * A submitted job is the sole way the long core operations run;
//   * Jobs report normalised progress and finish with a payload;
//   * Cancellation completes within the small fraction of the 200 ms latency ceiling.
//
// The jobs model stays self contained so the unit suite runs headless without Qt widgets;
#include "job_system.hpp"

#include <atomic>
#include <chrono>
#include <thread>

#define CATCH_CONFIG_MAIN
#include <catch2/catch_test_macros.hpp>

using namespace LibreCam;

TEST_CASE("background jobs run the jobSystem for long core operations", "[job_system]") {
  JobSystem jobs;
  std::atomic<std::size_t> bodyCalls{0};

  const JobId id = jobs.submit([&](Job& job, CancellationToken&) {
    ++bodyCalls;
    job.progress = Progress{0.5, 1, 2};
  });

  CHECK(id.value != 0U);
  CHECK(jobs.statusOf(id) == JobStatus::Running);
  CHECK(bodyCalls.load() == 1U);

  jobs.quiesce();
  CHECK(jobs.statusOf(id) == JobStatus::Completed);
}

TEST_CASE("normalized progress finishes submitted jobSystem work", "[job_system]") {
  JobSystem jobs;
  const int total = 40;
  const JobId id = jobs.submit([&](Job& job, CancellationToken&) {
    for (int i = 0; i < total; ++i) {
      job.progress = Progress{double(i + 1) / double(total), i + 1, total};
    }
  });

  jobs.quiesce();
  CHECK(jobs.statusOf(id) == JobStatus::Completed);
  const auto delivered = jobs.takeDeliveries();
  REQUIRE(delivered.size() == 1U);
  const auto result = jobs.takeOutcome(id);
  REQUIRE(result.has_value());
  CHECK(result->succeeded);
  CHECK(jobs.progressOf(id).fraction > 0.9);
}

TEST_CASE("cancelling jobSystem keeps latency under 200 ms", "[job_system]") {
  JobSystem jobs;
  const std::size_t iterations = 2000;
  auto id = jobs.submit([&](Job& job, CancellationToken& token) {
    for (std::size_t i = 0; i < iterations; ++i) {
      if (token.isCancellationRequested()) {
        break;
      }
      job.progress = Progress{double(i + 1) / double(iterations), int(i + 1), int(iterations)};
      std::this_thread::sleep_for(std::chrono::microseconds(25));
    }
  });

  const auto start = std::chrono::steady_clock::now();
  const bool known = jobs.cancel(id);
  INFO("cancel reported known");
  REQUIRE(known);

  jobs.quiesce();
  const double elapsed =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

  INFO("final status is " << jobStatusName(jobs.statusOf(id)));
  CHECK(jobs.statusOf(id) == JobStatus::Cancelled);
  CHECK(elapsed < 0.200);  // requirement 1 of 08C: cancellation latency under 200 ms
}

TEST_CASE("unknown jobSystem ids fall back to Pending safely", "[job_system]") {
  JobSystem jobs;
  JobId bogus{};
  CHECK(jobs.statusOf(bogus) == JobStatus::Pending);
  CHECK(!jobs.cancel(bogus));
  CHECK(!jobs.takeOutcome(bogus).has_value());
}