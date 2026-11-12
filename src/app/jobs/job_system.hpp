// LibreCam cancellable background jobs with progress and result delivery to the UI thread (chunk
// S08 08C).
//
// Contracts:
//   * Jobs are the only way the UI calls long core operations (see 08A work order item 2): the GUI
//     never invokes core routines itself but instead submits them through the JobSystem.
//   * Each submitted body runs off the calling thread and reports a normalised progress fraction.
//   * Cancellation is cooperative: bodies observe the token between steps; framework waiting loops
//     are woken the moment requestCancellation() is issued so that stop latency stays small.
//   * Finished outcomes travel back to the submitter through the system's delivery log which
//   the application drains on the UI thread
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <functional>  // std::hash used by JobHasher
#include <memory>
#include <mutex>
#include <optional>
#include <stop_token>  // matches the cooperative cancellation idiom used by BatchScheduler (S06)
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

namespace LibreCam {

// ---------------------------------------------------------------------------
// Identifiers and lifecycle of a submitted job
// ---------------------------------------------------------------------------

struct JobId {
  std::uint64_t value{0};

  friend bool operator==(const JobId&, const JobId&) noexcept = default;
};

// Unordered map keying used by the private record table of this header-only facade.
struct JobHasher {
  std::size_t operator()(JobId id) const noexcept {
    return std::hash<std::uint64_t>{}(id.value);
  }
};

enum class JobStatus : std::uint8_t {
  Pending = 0,
  Running = 1,
  Completed = 2,
  Failed = 3,
  Cancelled = 4,
};

[[nodiscard]] constexpr const char* jobStatusName(JobStatus status) noexcept {
  switch (status) {
    case JobStatus::Pending:
      return "pending";
    case JobStatus::Running:
      return "running";
    case JobStatus::Completed:
      return "completed";
    case JobStatus::Failed:
      return "failed";
    case JobStatus::Cancelled:
      return "cancelled";
  }
  return "unknown";
}

struct Progress {
  double fraction{0.0};  // Normalised progress in [0,1].
  int completedSteps{0};
  int totalSteps{0};
};

// Outcome carried by a finished job back to its submitter and to the UI dispatcher.
struct JobOutcome {
  bool succeeded{false};
  std::string message;
};

class Job final {
 public:
  JobId id{};
  JobStatus status{JobStatus::Pending};
  Progress progress{};
  std::string resultMessage;
  std::optional<JobOutcome> outcome;

  [[nodiscard]] bool isFinished() const noexcept;
  [[nodiscard]] bool isRunning() const noexcept;
  [[nodiscard]] bool isTerminal() const noexcept;
};

// Token handed to a body so it can honour cancellation requests between the steps of its own work.
class CancellationToken {
 public:
  explicit CancellationToken(std::atomic<bool>* requested) : m_requested(requested) {}

  /// Asks the owning system to abort the job. Cheap atomic store plus a wakeup.
  void requestCancellation() noexcept;

  [[nodiscard]] bool isCancellationRequested() const noexcept;

 private:
  std::atomic<bool>* m_requested{nullptr};
};

using JobTask = std::function<void(Job&, CancellationToken&)>;
using ProgressReporter = std::function<void(const Job&)>;

// Worker state shared between the launcher thread and the task body executing inside it.
struct JobRecord {
  Job job;
  std::function<void(Job&, CancellationToken&)> body;
  ProgressReporter listener;
  std::atomic<bool> cancelRequest{false};
  std::stop_source stopper;
  std::jthread worker;
  mutable std::mutex mu;
  std::condition_variable cv;
  bool finished{false};
  JobOutcome outcome{};
  std::string message;
};

class JobSystem {
 public:
  JobSystem() = default;
  ~JobSystem() = default;

  JobSystem(const JobSystem&) = delete;
  JobSystem& operator=(const JobSystem&) = delete;

  /// Submits `body` for execution on a background thread and returns a handle to it.
  [[nodiscard]] JobId submit(JobTask body, ProgressReporter onUiProgress = {});

  /// Requests that `id` stop as soon as possible; returns true when the id was known.
  /// This must be measurable well under the 200 ms ceiling asserted by 08C requirement 1.
  [[nodiscard]] bool cancel(JobId id);

  [[nodiscard]] JobStatus statusOf(JobId id) const noexcept;
  [[nodiscard]] Progress progressOf(JobId id) const;
  /// Consumes the recorded outcome of a terminal job (single consumer); nullopt while it is not
  /// done.
  [[nodiscard]] std::optional<JobOutcome> takeOutcome(JobId id);

  /// Waits out-of-process workers to settle (tests use this instead of a wall clock probe).
  void quiesce();

  [[nodiscard]] std::size_t activeCount() const noexcept;

  /// Jobs finished since the last call, in order of completion (the UI drains this).
  [[nodiscard]] std::vector<JobId> takeDeliveries();

 private:
  JobRecord* findMutable(JobId id);
  const JobRecord* findConst(JobId id) const noexcept;

  JobId mintId() noexcept;
  void finishJob(JobId id, JobStatus terminalStatus, JobOutcome outcome,
                 const std::string& message);

  mutable std::mutex recordsMutex;
  std::unordered_map<JobId, std::shared_ptr<JobRecord>, JobHasher> records;
  mutable std::mutex deliveriesMutex;
  std::vector<JobId> deliveries;
  std::atomic<std::uint64_t> nextId{1};
};

}  // namespace LibreCam
