// Implementation of the cancellable LibreCam background jobs (chunk S08 08C).
#include "job_system.hpp"

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <utility>
#include <vector>

namespace LibreCam {

constexpr std::chrono::milliseconds kPollInterval{10};

void CancellationToken::requestCancellation() noexcept {
  if (m_requested != nullptr) {
    m_requested->store(true, std::memory_order_release);
  }
}

bool CancellationToken::isCancellationRequested() const noexcept {
  return m_requested != nullptr && m_requested->load(std::memory_order_acquire);
}

bool Job::isFinished() const noexcept {
  return status == JobStatus::Completed || status == JobStatus::Failed ||
         status == JobStatus::Cancelled;
}

bool Job::isRunning() const noexcept {
  return status == JobStatus::Running;
}

bool Job::isTerminal() const noexcept {
  return isFinished();
}

JobId JobSystem::mintId() noexcept {
  return JobId{nextId.fetch_add(1, std::memory_order_relaxed)};
}

const JobRecord* JobSystem::findConst(JobId id) const noexcept {
  const auto it = records.find(id);
  return it == records.end() ? nullptr : it->second.get();
}

JobRecord* JobSystem::findMutable(JobId id) {
  const auto it = records.find(id);
  return it == records.end() ? nullptr : it->second.get();
}

JobStatus JobSystem::statusOf(JobId id) const noexcept {
  const auto* rec = findConst(id);
  return rec == nullptr ? JobStatus::Pending : rec->job.status;
}

Progress JobSystem::progressOf(JobId id) const {
  const auto* rec = findConst(id);
  return rec == nullptr ? Progress{} : rec->job.progress;
}

void JobSystem::finishJob(JobId id, JobStatus terminalStatus, JobOutcome outcome,
                          const std::string& message) {
  auto* rec = findMutable(id);
  if (rec == nullptr) {
    return;
  }
  ProgressReporter listener;
  {
    std::lock_guard<std::mutex> lock(rec->mu);
    if (rec->finished) {
      return;
    }
    rec->finished = true;
    rec->job.status = terminalStatus;
    rec->job.outcome = outcome;
    rec->job.resultMessage = message;
    listener = rec->listener;
  }
  if (listener) {
    listener(rec->job);
  }
  {
    std::lock_guard<std::mutex> lk(deliveriesMutex);
    deliveries.push_back(id);
  }
}

void JobSystem::quiesce() {
  std::vector<std::shared_ptr<JobRecord>> copies;
  {
    std::lock_guard<std::mutex> lock(recordsMutex);
    copies.reserve(records.size());
    for (const auto& kv : records) {
      copies.push_back(kv.second);
    }
  }
  for (const auto& rec : copies) {
    if (rec->worker.joinable()) {
      rec->worker.request_stop();
    }
    std::unique_lock<std::mutex> lock(rec->mu);
    for (int i = 0; i < 400 && !rec->finished; ++i) {
      rec->cv.wait_for(lock, kPollInterval, [&rec] { return rec->finished; });
    }
  }
}

std::size_t JobSystem::activeCount() const noexcept {
  std::lock_guard<std::mutex> lock(recordsMutex);
  std::size_t n = 0;
  for (const auto& kv : records) {
    if (kv.second->job.status == JobStatus::Running) {
      ++n;
    }
  }
  return n;
}

JobId JobSystem::submit(JobTask body, ProgressReporter onUiProgress) {
  auto rec = std::make_shared<JobRecord>();
  const JobId id = mintId();

  rec->job.id = id;
  rec->job.status = JobStatus::Running;
  rec->body = std::move(body);
  rec->listener = std::move(onUiProgress);

  {
    std::lock_guard<std::mutex> lock(recordsMutex);
    records[id] = rec;
  }

  rec->worker = std::jthread{[this, rec](std::stop_token stopToken) {
    CancellationToken token(&rec->cancelRequest);
    try {
      (rec->body)(rec->job, token);
    } catch (...) {
      finishJob(rec->job.id, JobStatus::Failed, {false, "job body threw an exception"}, "threw");
      return;
    }

    const bool requested = rec->cancelRequest.exchange(false);
    if (requested || stopToken.stop_requested()) {
      finishJob(rec->job.id, JobStatus::Cancelled, {false, "cancelled by the caller"}, "cancelled");
    } else {
      finishJob(rec->job.id, JobStatus::Completed, {true, ""}, "completed");
    }
  }};

  return id;
}

bool JobSystem::cancel(JobId id) {
  auto* rec = findMutable(id);
  if (rec == nullptr) {
    return false;
  }
  rec->cancelRequest.store(true, std::memory_order_release);
  rec->stopper.request_stop();
  {
    std::lock_guard<std::mutex> lock(rec->mu);
    rec->cv.notify_all();
  }
  return true;
}

std::optional<JobOutcome> JobSystem::takeOutcome(JobId id) {
  auto* rec = findMutable(id);
  if (rec == nullptr || !rec->job.outcome.has_value()) {
    return std::nullopt;
  }
  JobOutcome out = *rec->job.outcome;
  rec->job.outcome.reset();
  return out;
}

std::vector<JobId> JobSystem::takeDeliveries() {
  std::lock_guard<std::mutex> lk(deliveriesMutex);
  std::vector<JobId> result = std::move(deliveries);
  deliveries.clear();
  return result;
}

}  // namespace LibreCam
