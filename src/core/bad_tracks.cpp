#include "librecam/bad_tracks.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <string>

namespace librecam {

namespace {

double median(std::vector<double> values) {
  if (values.empty()) {
    return 0.0;
  }
  const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

void refresh_stats(SolveProblem& problem) {
  std::vector<int> lengths(problem.points.size(), 0);
  for (const ProblemObservation& o : problem.observations) {
    ++lengths.at(static_cast<std::size_t>(o.point_index));
  }
  ObservationStats stats;
  stats.observation_count = static_cast<int>(problem.observations.size());
  stats.track_count = static_cast<int>(lengths.size());
  if (!lengths.empty()) {
    const auto [lo, hi] = std::minmax_element(lengths.begin(), lengths.end());
    stats.min_track_length = *lo;
    stats.max_track_length = *hi;
    stats.mean_track_length =
        static_cast<double>(stats.observation_count) / static_cast<double>(lengths.size());
  }
  problem.stats = stats;
}

}  // namespace

std::vector<TrackVerdict> detect_bad_tracks(const SolveOutput& solved,
                                            const BadTrackOptions& options) {
  const SolveProblem& problem = solved.problem;
  const std::vector<double>& residuals = solved.summary.residuals_px;
  const std::size_t track_count = problem.points.size();
  std::vector<TrackVerdict> verdicts(track_count);
  if (residuals.size() != 2 * problem.observations.size() || options.sensitivity <= 0.0) {
    return {};
  }
  // Residuals of each track by frame.
  std::vector<std::map<int, Vec2>> by_frame(track_count);
  for (std::size_t i = 0; i < problem.observations.size(); ++i) {
    const ProblemObservation& o = problem.observations[i];
    const int frame = problem.frames.at(static_cast<std::size_t>(o.camera_index));
    by_frame.at(static_cast<std::size_t>(o.point_index))[frame] =
        Vec2(residuals[2 * i], residuals[2 * i + 1]);
  }
  std::vector<double> all_rms;
  std::vector<double> all_jumps;
  for (std::size_t t = 0; t < track_count; ++t) {
    TrackVerdict& v = verdicts[t];
    v.track_id = problem.track_ids.at(t);
    v.length = static_cast<int>(by_frame[t].size());
    double sum = 0.0;
    const std::pair<const int, Vec2>* previous = nullptr;
    for (const auto& entry : by_frame[t]) {
      sum += entry.second.squaredNorm();
      v.max_px = std::max(v.max_px, entry.second.norm());
      if (previous != nullptr && previous->first + 1 == entry.first) {
        v.jump_px = std::max(v.jump_px, (entry.second - previous->second).norm());
      }
      previous = &entry;
    }
    if (v.length > 0) {
      v.rms_px = std::sqrt(sum / v.length);
      all_rms.push_back(v.rms_px);
      all_jumps.push_back(v.jump_px);
    }
  }
  const double rms_limit = std::max(
      options.rms_ratio * median(std::move(all_rms)) / options.sensitivity, options.floor_px);
  const double jump_limit = std::max(
      options.jump_ratio * median(std::move(all_jumps)) / options.sensitivity, options.floor_px);
  for (TrackVerdict& v : verdicts) {
    v.badness = std::max(v.rms_px / rms_limit, v.jump_px / jump_limit);
    v.bad = v.badness > 1.0;
  }
  return verdicts;
}

std::pair<SolveProblem, TrackChangeSet> remove_tracks(const SolveProblem& problem,
                                                      const std::vector<int>& track_ids) {
  const std::set<int> doomed(track_ids.begin(), track_ids.end());
  SolveProblem out = problem;
  TrackChangeSet changes;
  out.track_ids.clear();
  out.points.clear();
  out.observations.clear();
  // New index of each kept point; -1 for a removed one.
  std::vector<int> new_index(problem.points.size(), -1);
  for (std::size_t i = 0; i < problem.points.size(); ++i) {
    const int id = problem.track_ids.at(i);
    if (doomed.contains(id)) {
      changes.tracks.push_back(TrackChangeSet::RemovedTrack{
          .point_index = i, .track_id = id, .point = problem.points[i]});
    } else {
      new_index[i] = static_cast<int>(out.points.size());
      out.track_ids.push_back(id);
      out.points.push_back(problem.points[i]);
    }
  }
  for (std::size_t i = 0; i < problem.observations.size(); ++i) {
    ProblemObservation o = problem.observations[i];
    const auto point = static_cast<std::size_t>(o.point_index);
    if (new_index.at(point) < 0) {
      changes.observations.push_back(
          TrackChangeSet::RemovedObservation{.index = i,
                                             .camera_index = o.camera_index,
                                             .track_id = problem.track_ids.at(point),
                                             .uv = o.uv,
                                             .weight = o.weight});
    } else {
      o.point_index = new_index[point];
      out.observations.push_back(o);
    }
  }
  refresh_stats(out);
  return {std::move(out), std::move(changes)};
}

Result<SolveProblem> restore_tracks(const SolveProblem& problem, const TrackChangeSet& changes) {
  SolveProblem out = problem;
  out.track_ids.clear();
  out.points.clear();
  out.observations.clear();
  const std::size_t point_total = problem.points.size() + changes.tracks.size();
  const std::size_t observation_total = problem.observations.size() + changes.observations.size();
  // Old (current) point index -> restored index, and track id -> restored index.
  std::vector<int> moved(problem.points.size(), -1);
  std::map<int, int> restored_index;
  std::size_t next_removed = 0;
  std::size_t next_kept = 0;
  for (std::size_t i = 0; i < point_total; ++i) {
    if (next_removed < changes.tracks.size() && changes.tracks[next_removed].point_index == i) {
      const TrackChangeSet::RemovedTrack& track = changes.tracks[next_removed++];
      restored_index[track.track_id] = static_cast<int>(i);
      out.track_ids.push_back(track.track_id);
      out.points.push_back(track.point);
    } else if (next_kept < problem.points.size()) {
      moved[next_kept] = static_cast<int>(i);
      out.track_ids.push_back(problem.track_ids.at(next_kept));
      out.points.push_back(problem.points[next_kept]);
      ++next_kept;
    } else {
      return Error{"change set does not fit this problem: track positions out of range"};
    }
  }
  if (next_removed != changes.tracks.size() || next_kept != problem.points.size()) {
    return Error{"change set does not fit this problem: track positions out of range"};
  }
  next_removed = 0;
  next_kept = 0;
  for (std::size_t i = 0; i < observation_total; ++i) {
    if (next_removed < changes.observations.size() &&
        changes.observations[next_removed].index == i) {
      const TrackChangeSet::RemovedObservation& o = changes.observations[next_removed++];
      const auto point = restored_index.find(o.track_id);
      if (point == restored_index.end() || o.camera_index < 0 ||
          static_cast<std::size_t>(o.camera_index) >= problem.cameras.size()) {
        return Error{"change set does not fit this problem: observation of track " +
                     std::to_string(o.track_id) + " has no track or camera"};
      }
      out.observations.push_back(ProblemObservation{.camera_index = o.camera_index,
                                                    .point_index = point->second,
                                                    .uv = o.uv,
                                                    .weight = o.weight});
    } else if (next_kept < problem.observations.size()) {
      ProblemObservation o = problem.observations[next_kept++];
      o.point_index = moved.at(static_cast<std::size_t>(o.point_index));
      out.observations.push_back(o);
    } else {
      return Error{"change set does not fit this problem: observation positions out of range"};
    }
  }
  if (next_removed != changes.observations.size()) {
    return Error{"change set does not fit this problem: observation positions out of range"};
  }
  refresh_stats(out);
  return out;
}

Result<CleanOutput> remove_worst_and_resolve(const SolveOutput& solved, double percent,
                                             const SolverOptions& solver,
                                             const BadTrackOptions& options, bool only_bad) {
  if (!(percent >= 0.0 && percent <= 100.0)) {
    return Error{"percent of tracks to remove must be between 0 and 100"};
  }
  if (options.sensitivity <= 0.0) {
    return Error{"bad track sensitivity must be positive"};
  }
  CleanOutput clean;
  clean.before = detect_bad_tracks(solved, options);
  if (clean.before.empty()) {
    return Error{"solve output carries no residuals to judge tracks by"};
  }
  std::vector<TrackVerdict> ranked = clean.before;
  std::stable_sort(ranked.begin(), ranked.end(), [](const TrackVerdict& a, const TrackVerdict& b) {
    return a.badness > b.badness;
  });
  const auto count = static_cast<std::size_t>(
      std::floor(percent / 100.0 * static_cast<double>(ranked.size()) + 1e-9));
  std::vector<int> doomed;
  for (std::size_t i = 0; i < count && i < ranked.size(); ++i) {
    if (!only_bad || ranked[i].bad) {
      doomed.push_back(ranked[i].track_id);
    }
  }
  auto [problem, changes] = remove_tracks(solved.problem, doomed);
  if (problem.points.empty()) {
    return Error{"removing " + std::to_string(doomed.size()) + " tracks leaves none to solve"};
  }
  Result<SolveOutput> again = solve(problem, solver);
  if (!again.ok()) {
    return Error{"re-solve after removing tracks failed: " + again.error().message};
  }
  clean.output = std::move(again.value());
  clean.changes = std::move(changes);
  return clean;
}

Result<std::vector<TrackVerdict>> measure_tracks(const Project& solved,
                                                 const BadTrackOptions& options) {
  Project measured = solved;
  std::set<int> has_point;
  for (const PointEntry& p : solved.points) {
    has_point.insert(p.track_id);
  }
  std::erase_if(measured.tracks, [&](const Track& t) { return !has_point.contains(t.id); });
  if (measured.tracks.empty() || measured.poses.empty()) {
    return std::vector<TrackVerdict>{};
  }
  auto problem = build_problem(measured, ProblemOptions{.ignore_unplaced_frames = true});
  if (!problem.ok()) {
    return problem.error();
  }
  SolverOptions none;
  none.max_iterations = 0;  // evaluate where it stands
  const auto at_rest = solve(problem.value(), none);
  if (!at_rest.ok()) {
    return at_rest.error();
  }
  return detect_bad_tracks(at_rest.value(), options);
}

}  // namespace librecam
