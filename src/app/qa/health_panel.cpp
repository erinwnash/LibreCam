#include "qa/health_panel.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <nlohmann/json.hpp>
#include <numbers>
#include <numeric>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "librecam/bad_tracks.hpp"
#include "librecam/degenerate.hpp"
#include "librecam/geometry.hpp"
#include "librecam/identifiability.hpp"
#include "librecam/pipeline.hpp"
#include "librecam/problem.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/track/quality.hpp"

namespace librecam {

namespace {

using Json = nlohmann::json;
constexpr double kPi = std::numbers::pi;
constexpr double kRadToDeg = 180.0 / std::numbers::pi;
constexpr double kDegToRad = std::numbers::pi / 180.0;

[[nodiscard]] double percentile(std::vector<double> xs, double p) {
  if (xs.empty()) {
    return 0.0;
  }
  std::ranges::sort(xs);
  const double idx = p * static_cast<double>(xs.size() - 1);
  const auto lo = static_cast<std::size_t>(std::floor(idx));
  const auto hi = static_cast<std::size_t>(std::ceil(idx));
  const double t = idx - static_cast<double>(lo);
  return (1.0 - t) * xs[lo] + t * xs[hi];
}

[[nodiscard]] std::string format_double(double val, int precision = 2) {
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(precision) << val;
  return ss.str();
}

[[nodiscard]] std::string_view severity_str(Severity s) {
  switch (s) {
    case Severity::kInfo:
      return "INFO";
    case Severity::kWarning:
      return "WARNING";
    case Severity::kCritical:
      return "CRITICAL";
  }
  return "WARNING";
}

[[nodiscard]] std::string_view default_advice_for_code(std::string_view code) {
  if (code == "low_parallax") {
    return "Move the camera laterally (dolly or truck) rather than panning in place to create "
           "sufficient triangulation baseline.";
  }
  if (code == "near_planar") {
    return "Add tracking features at varying scene depths (foreground and background) to avoid "
           "planar homography degeneracy.";
  }
  if (code == "pure_pan" || code == "nodal_mode") {
    return "If the shot is a nodal pan, use nodal camera solve mode; otherwise, introduce "
           "translational camera motion.";
  }
  if (code == "focal_depth_ambiguity") {
    return "Fix the camera focal length to a known calibrated value or add camera motion with "
           "depth variation.";
  }
  if (code == "bad_tracks") {
    return "Inspect offending tracks in the Deviation Browser, remove outliers, or gate unstable "
           "frame intervals.";
  }
  if (code == "high_rms") {
    return "Check for tracking drift, verify sensor and focal length settings, or re-run "
           "self-calibration.";
  }
  if (code == "unregistered_frames") {
    return "Add additional continuous tracks across the gap to link unregistered frames into the "
           "trajectory.";
  }
  return "Review scene geometry and feature distribution.";
}

}  // namespace

LibreCam::PanelRegistry::Descriptor HealthPanel::descriptor() {
  return LibreCam::PanelRegistry::Descriptor{.id = std::string(kPanelId), .name = "Solve Health"};
}

HealthPanel::HealthPanel() = default;

HealthPanel::HealthPanel(Project& project, SelectionModel* selection)
    : project_(&project), selection_(selection) {
  refresh();
}

HealthPanel::HealthPanel(Project* project, SelectionModel* selection)
    : project_(project), selection_(selection) {
  refresh();
}

HealthPanel::HealthPanel(const HealthReport& report, SelectionModel* selection)
    : selection_(selection) {
  set_report(report);
}

HealthPanel::HealthPanel(Project* project, const HealthReport& report, SelectionModel* selection)
    : project_(project), selection_(selection) {
  set_report(report);
}

HealthPanel::~HealthPanel() = default;

HealthPanel::HealthPanel(HealthPanel&&) noexcept = default;
HealthPanel& HealthPanel::operator=(HealthPanel&&) noexcept = default;

const HealthWarning& HealthPanel::warning_at(std::size_t index) const {
  return warnings_.at(index);
}

const HealthWarning* HealthPanel::find_warning(std::string_view code) const noexcept {
  for (const auto& w : warnings_) {
    if (w.code == code) {
      return &w;
    }
  }
  return nullptr;
}

bool HealthPanel::has_warning(std::string_view code) const noexcept {
  return find_warning(code) != nullptr;
}

bool HealthPanel::has_critical_warnings() const noexcept {
  for (const auto& w : warnings_) {
    if (w.severity == Severity::kCritical) {
      return true;
    }
  }
  return false;
}

void HealthPanel::add_warning(HealthWarning warning) {
  warnings_.push_back(std::move(warning));
}

void HealthPanel::clear_warnings() {
  warnings_.clear();
}

void HealthPanel::set_project(Project* project) {
  project_ = project;
  refresh();
}

void HealthPanel::set_report(const HealthReport& report) {
  raw_report_ = report;
  rms_px_ = report.rms_px;
  parallax_ = report.parallax;
  registered_frames_ = report.registered_frames;
  total_frames_ = report.frames > 0 ? report.frames : report.registered_frames;
  points_count_ = report.points;
  pipeline_mode_ = report.mode;
  shot_kind_ = report.classified_as;
  solve_strategy_ = report.strategy;

  depth_uncertainty_median_ = report.depth_uncertainty_median;
  depth_uncertainty_p90_ = report.depth_uncertainty_p90;
  depth_uncertainty_min_ = 0.0;
  depth_uncertainty_max_ = report.depth_uncertainty_p90 * 1.5;

  bad_tracks_ = report.bad_tracks;
  notes_ = report.notes;

  populate_warnings_from_report();
  if (project_ != nullptr) {
    enrich_warning_links();
  }
}

void HealthPanel::populate_warnings_from_report() {
  warnings_.clear();

  for (const auto& w : raw_report_.warnings) {
    HealthWarning hw;
    hw.severity = w.severity;
    hw.code = w.code;
    hw.message = w.message;
    hw.advice =
        w.capture_improvement.empty() ? default_advice_for_code(w.code) : w.capture_improvement;
    warnings_.push_back(std::move(hw));
  }

  if (!bad_tracks_.empty()) {
    HealthWarning bad_w;
    bad_w.severity = Severity::kWarning;
    bad_w.code = "bad_tracks";
    bad_w.message =
        std::to_string(bad_tracks_.size()) + " tracks judged bad (large residual or jump).";
    bad_w.advice = default_advice_for_code("bad_tracks");
    for (const auto& bt : bad_tracks_) {
      bad_w.offending_track_ids.push_back(bt.track_id);
    }
    warnings_.push_back(std::move(bad_w));
  }

  if (rms_px_ > 2.0) {
    HealthWarning rms_w;
    rms_w.severity = Severity::kWarning;
    rms_w.code = "high_rms";
    rms_w.message = "Reprojection RMS (" + format_double(rms_px_, 2) + " px) is elevated.";
    rms_w.advice = default_advice_for_code("high_rms");
    warnings_.push_back(std::move(rms_w));
  }
}

void HealthPanel::refresh() {
  if (project_ == nullptr) {
    return;
  }
  compute_from_project();
}

void HealthPanel::compute_from_project() {
  if (project_ == nullptr) {
    return;
  }

  warnings_.clear();
  bad_tracks_.clear();
  notes_.clear();

  // If poses or points are empty, project is not solved
  if (project_->poses.empty() || project_->points.empty()) {
    rms_px_ = 0.0;
    registered_frames_ = 0;
    points_count_ = 0;
    total_frames_ = static_cast<int>(project_->poses.size());
    parallax_ = ParallaxDistribution{};
    depth_uncertainty_median_ = 0.0;
    depth_uncertainty_p90_ = 0.0;
    depth_uncertainty_min_ = 0.0;
    depth_uncertainty_max_ = 0.0;

    const ShotClassification shot = classify_shot(*project_);
    shot_kind_ = shot.kind;
    notes_.push_back(std::string("classified as ") + to_string(shot.kind) + ": " + shot.reason);
    return;
  }

  registered_frames_ = static_cast<int>(project_->poses.size());
  points_count_ = static_cast<int>(project_->points.size());

  // Frame span
  int min_frame = std::numeric_limits<int>::max();
  int max_frame = std::numeric_limits<int>::min();
  for (const auto& pose : project_->poses) {
    min_frame = std::min(min_frame, pose.frame);
    max_frame = std::max(max_frame, pose.frame);
  }
  for (const auto& track : project_->tracks) {
    for (const auto& obs : track.observations) {
      min_frame = std::min(min_frame, obs.frame);
      max_frame = std::max(max_frame, obs.frame);
    }
  }
  for (const auto& tracker : project_->trackers) {
    for (const auto& [frame, _] : tracker.samples()) {
      min_frame = std::min(min_frame, frame);
      max_frame = std::max(max_frame, frame);
    }
  }
  total_frames_ = (min_frame <= max_frame) ? (max_frame - min_frame + 1) : registered_frames_;
  if (total_frames_ < registered_frames_) {
    total_frames_ = registered_frames_;
  }

  // 1. Reprojection RMS and track/frame statistics
  double sum_sq = 0.0;
  std::size_t obs_count = 0;
  std::map<int, double> track_sq_sums;
  std::map<int, std::size_t> track_counts;
  std::map<int, std::pair<int, double>> track_worst_residuals;  // track_id -> {frame, max_res}
  std::map<int, double> frame_sq_sums;
  std::map<int, std::size_t> frame_counts;

  const std::vector<Track>& tracks = project_->tracks;
  for (const auto& track : tracks) {
    const std::map<int, double> residuals = track::solved_residuals(*project_, track.id);
    for (const auto& [frame, res] : residuals) {
      const double r2 = res * res;
      sum_sq += r2;
      obs_count++;

      track_sq_sums[track.id] += r2;
      track_counts[track.id]++;
      if (res > track_worst_residuals[track.id].second) {
        track_worst_residuals[track.id] = {frame, res};
      }

      frame_sq_sums[frame] += r2;
      frame_counts[frame]++;
    }
  }

  // Also include trackers not in project_->tracks if any
  for (const auto& tracker : project_->trackers) {
    if (track_counts.find(tracker.id) != track_counts.end()) {
      continue;
    }
    const std::map<int, double> residuals = track::solved_residuals(*project_, tracker.id);
    for (const auto& [frame, res] : residuals) {
      const double r2 = res * res;
      sum_sq += r2;
      obs_count++;

      track_sq_sums[tracker.id] += r2;
      track_counts[tracker.id]++;
      if (res > track_worst_residuals[tracker.id].second) {
        track_worst_residuals[tracker.id] = {frame, res};
      }

      frame_sq_sums[frame] += r2;
      frame_counts[frame]++;
    }
  }

  rms_px_ = (obs_count > 0) ? std::sqrt(sum_sq / static_cast<double>(obs_count)) : 0.0;

  // 2. Parallax Distribution
  std::map<int, Vec3> camera_centers;
  for (const auto& p : project_->poses) {
    camera_centers[p.frame] = p.camera_from_world.inverse().translation();
  }

  std::map<int, std::vector<int>> point_frames;
  for (const auto& track : tracks) {
    for (const auto& obs : track.observations) {
      if (camera_centers.find(obs.frame) != camera_centers.end()) {
        point_frames[track.id].push_back(obs.frame);
      }
    }
  }
  for (const auto& tracker : project_->trackers) {
    if (point_frames.find(tracker.id) != point_frames.end()) {
      continue;
    }
    for (const auto& [frame, _] : tracker.samples()) {
      if (camera_centers.find(frame) != camera_centers.end()) {
        point_frames[tracker.id].push_back(frame);
      }
    }
  }

  std::vector<double> parallax_angles;
  std::map<int, double> track_parallax;
  for (const auto& pt : project_->points) {
    const auto it = point_frames.find(pt.track_id);
    if (it == point_frames.end() || it->second.size() < 2) {
      continue;
    }
    const std::vector<int>& frames = it->second;
    double widest = 0.0;
    const std::size_t step = std::max<std::size_t>(1, frames.size() / 8);
    for (std::size_t a = 0; a < frames.size(); a += step) {
      for (std::size_t b = a + 1; b < frames.size(); b += step) {
        const Vec3 ra = (camera_centers[frames[a]] - pt.position).normalized();
        const Vec3 rb = (camera_centers[frames[b]] - pt.position).normalized();
        widest = std::max(widest, std::acos(std::clamp(ra.dot(rb), -1.0, 1.0)) * kRadToDeg);
      }
    }
    parallax_angles.push_back(widest);
    track_parallax[pt.track_id] = widest;
  }

  if (!parallax_angles.empty()) {
    std::ranges::sort(parallax_angles);
    parallax_.minimum = parallax_angles.front();
    parallax_.median = percentile(parallax_angles, 0.5);
    parallax_.p90 = percentile(parallax_angles, 0.9);
    parallax_.maximum = parallax_angles.back();

    // 3. Depth Uncertainty Secondary: sigma_z / z = RMS / (f * theta_rad)
    const double fx = (project_->camera.fx > 0.0) ? project_->camera.fx : 1000.0;
    std::vector<double> uncertainties;
    uncertainties.reserve(parallax_angles.size());
    for (const double deg : parallax_angles) {
      const double rad = std::max(deg, 0.01) * kDegToRad;
      uncertainties.push_back(rms_px_ / (fx * rad));
    }
    std::ranges::sort(uncertainties);
    depth_uncertainty_median_ = percentile(uncertainties, 0.5);
    depth_uncertainty_p90_ = percentile(uncertainties, 0.9);
    depth_uncertainty_min_ = uncertainties.front();
    depth_uncertainty_max_ = uncertainties.back();
  }

  // 4. Degeneracy analysis via core
  const auto prob_res = build_problem(*project_, librecam::ProblemOptions{.ignore_unplaced_frames = true});
  if (prob_res.ok()) {
    const auto degen_res = analyze_degeneracy(prob_res.value());
    if (degen_res.ok()) {
      for (const auto& w : degen_res.value().warnings) {
        HealthWarning hw;
        hw.severity = w.severity;
        hw.code = w.code;
        hw.message = w.message;
        hw.advice =
            w.capture_improvement.empty() ? default_advice_for_code(w.code) : w.capture_improvement;
        warnings_.push_back(std::move(hw));
      }
    }
  }

  // 5. Bad tracks and outlier detection
  std::vector<double> track_rms_vals;
  for (const auto& [tid, sq] : track_sq_sums) {
    const std::size_t count = track_counts[tid];
    if (count > 0) {
      track_rms_vals.push_back(std::sqrt(sq / static_cast<double>(count)));
    }
  }
  const double median_track_rms = percentile(track_rms_vals, 0.5);

  std::vector<int> bad_track_ids;
  std::vector<int> bad_frames;
  for (const auto& [tid, sq] : track_sq_sums) {
    const std::size_t count = track_counts[tid];
    if (count == 0) {
      continue;
    }
    const double trk_rms = std::sqrt(sq / static_cast<double>(count));
    const double worst_res = track_worst_residuals[tid].second;
    if (trk_rms > std::max(3.0 * median_track_rms, 3.0) || worst_res > 10.0) {
      bad_track_ids.push_back(tid);
      const int wf = track_worst_residuals[tid].first;
      if (wf > 0) {
        bad_frames.push_back(wf);
      }
      TrackVerdict v;
      v.track_id = tid;
      v.length = static_cast<int>(count);
      v.rms_px = trk_rms;
      v.max_px = worst_res;
      v.bad = true;
      bad_tracks_.push_back(v);
    }
  }

  if (!bad_track_ids.empty() && !has_warning("bad_tracks")) {
    HealthWarning bad_w;
    bad_w.severity = Severity::kWarning;
    bad_w.code = "bad_tracks";
    bad_w.message =
        std::to_string(bad_track_ids.size()) + " tracks have excessive reprojection residual.";
    bad_w.advice = default_advice_for_code("bad_tracks");
    bad_w.offending_track_ids = bad_track_ids;
    std::ranges::sort(bad_frames);
    const auto [bad_it, bad_end] = std::ranges::unique(bad_frames);
    bad_frames.erase(bad_it, bad_end);
    bad_w.offending_frames = bad_frames;
    warnings_.push_back(std::move(bad_w));
  }

  // 6. High overall RMS check
  if (rms_px_ > 2.0 && !has_warning("high_rms")) {
    HealthWarning rms_w;
    rms_w.severity = Severity::kWarning;
    rms_w.code = "high_rms";
    rms_w.message = "Reprojection RMS (" + format_double(rms_px_, 2) + " px) is elevated.";
    rms_w.advice = default_advice_for_code("high_rms");
    // Link top offending tracks and frames
    std::vector<std::pair<double, int>> ranked_tracks;
    ranked_tracks.reserve(track_sq_sums.size());
    for (const auto& [tid, sq] : track_sq_sums) {
      ranked_tracks.emplace_back(sq / static_cast<double>(track_counts[tid]), tid);
    }
    std::ranges::sort(ranked_tracks, std::greater<>{});
    for (std::size_t i = 0; i < std::min<std::size_t>(ranked_tracks.size(), 5); ++i) {
      rms_w.offending_track_ids.push_back(ranked_tracks[i].second);
      const int wf = track_worst_residuals[ranked_tracks[i].second].first;
      if (wf > 0) {
        rms_w.offending_frames.push_back(wf);
      }
    }
    warnings_.push_back(std::move(rms_w));
  }

  // 7. Unregistered frames check
  if (registered_frames_ < total_frames_ && !has_warning("unregistered_frames")) {
    std::set<int> reg_set;
    for (const auto& p : project_->poses) {
      reg_set.insert(p.frame);
    }
    std::vector<int> missing_frames;
    for (int f = min_frame; f <= max_frame; ++f) {
      if (reg_set.find(f) == reg_set.end()) {
        missing_frames.push_back(f);
      }
    }
    HealthWarning unreg_w;
    unreg_w.severity = Severity::kCritical;
    unreg_w.code = "unregistered_frames";
    unreg_w.message = std::to_string(missing_frames.size()) +
                      " frames could not be registered in the solved camera path.";
    unreg_w.advice = default_advice_for_code("unregistered_frames");
    unreg_w.offending_frames = std::move(missing_frames);
    warnings_.push_back(std::move(unreg_w));
  }

  enrich_warning_links();
}

void HealthPanel::enrich_warning_links() {
  if (project_ == nullptr) {
    return;
  }

  // Build index of track residuals and point parallax
  std::map<int, std::pair<int, double>> track_worst;  // track_id -> {frame, max_res}
  for (const auto& track : project_->tracks) {
    const std::map<int, double> residuals = track::solved_residuals(*project_, track.id);
    for (const auto& [frame, res] : residuals) {
      if (res > track_worst[track.id].second) {
        track_worst[track.id] = {frame, res};
      }
    }
  }
  for (const auto& tracker : project_->trackers) {
    if (track_worst.find(tracker.id) != track_worst.end()) {
      continue;
    }
    const std::map<int, double> residuals = track::solved_residuals(*project_, tracker.id);
    for (const auto& [frame, res] : residuals) {
      if (res > track_worst[tracker.id].second) {
        track_worst[tracker.id] = {frame, res};
      }
    }
  }

  // Camera centers for parallax
  std::map<int, Vec3> camera_centers;
  for (const auto& p : project_->poses) {
    camera_centers[p.frame] = p.camera_from_world.inverse().translation();
  }

  std::map<int, double> point_parallax_map;
  for (const auto& pt : project_->points) {
    std::vector<int> observed_frames;
    for (const auto& track : project_->tracks) {
      if (track.id == pt.track_id) {
        for (const auto& obs : track.observations) {
          observed_frames.push_back(obs.frame);
        }
      }
    }
    double widest = 0.0;
    for (std::size_t a = 0; a < observed_frames.size(); ++a) {
      for (std::size_t b = a + 1; b < observed_frames.size(); ++b) {
        if (camera_centers.find(observed_frames[a]) != camera_centers.end() &&
            camera_centers.find(observed_frames[b]) != camera_centers.end()) {
          const Vec3 ra = (camera_centers[observed_frames[a]] - pt.position).normalized();
          const Vec3 rb = (camera_centers[observed_frames[b]] - pt.position).normalized();
          widest = std::max(widest, std::acos(std::clamp(ra.dot(rb), -1.0, 1.0)) * kRadToDeg);
        }
      }
    }
    point_parallax_map[pt.track_id] = widest;
  }

  for (auto& w : warnings_) {
    // If warning has no tracks linked yet, populate based on code
    if (w.offending_track_ids.empty()) {
      if (w.code == "low_parallax" || w.code == "focal_depth_ambiguity") {
        const double cutoff = std::max(2.0, parallax_.median);
        for (const auto& [tid, par] : point_parallax_map) {
          if (par < cutoff) {
            w.offending_track_ids.push_back(tid);
          }
        }
      } else if (w.code == "near_planar") {
        for (const auto& pt : project_->points) {
          w.offending_track_ids.push_back(pt.track_id);
        }
      } else if (w.code == "bad_tracks") {
        for (const auto& bt : bad_tracks_) {
          w.offending_track_ids.push_back(bt.track_id);
        }
      }
    }

    // Populate offending frames from tracks if empty
    if (w.offending_frames.empty()) {
      if (w.code == "pure_pan" || w.code == "nodal_mode") {
        for (const auto& p : project_->poses) {
          if (p.camera_from_world.translation().norm() < 1e-4) {
            w.offending_frames.push_back(p.frame);
          }
        }
      } else {
        std::set<int> frames;
        for (int tid : w.offending_track_ids) {
          const auto it = track_worst.find(tid);
          if (it != track_worst.end() && it->second.first > 0) {
            frames.insert(it->second.first);
          }
        }
        w.offending_frames.assign(frames.begin(), frames.end());
      }
    }

    // Sort and deduplicate
    std::ranges::sort(w.offending_track_ids);
    const auto [track_it, track_end] = std::ranges::unique(w.offending_track_ids);
    w.offending_track_ids.erase(track_it, track_end);

    std::ranges::sort(w.offending_frames);
    const auto [frame_it, frame_end] = std::ranges::unique(w.offending_frames);
    w.offending_frames.erase(frame_it, frame_end);
  }
}

// ---------------------------------------------------------------------------
// Requirement 1: Warnings link to offending trackers/frames
// ---------------------------------------------------------------------------

void HealthPanel::click_warning_track(std::size_t warning_index, int track_id) {
  if (warning_index >= warnings_.size()) {
    return;
  }

  // Jump to offending frame for this track
  const auto& w = warnings_[warning_index];
  int jump_target = 0;

  // First check if track has a worst frame recorded in project
  if (project_ != nullptr) {
    const std::map<int, double> residuals = track::solved_residuals(*project_, track_id);
    double worst_res = -1.0;
    for (const auto& [frame, res] : residuals) {
      if (res > worst_res) {
        worst_res = res;
        jump_target = frame;
      }
    }
  }

  // Fallback to warning's offending frames
  if (jump_target == 0 && !w.offending_frames.empty()) {
    jump_target = w.offending_frames.front();
  }

  if (jump_target > 0) {
    jump_to_frame(jump_target, false);
  }

  if (selection_ != nullptr) {
    selection_->select_track(track_id);
  }
}

void HealthPanel::click_warning_frame(std::size_t warning_index, int frame) {
  if (warning_index >= warnings_.size()) {
    return;
  }
  jump_to_frame(frame, true);
}

void HealthPanel::click_warning(std::size_t warning_index) {
  if (warning_index >= warnings_.size()) {
    return;
  }
  const auto& w = warnings_[warning_index];
  if (!w.offending_frames.empty()) {
    jump_to_frame(w.offending_frames.front(), w.offending_track_ids.empty());
  }
  if (!w.offending_track_ids.empty() && selection_ != nullptr) {
    selection_->select_track(w.offending_track_ids.front());
  }
}

void HealthPanel::set_jump_callback(JumpCallback callback) {
  jump_callback_ = std::move(callback);
}

void HealthPanel::jump_to_frame(int frame, bool update_selection) {
  current_frame_ = frame;
  if (jump_callback_) {
    jump_callback_(frame);
  }
  if (update_selection && selection_ != nullptr) {
    selection_->select_frame(frame);
  }
}

// ---------------------------------------------------------------------------
// Requirement 2: Copyable report text & Clipboard
// ---------------------------------------------------------------------------

std::string HealthPanel::report_text() const {
  std::ostringstream ss;
  ss << "================================================================================\n";
  ss << "LIBRECAM SOLVE HEALTH REPORT\n";
  ss << "================================================================================\n\n";

  // Measured Data First
  ss << "[MEASURED DATA]\n";
  ss << "Reprojection RMS:           " << format_double(rms_px_, 2) << " px\n";
  ss << "Registered Frames:          " << registered_frames_ << " / " << total_frames_ << "\n";
  ss << "Solved 3D Points:           " << points_count_ << "\n";
  ss << "Parallax Distribution:\n";
  ss << "  Minimum:                  " << format_double(parallax_.minimum, 2) << "°\n";
  ss << "  Median:                   " << format_double(parallax_.median, 2) << "°\n";
  ss << "  P90 (90th percentile):    " << format_double(parallax_.p90, 2) << "°\n";
  ss << "  Maximum:                  " << format_double(parallax_.maximum, 2) << "°\n\n";

  // Uncertainty Secondary
  ss << "[UNCERTAINTY]\n";
  ss << "Relative Depth Uncertainty (sigma_z / z):\n";
  ss << "  Median:                   " << format_double(depth_uncertainty_median_, 4) << "\n";
  ss << "  P90 (90th percentile):    " << format_double(depth_uncertainty_p90_, 4) << "\n\n";

  // Degenerate Warnings & Plain-Language Advice
  ss << "[DEGENERATE WARNINGS & ADVICE]\n";
  if (warnings_.empty()) {
    ss << "No degenerate warnings detected. Solve is well-conditioned.\n";
  } else {
    for (const auto& w : warnings_) {
      ss << "* [" << severity_str(w.severity) << "] " << w.code << ": " << w.message << "\n";
      ss << "  Advice: " << w.advice << "\n";
      if (!w.offending_track_ids.empty()) {
        ss << "  Offending Trackers: ";
        for (std::size_t j = 0; j < w.offending_track_ids.size(); ++j) {
          if (j > 0) ss << ", ";
          ss << "#" << w.offending_track_ids[j];
        }
        ss << "\n";
      }
      if (!w.offending_frames.empty()) {
        ss << "  Offending Frames: ";
        for (std::size_t j = 0; j < w.offending_frames.size(); ++j) {
          if (j > 0) ss << ", ";
          ss << w.offending_frames[j];
        }
        ss << "\n";
      }
      ss << "\n";
    }
  }

  if (!notes_.empty()) {
    ss << "[PIPELINE NOTES]\n";
    for (const auto& note : notes_) {
      ss << "- " << note << "\n";
    }
    ss << "\n";
  }

  return ss.str();
}

std::string HealthPanel::to_markdown() const {
  std::ostringstream ss;
  ss << "# LibreCam Solve Health Report\n\n";

  // Measured Data First
  ss << "## Measured Data\n";
  ss << "- **Reprojection RMS:** " << format_double(rms_px_, 2) << " px\n";
  ss << "- **Registered Frames:** " << registered_frames_ << " / " << total_frames_ << "\n";
  ss << "- **Solved 3D Points:** " << points_count_ << "\n";
  ss << "- **Parallax Distribution:**\n";
  ss << "  - Minimum: " << format_double(parallax_.minimum, 2) << "°\n";
  ss << "  - Median: " << format_double(parallax_.median, 2) << "°\n";
  ss << "  - P90: " << format_double(parallax_.p90, 2) << "°\n";
  ss << "  - Maximum: " << format_double(parallax_.maximum, 2) << "°\n\n";

  // Uncertainty Secondary
  ss << "## Uncertainty\n";
  ss << "- **Relative Depth Uncertainty (sigma_z / z):**\n";
  ss << "  - Median: " << format_double(depth_uncertainty_median_, 4) << "\n";
  ss << "  - P90: " << format_double(depth_uncertainty_p90_, 4) << "\n\n";

  // Degenerate Warnings & Advice
  ss << "## Degenerate Warnings & Advice\n";
  if (warnings_.empty()) {
    ss << "_No degenerate warnings detected. Solve is well-conditioned._\n\n";
  } else {
    for (const auto& w : warnings_) {
      ss << "### [" << severity_str(w.severity) << "] " << w.code << "\n";
      ss << "> " << w.message << "\n\n";
      ss << "**Advice:** " << w.advice << "\n\n";
      if (!w.offending_track_ids.empty()) {
        ss << "- **Offending Trackers:** ";
        for (std::size_t j = 0; j < w.offending_track_ids.size(); ++j) {
          if (j > 0) ss << ", ";
          ss << "[Tracker " << w.offending_track_ids[j] << "](tracker://"
             << w.offending_track_ids[j] << ")";
        }
        ss << "\n";
      }
      if (!w.offending_frames.empty()) {
        ss << "- **Offending Frames:** ";
        for (std::size_t j = 0; j < w.offending_frames.size(); ++j) {
          if (j > 0) ss << ", ";
          ss << "[Frame " << w.offending_frames[j] << "](frame://" << w.offending_frames[j] << ")";
        }
        ss << "\n";
      }
      ss << "\n";
    }
  }

  if (!notes_.empty()) {
    ss << "## Pipeline Notes\n";
    for (const auto& note : notes_) {
      ss << "- " << note << "\n";
    }
    ss << "\n";
  }

  return ss.str();
}

void HealthPanel::copy_to_clipboard() {
  clipboard_text_ = report_text();
  if (clipboard_callback_) {
    clipboard_callback_(clipboard_text_);
  }
}

void HealthPanel::set_clipboard_callback(ClipboardCallback callback) {
  clipboard_callback_ = std::move(callback);
}

// ---------------------------------------------------------------------------
// Scripting & JSON API
// ---------------------------------------------------------------------------

std::string HealthPanel::to_json() const {
  Json root;
  root["measured_data"] = {
      {"rms_px", rms_px_},
      {"registered_frames", registered_frames_},
      {"total_frames", total_frames_},
      {"points_count", points_count_},
      {"parallax",
       {{"min", parallax_.minimum},
        {"median", parallax_.median},
        {"p90", parallax_.p90},
        {"max", parallax_.maximum}}},
  };

  root["uncertainty"] = {
      {"depth_uncertainty_median", depth_uncertainty_median_},
      {"depth_uncertainty_p90", depth_uncertainty_p90_},
      {"depth_uncertainty_min", depth_uncertainty_min_},
      {"depth_uncertainty_max", depth_uncertainty_max_},
  };

  Json warnings_arr = Json::array();
  for (const auto& w : warnings_) {
    Json w_json;
    w_json["code"] = w.code;
    w_json["severity"] = severity_str(w.severity);
    w_json["message"] = w.message;
    w_json["advice"] = w.advice;
    w_json["offending_track_ids"] = w.offending_track_ids;
    w_json["offending_frames"] = w.offending_frames;
    warnings_arr.push_back(std::move(w_json));
  }
  root["warnings"] = warnings_arr;
  root["notes"] = notes_;
  root["report_text"] = report_text();
  return root.dump(2);
}

std::string HealthPanel::execute_script_action(const std::string& action,
                                               const std::string& json_args) {
  Json res;
  res["success"] = false;

  try {
    const Json args = json_args.empty() ? Json::object() : Json::parse(json_args);

    if (action == "copy_report" || action == "copy_to_clipboard") {
      copy_to_clipboard();
      res["success"] = true;
      res["clipboard_text"] = clipboard_text_;
    } else if (action == "get_report_text") {
      res["success"] = true;
      res["report_text"] = report_text();
    } else if (action == "jump_to_frame") {
      const int frame = args.value("frame", 0);
      jump_to_frame(frame);
      res["success"] = true;
      res["current_frame"] = current_frame_;
    } else if (action == "click_warning") {
      const auto idx = static_cast<std::size_t>(args.value("warning_index", 0));
      click_warning(idx);
      res["success"] = true;
      res["current_frame"] = current_frame_;
    } else if (action == "click_warning_track") {
      const auto idx = static_cast<std::size_t>(args.value("warning_index", 0));
      const int tid = args.value("track_id", 0);
      click_warning_track(idx, tid);
      res["success"] = true;
      res["current_frame"] = current_frame_;
    } else if (action == "click_warning_frame") {
      const auto idx = static_cast<std::size_t>(args.value("warning_index", 0));
      const int frame = args.value("frame", 0);
      click_warning_frame(idx, frame);
      res["success"] = true;
      res["current_frame"] = current_frame_;
    } else if (action == "refresh") {
      refresh();
      res["success"] = true;
    } else {
      res["error"] = "unknown action: " + action;
    }
  } catch (const std::exception& e) {
    res["success"] = false;
    res["error"] = e.what();
  }

  return res.dump();
}

}  // namespace librecam
