#include "session/session.hpp"

#include "librecam/proxy_shapes.hpp"

#include "librecam/output_guard.hpp"
#include <atomic>
#include <cstdlib>
#include <thread>
#include <OpenImageIO/imageio.h>
#include <cstdio>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <Eigen/Eigenvalues>
#include <Eigen/SVD>
#include <ctime>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <format>
#include <numbers>
#include <set>

#include "librecam/problem.hpp"
#include "librecam/solver.hpp"
#include <utility>

#include "librecam/bad_tracks.hpp"
#include "librecam/export/alembic.hpp"
#include "librecam/export/basic.hpp"
#include "librecam/export/colmap.hpp"
#include "librecam/export/dcc.hpp"
#include "librecam/export/exporter.hpp"
#include "librecam/export/lens_export.hpp"
#include "librecam/squeeze_detect.hpp"
#include "librecam/export/proxy_mesh_io.hpp"
#include "librecam/export/nuke.hpp"
#include "librecam/passive_points.hpp"
#include "librecam/export/usd.hpp"
#include "librecam/filmback.hpp"
#include "librecam/lens_inverse.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/lens_stage.hpp"
#include "librecam/lens_warp.hpp"
#include "librecam/geometry.hpp"
#include "librecam/moving_tracks.hpp"
#include "librecam/track/zncc.hpp"
#include "librecam/sfm.hpp"
#include "librecam/track/driver.hpp"
#include "librecam/track/modes.hpp"
#include "librecam/track_edit.hpp"
#include "librecam/track_import.hpp"
#include "librecam/tracker.hpp"

namespace librecam {

namespace {

// The single-channel image the trackers see: the default channel mix of a tracker.
track::GrayImage to_gray(const ImageFrame& frame) {
  const ChannelFilter mix;
  track::GrayImage out(frame.width, frame.height);
  for (int y = 0; y < frame.height; ++y) {
    for (int x = 0; x < frame.width; ++x) {
      const float* p = frame.pixel(x, y);
      out.at(x, y) = static_cast<float>(mix.rgb_weights[0] * p[0] + mix.rgb_weights[1] * p[1] +
                                        mix.rgb_weights[2] * p[2]);
    }
  }
  return out;
}

Error no_sequence() {
  return Error{"no image sequence is open"};
}

}  // namespace

Session::Session() = default;
Session::~Session() = default;

namespace {

/// The pixel aspect the plate's own metadata states (EXR "pixelAspectRatio" and the like), when it is a sensible
/// number other than 1; 1 when the file says nothing or says square.
double pixel_aspect_from_metadata(const nlohmann::json& metadata) {
  if (!metadata.is_object()) {
    return 1.0;
  }
  for (const char* name : {"PixelAspectRatio", "pixelAspectRatio", "pixel_aspect_ratio"}) {
    const auto it = metadata.find(name);
    if (it != metadata.end() && it->is_number()) {
      const double v = it->get<double>();
      if (std::isfinite(v) && v >= 0.25 && v <= 4.0 && std::abs(v - 1.0) > 0.01) {
        return v;
      }
    }
  }
  return 1.0;
}

}  // namespace

std::optional<double> frame_rate_from_metadata(const nlohmann::json& metadata) {
  if (!metadata.is_object()) {
    return std::nullopt;
  }
  for (const char* name : {"FramesPerSecond", "framesPerSecond", "dpx:FramesPerSecond", "fps"}) {
    const auto it = metadata.find(name);
    if (it == metadata.end()) {
      continue;
    }
    double v = 0.0;
    if (it->is_number()) {
      v = it->get<double>();
    } else if (it->is_string()) {
      const std::string text = it->get<std::string>();
      try {
        if (const auto slash = text.find('/'); slash != std::string::npos) {
          const double den = std::stod(text.substr(slash + 1));
          v = den != 0.0 ? std::stod(text.substr(0, slash)) / den : 0.0;
        } else {
          v = std::stod(text);
        }
      } catch (const std::exception&) {
        v = 0.0;
      }
    }
    if (std::isfinite(v) && v >= 1.0 && v <= 1000.0) {
      return v;
    }
  }
  return std::nullopt;
}

Status Session::open_sequence(const std::filesystem::path& spec,
                              std::optional<std::pair<int, int>> frame_range) {
  stop_disk_fills();  // a background cache fill reads the plate: it stops before the plate changes
  ImageSourceOptions options;
  options.frame_range = frame_range;
  auto opened = open_image_source(spec, options);
  if (!opened.ok()) {
    return opened.error();
  }
  auto first = opened.value()->frame(opened.value()->first_frame());
  if (!first.ok()) {
    return first.error();
  }
  Project fresh;
  fresh.camera.image_width = first.value()->width;
  fresh.camera.image_height = first.value()->height;
  // The squeeze is part of the camera from the start: an anamorphic plate says so in its own metadata (the pixel
  // aspect of the file). Without that it is square, and the solve looks for a squeeze in the tracks.
  const double squeeze = pixel_aspect_from_metadata(first.value()->metadata);
  // No focal length is known: a moderate lens is assumed and carried as an estimate. It is a vertical focal length
  // of the desqueezed picture (width times the squeeze), with fx following from the squeeze.
  fresh.camera.fy =
      std::max(static_cast<double>(first.value()->width) * squeeze, static_cast<double>(first.value()->height));
  fresh.camera.fx = fresh.camera.fy / squeeze;
  fresh.camera.cx = 0.5 * (first.value()->width - 1.0);
  fresh.camera.cy = 0.5 * (first.value()->height - 1.0);
  fresh.camera.source = ParamSource::kEstimated;
  if (std::abs(squeeze - 1.0) > 1e-9) {
    set_camera_pixel_aspect(fresh.camera, squeeze);
    fresh.extra["squeeze"] = {{"source", "metadata"}, {"confidence", 1.0}};
  }
  // The frame rate the files carry, when they carry one; otherwise it stays to be set (24 until then).
  if (const auto rate = frame_rate_from_metadata(first.value()->metadata)) {
    fresh.extra["fps"] = *rate;
  }
  source_ = std::move(opened.value());
  spec_ = spec;
  project_ = std::move(fresh);
  depth_.reset();  // a new project: the old shot's depth pass does not belong to it
  depth_problem_.clear();
  health_.reset();
  reset_gray();
  clear_undo();
  track_range_.reset();  // a work range and a region belonged to the sequence that was open
  region_outline_.clear();
  region_blocked_.clear();
  region_frame_ = -1;
  matte_.clear();
  matte_spec_.clear();
  scan_.reset();  // read again from the new project's record when asked
  versions_.clear();
  moving_judged_.clear();
  edited_ = false;
  return ok_status();
}

Status Session::attach_sequence(const std::filesystem::path& spec, std::optional<std::pair<int, int>> frame_range) {
  stop_disk_fills();
  ImageSourceOptions options;
  options.frame_range = frame_range;
  auto opened = open_image_source(spec, options);
  if (!opened.ok()) {
    return opened.error();
  }
  auto first = opened.value()->frame(opened.value()->first_frame());
  if (!first.ok()) {
    return first.error();
  }
  if (first.value()->width != project_.camera.image_width || first.value()->height != project_.camera.image_height) {
    return Error{"the footage is " + std::to_string(first.value()->width) + " x " + std::to_string(first.value()->height) +
                 " but the project was made on " + std::to_string(project_.camera.image_width) + " x " +
                 std::to_string(project_.camera.image_height)};
  }
  source_ = std::move(opened.value());
  spec_ = spec;
  reset_gray();
  clear_undo();
  // The work range, region and matte belong to the project and came back with it; only a range that
  // no longer fits the footage is dropped.
  if (track_range_.has_value() &&
      (track_range_->last < source_->first_frame() || track_range_->first > source_->last_frame())) {
    track_range_.reset();
  }
  if (!matte_spec_.empty()) {
    matte_.clear();
    if (!set_exclusion_matte(matte_spec_).ok()) {
      matte_spec_.clear();  // the matte file is gone; the project goes on without it
    }
  }
  return ok_status();
}

Result<std::pair<int, int>> Session::probe_range(const std::filesystem::path& spec) {
  auto opened = open_image_source(spec);
  if (!opened.ok()) {
    return opened.error();
  }
  return std::make_pair(opened.value()->first_frame(), opened.value()->last_frame());
}

Status Session::set_frame_range(int first, int last) {
  if (!source_) {
    return no_sequence();
  }
  stop_disk_fills();
  ImageSourceOptions options;
  options.frame_range = std::make_pair(first, last);
  auto opened = open_image_source(spec_, options);
  if (!opened.ok()) {
    return opened.error();
  }
  auto probe = opened.value()->frame(opened.value()->first_frame());
  if (!probe.ok()) {
    return probe.error();
  }
  if (probe.value()->width != project_.camera.image_width ||
      probe.value()->height != project_.camera.image_height) {
    return Error{"the new frames differ in size from the plate"};
  }
  source_ = std::move(opened.value());
  reset_gray();  // read again as needed, for the new range
  track_range_.reset();
  return ok_status();
}

Result<int> Session::extend_trackers(const Progress& progress, const std::atomic<bool>* cancel) {
  if (!source_) {
    return no_sequence();
  }
  if (auto read = load_gray(source_->first_frame(), source_->last_frame(), progress, 0.0, 0.5, cancel);
      !read.ok()) {
    return read.error();
  }
  // Work on copies and commit at the end, so a cancel or a failure leaves the trackers as they were.
  std::vector<Tracker> work = project_.trackers;
  int added = 0;
  for (std::size_t i = 0; i < work.size(); ++i) {
    if (cancel != nullptr && cancel->load()) {
      return cancelled_error();
    }
    track::DriverOptions driver;
    driver.reacquire = tracking_options_.reacquire;
    driver.cancel = cancel;
    watch(driver);
    auto extended = track::extend_tracker(work[i], gray_, driver);
    if (!extended.ok()) {
      return extended.error();
    }
    added += extended.value().added_before + extended.value().added_after;
    if (progress) {
      progress("extending", 0.5 + 0.5 * (i + 1.0) / static_cast<double>(work.size()));
    }
  }
  project_.trackers = std::move(work);
  for (const Tracker& tracker : project_.trackers) {
    refresh_track(tracker);
  }
  if (added > 0) {
    edited_ = true;  // the solve no longer covers every observation
  }
  clear_undo();
  return added;
}

std::vector<Session::LiveMark> Session::live_marks() const {
  const std::lock_guard<std::mutex> lock(live_mutex_);
  std::vector<LiveMark> marks;
  marks.reserve(live_.size());
  for (const auto& [id, mark] : live_) {
    marks.push_back(mark);
  }
  return marks;
}

std::vector<Session::LiveTrail> Session::live_trails() const {
  const std::lock_guard<std::mutex> lock(live_mutex_);
  std::vector<LiveTrail> trails;
  trails.reserve(live_trails_.size());
  for (const auto& [id, trail] : live_trails_) {
    trails.push_back(trail);
  }
  return trails;
}

void Session::clear_live_marks() {
  const std::lock_guard<std::mutex> lock(live_mutex_);
  live_.clear();
  live_trails_.clear();
}

void Session::watch(track::DriverOptions& driver) {
  driver.sequence.robust = tracking_options_.robust;
  driver.sequence.blur_aware = tracking_options_.blur_aware;
  switch (tracking_options_.pattern_update) {
    case 1:
      driver.sequence.update = track::TemplateUpdate::kNone;
      break;
    case 2:
      driver.sequence.update = track::TemplateUpdate::kPeriodic;
      break;
    case 3:
      driver.sequence.update = track::TemplateUpdate::kOnWeakMatch;
      break;
    default:
      driver.sequence.update = track::TemplateUpdate::kDriftBounded;
      break;
  }
  driver.sequence.update_period = std::max(1, tracking_options_.update_period);
  driver.sequence.regrab_below = tracking_options_.regrab_below;
  // One call per matched frame, from whichever thread is tracking: where it is, and how good the match.
  driver.on_sample = [this](int id, int frame, const Vec2& position, double score, double forward_backward) {
    const std::lock_guard<std::mutex> lock(live_mutex_);
    live_[id] = LiveMark{id, frame, position, score, forward_backward};
    LiveTrail& trail = live_trails_[id];
    trail.id = id;
    if (!(score > 0.0) && !trail.points.empty()) {
      trail.scores.back() = 0.0;  // not matched on this frame: the path stays where it was, flagged
      return;
    }
    trail.points.emplace_back(frame, position);
    trail.scores.push_back(score);
    constexpr std::size_t kKeep = 600;  // a long run keeps its recent part, not all of it
    if (trail.points.size() > kKeep) {
      trail.points.erase(trail.points.begin(), trail.points.begin() + 100);
      trail.scores.erase(trail.scores.begin(), trail.scores.begin() + 100);
    }
  };
}

Result<SolveReport> Session::extend_solve(const std::atomic<bool>* cancel) {
  if (!source_) {
    return no_sequence();
  }
  if (project_.poses.size() < 2 || project_.points.size() < 4) {
    return Error{"nothing is solved yet: solve the shot first, an extension needs a working camera "
                 "to start from"};
  }
  // The same input a solve uses: tracks weighted 0 stay out, and on a plate with a lens the
  // observations are moved onto the ideal plate (the earlier poses were fitted to that).
  Project input = solvable(project_);
  std::erase_if(input.tracks, [](const Track& t) { return t.weight <= 0.0; });
  if (project_.lens.has_value()) {  // undistort_point leaves a point alone when the lens is unusable
    for (Track& t : input.tracks) {
      for (Observation& o : t.observations) {
        o.uv = undistort_point(o.uv);
      }
    }
  }
  SfmOptions options;
  options.cancel = cancel;
  auto extended = librecam::extend_solve(input, options);
  if (!extended.ok()) {
    return extended.error();
  }
  const ExtendSolveResult& e = extended.value();

  Project working = project_;  // distorted tracks as the user sees them, left-out tracks included
  working.poses = e.project.poses;
  working.points = e.project.points;
  std::set<int> frames;
  for (const Track& t : working.tracks) {
    for (const Observation& o : t.observations) {
      frames.insert(o.frame);
    }
  }
  HealthReport health = health_.value_or(HealthReport{});
  health.frames = static_cast<int>(frames.size());
  health.registered_frames = static_cast<int>(working.poses.size());
  health.points = static_cast<int>(working.points.size());
  health.rms_px = e.rms_px;
  health.notes.push_back("extended from the earlier solve: " + std::to_string(e.added.size()) +
                         " frames added");
  const std::vector<int> extend_filled = fill_untrackable(working);
  if (const auto measured = measure_tracks(solvable(working)); measured.ok()) {
    health.track_stats = measured.value();
    health.bad_tracks.clear();
    for (const TrackVerdict& v : measured.value()) {
      if (v.bad) {
        health.bad_tracks.push_back(v);
      }
    }
  }

  SolveReport report;
  report.frames = health.frames;
  report.registered_frames = health.registered_frames;
  report.points = health.points;
  report.rms_px = e.rms_px;
  if (project_.lens.has_value()) {
    report.lens = "kept";
  }
  report.notes.push_back(
      "extended the earlier solve: " + std::to_string(e.added.size()) + " frames added, " +
      std::to_string(e.new_points) + " new points" +
      (e.unregistered.empty() ? std::string()
                              : ", " + std::to_string(e.unregistered.size()) + " frames could not be placed"));
  if (e.aligned) {
    report.notes.push_back("the earlier camera moved at most " + std::to_string(e.max_rotation_drift_deg) +
                           " degrees (" + std::to_string(100.0 * e.max_centre_drift) +
                           "% of its path) while refitting");
  }
  for (const SfmDiagnostic& d : e.diagnostics) {
    if (d.code != "frame_unregistered") {
      report.notes.push_back(d.message);
    }
  }
  note_untrackable(working, extend_filled, report.notes);
  project_ = std::move(working);
  health_ = std::move(health);
  keep_zoom();
  edited_ = false;
  measure_focal(report.notes);
  record_version(report);
  return report;
}

bool Session::has_sequence() const noexcept {
  return source_ != nullptr;
}

int Session::first_frame() const {
  return source_ ? source_->first_frame() : 0;
}

std::filesystem::path Session::frame_path(int frame) const {
  return source_ ? source_->path_of(frame) : std::filesystem::path();
}

int Session::last_frame() const {
  return source_ ? source_->last_frame() : 0;
}

Result<std::shared_ptr<const ImageFrame>> Session::frame(int frame) const {
  if (!source_) {
    return no_sequence();
  }
  auto read = source_->frame(frame);
  if (read.ok()) {
    cache_gray(frame, *read.value());
  }
  return read;
}

track::GrayImage Session::gray_of(const ImageFrame& image) const {
  if (proxy_maker_.has_value()) {
    track::GrayImage seen(image.width, image.height);
    seen.pixels = proxy_maker_->make(image).pixels;
    return seen;
  }
  return to_gray(image);
}

void Session::reset_gray() {
  const std::lock_guard<std::mutex> lock(gray_mutex_);
  gray_.assign(source_ ? static_cast<std::size_t>(std::max(source_->last_frame(), 0)) + 1 : 0, track::GrayImage());
}

Status Session::clear_tracking_cache() {
  if (working_.load()) {
    return Error{"tracking is running"};
  }
  reset_gray();
  return ok_status();
}

int Session::tracking_cache_frames() const {
  const std::lock_guard<std::mutex> lock(gray_mutex_);
  return static_cast<int>(
      std::count_if(gray_.begin(), gray_.end(), [](const track::GrayImage& g) { return !g.pixels.empty(); }));
}

void Session::cache_gray(int f, const ImageFrame& image) const {
  if (working_.load() || image.width != project_.camera.image_width || image.height != project_.camera.image_height) {
    return;  // a job owns the grey frames while it runs
  }
  const std::size_t per_frame = static_cast<std::size_t>(image.width) * static_cast<std::size_t>(image.height);
  {
    const std::lock_guard<std::mutex> lock(gray_mutex_);
    if (f < 0 || static_cast<std::size_t>(f) >= gray_.size() || !gray_[static_cast<std::size_t>(f)].pixels.empty()) {
      return;
    }
    std::size_t held = 0;
    for (const track::GrayImage& g : gray_) {
      held += g.pixels.size();
    }
    if (held + per_frame > gray_budget_floats_) {
      return;  // full: what is held stays, and the rest is read when the tracker reaches it
    }
  }
  track::GrayImage made = gray_of(image);  // the slow part, outside the lock
  const std::lock_guard<std::mutex> lock(gray_mutex_);
  if (static_cast<std::size_t>(f) < gray_.size() && gray_[static_cast<std::size_t>(f)].pixels.empty()) {
    gray_[static_cast<std::size_t>(f)] = std::move(made);
  }
}

Status Session::read_gray_frame(int f) {
  {
    const std::lock_guard<std::mutex> lock(gray_mutex_);
    if (f < 0 || static_cast<std::size_t>(f) >= gray_.size()) {
      return Error{"frame " + std::to_string(f) + " is not in the tracking range"};
    }
    if (!source_->has_frame(f) || !gray_[static_cast<std::size_t>(f)].pixels.empty()) {
      return ok_status();
    }
  }
  auto image = source_->frame(f);
  if (!image.ok()) {
    return image.error();
  }
  if (image.value()->width != project_.camera.image_width ||
      image.value()->height != project_.camera.image_height) {
    return Error{"frame " + std::to_string(f) + " differs in size from the first frame"};
  }
  track::GrayImage made = gray_of(*image.value());
  const std::lock_guard<std::mutex> lock(gray_mutex_);
  if (gray_[static_cast<std::size_t>(f)].pixels.empty()) {
    gray_[static_cast<std::size_t>(f)] = std::move(made);
  }
  return ok_status();
}

Status Session::load_gray(int first, int last, const Progress& progress, double from, double to,
                          const std::atomic<bool>* cancel) {
  std::unique_lock<std::mutex> evict_lock(gray_mutex_);
  if (gray_.size() < static_cast<std::size_t>(last) + 1) {
    gray_.resize(static_cast<std::size_t>(last) + 1);
  }
  // Read frames are kept for the next track or step: nothing is let go while it all fits in the budget,
  // and past it only as much as the frames still to be read need, the ones farthest from the wanted
  // range first. A short step never clears what a long track read.
  std::size_t held = 0;
  std::size_t missing = 0;
  const std::size_t per_frame = static_cast<std::size_t>(project_.camera.image_width) *
                                static_cast<std::size_t>(project_.camera.image_height);
  for (std::size_t i = 0; i < gray_.size(); ++i) {
    held += gray_[i].pixels.size();
    if (static_cast<int>(i) >= first && static_cast<int>(i) <= last && gray_[i].pixels.empty()) {
      missing += per_frame;
    }
  }
  const int centre = (first + last) / 2;
  while (held + missing > gray_budget_floats_) {
    int farthest = -1;
    for (int f = 0; f < static_cast<int>(gray_.size()); ++f) {
      if ((f < first || f > last) && !gray_[static_cast<std::size_t>(f)].pixels.empty() &&
          (farthest < 0 || std::abs(f - centre) > std::abs(farthest - centre))) {
        farthest = f;
      }
    }
    if (farthest < 0) {
      break;  // only the wanted range is held: it is read anyway
    }
    held -= gray_[static_cast<std::size_t>(farthest)].pixels.size();
    gray_[static_cast<std::size_t>(farthest)] = track::GrayImage();
  }
  evict_lock.unlock();
  for (int f = first; f <= last; ++f) {
    if (cancel != nullptr && cancel->load()) {
      return cancelled_error();
    }
    if (auto read = read_gray_frame(f); !read.ok()) {
      return read;
    }
    if (progress) {
      progress("reading", from + (to - from) * (f - first + 1.0) / (last - first + 1.0));
    }
  }
  return ok_status();
}

void Session::set_track_range(std::optional<FrameRange> range) {
  track_range_ = range.has_value() && range->first <= range->last ? range : std::nullopt;
}

Status Session::remove_tracker_key(int id, int frame) {
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  const auto here = t->sample(frame);
  if (!here.has_value() || here->state != TrackerState::kUserKey) {
    return Error{"frame " + std::to_string(frame) +
                 " has no key to delete (the first and last frames are where the tracker starts "
                 "and ends)"};
  }
  remember(id);
  t->remove_key(frame);
  refresh_track(*t);
  edited_ = true;
  return ok_status();
}

Result<int> Session::remove_tracker_keys(int id, const std::vector<int>& frames) {
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  std::vector<int> keys;
  for (const int f : frames) {
    const auto here = t->sample(f);
    if (here.has_value() && here->state == TrackerState::kUserKey) {
      keys.push_back(f);
    }
  }
  if (keys.empty()) {
    return 0;
  }
  remember(id);
  for (const int f : keys) {
    t->remove_key(f);
  }
  refresh_track(*t);
  edited_ = true;
  return static_cast<int>(keys.size());
}

Status Session::set_frames_enabled_at(int id, const std::vector<int>& frames, bool enabled) {
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  if (frames.empty()) {
    return ok_status();
  }
  remember(id);
  for (const int f : frames) {
    const FrameRange one{f, f};
    if (enabled) {
      t->enable(one);
      t->force_enable(one);
    } else {
      t->disable(one);
      t->force_disable(one);
    }
  }
  refresh_track(*t);
  edited_ = true;
  return ok_status();
}

int Session::picture_kind(const ProxySpec& spec, bool* adjusted) {
  if (adjusted != nullptr) {
    *adjusted = spec.cache_key() != ProxySpec{}.cache_key();
  }
  if (spec.filter == FilterKind::kBandPass) {
    return 4;
  }
  if (spec.filter == FilterKind::kEdge) {
    return 5;
  }
  switch (spec.mix) {
    case MixKind::kRed:
      return 1;
    case MixKind::kGreen:
      return 2;
    case MixKind::kBlue:
      return 3;
    case MixKind::kHslLightness:
      return 7;
    default:
      break;
  }
  return !spec.input_space.empty() ? 6 : 0;
}

Status Session::set_tracking_image(const ProxySpec& spec) {
  std::optional<ProxyMaker> maker;
  if (spec.cache_key() != ProxySpec{}.cache_key()) {
    auto made = ProxyMaker::create(spec);
    if (!made.ok()) {
      return made.error();
    }
    maker = std::move(made.value());
  }
  proxy_spec_ = spec;
  proxy_maker_ = std::move(maker);
  reset_gray();  // what was read looked different; it is read again as needed
  return ok_status();
}

void Session::add_autotrack_region(std::vector<Vec2> outline) {
  if (region_outline_.size() >= 3 && outline.size() >= 3) {
    region_more_.push_back(std::move(outline));
  }
}

void Session::set_autotrack_region(std::vector<Vec2> outline, int frame) {
  region_more_.clear();
  region_outline_ = outline.size() >= 3 ? std::move(outline) : std::vector<Vec2>();
  region_blocked_.clear();  // a new region is a new set of candidates
  region_frame_ = region_outline_.empty() ? -1 : frame;
}

namespace {

bool inside_polygon(const std::vector<Vec2>& polygon, const Vec2& p) {
  bool inside = false;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const Vec2& a = polygon[i];
    const Vec2& b = polygon[j];
    if ((a.y() > p.y()) != (b.y() > p.y()) &&
        p.x() < (b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y()) + a.x()) {
      inside = !inside;
    }
  }
  return inside;
}

}  // namespace

bool Session::in_any_region(const Vec2& p) const {
  if (inside_polygon(region_outline_, p)) {
    return true;
  }
  return std::any_of(region_more_.begin(), region_more_.end(), [&](const std::vector<Vec2>& r) { return inside_polygon(r, p); });
}

Result<TrackSummary> Session::track_in_region(const track::AutotrackSettings& settings,
                                              const Progress& progress,
                                              const std::atomic<bool>* cancel) {
  int first = source_->first_frame();
  int last = source_->last_frame();
  if (track_range_.has_value()) {
    first = std::max(first, track_range_->first);
    last = std::min(last, track_range_->last);
    if (last < first) {
      return Error{"the work range does not overlap the sequence"};
    }
  }
  const int at = region_frame_ >= first && region_frame_ <= last ? region_frame_ : first;
  if (auto read = load_gray(first, last, progress, 0.0, 0.3, cancel); !read.ok()) {
    return read.error();
  }
  const std::span<const track::GrayImage> frames =
      std::span<const track::GrayImage>(gray_).first(static_cast<std::size_t>(last) + 1);
  const track::GrayImage& image = frames[static_cast<std::size_t>(at)];
  const double margin = settings.pattern_half + 1.0;
  std::vector<Vec2> seeds;
  for (const track::Feature& f : track::detect_features(image, settings, 0)) {
    const Vec2& p = f.position;
    if (static_cast<int>(seeds.size()) >= settings.max_active) {
      break;
    }
    if (p.x() < margin || p.y() < margin || p.x() > image.width - 1.0 - margin ||
        p.y() > image.height - 1.0 - margin || !in_any_region(p)) {
      continue;
    }
    seeds.push_back(p);
  }
  if (seeds.empty()) {
    return Error{"no features found inside the region on frame " + std::to_string(at) +
                 " (draw it over more detail, or raise the sensitivity)"};
  }
  int next_id = 1;
  for (const Tracker& t : project_.trackers) {
    next_id = std::max(next_id, t.id + 1);
  }
  for (const Track& t : project_.tracks) {
    next_id = std::max(next_id, t.id + 1);
  }
  std::vector<Tracker> made;
  int discarded = 0;
  for (std::size_t i = 0; i < seeds.size(); ++i) {
    if (cancel != nullptr && cancel->load()) {
      return cancelled_error();
    }
    Tracker tracker;
    tracker.id = next_id++;
    tracker.name = "region " + std::to_string(tracker.id);
    tracker.pattern = TrackerRegion{settings.pattern_half, settings.pattern_half};
    tracker.search = TrackerRegion{settings.search_half, settings.search_half};
    tracker.set_key(at, seeds[i]);  // a key, so the run goes both ways from this frame
    track::DriverOptions driver;
    driver.reacquire = tracking_options_.reacquire;
    driver.cancel = cancel;
    watch(driver);
    const auto run = track::run_tracker(tracker, frames, driver);
    if (!run.ok()) {
      return run.error();
    }
    int usable = 0;
    for (const auto& [frame, sample] : tracker.samples()) {
      usable += tracker.usable(frame) ? 1 : 0;
    }
    if (usable < settings.min_track_length) {
      ++discarded;
      continue;
    }
    made.push_back(std::move(tracker));
    if (progress) {
      progress("tracking", 0.3 + 0.7 * static_cast<double>(i + 1) / static_cast<double>(seeds.size()));
    }
  }
  for (Tracker& tracker : made) {
    refresh_track(tracker);
    project_.trackers.push_back(std::move(tracker));
  }
  // The points already there are as they were: a solve made from them stays, out of date, so Refine can start
  // from it (the new points join it at the next solve, when they get 3D points).
  health_.reset();
  edited_ = !project_.poses.empty();
  (void)apply_roto_masks();  // points that run into a roto mask are switched off there
  clear_undo();
  return TrackSummary{static_cast<int>(made.size()), discarded};
}

Result<TrackSummary> Session::track(const track::AutotrackSettings& settings, unsigned seed,
                                    const Progress& progress, const std::atomic<bool>* cancel) {
  if (!source_) {
    return no_sequence();
  }
  if (region_outline_.size() >= 3) {
    return track_in_region(settings, progress, cancel);
  }
  int first = source_->first_frame();
  int last = source_->last_frame();
  if (track_range_.has_value()) {
    first = std::max(first, track_range_->first);
    last = std::min(last, track_range_->last);
    if (last < first) {
      return Error{"the work range does not overlap the sequence"};
    }
  }
  if (auto read = load_gray(first, last, progress, 0.0, 0.3, cancel); !read.ok()) {
    return read.error();
  }
  // Only up to the end of the work range, even when later frames were read for something else.
  const std::span<const track::GrayImage> frames =
      std::span<const track::GrayImage>(gray_).first(static_cast<std::size_t>(last) + 1);

  track::AutotrackOptions options;
  track::AutotrackRegion region;
  region.settings = settings;
  if (first > source_->first_frame()) {
    // Frames before the work range were not read: nothing is detected there and tracks start after.
    region.disabled.push_back(FrameRange{0, first - 1});
  }
  if (region_outline_.size() >= 3) {
    // The outline holds on every frame: one key, held outside it.
    region.kind = track::RegionKind::kSplineMatte;
    region.spline_keys[first] = region_outline_;
  }
  region.exclusion = exclusion_with_masks(last);  // an occluding matte and the roto masks, when set
  region.blocked = region_blocked_;
  region.blocked_radius_px = std::max(4.0, 0.5 * settings.min_distance_px);
  region.point_group = region_group(0);
  options.regions.push_back(region);
  std::size_t region_index = 1;
  for (const std::vector<Vec2>& more : region_more_) {  // further regions, after the first in priority
    track::AutotrackRegion next = region;
    next.spline_keys.clear();
    next.spline_keys[first] = more;
    next.point_group = region_group(region_index++);
    options.regions.push_back(std::move(next));
  }
  options.seed = seed;
  options.cancel = cancel;
  // Forward through the shot, features started as they are needed; a feature hidden for a while is
  // picked up again on the far side; then every new feature is followed back and checked against
  // itself.
  options.tracking.reacquire = tracking_options_.reacquire;
  watch(options.tracking);
  options.tracking.cancel = cancel;
  options.backward_pass = tracking_options_.backward_pass;
  options.vet_px = tracking_options_.vet
                       ? 1.5 * std::max(1.0, project_.camera.image_width / 1920.0)
                       : 0.0;
  options.vet_progress = [&](int done, int total) {
    if (progress) {
      progress("vetting", total > 0 ? static_cast<double>(done) / total : 1.0);
    }
  };
  for (const Track& track : project_.tracks) {
    options.first_id = std::max(options.first_id, track.id + 1);
  }
  options.progress = [&](int frame, int frame_count, int) {
    if (progress) {
      progress("tracking", 0.3 + 0.7 * (frame + 1.0) / std::max(frame_count, 1));
    }
  };
  // Other pictures of the frames, made from the grey ones already read, for the features to be tried on.
  std::vector<std::vector<track::GrayImage>> alternatives;
  if (tracking_options_.best_picture) {
    if (progress) {
      progress("preparing", -1.0);
    }
    const double scale = std::max(1.0, project_.camera.image_width / 1920.0);
    for (int kind = 0; kind < 2; ++kind) {
      std::vector<track::GrayImage> stack(frames.size());
      for (std::size_t f = 0; f < frames.size(); ++f) {
        if (frames[f].pixels.empty()) {
          continue;
        }
        if (cancel != nullptr && cancel->load()) {
          return cancelled_error();
        }
        track::GrayImage picture(frames[f].width, frames[f].height);
        picture.pixels = kind == 0 ? band_pass_pixels(frames[f].pixels, frames[f].width, frames[f].height, 0.0, 4.0 * scale)
                                   : edge_pixels(frames[f].pixels, frames[f].width, frames[f].height, 1.5 * scale);
        stack[f] = std::move(picture);
      }
      alternatives.push_back(std::move(stack));
    }
    for (const auto& stack : alternatives) {
      options.pictures.emplace_back(stack.data(), stack.size());
    }
  }
  auto tracked = track::autotrack(frames, options, project_.trackers);
  if (!tracked.ok()) {
    return tracked.error();
  }
  track::AutotrackReport& report = tracked.value();

  std::set<int> ids;
  for (const Tracker& tracker : report.trackers) {
    ids.insert(tracker.id);
  }
  std::map<int, double> weights;  // a tracked-again track keeps the weight the user gave it
  for (const Track& t : project_.tracks) {
    weights[t.id] = t.weight;
  }
  std::erase_if(project_.tracks, [&](const Track& t) { return ids.contains(t.id); });
  for (const Tracker& tracker : report.trackers) {
    Track track = to_track(tracker);
    if (const auto w = weights.find(track.id); w != weights.end()) {
      track.weight = w->second;
    }
    if (track.observations.size() >= 2) {
      project_.tracks.push_back(std::move(track));
    }
  }
  // Features the vetting did not trust are kept and switched off, never deleted.
  for (const int rejected : report.rejected) {
    for (Track& t : project_.tracks) {
      if (t.id == rejected) {
        t.weight = 0.0;
        note_off(rejected, "vetting");
      }
    }
  }
  std::sort(project_.tracks.begin(), project_.tracks.end(),
            [](const Track& a, const Track& b) { return a.id < b.id; });
  project_.trackers = std::move(report.trackers);
  // The tracks that were there keep their results (see autotrack), so a solve made from them stays, out of date,
  // for Refine to start from; the new features join at the next solve. Solving again from scratch is still there.
  health_.reset();
  edited_ = !project_.poses.empty();
  (void)apply_roto_masks();  // points that run into a roto mask are switched off there
  clear_undo();
  moving_judged_.clear();  // a new set of tracks is judged afresh
  int moving = 0;
  if (tracking_options_.moving_check && !report.cancelled) {
    if (const auto found = deactivate_moving_tracks(cancel); found.ok()) {
      moving = found.value().whole + found.value().partial;
    }
    edited_ = false;  // nothing is solved yet: there is no solve to be out of date
  }
  return TrackSummary{static_cast<int>(project_.tracks.size()), report.discarded_short, report.extended_back,
                      static_cast<int>(report.rejected.size()), report.discarded_trial, report.on_other_picture,
                      moving, report.cancelled};
}

Result<TrackSummary> Session::track_dense(const DenseMatcher& matcher, int min_track_length,
                                          const Progress& progress, const std::atomic<bool>* cancel) {
  if (!source_) {
    return no_sequence();
  }
  if (!matcher) {
    return Error{"no dense matcher"};
  }
  int first = source_->first_frame();
  int last = source_->last_frame();
  if (track_range_.has_value()) {
    first = std::max(first, track_range_->first);
    last = std::min(last, track_range_->last);
    if (last < first) {
      return Error{"the work range does not overlap the sequence"};
    }
  }
  if (auto read = load_gray(first, last, progress, 0.0, 0.2, cancel); !read.ok()) {
    return read.error();
  }
  const std::span<const track::GrayImage> frames =
      std::span<const track::GrayImage>(gray_).first(static_cast<std::size_t>(last) + 1);
  const Progress scaled = [&](const std::string& stage, double f) {
    if (progress) {
      progress(stage, f < 0.0 ? f : 0.2 + 0.8 * std::clamp(f, 0.0, 1.0));
    }
  };
  auto found = matcher(frames, first, last, scaled, cancel);
  if (!found.ok()) {
    return found.error();
  }
  if (cancel != nullptr && cancel->load()) {
    return cancelled_error();
  }
  // Only what lies in the work range and on the plate; a point outside ends the track there.
  const double w = project_.camera.image_width;
  const double h = project_.camera.image_height;
  std::vector<track::DenseTrack> kept;
  for (const track::DenseTrack& t : found.value()) {
    track::DenseTrack cut;
    for (const track::DensePoint& p : t.points) {
      if (p.frame < first) {
        continue;
      }
      const bool inside = p.frame <= last && p.position.x() >= 0.0 && p.position.y() >= 0.0 &&
                          p.position.x() <= w - 1.0 && p.position.y() <= h - 1.0;
      if (!inside) {
        break;
      }
      cut.points.push_back(p);
    }
    kept.push_back(std::move(cut));
  }
  int first_id = 1;
  for (const Tracker& t : project_.trackers) {
    first_id = std::max(first_id, t.id + 1);
  }
  for (const Track& t : project_.tracks) {
    first_id = std::max(first_id, t.id + 1);
  }
  std::vector<Tracker> made = track::dense_trackers(kept, first_id, min_track_length, region_group(0));
  for (const Tracker& tracker : made) {
    Track track = to_track(tracker);
    if (track.observations.size() >= 2) {
      project_.tracks.push_back(std::move(track));
    }
  }
  std::sort(project_.tracks.begin(), project_.tracks.end(),
            [](const Track& a, const Track& b) { return a.id < b.id; });
  const int created = static_cast<int>(made.size());
  const int short_ones = static_cast<int>(found.value().size()) - created;
  for (Tracker& t : made) {
    project_.trackers.push_back(std::move(t));
  }
  health_.reset();
  edited_ = !project_.poses.empty();
  (void)apply_roto_masks();  // points that run into a roto mask are switched off there
  clear_undo();
  moving_judged_.clear();
  int moving = 0;
  if (tracking_options_.moving_check) {
    if (const auto judged = deactivate_moving_tracks(cancel); judged.ok()) {
      moving = judged.value().whole + judged.value().partial;
    }
    edited_ = false;
  }
  TrackSummary summary;
  summary.tracks = static_cast<int>(project_.tracks.size());
  summary.discarded_short = short_ones;
  summary.moving = moving;
  return summary;
}

Result<MovingReport> Session::deactivate_moving_tracks(const std::atomic<bool>* cancel) {
  if (!source_) {
    return no_sequence();
  }
  if (project_.tracks.empty()) {
    return Error{"nothing is tracked yet"};
  }
  if (cancel != nullptr && cancel->load()) {
    return cancelled_error();
  }
  MovingTrackOptions options;
  options.threshold_px = 1.5 * std::max(1.0, project_.camera.image_width / 1920.0);
  const auto found = detect_moving_tracks(project_, options);
  if (!found.ok()) {
    return found.error();
  }
  MovingReport out;
  out.pairs_used = found.value().pairs_used;
  out.note = found.value().note;
  for (const MovingTrack& m : found.value().moving) {
    if (!moving_judged_.insert(m.track_id).second) {
      continue;  // judged before: if it was switched back on, that stands
    }
    if (m.whole) {
      if (set_track_weight(m.track_id, 0.0).ok()) {
        note_off(m.track_id, "moving");
        ++out.whole;
      }
    } else {
      for (const FrameRange& range : m.frames) {
        if (set_frames_enabled(m.track_id, range, false).ok()) {
          out.frames_disabled += range.last - range.first + 1;
        }
      }
      note_off(m.track_id, "moving");
      ++out.partial;
    }
  }
  if (out.whole + out.partial > 0) {
    edited_ = true;
  }
  return out;
}

namespace {

// Whether the reduced matte covers a plate position on a frame.
bool matte_covers(const std::vector<track::GrayImage>& matte, int frame, const Vec2& uv, int width, int height) {
  if (matte.empty() || frame < 0 || width <= 0 || height <= 0) {
    return false;
  }
  const track::GrayImage& m = matte[std::min(static_cast<std::size_t>(frame), matte.size() - 1)];
  if (m.width <= 0 || m.height <= 0) {
    return false;
  }
  const int x = static_cast<int>(std::floor(uv.x() * m.width / width));
  const int y = static_cast<int>(std::floor(uv.y() * m.height / height));
  return x >= 0 && y >= 0 && x < m.width && y < m.height && m.at(x, y) > 0.5F;
}

}  // namespace

Status Session::set_exclusion_matte(const std::filesystem::path& spec) {
  if (spec.empty()) {
    matte_.clear();
    matte_spec_.clear();
    return ok_status();
  }
  if (!source_) {
    return no_sequence();
  }
  auto made = track::load_exclusion_matte(spec, source_->first_frame(), source_->last_frame());
  if (!made.ok()) {
    return made.error();
  }
  matte_ = std::move(made.value());
  std::error_code ignored;
  const std::filesystem::path absolute = std::filesystem::absolute(spec, ignored);
  matte_spec_ = ignored ? spec : absolute;
  return ok_status();
}

Result<int> Session::apply_exclusion_matte() {
  if (matte_.empty()) {
    return 0;
  }
  int frames = 0;
  const int width = project_.camera.image_width;
  const int height = project_.camera.image_height;
  const std::vector<Track> tracks = project_.tracks;  // set_frames_enabled changes the originals
  for (const Track& t : tracks) {
    std::vector<FrameRange> runs;
    int start = -1;
    int last = -1;
    const auto flush = [&] {
      if (start >= 0) {
        runs.push_back(FrameRange{start, last});
        start = -1;
      }
    };
    for (const Observation& o : t.observations) {
      if (matte_covers(matte_, o.frame, o.uv, width, height)) {
        if (start >= 0 && o.frame == last + 1) {
          last = o.frame;
        } else {
          flush();
          start = last = o.frame;
        }
      } else {
        flush();
      }
    }
    flush();
    for (const FrameRange& range : runs) {
      if (set_frames_enabled(t.id, range, false).ok()) {
        frames += range.last - range.first + 1;
      }
    }
  }
  if (frames > 0) {
    edited_ = true;
  }
  return frames;
}

// ----- Roto masks -----

namespace {

void write_masks(Project& project, const std::vector<RotoShape>& masks) {
  if (masks.empty()) {
    project.extra.erase("roto_masks");
  } else {
    project.extra["roto_masks"] = roto_to_json(masks);
  }
}

/// The outline pushed out by `grow` pixels along its normals (a close stand-in for the grown area of a smooth
/// shape, enough for the reduced pictures auto-track reads).
std::vector<Vec2> grown_outline(std::vector<Vec2> outline, double grow) {
  const std::size_t n = outline.size();
  if (grow <= 0.0 || n < 3) {
    return outline;
  }
  double area = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    const Vec2& a = outline[i];
    const Vec2& b = outline[(i + 1) % n];
    area += a.x() * b.y() - b.x() * a.y();
  }
  const double side = area > 0.0 ? 1.0 : -1.0;  // which perpendicular points out
  std::vector<Vec2> out(n);
  for (std::size_t i = 0; i < n; ++i) {
    const Vec2 d = outline[(i + 1) % n] - outline[(i + n - 1) % n];
    const double len = d.norm();
    const Vec2 normal = len > 0.0 ? Vec2(Vec2(d.y(), -d.x()) * (side / len)) : Vec2(Vec2::Zero());
    out[i] = outline[i] + grow * normal;
  }
  return out;
}

/// Fills the inside of a polygon (plate pixels) into `image`, which covers a `width` x `height` plate.
void fill_polygon(track::GrayImage& image, const std::vector<Vec2>& poly, int width, int height, bool inverted) {
  const double sx = static_cast<double>(image.width) / width;
  const double sy = static_cast<double>(image.height) / height;
  std::vector<double> xs;
  for (int y = 0; y < image.height; ++y) {
    const double py = (y + 0.5) / sy;
    xs.clear();
    const std::size_t n = poly.size();
    for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
      const Vec2& a = poly[i];
      const Vec2& b = poly[j];
      if ((a.y() > py) != (b.y() > py)) {
        xs.push_back((b.x() - a.x()) * (py - a.y()) / (b.y() - a.y()) + a.x());
      }
    }
    std::sort(xs.begin(), xs.end());
    std::vector<char> inside(static_cast<std::size_t>(image.width), 0);
    for (std::size_t k = 0; k + 1 < xs.size(); k += 2) {
      const int x0 = std::max(0, static_cast<int>(std::ceil(xs[k] * sx - 0.5)));
      const int x1 = std::min(image.width - 1, static_cast<int>(std::floor(xs[k + 1] * sx - 0.5)));
      for (int x = x0; x <= x1; ++x) {
        inside[static_cast<std::size_t>(x)] = 1;
      }
    }
    for (int x = 0; x < image.width; ++x) {
      if ((inside[static_cast<std::size_t>(x)] != 0) != inverted) {
        image.at(x, y) = 1.0F;
      }
    }
  }
}

}  // namespace

std::vector<RotoShape> Session::roto_masks() const {
  const auto it = project_.extra.find("roto_masks");
  if (it == project_.extra.end()) {
    return {};
  }
  auto read = roto_from_json(*it);
  return read.ok() ? std::move(read.value()) : std::vector<RotoShape>();
}

std::optional<RotoShape> Session::roto_mask(int id) const {
  for (RotoShape& s : roto_masks()) {
    if (s.id == id) {
      return std::move(s);
    }
  }
  return std::nullopt;
}

Result<int> Session::add_roto_mask(const std::vector<RotoVertex>& vertices, int frame, const std::string& name) {
  if (vertices.size() < 3) {
    return Error{"a roto mask needs at least three points"};
  }
  std::vector<RotoShape> masks = roto_masks();
  RotoShape shape;
  shape.id = next_roto_id(masks);
  shape.name = name.empty() ? "Mask " + std::to_string(shape.id) : name;
  key_shape(shape, frame, vertices);
  masks.push_back(std::move(shape));
  push_undo(snapshot_masks());
  write_masks(project_, masks);
  edited_ = true;
  return masks.back().id;
}

Status Session::update_roto_mask(const RotoShape& shape) {
  if (shape.points.size() < 3) {
    return Error{"a roto mask needs at least three points"};
  }
  if (std::any_of(shape.points.begin(), shape.points.end(), [](const RotoPoint& p) { return p.keys.empty(); })) {
    return Error{"every point of a roto mask needs a key"};
  }
  std::vector<RotoShape> masks = roto_masks();
  const auto it = std::find_if(masks.begin(), masks.end(), [&](const RotoShape& m) { return m.id == shape.id; });
  if (it == masks.end()) {
    return Error{"no roto mask " + std::to_string(shape.id)};
  }
  *it = shape;
  push_undo(snapshot_masks());
  write_masks(project_, masks);
  edited_ = true;
  return ok_status();
}

Status Session::remove_roto_mask(int id) {
  std::vector<RotoShape> masks = roto_masks();
  const auto gone = std::erase_if(masks, [&](const RotoShape& m) { return m.id == id; });
  if (gone == 0) {
    return Error{"no roto mask " + std::to_string(id)};
  }
  push_undo(snapshot_masks());
  write_masks(project_, masks);
  edited_ = true;
  return ok_status();
}

Result<track::RotoTrackRun> Session::track_roto_mask(int id, int from, int to, const Progress& progress,
                                                     const std::atomic<bool>* cancel,
                                                     const track::RotoTrackOptions& options) {
  if (!source_) {
    return no_sequence();
  }
  std::vector<RotoShape> masks = roto_masks();
  const auto it = std::find_if(masks.begin(), masks.end(), [&](const RotoShape& m) { return m.id == id; });
  if (it == masks.end()) {
    return Error{"no roto mask " + std::to_string(id)};
  }
  const int first = source_->first_frame();
  const int last = source_->last_frame();
  from = std::clamp(from, first, last);
  to = std::clamp(to, first, last);
  const int lo = std::min(from, to);
  const int hi = std::max(from, to);
  if (auto read = load_gray(lo, hi, progress, 0.0, 0.4, cancel); !read.ok()) {
    return read.error();
  }
  const track::FrameFetch fetch = [&](int f) -> const track::GrayImage* {
    if (f < lo || f > hi || static_cast<std::size_t>(f) >= gray_.size() ||
        gray_[static_cast<std::size_t>(f)].pixels.empty()) {
      return nullptr;
    }
    return &gray_[static_cast<std::size_t>(f)];
  };
  const double span = std::max(1, hi - lo);
  const auto step = [&](int frame) {
    if (progress) {
      progress("tracking the mask", 0.4 + 0.6 * std::abs(frame - from) / span);
    }
  };
  RotoShape work = *it;
  auto run = track::track_roto_shape(work, from, to, fetch, options, cancel, step);
  if (!run.ok()) {
    return run.error();
  }
  *it = std::move(work);
  push_undo(snapshot_masks());
  write_masks(project_, masks);
  edited_ = true;
  return run;
}

bool Session::roto_covers_point(int frame, const Vec2& uv) const {
  const std::vector<RotoShape> masks = roto_masks();
  return any_roto_covers(masks, frame, uv);
}

int Session::mask_off_frames(const std::set<int>& only) {
  const std::vector<RotoShape> masks = roto_masks();
  if (std::none_of(masks.begin(), masks.end(), [](const RotoShape& m) { return m.enabled; })) {
    return 0;
  }
  int frames = 0;
  const std::vector<Track> tracks = project_.tracks;  // set_frames_enabled changes the originals
  begin_edit_group();
  for (const Track& t : tracks) {
    if (!only.empty() && only.count(t.id) == 0) {
      continue;
    }
    std::vector<FrameRange> runs;
    int start = -1;
    int last = -1;
    const auto flush = [&] {
      if (start >= 0) {
        runs.push_back(FrameRange{start, last});
        start = -1;
      }
    };
    for (const Observation& o : t.observations) {
      if (any_roto_covers(masks, o.frame, o.uv)) {
        if (start >= 0 && o.frame == last + 1) {
          last = o.frame;
        } else {
          flush();
          start = last = o.frame;
        }
      } else {
        flush();
      }
    }
    flush();
    for (const FrameRange& range : runs) {
      if (set_frames_enabled(t.id, range, false).ok()) {
        frames += range.last - range.first + 1;
      }
    }
  }
  end_edit_group();
  if (frames > 0) {
    edited_ = true;
  }
  return frames;
}

Result<int> Session::apply_roto_masks() {
  return mask_off_frames({});
}

std::vector<track::GrayImage> Session::exclusion_with_masks(int last) const {
  std::vector<RotoShape> masks = roto_masks();
  std::erase_if(masks, [](const RotoShape& m) { return !m.enabled || m.points.size() < 3; });
  const int width = project_.camera.image_width;
  const int height = project_.camera.image_height;
  if (masks.empty() || width <= 0 || height <= 0 || last < 0) {
    return matte_;
  }
  // Pictures of about 384 pixels across: auto-track only reads them to keep features out of the masks (and drop
  // a feature that goes behind one); the exact edge is applied to the tracks afterwards.
  const double scale = std::min(1.0, 384.0 / width);
  const int w = std::max(1, static_cast<int>(std::lround(width * scale)));
  const int h = std::max(1, static_cast<int>(std::lround(height * scale)));
  std::vector<track::GrayImage> out(static_cast<std::size_t>(last) + 1);
  for (int f = 0; f <= last; ++f) {
    track::GrayImage image;
    for (const RotoShape& m : masks) {
      if (m.life && (f < m.life->first || f > m.life->last)) {
        continue;
      }
      if (image.width == 0) {
        image = track::GrayImage(w, h, 0.0F);
      }
      fill_polygon(image, grown_outline(roto_outline(shape_at(m, f)), m.grow_px), width, height, m.inverted);
    }
    if (!matte_.empty()) {
      const track::GrayImage& matte = matte_[std::min(static_cast<std::size_t>(f), matte_.size() - 1)];
      if (matte.width > 0 && image.width == 0) {
        image = matte;  // no mask on this frame: the matte as it is
      } else if (matte.width > 0) {
        for (int y = 0; y < h; ++y) {
          for (int x = 0; x < w; ++x) {
            const Vec2 uv((x + 0.5) / scale, (y + 0.5) / scale);
            if (matte_covers(matte_, f, uv, width, height)) {
              image.at(x, y) = 1.0F;
            }
          }
        }
      }
    }
    out[static_cast<std::size_t>(f)] = std::move(image);  // empty where nothing covers the frame
  }
  return out;
}

namespace {

DistortionAdjustOptions distortion_adjust_options(const Session::DistortionSetup& setup, bool squeezed) {
  DistortionAdjustOptions o;
  // "auto": the plate decides. A squeezed (anamorphic) plate gets the anamorphic lens, whose two radial terms bend the
  // axes differently; the squeeze itself is in the camera's pixel aspect, so the lens's own squeeze term stays 1.
  o.model = (setup.model.empty() || setup.model == "auto") ? (squeezed ? "anamorphic" : "brown_conrady") : setup.model;
  o.start = setup.start;
  for (const int s : setup.states) {
    o.states.push_back(s == 0 ? ParamPreset::kFixed : s == 1 ? ParamPreset::kFineAdjust : ParamPreset::kUnknown);
  }
  return o;
}

/// "none" when every term is negligible, "radial1" when only the first is used, "radial2" otherwise.
std::string distortion_label(const std::vector<double>& params) {
  bool any = false;
  bool beyond_first = false;
  for (std::size_t i = 0; i < params.size(); ++i) {
    if (std::abs(params[i]) > 1e-4) {
      any = true;
      beyond_first = beyond_first || i > 0;
    }
  }
  return !any ? "none" : beyond_first ? "radial2" : "radial1";
}

}  // namespace

Result<SolveReport> Session::solve(const PipelineOptions& options, bool fit_lens) {
  if (!source_) {
    return no_sequence();
  }
  if (project_.tracks.empty()) {
    return Error{"nothing is tracked yet"};
  }
  // Tracks the user weighted 0 stay in the project but take no part in the solve; nor do the untrackable sections.
  Project input = solvable(project_);
  std::vector<Track> left_out;
  // Points in an object group are not part of the camera's static scene: they are kept out of the camera solve and
  // solved afterwards as rigid bodies against the solved camera.
  std::set<int> object_ids;
  for (const Tracker& t : project_.trackers) {
    if (t.point_group != 0) {
      object_ids.insert(t.id);
    }
  }
  std::vector<Track> object_tracks;
  for (auto it = input.tracks.begin(); it != input.tracks.end();) {
    if (object_ids.count(it->id) != 0) {
      object_tracks.push_back(std::move(*it));
      it = input.tracks.erase(it);
    } else if (it->weight <= 0.0) {
      left_out.push_back(std::move(*it));
      it = input.tracks.erase(it);
    } else {
      ++it;
    }
  }
  if (input.tracks.empty()) {
    return Error{"every track is switched off (weight 0)"};
  }
  // An anamorphic plate whose squeeze nobody gave and whose file did not say: look for it in the tracks. A confident
  // find at a standard ratio is used for this solve and kept as a guess (flagged "detected"); a weak one changes nothing.
  std::optional<SqueezeEstimate> found_squeeze;
  if (squeeze().source == "default") {
    const auto estimate = detect_squeeze(input.tracks, input.camera.image_width, input.camera.image_height);
    if (estimate.ok() && !estimate.value().low_confidence && estimate.value().snapped &&
        std::abs(estimate.value().squeeze - 1.0) > 0.1) {
      found_squeeze = estimate.value();
      set_camera_pixel_aspect(input.camera, found_squeeze->squeeze);
      input.camera.fx = input.camera.fy / found_squeeze->squeeze;
    }
  }
  PipelineOptions pipeline_options = options;
  if (survey_in_solve_ && pipeline_options.constraints.survey_points.empty()) {
    for (const nlohmann::json& entry : survey_points()) {
      if (!entry.is_object() || !entry.contains("track_id") || !entry.contains("position") ||
          !entry.at("position").is_array() || entry.at("position").size() != 3) {
        continue;
      }
      SurveyPoint s;
      s.track_id = entry.at("track_id").get<int>();
      s.position = Vec3(entry.at("position")[0].get<double>(), entry.at("position")[1].get<double>(),
                        entry.at("position")[2].get<double>());
      s.sigma = entry.value("sigma", 0.01);
      pipeline_options.constraints.survey_points.push_back(s);
    }
  }
  // Measured planes and directions saved with the project: they are in the world's own frame, which only a survey
  // of three points or more fixes, so they are used only then (the solve's own world is arbitrary and the fit
  // would be bent to match it). Distances are applied after the solve, as a scale (see below).
  std::vector<std::string> constraint_notes;
  {
    const nlohmann::json saved = constraints();
    const auto vec = [](const nlohmann::json& j) { return Vec3(j.at(0).get<double>(), j.at(1).get<double>(), j.at(2).get<double>()); };
    try {
      const bool pinned = pipeline_options.constraints.pins_world();
      const nlohmann::json no_list = nlohmann::json::array();
      const auto planes = saved.value("planes", no_list);
      const auto axes = saved.value("axes", no_list);
      if (!pinned && (!planes.empty() || !axes.empty())) {
        constraint_notes.push_back("planes and directions are not used: they need three survey points to say where the world is");
      }
      for (const nlohmann::json& p : (pinned ? planes : no_list)) {
        PlaneConstraint plane;
        plane.tracks = p.at("tracks").get<std::vector<int>>();
        plane.normal = vec(p.at("normal")).normalized();
        plane.offset = p.value("offset", 0.0);
        plane.sigma = p.value("sigma", 0.01);
        pipeline_options.constraints.planes.push_back(std::move(plane));
      }
      for (const nlohmann::json& a : (pinned ? axes : no_list)) {
        AxisConstraint axis;
        axis.track_a = a.at("a").get<int>();
        axis.track_b = a.at("b").get<int>();
        axis.direction = vec(a.at("direction")).normalized();
        axis.sigma_degrees = a.value("sigma_degrees", 0.5);
        pipeline_options.constraints.axes.push_back(axis);
      }
    } catch (const nlohmann::json::exception&) {
      return Error{"the saved constraints could not be read"};
    }
    // Coplanar groups say only that the points share a plane, wherever it is: they need no survey.
    try {
      for (CoplanarConstraint& group : coplanar_constraints()) {
        pipeline_options.constraints.coplanar.push_back(std::move(group));
      }
    } catch (const nlohmann::json::exception&) {
      return Error{"the saved constraints could not be read"};
    }
  }
  std::shared_ptr<DepthTerm> depth_term;
  std::string depth_note;
  const double previous_rms = health_ ? health_->rms_px : 0.0;  // the solve the pass is aligned to
  if (depth_cue_in_solve()) {
    depth_term = depth_cue(constraint_notes, depth_note);
    if (depth_term) {
      pipeline_options.extra_terms.push_back(depth_term);
    }
  }
  auto solved = solve_pipeline(input, pipeline_options);
  // The cue is kept only when it does no harm: if the tracks fit clearly worse with it than the solve it was aligned
  // to, the shot is solved again without it.
  if (depth_term && solved.ok() && previous_rms > 0.0 &&
      solved.value().health.rms_px > std::max(1.10 * previous_rms, previous_rms + 0.05)) {
    const double with = solved.value().health.rms_px;
    std::erase(pipeline_options.extra_terms, std::static_pointer_cast<const SolveTerm>(depth_term));
    solved = solve_pipeline(input, pipeline_options);
    char text[200];
    std::snprintf(text, sizeof(text),
                  "the depth pass was tried as a cue but the tracks fit worse with it (%.3f px against %.3f px "
                  "before), so the shot was solved without it",
                  with, previous_rms);
    depth_note = text;
  }
  if (!depth_note.empty()) {
    constraint_notes.push_back(depth_note);
  }
  if (!solved.ok()) {
    return solved.error();
  }
  // Everything is built on copies and committed at the end, so a cancel leaves the session as it
  // was.
  const HealthReport& health = solved.value().health;
  SolveReport report{health.frames, health.registered_frames, health.points, health.rms_px,
                     health.notes};
  Project working = std::move(solved.value().project);
  HealthReport working_health = solved.value().health;
  if (!left_out.empty()) {
    report.notes.push_back(std::to_string(left_out.size()) + " tracks are switched off (weight 0)");
  }
  for (const std::string& note : constraint_notes) {
    report.notes.push_back(note);
  }
  if (found_squeeze) {
    report.notes.push_back("the tracks show an anamorphic squeeze of " + std::to_string(found_squeeze->squeeze) +
                           "x (confidence " + std::to_string(found_squeeze->confidence) +
                           "); it was used for this solve and is a guess: set the squeeze in the Solve panel if it is wrong");
  } else if (const double aspect = camera_pixel_aspect(input.camera); std::abs(aspect - 1.0) > 1e-9) {
    report.notes.push_back("solved with a pixel aspect (squeeze) of " + std::to_string(aspect) + "x, " +
                           (squeeze().source == "metadata" ? "from the plate's own metadata" : "as set"));
  }
  if (profile_) {
    ProfileRefineOptions refine;
    refine.solver.cancel = options.cancel;
    refine.profile_sigma = profile_sigma_;
    auto refined = refine_lens_from_profile(working, *profile_, refine);
    if (!refined.ok() && is_cancelled(refined.error())) {
      return refined.error();
    }
    if (!refined.ok()) {
      report.notes.push_back("lens profile skipped: " + refined.error().message);
    } else {
      const ProfileRefineResult& r = refined.value();
      report.rms_px = r.rms_px;
      report.rms_px_profile_as_given = r.rms_px_as_given;
      report.lens_profile_deviation = r.deviation_sigma;
      report.lens = "profile";
      working = r.project;
      report.notes.push_back(
          r.deviation_sigma > 1.0
              ? "the lens profile does not match this shot (moved " +
                    std::to_string(r.deviation_sigma) +
                    " sigma); the lens was re-mounted or the profile is for another setting"
              : "the lens profile agrees with this shot");
    }
  } else if (fit_lens) {
    // The distortion starts from the Distortion page's rough lens and states (or the defaults: the main radial
    // term searched for from nothing) and is adjusted from the tracks: a coarse scan, then everything together.
    DistortionAdjustOptions adjust = distortion_adjust_options(distortion_setup(), std::abs(camera_pixel_aspect(input.camera) - 1.0) > 1e-9);
    adjust.solver.cancel = options.cancel;
    auto lens = librecam::adjust_distortion(working, adjust);
    if (!lens.ok() && is_cancelled(lens.error())) {
      return lens.error();
    }
    if (lens.ok() && lens.value().cancelled) {
      return cancelled_error();
    }
    if (!lens.ok()) {
      report.notes.push_back("distortion adjustment skipped: " + lens.error().message);
    } else {
      DistortionAdjustResult& r = lens.value();
      report.rms_px = r.rms_px;
      report.lens = distortion_label(r.params);
      std::string terms;
      for (std::size_t i = 0; i < r.params.size(); ++i) {
        terms += (i == 0 ? "" : ", ") + std::to_string(r.params[i]);
      }
      report.notes.push_back("distortion adjusted from the tracks (" + terms + "): " + std::to_string(r.rms_px) +
                             " px against " + std::to_string(r.rms_pinhole_px) +
                             " px with no lens; an estimate from the tracks, not a measurement");
      for (const std::string& note : r.notes) {
        report.notes.push_back(note);
      }
      for (const std::string& note : r.check.notes) {
        report.notes.push_back(note);
      }
      working = std::move(r.project);
    }
  }
  if (fit_lens && !working.lens.has_value()) {
    // Every real lens distorts a little. When the tracks showed too little to measure, the project still
    // carries a lens (all terms zero, an estimate) so the lens workflow exists downstream (exports, the
    // lens panel, a later refine) instead of silently having none.
    if (auto made = make_lens_model("brown_conrady"); made.ok()) {
      working.lens = ProjectLens{"brown_conrady", made.value()->version(), made.value()->default_parameters(),
                                 ParamSource::kEstimated};
      report.notes.push_back(
          "no distortion could be measured from the tracks; the lens is kept as an identity (zero) estimate "
          "so it can be set or refined later");
    }
  }
  if (report.lens != "none") {
    working_health.rms_px = report.rms_px;  // the health report states the final fit, lens included
  }
  // Error per track at the final solution, lens included, for the track list.
  if (const auto measured = measure_tracks(working); measured.ok()) {
    std::vector<TrackVerdict> bad;
    for (const TrackVerdict& v : working_health.bad_tracks) {
      if (v.rms_px < 0.0) {
        bad.push_back(v);  // no 3D point: no fit to measure
      }
    }
    working_health.track_stats = measured.value();
    for (const TrackVerdict& v : measured.value()) {
      if (v.bad) {
        bad.push_back(v);
      }
    }
    working_health.bad_tracks = std::move(bad);
  }
  // Tracks switched off (weight 0) are passive points: they did not touch the solve, but each gets
  // a place in the scene, triangulated from the solved cameras.
  if (!left_out.empty()) {
    const PassiveResult passive = triangulate_passive(working, left_out);
    for (const PassivePoint& p : passive.points) {
      working.points.push_back(PointEntry{p.track_id, p.position});
    }
    if (!passive.points.empty() || !passive.skipped.empty()) {
      report.notes.push_back(std::to_string(passive.points.size()) + " of " + std::to_string(left_out.size()) +
                             " switched-off tracks were placed in the scene as passive points (" +
                             std::to_string(passive.skipped.size()) + " could not be)");
    }
  }
  for (Track& t : left_out) {
    working.tracks.push_back(std::move(t));
  }
  const std::size_t objects_kept = object_tracks.size();
  for (Track& t : object_tracks) {
    working.tracks.push_back(std::move(t));
  }
  if (objects_kept > 0) {
    report.notes.push_back(std::to_string(objects_kept) + " tracks belong to object groups: left out of the camera solve, solved as moving bodies");
  }
  std::sort(working.tracks.begin(), working.tracks.end(),
            [](const Track& a, const Track& b) { return a.id < b.id; });
  // The untrackable sections: their observations back (as tracked), and the camera filled in across them.
  restore_span_observations(working, project_, untrackable_sections());
  const std::vector<int> filled = fill_untrackable(working);
  note_untrackable(working, filled, report.notes);
  project_ = std::move(working);
  if (found_squeeze) {
    project_.extra["squeeze"] = {{"source", "detected"}, {"confidence", found_squeeze->confidence}};
  }
  health_ = std::move(working_health);
  keep_zoom();
  edited_ = false;
  // A fresh solve has no idea which way is up. Put the world right now, before anything is built on it: Z is up
  // by the way the cameras are held (X and Y lie in the ground). It is not a step the user took, so it is not on
  // the world undo stack; Flip up and Up from cameras are there if the cameras themselves were held the other way.
  if (alignment_history(project_).empty() && up_from_cameras().ok() && !world_undo_.empty()) {
    world_undo_.pop_back();
  }
  // Measured distances between points give the scale: the world is scaled about the origin by the median of
  // measured / solved over them (a single wrong one cannot drag it far).
  {
    std::vector<double> ratios;
    for (const nlohmann::json& d : constraints().value("distances", nlohmann::json::array())) {
      const int ia = d.value("a", -1);
      const int ib = d.value("b", -1);
      const PointEntry* pa = nullptr;
      const PointEntry* pb = nullptr;
      for (const PointEntry& p : project_.points) {
        pa = p.track_id == ia ? &p : pa;
        pb = p.track_id == ib ? &p : pb;
      }
      const double known = d.value("distance", 0.0);
      if (pa != nullptr && pb != nullptr && known > 0.0 && (pa->position - pb->position).norm() > 1e-12) {
        ratios.push_back(known / (pa->position - pb->position).norm());
      }
    }
    if (!ratios.empty() && !pipeline_options.constraints.pins_world()) {  // a survey has set the scale already
      std::sort(ratios.begin(), ratios.end());
      const double factor = ratios[ratios.size() / 2];
      const Vec3 up = up_direction();
      Similarity scale_only;
      scale_only.scale = factor;
      apply_alignment(project_, scale_only);
      store_up(up);
      report.notes.push_back("scaled by " + std::to_string(factor) + " to match " + std::to_string(ratios.size()) +
                             " measured distance(s)");
    }
  }
  if (objects_kept > 0) {
    objects_sig_ = "-";  // placed against the finished (and aligned) camera, here and again after any world move
    const std::vector<ObjectSolution>& placed = object_solutions();
    report.notes.push_back(std::to_string(placed.size()) + " object group(s) placed" +
                           (objects_note_.empty() ? std::string() : "; " + objects_note_));
  }
  measure_focal(report.notes);
  record_version(report);
  return report;
}

Result<int> Session::reestimate() {
  if (!health_.has_value() || project_.poses.empty() || project_.points.empty()) {
    return Error{"solve first: the quick look needs solved cameras"};
  }
  std::set<int> solved_ids;
  for (const PointEntry& p : project_.points) {
    solved_ids.insert(p.track_id);
  }
  std::vector<Track> again;
  const Project basis = solvable(project_);  // the untrackable sections play no part
  for (const Track& t : basis.tracks) {
    if (solved_ids.count(t.id) != 0 && t.weight > 0.0) {
      again.push_back(t);
    }
  }
  const PassiveResult result = triangulate_passive(basis, again);
  int moved = 0;
  for (const PassivePoint& moved_to : result.points) {
    for (PointEntry& p : project_.points) {
      if (p.track_id == moved_to.track_id) {
        if ((p.position - moved_to.position).norm() > 1e-9) {
          ++moved;
        }
        p.position = moved_to.position;
      }
    }
  }
  if (const auto measured = measure_tracks(solvable(project_)); measured.ok()) {
    health_->track_stats = measured.value();
    health_->bad_tracks.clear();
    for (const TrackVerdict& v : measured.value()) {
      if (v.bad) {
        health_->bad_tracks.push_back(v);
      }
    }
    if (!measured.value().empty()) {
      double sum = 0.0;
      for (const TrackVerdict& v : measured.value()) {
        sum += v.rms_px * v.rms_px;
      }
      health_->rms_px = std::sqrt(sum / static_cast<double>(measured.value().size()));
    }
  }
  return moved;
}

Result<SolveReport> Session::refine(const std::atomic<bool>* cancel, const CameraStates& camera,
                                    const Progress& progress, bool hold_fixed_lens_terms) {
  if (!source_) {
    return no_sequence();
  }
  if (project_.poses.empty() || project_.points.empty()) {
    return Error{"solve first: refine starts from the current solution"};
  }
  std::set<int> solved_ids;
  for (const PointEntry& p : project_.points) {
    solved_ids.insert(p.track_id);
  }
  Project input = solvable(project_);
  input.tracks.erase(std::remove_if(input.tracks.begin(), input.tracks.end(),
                                    [&](const Track& t) { return t.weight <= 0.0 || solved_ids.count(t.id) == 0; }),
                     input.tracks.end());
  if (input.tracks.empty()) {
    return Error{"no solved track is switched on"};
  }
  // A track switched off after the solve keeps its point for proxies, but the point stays out of the refine.
  {
    std::set<int> on_ids;
    for (const Track& t : input.tracks) {
      on_ids.insert(t.id);
    }
    std::erase_if(input.points, [&](const PointEntry& p) { return !on_ids.contains(p.track_id); });
  }
  ProblemOptions problem_options;
  problem_options.ignore_unplaced_frames = true;
  auto problem = build_problem(input, problem_options);
  if (!problem.ok()) {
    return problem.error();
  }
  // The lens centre and the pixel aspect are held unless the Solve panel leaves them to the solver: a free centre
  // drifts (it trades against the cameras and the lens), and Refine used to let it.
  {
    librecam::ParamBlock& k = problem.value().intrinsics;
    const double width = static_cast<double>(input.camera.image_width);
    const double height = static_cast<double>(input.camera.image_height);
    apply_preset(k, 2, camera.lens_centre, k.values[2], width);
    apply_preset(k, 3, camera.lens_centre, k.values[3], height);
    if (camera.pixel_aspect != ParamPreset::kFixed) {
      apply_preset(k, 1, camera.pixel_aspect, k.values[1], k.values[1]);
    }
  }
  // Points marked coplanar are pulled onto their plane here too.
  try {
    ConstraintSet coplanar;
    coplanar.coplanar = coplanar_constraints();
    if (!coplanar.empty()) {
      add_constraints(problem.value(), coplanar);
    }
  } catch (const nlohmann::json::exception&) {
    return Error{"the saved coplanar groups could not be read"};
  }
  // A lens that is only the identity placeholder (nothing was measured) is held, so it cannot trade against the
  // focal length and points; a measured or fitted lens stays free.
  const auto& lens_values = problem.value().lens.parameters.values;
  if (problem.value().lens.model &&
      std::all_of(lens_values.begin(), lens_values.end(), [](double v) { return v == 0.0; })) {
    for (int i = 0; i < problem.value().lens.parameter_count(); ++i) {
      problem.value().lens.fix(i);
    }
  }
  // Refine with the Distortion page's setup: the terms it marks Fixed stay exactly where they are.
  if (hold_fixed_lens_terms && problem.value().lens.model) {
    const DistortionSetup setup = distortion_setup();
    const int count = problem.value().lens.parameter_count();
    if (static_cast<int>(setup.states.size()) == count) {
      for (int i = 0; i < count; ++i) {
        if (setup.states[static_cast<std::size_t>(i)] == 0) {
          problem.value().lens.fix(i);
        }
      }
    }
  }
  SolverOptions solver_options;
  solver_options.cancel = cancel;
  if (progress) {
    // How far along, from the iterations (it often settles before the last, and then jumps to the end).
    solver_options.on_iteration = [&progress](int iteration, int most) {
      progress("refining", std::clamp(static_cast<double>(iteration) / std::max(1, most), 0.0, 0.99));
    };
  }
  // Robust, as the solve's own final fit: a point that slipped onto something else on some frames is pulled in
  // less and less the further off it is, instead of dragging every camera towards it.
  solver_options.loss = LossConfig{LossKind::kCauchy, 2.0};
  // The depth pass as a weak cue, when it is switched on (Calc menu): the same checks and the same term as the solve.
  std::vector<std::string> depth_notes;
  std::string depth_note;
  std::shared_ptr<DepthTerm> depth_term;
  const SolveProblem without_depth = problem.value();
  if (depth_cue_in_solve()) {
    depth_term = depth_cue(depth_notes, depth_note);
    if (depth_term) {
      problem.value().terms.push_back(depth_term);
    }
  }
  // A fitted lens moves with the cameras, but only in its distortion terms in use, held near zero where the edges are
  // not tracked, and never into a lens map that folds in the overscan: what the thorough adjustment chose stands.
  auto out = librecam::solve_with_lens_safeguards(problem.value(), solver_options, input.camera.image_width,
                                                  input.camera.image_height);
  if (!out.ok()) {
    return out.error();
  }
  // Kept only when it does no harm: tracks fitting clearly worse with the cue than before refine again without it.
  const double previous_rms = health_ ? health_->rms_px : 0.0;
  if (depth_term && previous_rms > 0.0 &&
      out.value().summary.rms_px > std::max(1.10 * previous_rms, previous_rms + 0.05)) {
    const double with = out.value().summary.rms_px;
    auto plain = librecam::solve_with_lens_safeguards(without_depth, solver_options, input.camera.image_width,
                                                      input.camera.image_height);
    if (!plain.ok()) {
      return plain.error();
    }
    out = std::move(plain);
    char text[200];
    std::snprintf(text, sizeof(text),
                  "the depth pass was tried as a cue but the tracks fit worse with it (%.3f px against %.3f px "
                  "before), so the refine was run without it",
                  with, previous_rms);
    depth_note = text;
  }
  Project working = apply_solution(project_, out.value());
  (void)fill_untrackable(working);  // the sections follow the refined cameras either side
  // Points the refine did not touch (switched-off tracks placed as passive points) keep their places.
  for (const PointEntry& old : project_.points) {
    const bool kept = std::any_of(working.points.begin(), working.points.end(),
                                  [&](const PointEntry& p) { return p.track_id == old.track_id; });
    if (!kept) {
      working.points.push_back(old);
    }
  }
  const Vec3 up = up_direction();
  push_undo(snapshot_solve());  // Ctrl+Z goes back to the solve Refine started from
  project_ = std::move(working);
  store_up(up);
  edited_ = false;
  SolveReport report{static_cast<int>(out.value().problem.frames.size()), static_cast<int>(out.value().problem.frames.size()),
                     static_cast<int>(out.value().problem.points.size()), out.value().summary.rms_px, {}};
  report.notes.push_back("refined from the current solution");
  for (const std::string& n : depth_notes) {
    report.notes.push_back(n);
  }
  if (!depth_note.empty()) {
    report.notes.push_back(depth_note);
  }
  record_version(report);
  return report;
}

Result<int> Session::add_tracker(int frame, double x, double y) {
  if (!source_) {
    return no_sequence();
  }
  if (!source_->has_frame(frame)) {
    return Error{"frame " + std::to_string(frame) + " is not in the sequence"};
  }
  if (x < 0.0 || y < 0.0 || x >= project_.camera.image_width || y >= project_.camera.image_height) {
    return Error{"the point is outside the image"};
  }
  const int id = next_track_id();
  remember(id);  // undo takes the new point away again
  Tracker tracker;
  tracker.id = id;
  tracker.name = "manual " + std::to_string(id);
  tracker.pattern = default_pattern_;
  tracker.search = default_search_;
  // A key, not a start: a hand-placed point is tracked from here both ways, and the user decides
  // where it begins and ends.
  tracker.set_key(frame, Vec2(x, y));
  project_.trackers.push_back(std::move(tracker));
  return id;
}

Status Session::use_boxes_for_new_points(int tracker_id, int frame) {
  const Tracker* t = tracker(tracker_id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(tracker_id)};
  }
  const TrackerRegion p = t->pattern_at(frame);
  const TrackerRegion s = t->search_at(frame);
  default_pattern_ = TrackerRegion{.half_width = p.half_width, .half_height = p.half_height};
  default_search_ = TrackerRegion{.half_width = s.half_width, .half_height = s.half_height};
  return ok_status();
}

Status Session::remove_tracker(int id) {
  const auto has_id = [&](const auto& item) { return item.id == id; };
  Undo before_delete = snapshot(id);
  if (!before_delete.tracker && !before_delete.track) {
    return Error{"no tracker " + std::to_string(id)};
  }
  push_undo(std::move(before_delete));  // undo brings the point back (solve again for its 3D point)
  std::erase_if(project_.trackers, has_id);
  std::erase_if(project_.tracks, has_id);
  std::erase_if(project_.points, [&](const PointEntry& p) { return p.track_id == id; });
  (void)remove_from_coplanar_groups({id});  // a deleted point leaves its coplanar group
  edited_ = true;  // a solve made with it is out of date
  return ok_status();
}

const Tracker* Session::tracker(int id) const {
  for (const Tracker& t : project_.trackers) {
    if (t.id == id) {
      return &t;
    }
  }
  return nullptr;
}

std::vector<TrackRow> Session::track_rows() const {
  std::set<int> solved;
  for (const PointEntry& p : project_.points) {
    solved.insert(p.track_id);
  }
  std::map<int, const TrackVerdict*> stats;
  std::map<int, const TrackVerdict*> verdicts;
  if (health_) {
    for (const TrackVerdict& v : health_->track_stats) {
      stats[v.track_id] = &v;
    }
    for (const TrackVerdict& v : health_->bad_tracks) {
      verdicts[v.track_id] = &v;
    }
  }
  std::set<int> ids;
  for (const Track& t : project_.tracks) {
    ids.insert(t.id);
  }
  for (const Tracker& t : project_.trackers) {
    ids.insert(t.id);
  }
  std::vector<TrackRow> rows;
  for (const int id : ids) {
    const auto found = std::find_if(project_.tracks.begin(), project_.tracks.end(),
                                    [&](const Track& candidate) { return candidate.id == id; });
    const Track empty{.id = id, .observations = {}, .weight = 1.0};
    const Track& t = found != project_.tracks.end() ? *found : empty;
    TrackRow row;
    row.id = t.id;
    row.length = static_cast<int>(t.observations.size());
    row.weight = t.weight;
    row.off_reason = off_reason(t.id);
    row.solved = solved.contains(t.id);
    if (!t.observations.empty()) {
      row.first_frame = t.observations.front().frame;
      row.last_frame = t.observations.back().frame;
    }
    if (const auto s = stats.find(t.id); s != stats.end()) {
      row.rms_px = s->second->rms_px;
      row.max_px = s->second->max_px;
      row.jump_px = s->second->jump_px;
    }
    if (const auto v = verdicts.find(t.id); v != verdicts.end()) {
      row.bad = v->second->bad;
      if (v->second->rms_px >= 0.0 && row.rms_px < 0.0) {
        row.rms_px = v->second->rms_px;
      }
    }
    if (const Tracker* tr = tracker(t.id)) {
      row.has_tracker = true;
      row.name = tr->name;
      row.manual = tr->name.rfind("manual", 0) == 0;
      row.mode = tr->mode;
      row.pattern_half = tr->pattern.half_width;
      row.search_half = tr->search.half_width;
      double quality = 0.0;
      for (const auto& [frame, q] : tr->quality) {
        quality += q;
      }
      row.mean_quality =
          tr->quality.empty() ? -1.0 : quality / static_cast<double>(tr->quality.size());
      int run_first = -1;
      int run_last = -1;
      for (const auto& [frame, sample] : tr->samples()) {
        switch (sample.state) {
          case TrackerState::kStart:
          case TrackerState::kEnd:
          case TrackerState::kUserKey:
            row.key_frames.push_back(frame);
            break;
          case TrackerState::kTracked:
            ++row.tracked;
            break;
          case TrackerState::kInterpolated:
            ++row.interpolated;
            break;
          case TrackerState::kInvalid:
            if (tr->is_outdated(frame)) {
              ++row.outdated;
            } else {
              ++row.invalid;
            }
            break;
        }
        if (!tr->is_enabled(frame)) {
          ++row.disabled;
        }
        if (tr->usable(frame)) {
          if (run_first >= 0 && frame == run_last + 1) {
            run_last = frame;
          } else {
            if (run_first >= 0) {
              row.ranges.push_back(FrameRange{run_first, run_last});
            }
            run_first = run_last = frame;
          }
        }
      }
      if (run_first >= 0) {
        row.ranges.push_back(FrameRange{run_first, run_last});
      }
    }
    rows.push_back(std::move(row));
  }
  return rows;
}

Tracker* Session::ensure_tracker(int id) {
  for (Tracker& t : project_.trackers) {
    if (t.id == id) {
      return &t;
    }
  }
  const auto track = std::find_if(project_.tracks.begin(), project_.tracks.end(),
                                  [&](const Track& t) { return t.id == id; });
  if (track == project_.tracks.end() || track->observations.empty()) {
    return nullptr;
  }
  // A bare track (from a loaded file) becomes a tracker: its first observation is the start and
  // the others are results the tracker may redo.
  Tracker made;
  made.id = id;
  made.name = "imported " + std::to_string(id);
  made.set_start(track->observations.front().frame, track->observations.front().uv);
  for (std::size_t i = 1; i < track->observations.size(); ++i) {
    made.set_tracked(track->observations[i].frame, track->observations[i].uv);
  }
  project_.trackers.push_back(std::move(made));
  return &project_.trackers.back();
}

void Session::refresh_track(const Tracker& tracker) {
  Track fresh = to_track(tracker);
  for (Track& t : project_.tracks) {
    if (t.id == tracker.id) {
      fresh.weight = t.weight;
      t = std::move(fresh);
      return;
    }
  }
  if (fresh.observations.size() >= 2) {
    project_.tracks.push_back(std::move(fresh));
    std::sort(project_.tracks.begin(), project_.tracks.end(),
              [](const Track& a, const Track& b) { return a.id < b.id; });
  }
}

Session::Undo Session::snapshot(int id) const {
  Undo u;
  u.id = id;
  if (const Tracker* t = tracker(id)) {
    u.tracker = *t;
  }
  for (const Track& t : project_.tracks) {
    if (t.id == id) {
      u.track = t;
    }
  }
  return u;
}

Session::Undo Session::snapshot_solve() const {
  auto s = std::make_shared<SolveState>();
  s->poses = project_.poses;
  s->points = project_.points;
  s->lens = project_.lens;
  s->camera = project_.camera;
  s->world_up = project_.extra.value("world_up", nlohmann::json());
  s->health = health_;
  s->edited = edited_;
  Undo u;
  u.id = 0;
  u.solve = std::move(s);
  return u;
}

Session::Undo Session::snapshot_like(const Undo& like) const {
  if (like.masks) {
    return snapshot_masks();
  }
  return like.solve ? snapshot_solve() : snapshot(like.id);
}

Session::Undo Session::snapshot_masks() const {
  Undo u;
  const auto it = project_.extra.find("roto_masks");
  u.masks = std::make_shared<const nlohmann::json>(it != project_.extra.end() ? *it : nlohmann::json());
  return u;
}

void Session::restore(const Undo& state) {
  if (state.masks) {
    if (state.masks->is_null()) {
      project_.extra.erase("roto_masks");
    } else {
      project_.extra["roto_masks"] = *state.masks;
    }
    edited_ = true;
    return;
  }
  if (state.solve) {
    project_.poses = state.solve->poses;
    project_.points = state.solve->points;
    project_.lens = state.solve->lens;
    project_.camera = state.solve->camera;
    if (state.solve->world_up.is_null()) {
      project_.extra.erase("world_up");
    } else {
      project_.extra["world_up"] = state.solve->world_up;
    }
    health_ = state.solve->health;
    edited_ = state.solve->edited;
    return;
  }
  const auto same = [&](const auto& item) { return item.id == state.id; };
  if (state.tracker) {
    const auto it = std::find_if(project_.trackers.begin(), project_.trackers.end(), same);
    if (it != project_.trackers.end()) {
      *it = *state.tracker;
    } else {
      project_.trackers.push_back(*state.tracker);
    }
  } else {
    std::erase_if(project_.trackers, same);
  }
  if (state.track) {
    const auto it = std::find_if(project_.tracks.begin(), project_.tracks.end(), same);
    if (it != project_.tracks.end()) {
      *it = *state.track;
    } else {
      project_.tracks.push_back(*state.track);
      std::sort(project_.tracks.begin(), project_.tracks.end(),
                [](const Track& a, const Track& b) { return a.id < b.id; });
    }
  } else {
    std::erase_if(project_.tracks, same);
  }
  edited_ = true;
}

void Session::push_undo(Undo state) {
  state.step = group_depth_ > 0 ? open_step_ : ++step_counter_;
  undo_.push_back(std::move(state));
  redo_.clear();
  // Keep a bounded history, dropping whole steps from the oldest end.
  constexpr std::size_t kUndoDepth = 400;
  while (undo_.size() > kUndoDepth && undo_.front().step != undo_.back().step) {
    const int oldest = undo_.front().step;
    while (!undo_.empty() && undo_.front().step == oldest) {
      undo_.erase(undo_.begin());
    }
  }
}

void Session::remember(int id) {
  push_undo(snapshot(id));
}

void Session::drop_last_undo() {
  if (!undo_.empty()) {
    undo_.pop_back();
  }
}

void Session::clear_undo() {
  undo_.clear();
  redo_.clear();
}

void Session::begin_edit_group() {
  if (group_depth_++ == 0) {
    open_step_ = ++step_counter_;
  }
}

void Session::end_edit_group() {
  if (group_depth_ > 0) {
    --group_depth_;
  }
}

int Session::next_track_id() const {
  int id = 1;
  for (const Tracker& t : project_.trackers) {
    id = std::max(id, t.id + 1);
  }
  for (const Track& t : project_.tracks) {
    id = std::max(id, t.id + 1);
  }
  return id;
}

Status Session::set_tracker_position(int id, int frame, const Vec2& position) {
  if (!source_) {
    return no_sequence();
  }
  if (!source_->has_frame(frame)) {
    return Error{"frame " + std::to_string(frame) + " is not in the sequence"};
  }
  if (!(position.x() >= 0.0 && position.y() >= 0.0 &&
        position.x() <= project_.camera.image_width - 1.0 &&
        position.y() <= project_.camera.image_height - 1.0)) {
    return Error{"the position is outside the image"};
  }
  // Undo returns to the state before: the tracker as it was, or the bare track it was made from.
  Undo u = snapshot(id);
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  if (!t->samples().empty() && frame < t->samples().begin()->first) {
    t->set_start(frame, position);
  } else {
    // The frames between the keys on either side were found from the old position. They are
    // shifted by the move, fading out towards those keys, and kept as "filled in" so the track
    // stays whole and usable until it is tracked again; they are not trusted as matches.
    const auto is_anchor = [](TrackerState s) {
      return s == TrackerState::kStart || s == TrackerState::kUserKey || s == TrackerState::kEnd;
    };
    std::optional<int> before_key;
    std::optional<int> after_key;
    for (const auto& [f, smp] : t->samples()) {
      if (is_anchor(smp.state) && f < frame) {
        before_key = f;
      }
      if (is_anchor(smp.state) && f > frame && !after_key) {
        after_key = f;
      }
    }
    std::vector<std::pair<int, Vec2>> carried;
    Vec2 moved = Vec2::Zero();
    const auto here = t->sample(frame);
    if (here && here->state != TrackerState::kInvalid) {
      moved = position - here->position;
      for (const auto& [f, smp] : t->samples()) {
        if (f != frame && smp.state != TrackerState::kInvalid && !is_anchor(smp.state) &&
            (!before_key || f > *before_key) && (!after_key || f < *after_key)) {
          carried.emplace_back(f, smp.position);
        }
      }
    }
    t->set_key(frame, position);
    for (const auto& [f, old_position] : carried) {
      const double w =
          f < frame
              ? (before_key ? static_cast<double>(f - *before_key) / (frame - *before_key) : 1.0)
              : (after_key ? static_cast<double>(*after_key - f) / (*after_key - frame) : 1.0);
      t->set_interpolated(f, old_position + moved * w);
    }
  }
  push_undo(std::move(u));
  refresh_track(*t);
  edited_ = true;
  return ok_status();
}

Status Session::clear_tracker_key(int id, int frame) {
  Undo u = snapshot(id);
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  if (!t->remove_key(frame)) {
    return Error{"frame " + std::to_string(frame) + " holds no key of tracker " +
                 std::to_string(id)};
  }
  push_undo(std::move(u));
  refresh_track(*t);
  edited_ = true;
  return ok_status();
}

bool Session::undo_edit() {
  if (undo_.empty() || group_depth_ > 0) {
    return false;
  }
  const int step = undo_.back().step;
  while (!undo_.empty() && undo_.back().step == step) {
    Undo u = std::move(undo_.back());
    undo_.pop_back();
    Undo now = snapshot_like(u);
    now.step = step;
    redo_.push_back(std::move(now));
    restore(u);
  }
  return true;
}

bool Session::redo_edit() {
  if (redo_.empty() || group_depth_ > 0) {
    return false;
  }
  const int step = redo_.back().step;
  while (!redo_.empty() && redo_.back().step == step) {
    Undo u = std::move(redo_.back());
    redo_.pop_back();
    Undo now = snapshot_like(u);
    now.step = step;
    undo_.push_back(std::move(now));  // not push_undo: that would forget the rest of the redo list
    restore(u);
  }
  return true;
}

Status Session::clear_track_curve(int id) {
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  remember(id);
  Tracker bare = *t;
  bare.assign_samples({});
  bare.assign_ranges({}, {}, {});
  bare.quality.clear();
  bare.sigma_px.clear();
  *t = std::move(bare);
  refresh_track(*t);
  std::erase_if(project_.points, [&](const PointEntry& p) { return p.track_id == id; });
  edited_ = true;
  return ok_status();
}

Result<int> Session::merge_tracks(const std::vector<int>& ids) {
  if (ids.size() < 2) {
    return Error{"select two or more points to merge"};
  }
  std::vector<Tracker> sources;
  for (const int id : ids) {
    const Tracker* t = ensure_tracker(id);
    if (t == nullptr) {
      return Error{"no tracker " + std::to_string(id)};
    }
    sources.push_back(*t);
  }
  auto merged = merge_trackers(sources, ids.front());
  if (!merged.ok()) {
    return merged.error();
  }
  begin_edit_group();
  for (const int id : ids) {
    remember(id);
  }
  for (std::size_t i = 1; i < ids.size(); ++i) {
    const int gone = ids[i];
    std::erase_if(project_.trackers, [&](const Tracker& t) { return t.id == gone; });
    std::erase_if(project_.tracks, [&](const Track& t) { return t.id == gone; });
    std::erase_if(project_.points, [&](const PointEntry& p) { return p.track_id == gone; });
    forget_off(gone);
    (void)remove_from_coplanar_groups({gone});  // merged into the first: only that one stays in a group
  }
  Tracker* kept = ensure_tracker(ids.front());
  *kept = std::move(merged).value();
  refresh_track(*kept);
  std::erase_if(project_.points, [&](const PointEntry& p) { return p.track_id == ids.front(); });
  end_edit_group();
  edited_ = true;
  return ids.front();
}

Result<int> Session::split_track(int id, FrameRange range) {
  const Tracker* source = ensure_tracker(id);
  if (source == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  const int new_id = next_track_id();
  auto split = split_tracker(*source, range, new_id);
  if (!split.ok()) {
    return split.error();
  }
  double weight = 1.0;
  for (const Track& t : project_.tracks) {
    if (t.id == id) {
      weight = t.weight;
    }
  }
  begin_edit_group();
  remember(id);
  remember(new_id);
  Tracker* kept = ensure_tracker(id);
  *kept = std::move(split.value().kept);
  refresh_track(*kept);
  project_.trackers.push_back(std::move(split.value().taken));
  refresh_track(project_.trackers.back());
  for (Track& t : project_.tracks) {
    if (t.id == new_id) {
      t.weight = weight;
    }
  }
  std::erase_if(project_.points, [&](const PointEntry& p) { return p.track_id == id; });
  end_edit_group();
  edited_ = true;
  return new_id;
}

Status Session::swap_tracks(int a, int b) {
  if (a == b) {
    return Error{"select two different points to swap"};
  }
  if (ensure_tracker(a) == nullptr || ensure_tracker(b) == nullptr) {
    return Error{"both points need positions to swap"};
  }
  begin_edit_group();
  remember(a);
  remember(b);
  Tracker* ta = ensure_tracker(a);
  Tracker* tb = ensure_tracker(b);
  swap_curves(*ta, *tb);
  refresh_track(*ta);
  refresh_track(*tb);
  std::erase_if(project_.points, [&](const PointEntry& p) { return p.track_id == a || p.track_id == b; });
  end_edit_group();
  edited_ = true;
  return ok_status();
}

Status Session::shift_tracks(const std::vector<int>& ids, int delta) {
  if (!source_) {
    return no_sequence();
  }
  if (ids.empty() || delta == 0) {
    return ok_status();
  }
  for (const int id : ids) {
    if (ensure_tracker(id) == nullptr) {
      return Error{"no tracker " + std::to_string(id)};
    }
  }
  begin_edit_group();
  for (const int id : ids) {
    remember(id);
    Tracker* t = ensure_tracker(id);
    Tracker moved = shift_tracker(*t, delta);
    // Positions that would land outside the footage have nowhere to be.
    std::map<int, TrackerSample> inside;
    for (const auto& [f, s] : moved.samples()) {
      if (f >= first_frame() && f <= last_frame()) {
        inside[f] = s;
      }
    }
    moved.assign_samples(std::move(inside));
    moved.name = t->name;
    *t = std::move(moved);
    refresh_track(*t);
    std::erase_if(project_.points, [&](const PointEntry& p) { return p.track_id == id; });
  }
  end_edit_group();
  edited_ = true;
  return ok_status();
}

Result<int> Session::fill_tracks(const std::vector<int>& ids, FrameRange range) {
  int filled = 0;
  begin_edit_group();
  for (const int id : ids) {
    Tracker* t = ensure_tracker(id);
    if (t == nullptr) {
      continue;
    }
    remember(id);
    const int n = fill_between_keys(*t, range);
    if (n == 0) {
      drop_last_undo();
      continue;
    }
    filled += n;
    refresh_track(*t);
  }
  end_edit_group();
  if (filled > 0) {
    edited_ = true;
  }
  return filled;
}

Result<std::vector<int>> Session::import_tracks(const std::filesystem::path& file, ExportCoordinates assumed) {
  if (!source_) {
    return no_sequence();
  }
  std::ifstream in(file, std::ios::binary);
  if (!in) {
    return Error{"cannot read " + file.string()};
  }
  const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  const auto read = librecam::import_tracks(text, assumed, project_.camera.image_height);
  if (!read.ok()) {
    return read.error();
  }
  std::vector<int> ids;
  begin_edit_group();
  for (const ImportedTrack& imported : read.value()) {
    std::map<int, TrackerSample> samples;
    for (const auto& [frame, p] : imported.positions) {
      if (source_->has_frame(frame) && p.x() >= 0.0 && p.y() >= 0.0 &&
          p.x() <= project_.camera.image_width - 1.0 && p.y() <= project_.camera.image_height - 1.0) {
        samples[frame] = TrackerSample{.position = p, .state = TrackerState::kTracked};
      }
    }
    if (samples.empty()) {
      continue;
    }
    samples.begin()->second.state = TrackerState::kStart;
    if (samples.size() >= 2) {
      samples.rbegin()->second.state = TrackerState::kEnd;
    }
    const int id = next_track_id();
    remember(id);
    Tracker t;
    t.id = id;
    t.name = imported.name.empty() ? "imported " + std::to_string(id) : imported.name;
    t.assign_samples(std::move(samples));
    project_.trackers.push_back(std::move(t));
    refresh_track(project_.trackers.back());
    ids.push_back(id);
  }
  end_edit_group();
  if (ids.empty()) {
    return Error{"none of the positions in the file fall on this shot's frames and picture"};
  }
  edited_ = true;
  return ids;
}

Result<int> Session::retrack(int id, const Progress& progress, const std::atomic<bool>* cancel,
                             track::TrackDirection direction) {
  if (!source_) {
    return no_sequence();
  }
  if (track_frozen(id)) {
    return Error{"point " + std::to_string(id) + " is set not to be tracked (Point menu: Do not track this point)"};
  }
  Tracker* found = ensure_tracker(id);
  if (found == nullptr || found->samples().empty()) {
    return Error{"no tracker " + std::to_string(id)};
  }
  // Work on a copy and commit at the end, so a cancel or a failure leaves the tracker as it was.
  Tracker work = *found;
  const auto& samples = work.samples();
  const bool has_start = samples.begin()->second.state == TrackerState::kStart;
  const bool has_end = samples.rbegin()->second.state == TrackerState::kEnd;
  // Frames that are not read stay empty, and a pass stops at one: so reading only what is needed
  // (the sequence, narrowed to the work range, but always including the anchors) is the limit.
  int first = has_start ? samples.begin()->first : source_->first_frame();
  int last = has_end ? samples.rbegin()->first : source_->last_frame();
  if (track_range_.has_value()) {
    if (!has_start) {
      first = std::max(first, std::min(track_range_->first, samples.begin()->first));
    }
    if (!has_end) {
      last = std::min(last, std::max(track_range_->last, samples.rbegin()->first));
    }
  }
  // Frames are read as the track reaches them, not all before it starts: a long plate takes minutes to
  // read, and the person watches the point from the first frame instead of waiting for the last.
  {
    const std::lock_guard<std::mutex> lock(gray_mutex_);
    if (gray_.size() < static_cast<std::size_t>(last) + 1) {
      gray_.resize(static_cast<std::size_t>(last) + 1);
    }
  }
  for (const auto& [f, sample] : samples) {
    if (sample.state == TrackerState::kStart || sample.state == TrackerState::kUserKey ||
        sample.state == TrackerState::kEnd) {
      if (auto read = read_gray_frame(f); !read.ok()) {
        return read.error();
      }
    }
  }
  if (cancel != nullptr && cancel->load()) {
    return cancelled_error();
  }
  std::optional<Error> read_failed;
  track::DriverOptions driver;
  driver.direction = direction;
  driver.reacquire = tracking_options_.reacquire;
  driver.cancel = cancel;
  driver.before_frame = [&](int f) {
    if (read_failed.has_value() || (cancel != nullptr && cancel->load())) {
      return;
    }
    if (auto read = read_gray_frame(f); !read.ok()) {
      read_failed = read.error();  // the frame stays empty and the track stops there
    }
    if (progress && last > first) {
      progress("tracking", 0.95 * std::abs(f - first) / static_cast<double>(last - first));
    }
  };
  watch(driver);
  // A tracker on a solved rigid object (a hard surface in an object group): a feature lost behind something is looked
  // for where the object's solved motion carries its point, not where it was last seen.
  // A tracker on a planar group (a flat hard surface) is looked for where the plane carries it, which needs no camera
  // solve: the plane comes from the group's other trackers.
  if (driver.reacquire) {
    for (const PlanarSolution& plane : planar_solutions()) {
      if (!plane.report.plane_points.contains(id)) {
        continue;
      }
      driver.predict = [report = plane.report, id](int tracker, int f) -> std::optional<Vec2> {
        if (tracker != id) {
          return std::nullopt;
        }
        return report.predict_track(id, f);
      };
      break;
    }
  }
  if (driver.reacquire && !driver.predict && !project_.poses.empty()) {
    for (const ObjectSolution& object : object_solutions()) {
      const auto point = std::ranges::find(object.points, id, &PointEntry::track_id);
      if (point == object.points.end()) {
        continue;
      }
      std::map<int, Sophus::SE3d> motion;
      for (const ObjectMotionFrame& m : object.motion) {
        motion[m.frame] = m.world_from_object;
      }
      std::map<int, Sophus::SE3d> camera;
      for (const FramePose& p : project_.poses) {
        camera[p.frame] = p.camera_from_world;
      }
      driver.predict = [motion = std::move(motion), camera = std::move(camera), at = point->position,
                        k = project_.camera, id](int tracker, int f) -> std::optional<Vec2> {
        if (tracker != id) {
          return std::nullopt;
        }
        return predict_object_track(motion, at, k, camera, f);
      };
      break;
    }
  }
  auto run = track::run_tracker(
      work, std::span<const track::GrayImage>(gray_).first(static_cast<std::size_t>(last) + 1), driver);
  if (read_failed.has_value()) {
    return *read_failed;
  }
  if (!run.ok()) {
    return run.error();
  }
  {
    // What the run saw of each frame is kept with the tracker, so its quality can be looked at later.
    const std::lock_guard<std::mutex> lock(live_mutex_);
    if (const auto trail = live_trails_.find(id); trail != live_trails_.end()) {
      for (std::size_t i = 0; i < trail->second.points.size(); ++i) {
        work.quality[trail->second.points[i].first] = std::clamp(trail->second.scores[i], 0.0, 1.0);
      }
    }
  }
  begin_edit_group();  // the track and the frames a roto mask switches off undo together
  remember(id);
  *found = std::move(work);
  refresh_track(*found);
  (void)mask_off_frames({id});
  end_edit_group();
  edited_ = true;
  if (progress) {
    progress("tracking", 1.0);
  }
  return run.value().tracked;
}

Result<Vec2> Session::step_tracker(int id, int frame, bool forward) {
  if (!source_) {
    return no_sequence();
  }
  if (working_.load()) {
    return Error{"tracking is running"};
  }
  Tracker* found = ensure_tracker(id);
  if (found == nullptr || found->samples().empty()) {
    return Error{"no tracker " + std::to_string(id)};
  }
  const int target = frame + (forward ? 1 : -1);
  if (!source_->has_frame(frame) || !source_->has_frame(target)) {
    return Error{std::string("there is no frame to step ") + (forward ? "forward" : "back") + " to"};
  }
  if (const Status read = load_gray(std::min(frame, target), std::max(frame, target), {}, 0.0, 1.0, nullptr);
      !read.ok()) {
    return read.error();
  }
  track::DriverOptions driver;
  driver.direction = forward ? track::TrackDirection::kForward : track::TrackDirection::kBackward;
  std::size_t count = static_cast<std::size_t>(std::max(frame, target)) + 1;
  // The step is checked against the good frame ahead of it, so that frame is read too.
  if (const auto ahead = track::validation_frame(*found, target, forward); ahead.has_value() && source_->has_frame(*ahead)) {
    if (const Status read = load_gray(std::min(*ahead, target), std::max(*ahead, target), {}, 0.0, 1.0, nullptr); !read.ok()) {
      return read.error();
    }
    count = std::max(count, static_cast<std::size_t>(*ahead) + 1);
  }
  const auto stepped = track::step_tracker(*found, frame, forward, std::span<const track::GrayImage>(gray_).first(std::min(count, gray_.size())), driver);
  if (!stepped.ok()) {
    return stepped.error();
  }
  if (!stepped.value().found) {
    if (!stepped.value().validated) {
      return Error{"point " + std::to_string(id) + " on frame " + std::to_string(target) + " disagrees with frame " +
                   std::to_string(stepped.value().validated_against) + " by " +
                   std::to_string(stepped.value().disagreement_px).substr(0, 4) +
                   " px, so it was not accepted (it would be a bump); nudge it by hand and step on"};
    }
    return Error{"point " + std::to_string(id) + " was not found on frame " + std::to_string(target) +
                 " (match " + std::to_string(static_cast<int>(stepped.value().score * 100.0)) +
                 "%); nudge it by hand and step on"};
  }
  remember(id);
  if (found->set_tracked(target, stepped.value().position)) {
    found->quality[target] = std::clamp(stepped.value().score, 0.0, 1.0);
    // Validated, so it counts again: a frame that had been switched off (and not by hand) turns back on.
    if (!found->is_enabled(target) && !found->is_forced_disabled(target)) {
      found->enable(FrameRange{target, target});
    }
  }
  refresh_track(*found);
  edited_ = true;
  return stepped.value().position;
}

Result<Session::FillSummary> Session::fill_dead_frames(const std::vector<int>& ids) {
  if (!source_) {
    return no_sequence();
  }
  // No working_ check: like retrack, this runs as the window's job (it reads the grey frames that job owns).
  {
    const std::lock_guard<std::mutex> lock(gray_mutex_);
    if (gray_.size() < static_cast<std::size_t>(source_->last_frame()) + 1) {
      gray_.resize(static_cast<std::size_t>(source_->last_frame()) + 1);
    }
  }
  FillSummary summary;
  begin_edit_group();
  for (const int id : ids) {
    if (track_frozen(id)) {
      continue;
    }
    Tracker* found = ensure_tracker(id);
    if (found == nullptr) {
      continue;
    }
    const std::vector<int> needs = track::dead_frame_needs(*found);
    if (needs.empty()) {
      continue;
    }
    for (const int f : needs) {
      if (const Status read = read_gray_frame(f); !read.ok()) {
        end_edit_group();
        return read.error();
      }
    }
    ++summary.points;
    Tracker work = *found;
    const track::FillReport report = track::fill_dead_frames(work, std::span<const track::GrayImage>(gray_));
    summary.left += static_cast<int>(report.left.size());
    if (!report.filled.empty()) {
      remember(id);
      *found = std::move(work);
      refresh_track(*found);
      summary.filled += static_cast<int>(report.filled.size());
      edited_ = true;
    }
  }
  end_edit_group();
  return summary;
}

Result<Session::SpanReport> Session::track_from(int id, int frame, bool forward, const Progress& progress,
                                                const std::atomic<bool>* cancel) {
  if (!source_) {
    return no_sequence();
  }
  // No working_ check: like retrack, this is the job itself, run while the window has set working_. The
  // check belongs to calls made from the window thread (step_tracker, grab), which must not race a job.
  Tracker* found = ensure_tracker(id);
  if (found == nullptr || found->samples().empty()) {
    return Error{"no tracker " + std::to_string(id)};
  }
  const auto here = found->sample(frame);
  if (!here.has_value() || here->state == TrackerState::kInvalid) {
    return Error{"the tracker has no position on frame " + std::to_string(frame) +
                 "; go to a frame it covers (or place it) and track from there"};
  }
  // The frames from the playhead to the key ahead (or the end of the shot) are all that is read.
  int stop_frame = forward ? source_->last_frame() : source_->first_frame();
  if (track_range_.has_value()) {
    stop_frame = forward ? std::min(stop_frame, std::max(track_range_->last, frame))
                         : std::max(stop_frame, std::min(track_range_->first, frame));
  }
  for (const auto& [f, sample] : found->samples()) {
    const bool key = sample.state == TrackerState::kStart || sample.state == TrackerState::kUserKey ||
                     sample.state == TrackerState::kEnd;
    if (key && ((forward && f > frame) || (!forward && f < frame))) {
      if (forward) {
        stop_frame = std::min(stop_frame, f);
        break;
      }
      stop_frame = std::max(stop_frame, f);
    }
  }
  const int lo = std::min(frame, stop_frame);
  const int hi = std::max(frame, stop_frame);
  {
    const std::lock_guard<std::mutex> lock(gray_mutex_);
    if (gray_.size() < static_cast<std::size_t>(hi) + 1) {
      gray_.resize(static_cast<std::size_t>(hi) + 1);
    }
  }
  // Both ends are read first: the track starts from one and is checked against the other.
  for (const int f : {frame, stop_frame}) {
    if (auto read = read_gray_frame(f); !read.ok()) {
      return read.error();
    }
  }
  std::optional<Error> read_failed;
  track::DriverOptions driver;
  driver.reacquire = tracking_options_.reacquire;
  driver.cancel = cancel;
  driver.before_frame = [&](int f) {
    if (read_failed.has_value() || (cancel != nullptr && cancel->load())) {
      return;
    }
    if (auto read = read_gray_frame(f); !read.ok()) {
      read_failed = read.error();
    }
    if (progress && hi > lo) {
      progress("tracking", 0.95 * std::abs(f - frame) / static_cast<double>(hi - lo));
    }
  };
  watch(driver);
  const auto span = track::track_span(*found, frame, forward,
                                      std::span<const track::GrayImage>(gray_).first(static_cast<std::size_t>(hi) + 1), driver);
  if (read_failed.has_value()) {
    return *read_failed;
  }
  if (cancel != nullptr && cancel->load()) {
    return cancelled_error();
  }
  if (!span.ok()) {
    return span.error();
  }
  SpanReport report;
  report.next_key = span.value().next_anchor;
  report.reached_key = span.value().reached_anchor;
  report.closure_px = span.value().closure_px;
  remember(id);
  for (const auto& [f, position] : span.value().positions) {
    if (found->set_tracked(f, position)) {  // a key is never written: set_tracked refuses one
      ++report.tracked;
      if (const auto q = span.value().scores.find(f); q != span.value().scores.end()) {
        found->quality[f] = std::clamp(q->second, 0.0, 1.0);
      }
      if (!found->is_enabled(f) && !found->is_forced_disabled(f)) {
        found->enable(FrameRange{f, f});
        ++report.enabled_again;
      }
    }
  }
  refresh_track(*found);
  edited_ = true;
  if (progress) {
    progress("tracking", 1.0);
  }
  return report;
}

Status Session::clear_tracker_range(int id, int frame, bool forward) {
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  if (!t->sample(frame).has_value()) {
    return Error{"the tracker has no position on frame " + std::to_string(frame) +
                 "; go to a frame it covers"};
  }
  remember(id);
  if (forward) {
    t->clear_after(frame);
  } else {
    t->clear_before(frame);
  }
  refresh_track(*t);
  edited_ = true;
  return ok_status();
}

Status Session::set_tracker_end(int id, int frame, bool on) {
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  const auto here = t->sample(frame);
  if (on && !here.has_value()) {
    return Error{"the tracker has no position on frame " + std::to_string(frame) +
                 "; go to a frame it covers"};
  }
  remember(id);
  if (on) {
    t->set_end(frame, here->position);
  } else if (!t->clear_end()) {
    drop_last_undo();
    return Error{"the tracker has no end to remove"};
  }
  refresh_track(*t);
  edited_ = true;
  return ok_status();
}

Status Session::set_tracker_start(int id, int frame, bool on) {
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  const auto here = t->sample(frame);
  if (on && !here.has_value()) {
    return Error{"the tracker has no position on frame " + std::to_string(frame) +
                 "; go to a frame it covers"};
  }
  remember(id);
  if (on) {
    t->set_start(frame, here->position);
  } else if (!t->clear_start()) {
    drop_last_undo();
    return Error{"the tracker has no start to remove"};
  }
  refresh_track(*t);
  edited_ = true;
  return ok_status();
}

Result<track::GrayImage> Session::tracking_view(int frame) const {
  if (!source_) {
    return no_sequence();
  }
  if (!source_->has_frame(frame)) {
    return Error{"frame " + std::to_string(frame) + " is not in the sequence"};
  }
  auto image = source_->frame(frame);
  if (!image.ok()) {
    return image.error();
  }
  if (!proxy_maker_.has_value()) {
    return to_gray(*image.value());
  }
  track::GrayImage seen(image.value()->width, image.value()->height);
  seen.pixels = proxy_maker_->make(*image.value()).pixels;
  return seen;
}

Result<track::GrayImage> Session::tracking_gray(int frame) {
  if (!source_) {
    return no_sequence();
  }
  if (working_.load()) {
    return Error{"tracking is running"};
  }
  if (!source_->has_frame(frame)) {
    return Error{"frame " + std::to_string(frame) + " is not in the sequence"};
  }
  if (const Status read = load_gray(frame, frame, {}, 0.0, 1.0, nullptr); !read.ok()) {
    return read.error();
  }
  return gray_[static_cast<std::size_t>(frame)];
}

std::vector<std::pair<int, Vec2>> Session::track_path(int id, int first, int last,
                                                      bool undistorted) const {
  std::vector<std::pair<int, Vec2>> out;
  const auto add = [&](int frame, const Vec2& uv) {
    out.emplace_back(frame, undistorted ? undistort_point(uv) : uv);
  };
  const auto track = std::find_if(project_.tracks.begin(), project_.tracks.end(),
                                  [&](const Track& t) { return t.id == id; });
  if (track != project_.tracks.end()) {
    for (const Observation& o : track->observations) {
      if (o.frame >= first && o.frame <= last) {
        add(o.frame, o.uv);
      }
    }
    return out;
  }
  if (const Tracker* t = tracker(id)) {
    for (const auto& [frame, sample] : t->samples()) {
      if (frame >= first && frame <= last && sample.state != TrackerState::kInvalid) {
        add(frame, sample.position);
      }
    }
  }
  return out;
}

void Session::record_version(const SolveReport& report) {
  SolveVersion v;
  const HealthReport* h = health_ ? &*health_ : nullptr;
  v.label = h != nullptr ? std::string(to_string(h->mode)) + ", " + to_string(h->strategy) : "solve";
  if (report.lens != "none") {
    v.label += ", lens " + report.lens;
  }
  const std::time_t now = std::time(nullptr);
  char stamp[16] = {};
  std::tm local{};
#ifdef _WIN32
  localtime_s(&local, &now);
#else
  localtime_r(&now, &local);
#endif
  std::strftime(stamp, sizeof(stamp), "%H:%M:%S", &local);
  v.time = stamp;
  v.frames = report.frames;
  v.registered_frames = report.registered_frames;
  v.points = report.points;
  v.rms_px = report.rms_px;
  v.lens = report.lens;
  v.poses = project_.poses;
  v.solved_points = project_.points;
  v.project_lens = project_.lens;
  v.camera = project_.camera;
  v.health = health_;
  versions_.push_back(std::move(v));
  constexpr std::size_t kKept = 20;
  if (versions_.size() > kKept) {
    versions_.erase(versions_.begin());
  }
}

Status Session::restore_solve_version(int index) {
  if (index < 0 || index >= static_cast<int>(versions_.size())) {
    return Error{"no such solve"};
  }
  const SolveVersion& v = versions_[static_cast<std::size_t>(index)];
  project_.poses = v.poses;
  project_.points = v.solved_points;
  project_.lens = v.project_lens;
  project_.camera = v.camera;
  health_ = v.health;
  keep_zoom();
  edited_ = true;  // the tracks may have changed since it was made
  return ok_status();
}

Session::SqueezeEntry Session::squeeze() const {
  SqueezeEntry entry;
  entry.value = camera_pixel_aspect(project_.camera);
  if (const auto it = project_.extra.find("squeeze"); it != project_.extra.end() && it->is_object()) {
    entry.source = it->value("source", entry.source);
    entry.confidence = it->value("confidence", 0.0);
  }
  return entry;
}

bool Session::reset_lens_centre() {
  const double w = project_.camera.image_width;
  const double h = project_.camera.image_height;
  if (w <= 0.0 || h <= 0.0) {
    return false;
  }
  const double cx = 0.5 * (w - 1.0);  // the middle, as a fresh plate starts
  const double cy = 0.5 * (h - 1.0);
  if (project_.camera.cx == cx && project_.camera.cy == cy) {
    return false;
  }
  project_.camera.cx = cx;
  project_.camera.cy = cy;
  edited_ = true;  // a solve made with the old centre no longer fits the camera
  return true;
}

void Session::set_squeeze(double value, const std::string& source, double confidence) {
  if (!(std::isfinite(value) && value >= 0.25 && value <= 4.0)) {
    return;
  }
  const double before = camera_pixel_aspect(project_.camera);
  if (std::abs(before - value) > 1e-9) {
    project_.camera.fx = project_.camera.fy / value;  // the vertical focal length stays; the horizontal one follows
    edited_ = true;                                   // a solve made with the old squeeze no longer fits the camera
  }
  set_camera_pixel_aspect(project_.camera, value);
  project_.extra["squeeze"] = {{"source", source}, {"confidence", confidence}};
}

Status Session::set_depth_pass(const DepthPassSpec& spec) {
  auto opened = DepthPass::open(spec);
  if (!opened.ok()) {
    return opened.error();  // the pass in place, if any, stays
  }
  // Any resolution, upscaled as it is read, but the plate's shape: a pass of another shape does not line up.
  const int plate_w = static_cast<int>(project_.camera.image_width);
  const int plate_h = static_cast<int>(project_.camera.image_height);
  if (plate_w > 0 && plate_h > 0) {
    const DepthPass& pass = *opened.value();
    for (int f = pass.first_plate_frame(); f <= pass.last_plate_frame(); ++f) {
      if (!pass.has_frame(f)) {
        continue;
      }
      const auto first = pass.frame(f);
      if (first.ok() && first.value()->width > 0 && first.value()->height > 0) {
        const double pass_aspect = static_cast<double>(first.value()->width) / first.value()->height;
        const double plate_aspect = static_cast<double>(plate_w) / plate_h;
        if (std::abs(pass_aspect / plate_aspect - 1.0) > 0.01) {
          return Error{"the depth pass is " + std::to_string(first.value()->width) + " x " +
                       std::to_string(first.value()->height) + ", not the plate's shape (" + std::to_string(plate_w) +
                       " x " + std::to_string(plate_h) + "): it would not line up. A smaller pass of the same shape is "
                       "fine; it is upscaled as it is read"};
        }
      }
      break;
    }
  }
  depth_ = std::shared_ptr<DepthPass>(std::move(opened.value()));
  depth_problem_.clear();
  project_.extra["depth_pass"] = depth_spec_to_json(spec);
  // The solve that exists is not changed by a pass beside it: it stays current (only the next solve can use it).
  return ok_status();
}

void Session::clear_depth_pass() {
  depth_.reset();  // lets go of the files
  depth_problem_.clear();
  project_.extra.erase("depth_pass");  // the solve that exists stays current
}

std::optional<DepthPassSpec> Session::depth_pass_spec() const {
  const auto it = project_.extra.find("depth_pass");
  if (it == project_.extra.end()) {
    return std::nullopt;
  }
  auto spec = depth_spec_from_json(*it);
  if (!spec.ok()) {
    return std::nullopt;
  }
  return std::move(spec.value());
}

Result<std::shared_ptr<const DepthMap>> Session::depth_frame(int plate_frame) const {
  if (!depth_) {
    return Error{"no depth pass is loaded"};
  }
  return depth_->frame(plate_frame);
}

Result<DepthAlignment> Session::align_depth_pass() const {
  if (!depth_) {
    return Error{"no depth pass is loaded"};
  }
  if (project_.points.empty() || project_.poses.empty()) {
    return Error{"there is no solve to compare the depth pass with yet"};
  }
  DepthAlignment a = librecam::align_depth_pass(project_, *depth_, project_.camera.image_width,
                                                project_.camera.image_height);
  if (a.frames.empty()) {
    return Error{"no frame has both the depth pass and solved points: check the frame offset"};
  }
  return a;
}

Result<DepthTrackCues> Session::depth_track_cues(const DepthAlignment& alignment) const {
  if (!depth_) {
    return Error{"no depth pass is loaded"};
  }
  return librecam::depth_track_cues(project_, *depth_, project_.camera.image_width, project_.camera.image_height,
                                    alignment);
}

void Session::set_known_focal(double focal_px) {
  if (focal_px > 0.0) {
    // The focal length given is the vertical one (the spherical-equivalent lens); fx follows from the squeeze.
    project_.camera.fy = focal_px;
    project_.camera.fx = focal_px / camera_pixel_aspect(project_.camera);
    project_.camera.source = ParamSource::kKnown;
  } else if (project_.camera.source == ParamSource::kKnown) {
    project_.camera.source = ParamSource::kEstimated;  // the box was cleared: the solve may find the focal length
  }
}

void Session::set_approximate_focal(double focal_px) {
  if (focal_px > 0.0) {
    project_.camera.fy = focal_px;
    project_.camera.fx = focal_px / camera_pixel_aspect(project_.camera);
    project_.camera.source = ParamSource::kEstimated;
  }
}

void Session::set_camera_entry(const CameraEntry& entry) {
  const auto positive = [](double v) { return std::isfinite(v) && v > 0.0; };
  if (!positive(entry.sensor_width_mm) && !positive(entry.sensor_height_mm) && !positive(entry.focal_mm)) {
    project_.extra.erase("camera_entry");
    return;
  }
  project_.extra["camera_entry"] = {{"sensor_width_mm", positive(entry.sensor_width_mm) ? entry.sensor_width_mm : 0.0},
                                    {"sensor_height_mm", positive(entry.sensor_height_mm) ? entry.sensor_height_mm : 0.0},
                                    {"focal_mm", positive(entry.focal_mm) ? entry.focal_mm : 0.0},
                                    {"approximate", entry.approximate}};
}

Session::CameraEntry Session::camera_entry() const {
  CameraEntry entry;
  const auto it = project_.extra.find("camera_entry");
  if (it == project_.extra.end() || !it->is_object()) {
    return entry;
  }
  entry.sensor_width_mm = it->value("sensor_width_mm", 0.0);
  entry.sensor_height_mm = it->value("sensor_height_mm", 0.0);
  entry.focal_mm = it->value("focal_mm", 0.0);
  entry.approximate = it->value("approximate", false);
  return entry;
}

void Session::set_distortion_setup(const DistortionSetup& setup) {
  project_.extra["distortion_setup"] = {{"model", setup.model}, {"start", setup.start}, {"states", setup.states}};
}

Session::DistortionSetup Session::distortion_setup() const {
  DistortionSetup setup;
  const auto it = project_.extra.find("distortion_setup");
  if (it == project_.extra.end() || !it->is_object()) {
    return setup;
  }
  try {
    setup.model = it->value("model", setup.model);
    setup.start = it->value("start", std::vector<double>{});
    setup.states = it->value("states", std::vector<int>{});
  } catch (const nlohmann::json::exception&) {
    return DistortionSetup{};  // a damaged entry is the defaults, not an error
  }
  // A setup saved for an older version of the lens (Brown-Conrady with two radial terms, the first anamorphic lens) is
  // moved onto the current one by term name, so p1 does not land on k3.
  const bool squeezed = std::abs(camera_pixel_aspect(project_.camera) - 1.0) > 1e-9;
  const std::string id = (setup.model.empty() || setup.model == "auto") ? (squeezed ? "anamorphic" : "brown_conrady") : setup.model;
  auto latest = make_lens_model(id);
  const std::size_t saved = std::max(setup.start.size(), setup.states.size());
  if (latest.ok() && saved > 0 && saved != static_cast<std::size_t>(latest.value()->parameter_count())) {
    for (int v = latest.value()->version() - 1; v >= 1; --v) {
      auto older = make_lens_model(id, v);
      if (!older.ok() || static_cast<std::size_t>(older.value()->parameter_count()) != saved) {
        continue;
      }
      const LensModel& now = *latest.value();
      std::vector<double> start = now.default_parameters();
      std::vector<int> states(start.size(), 0);
      for (int i = 0; i < older.value()->parameter_count(); ++i) {
        const auto from = static_cast<std::size_t>(i);
        for (int j = 0; j < now.parameter_count(); ++j) {
          if (now.parameter_name(j) == older.value()->parameter_name(i)) {
            const auto to = static_cast<std::size_t>(j);
            if (from < setup.start.size()) {
              start[to] = setup.start[from];
            }
            if (from < setup.states.size()) {
              states[to] = setup.states[from];
            }
          }
        }
      }
      setup.start = std::move(start);
      setup.states = std::move(states);
      break;
    }
  }
  return setup;
}

Result<DistortionAdjustResult> Session::fit_distortion(const std::function<void(const DistortionAttempt&)>& progress,
                                                       const std::atomic<bool>* cancel, bool thorough) {
  if (!source_) {
    return no_sequence();
  }
  if (project_.poses.empty() || project_.points.empty()) {
    return Error{"solve first: the distortion is adjusted from the solved tracks"};
  }
  DistortionAdjustOptions adjust = distortion_adjust_options(distortion_setup(), std::abs(camera_pixel_aspect(project_.camera) - 1.0) > 1e-9);
  adjust.solver.cancel = cancel;
  adjust.on_attempt = progress;
  try {
    adjust.coplanar = coplanar_constraints();  // the planes the user marked hold while the lens is fitted
  } catch (const nlohmann::json::exception&) {
    return Error{"the saved coplanar groups could not be read"};
  }
  // Tracks switched off take no part in the fit; they keep their places afterwards. Nor do the untrackable sections.
  Project input = solvable(project_);
  std::erase_if(input.tracks, [](const Track& t) { return t.weight <= 0.0; });
  auto fitted = thorough ? librecam::adjust_distortion_thorough(input, adjust) : librecam::adjust_distortion(input, adjust);
  if (!fitted.ok()) {
    return fitted.error();
  }
  DistortionAdjustResult result = std::move(fitted.value());
  Project working = std::move(result.project);
  working.tracks = project_.tracks;
  (void)fill_untrackable(working);  // the sections follow the cameras refitted either side
  for (const PointEntry& old : project_.points) {
    const bool kept = std::any_of(working.points.begin(), working.points.end(),
                                  [&](const PointEntry& p) { return p.track_id == old.track_id; });
    if (!kept) {
      working.points.push_back(old);
    }
  }
  const Vec3 up = up_direction();
  project_ = std::move(working);
  store_up(up);
  edited_ = false;
  (void)reestimate();  // the per-track errors and the health figures follow the new lens
  const int frames = static_cast<int>(project_.poses.size());
  SolveReport report{frames, frames, static_cast<int>(project_.points.size()), result.rms_px, {}};
  report.lens = distortion_label(result.params);
  report.notes.push_back(result.cancelled ? "distortion adjustment stopped; the best attempt so far was kept"
                         : thorough       ? "distortion adjusted from the tracks (thorough)"
                                          : "distortion adjusted from the tracks");
  record_version(report);
  result.project = Project{};  // the session holds the current one; keep only the figures
  distortion_last_ = result;
  project_.extra["distortion_adjusted"] = true;  // kept with the project: the cache warnings wait for it
  return result;
}

Result<DistortionCheck> Session::distortion_check(const std::atomic<bool>* cancel, const Progress& progress) const {
  if (project_.poses.empty() || project_.points.empty()) {
    return Error{"solve first: the lens is checked against the solved tracks"};
  }
  Project input = solvable(project_);
  std::erase_if(input.tracks, [](const Track& t) { return t.weight <= 0.0; });
  SolverOptions solver;
  solver.cancel = cancel;
  if (progress) {
    solver.on_iteration = [&progress](int iteration, int most) {
      progress("checking", std::clamp(static_cast<double>(iteration) / std::max(1, most), 0.0, 0.99));
    };
  }
  return librecam::check_distortion(input, solver);
}

Status Session::use_lens(const ProjectLens& lens) {
  auto made = make_lens_model(lens.model, lens.version);
  if (!made.ok()) {
    return made.error();
  }
  if (made.value()->parameter_count() != static_cast<int>(lens.params.size()) ||
      !std::all_of(lens.params.begin(), lens.params.end(), [](double v) { return std::isfinite(v); })) {
    return Error{"the lens file's terms do not fit its lens model"};
  }
  project_.lens = lens;
  edited_ = true;  // the solve was made with another lens
  return ok_status();
}

Status Session::set_track_weight(int id, double weight) {
  if (!(weight >= 0.0) || !std::isfinite(weight)) {
    return Error{"a weight is 0 or more"};
  }
  for (Track& t : project_.tracks) {
    if (t.id == id) {
      t.weight = weight;
      edited_ = true;
      if (weight > 0.0) {
        forget_off(id);  // switched back on: it no longer says it is off
      } else if (off_reason(id).empty()) {
        note_off(id, "user");
      }
      return ok_status();
    }
  }
  return Error{"no track " + std::to_string(id)};
}

Status Session::set_track_frozen(int id, bool frozen) {
  if (tracker(id) == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  nlohmann::json list = project_.extra.value("frozen_points", nlohmann::json::array());
  if (!list.is_array()) {
    list = nlohmann::json::array();
  }
  nlohmann::json next = nlohmann::json::array();
  for (const auto& v : list) {
    if (!v.is_number_integer() || v.get<int>() != id) {
      next.push_back(v);
    }
  }
  if (frozen) {
    next.push_back(id);
  }
  project_.extra["frozen_points"] = std::move(next);
  edited_ = true;
  return ok_status();
}

Status Session::set_track_colour(int id, const std::string& hex) {
  if (tracker(id) == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  const bool valid = hex.size() == 7 && hex[0] == '#' &&
                     std::all_of(hex.begin() + 1, hex.end(), [](unsigned char c) { return std::isxdigit(c) != 0; });
  if (!hex.empty() && !valid) {
    return Error{"a colour is written #rrggbb"};
  }
  nlohmann::json map = project_.extra.value("point_colours", nlohmann::json::object());
  if (!map.is_object()) {
    map = nlohmann::json::object();
  }
  if (hex.empty()) {
    map.erase(std::to_string(id));
  } else {
    map[std::to_string(id)] = hex;
  }
  project_.extra["point_colours"] = std::move(map);
  edited_ = true;
  return ok_status();
}

std::map<int, std::string> Session::track_colours() const {
  std::map<int, std::string> out;
  const auto it = project_.extra.find("point_colours");
  if (it == project_.extra.end() || !it->is_object()) {
    return out;
  }
  for (const auto& [key, value] : it->items()) {
    if (value.is_string()) {
      try {
        out[std::stoi(key)] = value.get<std::string>();
      } catch (const std::exception&) {
      }
    }
  }
  return out;
}

std::vector<Session::PointGroup> Session::point_groups() const {
  std::vector<PointGroup> out;
  const auto it = project_.extra.find("point_groups");
  if (it == project_.extra.end() || !it->is_array()) {
    return out;
  }
  for (const auto& g : *it) {
    if (!g.is_object() || !g.contains("id") || !g["id"].is_number_integer()) {
      continue;
    }
    PointGroup pg;
    pg.id = g["id"].get<int>();
    pg.name = g.value("name", std::string("object"));
    pg.scale_a = g.value("scale_a", 0);
    pg.scale_b = g.value("scale_b", 0);
    pg.scale_distance = g.value("scale_distance", 0.0);
    if (pg.id > 0) {
      out.push_back(std::move(pg));
    }
  }
  return out;
}

namespace {
nlohmann::json groups_json(const std::vector<Session::PointGroup>& groups) {
  nlohmann::json list = nlohmann::json::array();
  for (const Session::PointGroup& g : groups) {
    list.push_back({{"id", g.id}, {"name", g.name}, {"scale_a", g.scale_a}, {"scale_b", g.scale_b}, {"scale_distance", g.scale_distance}});
  }
  return list;
}
}  // namespace

Result<int> Session::add_point_group(const std::string& name) {
  if (name.empty()) {
    return Error{"a group needs a name"};
  }
  std::vector<PointGroup> groups = point_groups();
  int id = 1;
  for (const PointGroup& g : groups) {
    if (g.name == name) {
      return Error{"there is a group called \"" + name + "\" already"};
    }
    id = std::max(id, g.id + 1);
  }
  PointGroup made;
  made.id = id;
  made.name = name;
  groups.push_back(std::move(made));
  project_.extra["point_groups"] = groups_json(groups);
  edited_ = true;
  return id;
}

Status Session::remove_point_group(int id) {
  std::vector<PointGroup> groups = point_groups();
  const auto found = std::find_if(groups.begin(), groups.end(), [&](const PointGroup& g) { return g.id == id; });
  if (found == groups.end()) {
    return Error{"no group " + std::to_string(id)};
  }
  groups.erase(found);
  project_.extra["point_groups"] = groups_json(groups);
  for (Tracker& t : project_.trackers) {
    if (t.point_group == id) {
      t.point_group = 0;
    }
  }
  nlohmann::json regions = project_.extra.value("region_groups", nlohmann::json::array());
  if (regions.is_array()) {
    for (auto& r : regions) {
      if (r.is_number_integer() && r.get<int>() == id) {
        r = 0;
      }
    }
    project_.extra["region_groups"] = regions;
  }
  edited_ = true;
  return ok_status();
}

Status Session::assign_point_group(const std::vector<int>& tracker_ids, int group) {
  if (group != 0) {
    const auto groups = point_groups();
    if (std::none_of(groups.begin(), groups.end(), [&](const PointGroup& g) { return g.id == group; })) {
      return Error{"no group " + std::to_string(group)};
    }
  }
  begin_edit_group();
  int changed = 0;
  for (const int id : tracker_ids) {
    Tracker* t = ensure_tracker(id);
    if (t != nullptr && t->point_group != group) {
      remember(id);
      t->point_group = group;
      ++changed;
    }
  }
  end_edit_group();
  if (changed > 0) {
    edited_ = true;
  }
  return ok_status();
}

Status Session::set_group_scale(int group, int track_a, int track_b, double distance) {
  std::vector<PointGroup> groups = point_groups();
  const auto found = std::find_if(groups.begin(), groups.end(), [&](const PointGroup& g) { return g.id == group; });
  if (found == groups.end()) {
    return Error{"no group " + std::to_string(group)};
  }
  if (distance < 0.0 || !std::isfinite(distance) || (distance > 0.0 && (track_a == track_b || track_a <= 0 || track_b <= 0))) {
    return Error{"a size is the distance between two different points"};
  }
  found->scale_a = distance > 0.0 ? track_a : 0;
  found->scale_b = distance > 0.0 ? track_b : 0;
  found->scale_distance = distance;
  project_.extra["point_groups"] = groups_json(groups);
  edited_ = true;
  return ok_status();
}

void Session::keep_zoom() {
  if (!health_) {
    return;
  }
  const ZoomCurve& z = health_->zoom;
  if (z.frames.empty() || z.frames.size() != z.focal.size()) {
    project_.extra.erase("zoom");
    return;
  }
  project_.extra["zoom"] = {{"frames", z.frames}, {"focal", z.focal}};
}

ZoomCurve Session::zoom_curve() const {
  ZoomCurve out;
  const auto it = project_.extra.find("zoom");
  if (it == project_.extra.end() || !it->is_object()) {
    return out;
  }
  const nlohmann::json frames = it->value("frames", nlohmann::json::array());
  const nlohmann::json focal = it->value("focal", nlohmann::json::array());
  if (!frames.is_array() || !focal.is_array() || frames.size() != focal.size()) {
    return out;
  }
  for (std::size_t i = 0; i < frames.size(); ++i) {
    if (!frames[i].is_number_integer() || !focal[i].is_number() || !(focal[i].get<double>() > 0.0) ||
        (!out.frames.empty() && frames[i].get<int>() <= out.frames.back())) {
      return {};  // not a curve this build understands: as if there were none
    }
    out.frames.push_back(frames[i].get<int>());
    out.focal.push_back(focal[i].get<double>());
  }
  return out;
}

PipelineSettings Session::pipeline_settings() const {
  return project_pipeline_settings(project_);
}

Status Session::set_pipeline_settings(const PipelineSettings& settings) {
  if (const auto name = pipeline_export_name(settings); !name.ok()) {
    return Error{"the name template: " + name.error().message};
  }
  if (const auto folder = pipeline_export_folder(settings); !folder.ok()) {
    return Error{"the export folder: " + folder.error().message};
  }
  if (!settings.save_folder.empty()) {
    if (const auto save = expand_name_template(settings.save_folder, settings.fields); !save.ok()) {
      return Error{"the save folder: " + save.error().message};
    }
  }
  set_project_pipeline_settings(project_, settings);  // the solve is untouched: no edited_
  return ok_status();
}

namespace {
Intrinsics camera_intrinsics(const Project& project);  // defined with the lens helpers below
}  // namespace

Intrinsics Session::intrinsics_at(int frame) const {
  Intrinsics k = camera_intrinsics(project_);
  const ZoomCurve zoom = zoom_curve();
  if (!zoom.frames.empty() && k.fx > 0.0) {
    const double aspect = k.fy / k.fx;
    k.fx = zoom.at(frame);
    k.fy = k.fx * aspect;
  }
  return k;
}

std::map<int, Vec3> Session::object_known_points() const {
  std::map<int, Vec3> out;
  const auto it = project_.extra.find("object_known_points");
  if (it == project_.extra.end() || !it->is_object()) {
    return out;
  }
  for (const auto& [key, value] : it->items()) {
    if (!value.is_array() || value.size() != 3 || !value[0].is_number() || !value[1].is_number() ||
        !value[2].is_number()) {
      continue;
    }
    try {
      out[std::stoi(key)] = Vec3(value[0].get<double>(), value[1].get<double>(), value[2].get<double>());
    } catch (const std::exception&) {
      continue;  // not a track id: left as it is in the file
    }
  }
  return out;
}

Status Session::set_object_known_point(int track, const std::optional<Vec3>& position) {
  if (track <= 0) {
    return Error{"no point " + std::to_string(track)};
  }
  if (position && !position->allFinite()) {
    return Error{"a known position is three finite numbers"};
  }
  nlohmann::json list = project_.extra.value("object_known_points", nlohmann::json::object());
  if (!list.is_object()) {
    list = nlohmann::json::object();
  }
  if (position) {
    list[std::to_string(track)] = {position->x(), position->y(), position->z()};
  } else {
    list.erase(std::to_string(track));
  }
  if (list.empty()) {
    project_.extra.erase("object_known_points");
  } else {
    project_.extra["object_known_points"] = list;
  }
  return ok_status();  // the camera's solve is untouched; the objects are solved again from the new signature
}

Status Session::set_region_group(std::size_t region, int group) {
  if (group != 0) {
    const auto groups = point_groups();
    if (std::none_of(groups.begin(), groups.end(), [&](const PointGroup& g) { return g.id == group; })) {
      return Error{"no group " + std::to_string(group)};
    }
  }
  nlohmann::json list = project_.extra.value("region_groups", nlohmann::json::array());
  if (!list.is_array()) {
    list = nlohmann::json::array();
  }
  while (list.size() <= region) {
    list.push_back(0);
  }
  list[region] = group;
  project_.extra["region_groups"] = std::move(list);
  edited_ = true;
  return ok_status();
}

int Session::region_group(std::size_t region) const {
  const auto it = project_.extra.find("region_groups");
  if (it == project_.extra.end() || !it->is_array() || region >= it->size() || !(*it)[region].is_number_integer()) {
    return 0;
  }
  return (*it)[region].get<int>();
}

const std::vector<ObjectSolution>& Session::object_solutions() const {
  const std::vector<PointGroup> groups = point_groups();
  std::string sig = std::to_string(project_.poses.size()) + "|";
  for (const FramePose& p : project_.poses) {
    const Vec3 t = p.camera_from_world.translation();
    sig += std::to_string(t.x() + 3.0 * t.y() + 7.0 * t.z()) + ",";
  }
  std::vector<TrackGroup> track_groups;
  std::vector<ObjectScale> scales;
  const std::set<int> loose = nonrigid_groups();
  for (const PointGroup& g : groups) {
    if (loose.contains(g.id)) {
      continue;
    }
    TrackGroup tg;
    tg.name = g.name;
    tg.kind = GroupKind::kObject;
    for (const Tracker& t : project_.trackers) {
      if (t.point_group == g.id) {
        tg.tracks.push_back(t.id);
      }
    }
    sig += "|" + g.name + ":";
    for (const int id : tg.tracks) {
      sig += std::to_string(id) + ",";
    }
    sig += std::to_string(g.scale_a) + "," + std::to_string(g.scale_b) + "," + std::to_string(g.scale_distance);
    if (g.scale_distance > 0.0) {
      scales.push_back(ObjectScale{g.scale_a, g.scale_b, g.scale_distance});
    }
    if (!tg.tracks.empty()) {
      track_groups.push_back(std::move(tg));
    }
  }
  const std::map<int, Vec3> known = object_known_points();
  for (const auto& [track, p] : known) {
    sig += "|k" + std::to_string(track) + ":" + std::to_string(p.x()) + "," + std::to_string(p.y()) + "," +
           std::to_string(p.z());
  }
  if (project_.lens) {  // the objects are solved with the lens taken out
    sig += "|lens " + project_.lens->model;
    for (const double v : project_.lens->params) {
      sig += "," + std::to_string(v);
    }
  }
  if (sig == objects_sig_) {
    return objects_;
  }
  objects_sig_ = sig;
  objects_.clear();
  objects_note_.clear();
  if (track_groups.empty() || project_.poses.empty()) {
    return objects_;
  }
  ObjectOptions options;
  options.scales = std::move(scales);
  options.rigid.known_points = known;
  auto solved = solve_objects(pinhole_project(), track_groups, options);
  if (solved.ok()) {
    objects_ = std::move(solved.value());
  } else {
    objects_note_ = solved.error().message;
  }
  return objects_;
}

std::string Session::object_note() const {
  (void)object_solutions();
  return objects_note_;
}

Result<Session::LandmarkImport> Session::import_landmarks(const MlPlugin& plugin, const LandmarkResult& result,
                                                          const std::string& group_name,
                                                          const LandmarkTrackerOptions& options) {
  if (!source_) {
    return no_sequence();
  }
  // Only frames of the open sequence.
  LandmarkResult kept;
  for (const auto& [name, samples] : result.tracks) {
    for (const auto& [frame, sample] : samples) {
      if (source_->has_frame(frame)) {
        kept.tracks[name][frame] = sample;
      }
    }
  }
  const int first = next_track_id();
  std::vector<Tracker> made = landmark_trackers(kept, plugin, first, 0, options);
  if (made.empty()) {
    return Error{"the plugin found no landmark on enough frames (" + std::to_string(options.min_samples) +
                 " or more, confidence " + std::to_string(options.min_confidence) + " or above)"};
  }
  auto group = add_point_group(group_name.empty() ? plugin.name : group_name);
  if (!group.ok()) {
    return group.error();
  }
  LandmarkImport out;
  out.group = group.value();
  nlohmann::json proposals = project_.extra.value("ml_proposals", nlohmann::json::object());
  if (!proposals.is_object()) {
    proposals = nlohmann::json::object();
  }
  const std::map<std::string, Vec3> tmpl = landmark_template(plugin, units());
  for (Tracker& t : made) {
    t.point_group = out.group;
    t.pattern = default_pattern_;
    t.search = default_search_;
    remember(t.id);  // undo takes each away again
    out.trackers.push_back(t.id);
    proposals[std::to_string(t.id)] = plugin.id;
    const std::string landmark = t.name.substr(0, t.name.rfind(" ("));
    project_.trackers.push_back(std::move(t));
    refresh_track(project_.trackers.back());  // the solvers read tracks, not trackers
    if (const auto at = tmpl.find(landmark); at != tmpl.end()) {
      if (set_object_known_point(out.trackers.back(), at->second).ok()) {
        ++out.known_points;
      }
    }
  }
  project_.extra["ml_proposals"] = proposals;
  return out;
}

std::map<int, std::string> Session::ml_proposals() const {
  std::map<int, std::string> out;
  const auto it = project_.extra.find("ml_proposals");
  if (it == project_.extra.end() || !it->is_object()) {
    return out;
  }
  for (const auto& [key, value] : it->items()) {
    try {
      if (value.is_string()) {
        out[std::stoi(key)] = value.get<std::string>();
      }
    } catch (const std::exception&) {
      continue;
    }
  }
  return out;
}

std::vector<int> Session::planar_groups() const {
  std::vector<int> out;
  const auto it = project_.extra.find("planar_groups");
  if (it == project_.extra.end() || !it->is_array()) {
    return out;
  }
  for (const auto& v : *it) {
    if (v.is_number_integer() && v.get<int>() > 0) {
      out.push_back(v.get<int>());
    }
  }
  return out;
}

Status Session::set_group_planar(int group, bool planar) {
  const auto groups = point_groups();
  if (std::none_of(groups.begin(), groups.end(), [&](const PointGroup& g) { return g.id == group; })) {
    return Error{"no group " + std::to_string(group) + " (the camera's scene cannot be planar)"};
  }
  std::vector<int> list = planar_groups();
  std::erase(list, group);
  if (planar) {
    list.push_back(group);
    std::ranges::sort(list);
  }
  if (list.empty()) {
    project_.extra.erase("planar_groups");
  } else {
    project_.extra["planar_groups"] = list;
  }
  return ok_status();  // nothing of the camera's solve changes
}

const std::vector<Session::PlanarSolution>& Session::planar_solutions() const {
  const std::vector<int> marked = planar_groups();
  const std::vector<PointGroup> groups = point_groups();
  // The signature: the groups, their trackers and what the trackers hold now (count and a sum of positions).
  std::string sig;
  std::vector<std::pair<const PointGroup*, std::vector<const Tracker*>>> work;
  for (const PointGroup& g : groups) {
    if (std::ranges::find(marked, g.id) == marked.end()) {
      continue;
    }
    std::vector<const Tracker*> members;
    sig += "|" + std::to_string(g.id) + ":";
    for (const Tracker& t : project_.trackers) {
      if (t.point_group != g.id) {
        continue;
      }
      members.push_back(&t);
      double sum = 0.0;
      for (const auto& [frame, sample] : t.samples()) {
        sum += sample.position.x() * 1.0001 + sample.position.y() + frame * 0.37 +
               static_cast<double>(static_cast<int>(sample.state));
      }
      sig += std::to_string(t.id) + "/" + std::to_string(t.samples().size()) + "/" + std::to_string(sum) + ",";
    }
    work.emplace_back(&g, std::move(members));
  }
  if (sig == planar_sig_) {
    return planar_;
  }
  planar_sig_ = sig;
  planar_.clear();
  planar_note_.clear();
  for (const auto& [group, members] : work) {
    Project plane;
    std::vector<int> ids;
    for (const Tracker* t : members) {
      plane.tracks.push_back(to_track(*t));
      ids.push_back(t->id);
    }
    auto solved = solve_planar_group(plane, ids);
    if (!solved.ok()) {
      planar_note_ += group->name + ": " + solved.error().message + "\n";
      continue;
    }
    planar_.push_back(PlanarSolution{.group = group->id, .name = group->name, .report = std::move(solved.value())});
  }
  return planar_;
}

std::string Session::planar_note() const {
  (void)planar_solutions();
  return planar_note_;
}

Result<std::filesystem::path> Session::export_corner_pin(int group, const std::filesystem::path& directory,
                                                         const nlohmann::json& settings) const {
  const auto& solutions = planar_solutions();
  const auto it = std::ranges::find(solutions, group, &PlanarSolution::group);
  if (it == solutions.end()) {
    const std::string note = planar_note();
    return Error{"group " + std::to_string(group) + " has no planar solve" + (note.empty() ? "" : ": " + note)};
  }
  if (!settings.is_object()) {
    return Error{"corner pin settings must be an object"};
  }
  const int offset = settings.value("frame_offset", 0);
  const std::string text =
      nuke_corner_pin(it->report, planar_bounds(it->report), project_.camera.image_height, it->name, offset);
  std::string base;
  for (const char c : it->name) {
    base += (std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '-' || c == '_') ? c : '_';
  }
  if (base.empty()) {
    base = "group" + std::to_string(group);
  }
  const std::string name = base + "_cornerpin.nk";
  if (const Status written = write_export_files(directory, {ManagedFile{.name = name, .bytes = text}}); !written.ok()) {
    return written.error();
  }
  return directory / name;
}

Status Session::set_fps(double fps) {
  if (!(fps >= 1.0 && fps <= 1000.0)) {
    return Error{"a frame rate is between 1 and 1000 frames a second"};
  }
  project_.extra["fps"] = fps;
  edited_ = true;
  return ok_status();
}

double Session::fps() const {
  const double v = project_.extra.value("fps", 24.0);
  return v >= 1.0 && v <= 1000.0 ? v : 24.0;
}

bool Session::track_frozen(int id) const {
  const auto it = project_.extra.find("frozen_points");
  if (it == project_.extra.end() || !it->is_array()) {
    return false;
  }
  for (const auto& v : *it) {
    if (v.is_number_integer() && v.get<int>() == id) {
      return true;
    }
  }
  return false;
}

namespace {
constexpr const char* kSwitchedOff = "switched_off";  // project.extra: track id -> why it is off
}  // namespace

std::string Session::off_reason(int id) const {
  const auto group = project_.extra.find(kSwitchedOff);
  if (group == project_.extra.end() || !group->is_object()) {
    return {};
  }
  const auto reason = group->find(std::to_string(id));
  return reason != group->end() && reason->is_string() ? reason->get<std::string>() : std::string();
}

void Session::note_off(int id, const std::string& reason) {
  if (!project_.extra.is_object()) {
    project_.extra = nlohmann::json::object();
  }
  project_.extra[kSwitchedOff][std::to_string(id)] = reason;
}

void Session::forget_off(int id) {
  const auto group = project_.extra.find(kSwitchedOff);
  if (group == project_.extra.end() || !group->is_object()) {
    return;
  }
  group->erase(std::to_string(id));
  if (group->empty()) {
    project_.extra.erase(kSwitchedOff);
  }
}

Status Session::accept_track(int id, double weight) {
  if (!source_) {
    return no_sequence();
  }
  if (const Status w = set_track_weight(id, weight > 0.0 ? weight : 1.0); !w.ok()) {
    return w;
  }
  // Every frame back on too (a stretch the moving-object check or the user had switched off).
  if (const Status f = set_frames_enabled(id, FrameRange{source_->first_frame(), source_->last_frame()}, true);
      !f.ok()) {
    return f;
  }
  forget_off(id);
  moving_judged_.insert(id);  // the checks leave it alone from now on
  edited_ = true;
  return ok_status();
}

Status Session::set_active_from(int id, int frame, bool active) {
  if (!source_) {
    return no_sequence();
  }
  if (!source_->has_frame(frame)) {
    return Error{"frame " + std::to_string(frame) + " is not in the sequence"};
  }
  return set_frames_enabled(id, FrameRange{frame, source_->last_frame()}, active);
}

bool matches_filter(const TrackRow& row, PointFilter filter) {
  switch (filter) {
    case PointFilter::kAll:
      return true;
    case PointFilter::kActive:
      return row.weight > 0.0 && !row.bad;
    case PointFilter::kSwitchedOff:
      return row.weight <= 0.0 || row.disabled > 0;
    case PointFilter::kRejected:
      return row.off_reason == "vetting";
    case PointFilter::kMoving:
      return row.off_reason == "moving";
    case PointFilter::kBad:
      return row.bad;
    case PointFilter::kByHand:
      return row.manual;
  }
  return true;
}

Status Session::set_tracker_mode(int id, TrackerMode mode) {
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  if (t->mode == mode) {
    return ok_status();  // nothing changed: no undo step
  }
  remember(id);
  t->mode = mode;
  return ok_status();
}

Result<std::vector<Vec2>> Session::preview_features(int frame,
                                                    const track::AutotrackSettings& settings) {
  if (!source_) {
    return no_sequence();
  }
  if (working_.load()) {
    return Error{"tracking is running"};
  }
  if (!source_->has_frame(frame)) {
    return Error{"frame " + std::to_string(frame) + " is not in the sequence"};
  }
  if (const Status read = load_gray(frame, frame, {}, 0.0, 1.0, nullptr); !read.ok()) {
    return read.error();
  }
  const track::GrayImage& image = gray_[static_cast<std::size_t>(frame)];
  const double margin = settings.pattern_half + 1.0;
  std::vector<Vec2> out;
  for (const track::Feature& f : track::detect_features(image, settings, 0)) {
    if (static_cast<int>(out.size()) >= settings.max_active) {
      break;
    }
    const Vec2& p = f.position;
    if (p.x() < margin || p.y() < margin || p.x() > image.width - 1.0 - margin ||
        p.y() > image.height - 1.0 - margin) {
      continue;
    }
    if (region_outline_.size() >= 3 && !in_any_region(p)) {
      continue;  // auto-track works only inside the region(s)
    }
    if (std::any_of(region_blocked_.begin(), region_blocked_.end(),
                    [&](const Vec2& b) { return (b - p).norm() < std::max(4.0, 0.5 * settings.min_distance_px); })) {
      continue;  // the person took this one out
    }
    out.push_back(p);
  }
  return out;
}

Result<GrabReport> Session::grab(int id, int frame) {
  if (!source_) {
    return no_sequence();
  }
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  const auto here = t->sample(frame);
  if (!here.has_value()) {
    return Error{"the tracker has no position on frame " + std::to_string(frame) +
                 "; move to a frame it covers, or place it first"};
  }
  GrabReport report;
  report.mode = t->mode;
  report.moved_from = here->position;
  report.position = here->position;
  if (t->mode != TrackerMode::kPattern) {
    if (working_.load()) {
      return Error{"tracking is running"};
    }
    if (const Status read = load_gray(frame, frame, {}, 0.0, 1.0, nullptr); !read.ok()) {
      return read.error();
    }
    const track::FeatureLocation found =
        track::locate_feature(*t, gray_[static_cast<std::size_t>(frame)], here->position);
    if (found.found) {
      report.position = found.position;
      report.snapped = true;
      report.score = found.score;
    }
  }
  if (const Status placed = set_tracker_position(id, frame, report.position); !placed.ok()) {
    return placed.error();
  }
  return report;
}

Status Session::set_tracker_regions(int id, const TrackerRegion& pattern, const TrackerRegion& search) {
  if (!(pattern.half_width >= 2.0) || !(pattern.half_height >= 2.0) ||
      !(search.half_width > pattern.half_width) || !(search.half_height > pattern.half_height)) {
    return Error{
        "the search box must be larger than the pattern box, and the pattern at least 2 px each way"};
  }
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  const auto same_box = [](const TrackerRegion& a, const TrackerRegion& b) {
    return a.half_width == b.half_width && a.half_height == b.half_height && a.offset_x == b.offset_x &&
           a.offset_y == b.offset_y;
  };
  if (same_box(t->pattern, pattern) && same_box(t->search, search)) {
    return ok_status();  // nothing changed: no undo step
  }
  remember(id);
  t->pattern = pattern;
  t->search = search;
  return ok_status();
}

Status Session::set_key_boxes(int id, int frame, const TrackerRegion& pattern, const TrackerRegion& search) {
  if (!(pattern.half_width >= 2.0) || !(pattern.half_height >= 2.0) ||
      !(search.half_width > pattern.half_width) || !(search.half_height > pattern.half_height)) {
    return Error{
        "the search box must be larger than the pattern box, and the pattern at least 2 px each way"};
  }
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  const auto s = t->sample(frame);
  if (!s.has_value() || (s->state != TrackerState::kStart && s->state != TrackerState::kUserKey &&
                         s->state != TrackerState::kEnd)) {
    return Error{"frame " + std::to_string(frame) + " is not a key of tracker " + std::to_string(id)};
  }
  remember(id);
  (void)t->set_key_boxes(frame, pattern, search);
  return ok_status();
}

Status Session::set_pattern_offset(int id, int frame, double dx, double dy) {
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  const auto here = t->sample(frame);
  if (!here.has_value()) {
    return Error{"the tracker has no position on frame " + std::to_string(frame) + " to offset the pattern from"};
  }
  if (!std::isfinite(dx) || !std::isfinite(dy)) {
    return Error{"the offset is not a number"};
  }
  begin_edit_group();
  remember(id);
  if (here->state != TrackerState::kStart && here->state != TrackerState::kUserKey &&
      here->state != TrackerState::kEnd) {
    t->set_key(frame, here->position);  // the pattern changes here, so the frame is taken over
  }
  TrackerRegion pattern = t->pattern_at(frame);
  const TrackerRegion search = t->search_at(frame);
  pattern.offset_x = dx;
  pattern.offset_y = dy;
  (void)t->set_key_boxes(frame, pattern, search);
  refresh_track(*t);
  edited_ = true;
  end_edit_group();
  return ok_status();
}

Status Session::clear_pattern_offset(int id, int frame) {
  return set_pattern_offset(id, frame, 0.0, 0.0);
}

Status Session::copy_boxes_to_all_keys(int id, int frame) {
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  const TrackerRegion pattern = t->pattern_at(frame);
  const TrackerRegion search = t->search_at(frame);
  remember(id);
  t->apply_boxes_to_all_keys(pattern, search);
  return ok_status();
}

Status Session::set_tracker_settings(int id, const TrackerSettings& settings) {
  if (!(settings.pattern_half >= 2.0) || !(settings.search_half > settings.pattern_half)) {
    return Error{
        "the search box must be larger than the pattern box, and the pattern at least 2 px"};
  }
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  const TrackerRegion pattern{settings.pattern_half, settings.pattern_half};
  const TrackerRegion search{settings.search_half, settings.search_half};
  if (t->name == settings.name && t->mode == settings.mode &&
      t->pattern.half_width == pattern.half_width && t->search.half_width == search.half_width) {
    return ok_status();  // nothing changed: no undo step
  }
  remember(id);
  t->name = settings.name;
  t->mode = settings.mode;
  t->pattern = TrackerRegion{settings.pattern_half, settings.pattern_half};
  t->search = TrackerRegion{settings.search_half, settings.search_half};
  return ok_status();
}

Status Session::set_frames_enabled(int id, FrameRange range, bool enabled) {
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  remember(id);
  if (enabled) {
    t->enable(range);
    t->force_enable(range);
  } else {
    t->disable(range);
    t->force_disable(range);
  }
  refresh_track(*t);
  edited_ = true;
  return ok_status();
}

std::vector<Marker> Session::markers_at(int frame, bool undistorted) const {
  std::vector<Marker> out = markers_at_distorted(frame);
  if (undistorted) {
    for (Marker& m : out) {
      const Vec2 u = undistort_point(Vec2(m.x, m.y));
      m.x = u.x();
      m.y = u.y();
      if (m.projected) {
        const Vec2 p = undistort_point(Vec2(m.px, m.py));
        m.px = p.x();
        m.py = p.y();
      }
    }
  }
  return out;
}

std::vector<Marker> Session::markers_at_distorted(int frame) const {
  std::set<int> with_point;
  for (const PointEntry& point : project_.points) {
    with_point.insert(point.track_id);
  }
  std::vector<Marker> out;
  std::map<int, double> weight;
  for (const Track& track : project_.tracks) {
    weight[track.id] = track.weight;
    for (const Observation& o : track.observations) {
      if (o.frame == frame) {
        Marker m{track.id, o.uv.x(), o.uv.y(), with_point.contains(track.id)};
        m.off = track.weight <= 0.0;
        out.push_back(m);
        break;
      }
    }
  }
  // A tracker placed by hand shows from the moment it exists, before any tracking. A frame the point
  // is switched off on has no observation in its track, but the point is still shown, dimmed.
  for (const Tracker& tracker : project_.trackers) {
    const bool shown = std::any_of(out.begin(), out.end(),
                                   [&](const Marker& m) { return m.track_id == tracker.id; });
    const auto sample = shown ? std::nullopt : tracker.sample(frame);
    if (sample.has_value()) {
      const Vec2 at = tracker.shown_position(frame).value_or(sample->position);
      Marker m{tracker.id, at.x(), at.y(), false, sample->state == TrackerState::kInvalid};
      const auto w = weight.find(tracker.id);
      m.off = !tracker.is_enabled(frame) || (w != weight.end() && w->second <= 0.0);
      out.push_back(m);
    }
  }
  // Where the solve puts each solved point on this frame, through the camera and the lens.
  const auto pose = std::find_if(project_.poses.begin(), project_.poses.end(),
                                 [&](const FramePose& p) { return p.frame == frame; });
  if (pose != project_.poses.end() && !project_.points.empty()) {
    std::map<int, const Vec3*> points;
    for (const PointEntry& p : project_.points) {
      points[p.track_id] = &p.position;
    }
    for (Marker& m : out) {
      if (const auto it = points.find(m.track_id); it != points.end()) {
        if (const auto uv = project_through_lens(pose->camera_from_world, *it->second)) {
          m.projected = true;
          m.px = uv->x();
          m.py = uv->y();
        }
      }
    }
  }
  return out;
}

namespace {

using nlohmann::json;

json vec2_list(const std::vector<Vec2>& points) {
  json out = json::array();
  for (const Vec2& p : points) {
    out.push_back({p.x(), p.y()});
  }
  return out;
}

std::vector<Vec2> vec2_from(const json& list) {
  std::vector<Vec2> out;
  if (list.is_array()) {
    for (const json& item : list) {
      if (item.is_array() && item.size() == 2 && item[0].is_number() && item[1].is_number()) {
        out.emplace_back(item[0].get<double>(), item[1].get<double>());
      }
    }
  }
  return out;
}

// A camera, its poses, points and lens as a project document, so a kept solve or a lens profile is
// written with the same code (and the same schema) as the project itself.
json solution_json(const CameraDef& camera, const std::vector<FramePose>& poses,
                   const std::vector<PointEntry>& points, const std::optional<ProjectLens>& lens) {
  Project p;
  p.camera = camera;
  p.poses = poses;
  p.points = points;
  p.lens = lens;
  return json::parse(serialize_project(p), nullptr, false);
}

std::optional<Project> solution_from(const json& j) {
  if (!j.is_object()) {
    return std::nullopt;
  }
  auto parsed = parse_project(j.dump());
  if (!parsed.ok()) {
    return std::nullopt;
  }
  return std::move(parsed.value());
}

}  // namespace

nlohmann::json Session::session_state() const {
  json s = json::object();
  const TrackingOptions& o = tracking_options_;
  s["tracking_options"] = {{"reacquire", o.reacquire},   {"backward_pass", o.backward_pass},
                           {"vet", o.vet},               {"robust", o.robust},
                           {"blur_aware", o.blur_aware}, {"best_picture", o.best_picture},
                           {"moving_check", o.moving_check}, {"pattern_update", o.pattern_update},
                           {"update_period", o.update_period}, {"regrab_below", o.regrab_below}};
  if (proxy_spec_.cache_key() != ProxySpec{}.cache_key()) {
    s["tracking_image"] = proxy_spec_.to_json();
  }
  if (track_range_.has_value()) {
    s["track_range"] = {track_range_->first, track_range_->last};
  }
  if (region_outline_.size() >= 3) {
    s["region"] = {{"frame", region_frame_}, {"outline", vec2_list(region_outline_)},
                   {"blocked", vec2_list(region_blocked_)}};
    if (!region_more_.empty()) {
      s["region"]["more"] = json::array();
      for (const std::vector<Vec2>& more : region_more_) {
        s["region"]["more"].push_back(vec2_list(more));
      }
    }
  }
  if (!matte_spec_.empty()) {
    s["matte"] = matte_spec_.generic_string();
  }
  if (!moving_judged_.empty()) {
    s["moving_judged"] = json(moving_judged_);
  }
  if (profile_) {
    s["lens_profile"] = {{"solution", solution_json(project_.camera, {}, {}, profile_)},
                         {"sigma", profile_sigma_}};
  }
  if (!versions_.empty()) {
    json list = json::array();
    for (const SolveVersion& v : versions_) {
      list.push_back({{"label", v.label},
                      {"time", v.time},
                      {"frames", v.frames},
                      {"registered_frames", v.registered_frames},
                      {"points", v.points},
                      {"rms_px", v.rms_px},
                      {"lens", v.lens},
                      {"solution", solution_json(v.camera, v.poses, v.solved_points, v.project_lens)}});
    }
    s["solve_versions"] = std::move(list);
  }
  if (health_) {
    const HealthReport& h = *health_;
    s["health"] = {{"mode", static_cast<int>(h.mode)},
                   {"strategy", static_cast<int>(h.strategy)},
                   {"classified_as", static_cast<int>(h.classified_as)},
                   {"frames", h.frames},
                   {"registered_frames", h.registered_frames},
                   {"points", h.points},
                   {"rms_px", h.rms_px},
                   {"parallax", {h.parallax.minimum, h.parallax.median, h.parallax.p90, h.parallax.maximum}},
                   {"depth_uncertainty", {h.depth_uncertainty_median, h.depth_uncertainty_p90}},
                   {"tracks_removed", h.tracks_removed},
                   {"notes", h.notes}};
  }
  s["edited_since_solve"] = edited_;
  return s;
}

void Session::restore_session_state(const nlohmann::json& s) {
  if (!s.is_object()) {
    return;
  }
  if (s.contains("tracking_options") && s["tracking_options"].is_object()) {
    const json& o = s["tracking_options"];
    TrackingOptions t;
    t.reacquire = o.value("reacquire", t.reacquire);
    t.backward_pass = o.value("backward_pass", t.backward_pass);
    t.vet = o.value("vet", t.vet);
    t.robust = o.value("robust", t.robust);
    t.blur_aware = o.value("blur_aware", t.blur_aware);
    t.best_picture = o.value("best_picture", t.best_picture);
    t.moving_check = o.value("moving_check", t.moving_check);
    t.pattern_update = std::clamp(o.value("pattern_update", t.pattern_update), 0, 3);
    t.update_period = std::max(1, o.value("update_period", t.update_period));
    t.regrab_below = std::clamp(o.value("regrab_below", t.regrab_below), 0.0, 1.0);
    tracking_options_ = t;
  }
  // A project saved on the normal picture puts the session back on it, whatever the last one was on.
  static_cast<void>(set_tracking_image(ProxySpec{}));
  if (s.contains("tracking_image")) {
    if (auto spec = ProxySpec::from_json(s["tracking_image"]); spec.ok()) {
      static_cast<void>(set_tracking_image(spec.value()));
    }
  }
  track_range_.reset();
  if (s.contains("track_range") && s["track_range"].is_array() && s["track_range"].size() == 2) {
    set_track_range(FrameRange{s["track_range"][0].get<int>(), s["track_range"][1].get<int>()});
  }
  region_outline_.clear();
  region_blocked_.clear();
  region_frame_ = -1;
  if (s.contains("region") && s["region"].is_object()) {
    std::vector<Vec2> outline = vec2_from(s["region"].value("outline", json::array()));
    set_autotrack_region(std::move(outline), s["region"].value("frame", -1));
    region_blocked_ = vec2_from(s["region"].value("blocked", json::array()));
    for (const json& more : s["region"].value("more", json::array())) {
      add_autotrack_region(vec2_from(more));
    }
  }
  matte_spec_ = s.contains("matte") && s["matte"].is_string() ? std::filesystem::path(s["matte"].get<std::string>())
                                                               : std::filesystem::path();
  moving_judged_.clear();
  if (s.contains("moving_judged") && s["moving_judged"].is_array()) {
    for (const json& id : s["moving_judged"]) {
      if (id.is_number_integer()) {
        moving_judged_.insert(id.get<int>());
      }
    }
  }
  profile_.reset();
  profile_sigma_.clear();
  if (s.contains("lens_profile") && s["lens_profile"].is_object()) {
    if (const auto p = solution_from(s["lens_profile"].value("solution", json())); p && p->lens) {
      profile_ = p->lens;
      profile_sigma_ = s["lens_profile"].value("sigma", std::vector<double>());
    }
  }
  versions_.clear();
  if (s.contains("solve_versions") && s["solve_versions"].is_array()) {
    for (const json& item : s["solve_versions"]) {
      const auto p = solution_from(item.value("solution", json()));
      if (!p) {
        continue;
      }
      SolveVersion v;
      v.label = item.value("label", std::string());
      v.time = item.value("time", std::string());
      v.frames = item.value("frames", 0);
      v.registered_frames = item.value("registered_frames", 0);
      v.points = item.value("points", 0);
      v.rms_px = item.value("rms_px", 0.0);
      v.lens = item.value("lens", std::string("none"));
      v.camera = p->camera;
      v.poses = p->poses;
      v.solved_points = p->points;
      v.project_lens = p->lens;
      versions_.push_back(std::move(v));
    }
  }
  health_.reset();
  if (s.contains("health") && s["health"].is_object() && !project_.points.empty()) {
    const json& h = s["health"];
    HealthReport report;
    report.mode = static_cast<PipelineMode>(h.value("mode", 0));
    report.strategy = static_cast<SolveStrategy>(h.value("strategy", 0));
    report.classified_as = static_cast<ShotKind>(h.value("classified_as", 0));
    report.frames = h.value("frames", 0);
    report.registered_frames = h.value("registered_frames", 0);
    report.points = h.value("points", 0);
    report.rms_px = h.value("rms_px", 0.0);
    const auto par = h.value("parallax", std::vector<double>());
    if (par.size() == 4) {
      report.parallax = {par[0], par[1], par[2], par[3]};
    }
    const auto depth = h.value("depth_uncertainty", std::vector<double>());
    if (depth.size() == 2) {
      report.depth_uncertainty_median = depth[0];
      report.depth_uncertainty_p90 = depth[1];
    }
    report.tracks_removed = h.value("tracks_removed", 0);
    report.notes = h.value("notes", std::vector<std::string>());
    // The error of every track is read off the solution again rather than written twice.
    if (const auto measured = measure_tracks(solvable(project_)); measured.ok()) {
      report.track_stats = measured.value();
      for (const TrackVerdict& v : measured.value()) {
        if (v.bad) {
          report.bad_tracks.push_back(v);
        }
      }
    }
    health_ = std::move(report);
  }
  edited_ = s.value("edited_since_solve", false);
}

Project Session::project_for_save() const {
  // Which footage the project was made on goes with it, so opening the project brings the footage back.
  Project copy = project_;
  if (source_) {
    std::error_code ignored;
    const std::filesystem::path absolute = std::filesystem::absolute(spec_, ignored);
    copy.provenance["sequence"] = {{"spec", (ignored ? spec_ : absolute).generic_string()},
                                   {"first", source_->first_frame()},
                                   {"last", source_->last_frame()},
                                   {"input_space", input_space_}};
  }
  copy.extra["session"] = session_state();
  return copy;
}

Status Session::save(const std::filesystem::path& path) const {
  return save_project(path, project_for_save());
}

Result<std::optional<std::filesystem::path>> Session::back_up_project_file(const std::filesystem::path& project,
                                                                         std::chrono::system_clock::time_point now,
                                                                         int keep, std::chrono::seconds min_interval) {
  std::error_code ec;
  if (!std::filesystem::is_regular_file(project, ec)) {
    return std::optional<std::filesystem::path>{};  // nothing written yet: nothing to keep
  }
  const auto is_project = [](const std::filesystem::path& p) { return is_json_with_keys(p, {"schema_version", "camera"}); };
  if (!is_project(project)) {
    return std::optional<std::filesystem::path>{};  // not a project: not ours to copy
  }
  const std::filesystem::path folder = project.parent_path() / (project.filename().string() + ".backups");
  const std::string stem = project.stem().string();
  // Copies are named by their UTC time, so their names sort by age.
  const auto stamp = [](std::chrono::system_clock::time_point t) {
    return std::format("{:%Y%m%d-%H%M%S}", std::chrono::floor<std::chrono::seconds>(t));
  };
  std::vector<std::filesystem::path> copies;
  if (std::filesystem::is_directory(folder, ec)) {
    for (const auto& entry : std::filesystem::directory_iterator(folder, ec)) {
      const std::string name = entry.path().filename().string();
      if (entry.is_regular_file() && name.starts_with(stem + ".") && entry.path().extension() == ".json") {
        copies.push_back(entry.path());
      }
    }
  }
  std::sort(copies.begin(), copies.end());
  if (!copies.empty()) {
    const std::string newest = copies.back().filename().string();
    if (newest >= stem + "." + stamp(now - min_interval)) {
      return std::optional<std::filesystem::path>{};  // a recent copy is there
    }
  }
  std::ifstream in(project, std::ios::binary);
  const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  if (bytes.empty()) {
    return std::optional<std::filesystem::path>{};
  }
  std::filesystem::create_directories(folder, ec);
  if (ec) {
    return Error{"cannot make the backup folder " + folder.string() + ": " + ec.message()};
  }
  const std::filesystem::path copy = folder / (stem + "." + stamp(now) + ".json");
  if (auto written = write_file_guarded(copy, bytes, OutputKind::kProject, is_project); !written.ok()) {
    return written.error();
  }
  copies.push_back(copy);
  std::sort(copies.begin(), copies.end());
  while (static_cast<int>(copies.size()) > std::max(1, keep)) {
    (void)remove_own_file(copies.front(), OutputKind::kProject, is_project);  // only a LibreCam project is removed
    copies.erase(copies.begin());
  }
  return std::optional<std::filesystem::path>{copy};
}

std::size_t Session::save_fingerprint() const {
  return std::hash<std::string>{}(serialize_project(project_for_save()));
}

Status Session::load(const std::filesystem::path& path) {
  auto loaded = load_project(path);
  if (!loaded.ok()) {
    return loaded.error();
  }
  project_ = std::move(loaded.value());
  world_undo_.clear();
  clear_undo();
  health_.reset();
  // A depth pass saved with the project is reopened. If its files have moved the project still opens, keeps the
  // setup, and says what went wrong.
  depth_.reset();
  depth_problem_.clear();
  if (const auto spec = depth_pass_spec()) {
    auto opened = DepthPass::open(*spec);
    if (opened.ok()) {
      depth_ = std::shared_ptr<DepthPass>(std::move(opened.value()));
    } else {
      depth_problem_ = opened.error().message;
    }
  }
  if (project_.extra.contains("session")) {
    const json state = project_.extra["session"];
    project_.extra.erase("session");  // held by the session now; save writes it again
    restore_session_state(state);
  } else {
    static_cast<void>(set_tracking_image(ProxySpec{}));
    edited_ = false;
  }
  return ok_status();
}

namespace {

struct ActiveLens {
  std::shared_ptr<const LensModel> model;
  std::vector<double> params;
};

std::optional<ActiveLens> active_lens(const Project& project) {
  if (!project.lens) {
    return std::nullopt;
  }
  auto made = make_lens_model(project.lens->model, project.lens->version);
  if (!made.ok() ||
      static_cast<int>(project.lens->params.size()) != made.value()->parameter_count()) {
    return std::nullopt;
  }
  return ActiveLens{std::shared_ptr<const LensModel>(std::move(made.value())),
                    project.lens->params};
}

Intrinsics camera_intrinsics(const Project& project) {
  Intrinsics k;
  k.fx = project.camera.fx;
  k.fy = project.camera.fy;
  k.cx = project.camera.cx;
  k.cy = project.camera.cy;
  return k;
}

}  // namespace

void Session::set_lens_profile(std::optional<ProjectLens> profile, std::vector<double> sigma) {
  profile_ = std::move(profile);
  profile_sigma_ = profile_ ? std::move(sigma) : std::vector<double>{};
}

namespace {
// Cache frame attributes, readable in any EXR viewer as LibreCam/<parameter>.
constexpr const char* kUndistortKeyAttr = "LibreCam/undistortKey";

// The part of an image from (x, y), width x height (inside it).
ImageFrame crop_frame(const ImageFrame& image, int x, int y, int width, int height) {
  ImageFrame out;
  out.width = width;
  out.height = height;
  out.metadata = image.metadata;
  out.rgba.resize(static_cast<std::size_t>(width) * height * 4);
  for (int row = 0; row < height; ++row) {
    const float* from = image.rgba.data() + (static_cast<std::size_t>(row + y) * image.width + x) * 4;
    std::copy(from, from + static_cast<std::size_t>(width) * 4,
              out.rgba.begin() + static_cast<std::ptrdiff_t>(static_cast<std::size_t>(row) * width * 4));
  }
  return out;
}

std::string overscan_mode_name(OverscanMode mode) {
  switch (mode) {
    case OverscanMode::kPercent: return "percent";
    case OverscanMode::kSize: return "size";
    case OverscanMode::kPixels: break;
  }
  return "pixels";
}

bool same_spec(const std::optional<OverscanSpec>& a, const std::optional<OverscanSpec>& b) {
  if (a.has_value() != b.has_value()) {
    return false;
  }
  return !a || (a->mode == b->mode && a->amount == b->amount && a->width == b->width && a->height == b->height);
}
}  // namespace

std::optional<OverscanSpec> Session::overscan_spec() const {
  const auto it = project_.extra.find("overscan");
  if (it == project_.extra.end() || !it->is_object()) {
    return std::nullopt;
  }
  OverscanSpec spec;
  const std::string mode = it->value("mode", std::string("pixels"));
  spec.mode = mode == "percent" ? OverscanMode::kPercent : mode == "size" ? OverscanMode::kSize : OverscanMode::kPixels;
  spec.amount = it->value("amount", 0.0);
  spec.width = it->value("width", 0);
  spec.height = it->value("height", 0);
  return spec;
}

void Session::set_overscan_spec(std::optional<OverscanSpec> spec) {
  if (same_spec(overscan_spec(), spec)) {
    return;
  }
  if (spec) {
    project_.extra["overscan"] = {{"mode", overscan_mode_name(spec->mode)},
                                  {"amount", spec->amount},
                                  {"width", spec->width},
                                  {"height", spec->height}};
  } else {
    project_.extra.erase("overscan");
  }
  edited_ = true;
}

Overscan Session::undistort_overscan() const {
  const int w = static_cast<int>(project_.camera.image_width);
  const int h = static_cast<int>(project_.camera.image_height);
  if (w <= 0 || h <= 0) {
    return {};
  }
  if (const auto spec = overscan_spec()) {
    const auto margins = resolve_overscan(*spec, w, h);
    return margins.ok() ? margins.value() : Overscan{};
  }
  // Automatic: the least that keeps every plate pixel, the same on every side (so it reads as one number of pixels,
  // as exporters and other tools take it).
  const Overscan need = plate_overscan().value_or(Overscan{});
  return Overscan(std::max({need.left, need.top, need.right, need.bottom}));
}

Result<std::shared_ptr<const ImageFrame>> Session::frame_view(int frame_number,
                                                              bool undistorted) const {
  // Always from the plate itself: this is what exports and measurements use, never the (lossy) display cache.
  return undistorted ? undistort_frame(frame_number) : frame(frame_number);
}

Result<std::shared_ptr<const ImageFrame>> Session::undistorted_for_display(int frame_number,
                                                                         bool with_overscan) const {
  const auto lens = active_lens(project_);
  if (!lens) {
    return frame(frame_number);
  }
  const int plate_w = static_cast<int>(project_.camera.image_width);
  const int plate_h = static_cast<int>(project_.camera.image_height);
  const Overscan margins = undistort_overscan();
  const int full_w = plate_w + margins.left + margins.right;
  const int full_h = plate_h + margins.top + margins.bottom;
  // The plate's own frame of an overscanned image, or the image itself.
  const auto shown = [&](std::shared_ptr<const ImageFrame> full) -> std::shared_ptr<const ImageFrame> {
    if (with_overscan || margins.none() || full->width != full_w || full->height != full_h) {
      return full;
    }
    return std::make_shared<const ImageFrame>(crop_frame(*full, margins.left, margins.top, plate_w, plate_h));
  };
  // The disk cache first: one read of a small file instead of a read of the plate and a warp.
  const std::filesystem::path file = undistort_cache_file(frame_number);
  const std::string key = file.empty() ? std::string() : undistort_key();
  if (!file.empty()) {
    std::error_code ec;
    if (std::filesystem::exists(file, ec)) {
      auto read = read_image_file(file);
      if (read.ok() && read.value().metadata.value(kUndistortKeyAttr, std::string()) == key &&
          read.value().width == full_w && read.value().height == full_h) {
        return shown(std::make_shared<const ImageFrame>(std::move(read.value())));
      }
    }
  }
  // Made at the full overscanned size only when it is wanted or kept; else the plate's size is enough.
  const bool full = !file.empty() || with_overscan;
  auto made = undistort_frame(frame_number, full ? margins : Overscan{});
  if (made.ok() && !file.empty() && claim_disk_frame(frame_number)) {
    // A cache: a frame that cannot be kept is made again next time; why is kept for the fill job to say. A frame a
    // background fill is writing now is left to it.
    const Status kept = write_undistort_cache_file(frame_number, *made.value());
    release_disk_frame(frame_number);
    disk_cache_error_ = kept.ok() ? std::string() : kept.error().message;
  }
  if (!made.ok()) {
    return made;
  }
  return shown(made.value());
}

Status Session::write_undistort_cache_file(int frame_number, const ImageFrame& full) const {
  const std::filesystem::path file = undistort_cache_file(frame_number);
  if (file.empty() || !active_lens(project_)) {
    return Error{"there is no disk cache or no lens"};
  }
  return write_tagged_image(file, full, undistort_write_options());
}

ImageWriteOptions Session::undistort_write_options() const {
  const auto lens = active_lens(project_);
  ImageWriteOptions options;
  if (!lens || !disk_cache_) {
    return options;
  }
  const std::string key = undistort_key();
  const int plate_w = static_cast<int>(project_.camera.image_width);
  const int plate_h = static_cast<int>(project_.camera.image_height);
  const Overscan margins = undistort_overscan();
  options.compression = disk_cache_->compression;
  options.float32 = false;
  // Readable too, as LibreCam/<parameter>: the lens (model, terms), camera, overscan and plate this frame was
  // undistorted with, so a reader (or a person with an EXR viewer) can tell which distortion solve made it.
  options.attributes[kUndistortKeyAttr] = key;
  options.attributes["LibreCam/lens"] = undistort_lens_text();
  options.attributes["LibreCam/lensModel"] = project_.lens->model;
  const auto metas = lens->model->parameters();
  for (std::size_t i = 0; i < lens->params.size(); ++i) {
    const std::string name = i < metas.size() ? metas[i].name : "p" + std::to_string(i);
    options.attributes["LibreCam/" + name] = nlohmann::json(lens->params[i]).dump();
  }
  const Intrinsics k = camera_intrinsics(project_);
  options.attributes["LibreCam/fx"] = nlohmann::json(k.fx).dump();
  options.attributes["LibreCam/fy"] = nlohmann::json(k.fy).dump();
  options.attributes["LibreCam/cx"] = nlohmann::json(k.cx + margins.left).dump();  // in this image
  options.attributes["LibreCam/cy"] = nlohmann::json(k.cy + margins.top).dump();
  options.attributes["LibreCam/plateWidth"] = std::to_string(plate_w);
  options.attributes["LibreCam/plateHeight"] = std::to_string(plate_h);
  options.attributes["LibreCam/overscanLeft"] = std::to_string(margins.left);
  options.attributes["LibreCam/overscanTop"] = std::to_string(margins.top);
  options.attributes["LibreCam/overscanRight"] = std::to_string(margins.right);
  options.attributes["LibreCam/overscanBottom"] = std::to_string(margins.bottom);
  options.attributes["LibreCam/plate"] = spec_.filename().generic_string();
  return options;
}

Result<std::shared_ptr<const ImageFrame>> Session::undistort_frame(int frame_number, const Overscan& overscan) const {
  auto original = frame(frame_number);
  const auto lens = active_lens(project_);
  if (!original.ok() || !lens) {
    return original;
  }
  LensWarp warp;
  warp.model = lens->model.get();
  warp.params = lens->params;
  warp.kind = StmapKind::kUndistort;
  // The frame's own focal length on a zoom (or focus breathing): each focal length has its map.
  warp.source = intrinsics_at(frame_number);
  warp.output = warp.source;
  warp.overscan = overscan;
  const ImageFrame& plate = *original.value();
  char focal[48];
  std::snprintf(focal, sizeof(focal), "%.6f,%.6f", warp.source.fx, warp.source.fy);
  const std::string key = undistort_key() + "|" + std::to_string(overscan.left) + "," + std::to_string(overscan.top) +
                          "," + std::to_string(overscan.right) + "," + std::to_string(overscan.bottom) + "|" +
                          std::to_string(plate.width) + "x" + std::to_string(plate.height) + "|" + focal;
  std::shared_ptr<const StmapGrid> map;
  {
    const std::lock_guard<std::mutex> lock(undistort_map_mutex_);
    if (const auto it = undistort_maps_.find(key); it != undistort_maps_.end()) {
      map = it->second;
    } else {
      auto built = lens_warp_map(warp, plate.width, plate.height);
      if (!built.ok()) {
        return built.error();
      }
      map = std::make_shared<const StmapGrid>(std::move(built.value()));
      // A few maps are kept (a fixed lens needs one; a zoom played back and forth reuses the nearby ones).
      constexpr std::size_t kKeptMaps = 12;
      if (undistort_maps_.size() >= kKeptMaps) {
        undistort_maps_.erase(undistort_maps_.begin());
      }
      undistort_maps_[key] = map;
    }
  }
  return std::shared_ptr<const ImageFrame>(std::make_shared<const ImageFrame>(apply_lens_map(plate, *map)));
}

std::optional<Overscan> Session::plate_overscan() const {
  const auto lens = active_lens(project_);
  if (!lens) {
    return std::nullopt;
  }
  const auto need = overscan_for_plate(*lens->model, lens->params, camera_intrinsics(project_),
                                       project_.camera.image_width, project_.camera.image_height);
  if (!need.ok()) {
    return std::nullopt;
  }
  return need.value();
}

Status Session::set_lens_parameter(int index, double value) {
  if (!project_.lens) {
    return Error{"there is no lens yet: solve or adjust the distortion first"};
  }
  if (index < 0 || index >= static_cast<int>(project_.lens->params.size()) || !std::isfinite(value)) {
    return Error{"no such lens term"};
  }
  project_.lens->params[static_cast<std::size_t>(index)] = value;
  edited_ = true;  // the solve was made with the old value
  return ok_status();
}

bool Session::distorted_pixel(double x, double y, double& source_x, double& source_y) const {
  const auto lens = active_lens(project_);
  if (!lens) {
    return false;
  }
  const Intrinsics k = camera_intrinsics(project_);
  Vec2 distorted;
  if (!lens->model->distort(lens->params.data(), Vec2((x - k.cx) / k.fx, (y - k.cy) / k.fy), distorted)) {
    return false;
  }
  source_x = k.fx * distorted.x() + k.cx;
  source_y = k.fy * distorted.y() + k.cy;
  return true;
}

void Session::set_undistort_disk_cache(std::optional<UndistortDiskCache> cache) {
  stop_disk_fills();  // a fill writes to the folder it started with
  if (cache && cache->folder.empty()) {
    cache.reset();
  }
  disk_cache_ = std::move(cache);
}

std::string Session::undistort_lens_text() const {
  if (!project_.lens || !active_lens(project_)) {
    return {};
  }
  const Intrinsics k = camera_intrinsics(project_);
  const Overscan o = undistort_overscan();
  nlohmann::json j = {{"model", project_.lens->model},
                      {"params", project_.lens->params},
                      {"k", {k.fx, k.fy, k.cx, k.cy}},
                      {"size", {project_.camera.image_width, project_.camera.image_height}},
                      {"overscan", {o.left, o.top, o.right, o.bottom}},
                      {"plate", spec_.filename().generic_string()}};
  // A zoom undistorts every frame with its own focal length, so the curve is part of what the frames were made with
  // (a fixed lens leaves it out, so the frames cached before there were zoom curves stay current).
  if (const ZoomCurve zoom = zoom_curve(); !zoom.frames.empty()) {
    j["zoom"] = {{"frames", zoom.frames}, {"focal", zoom.focal}};
  }
  return j.dump();
}

std::string Session::undistort_key() const {
  const std::string text = undistort_lens_text();
  return text.empty() ? std::string() : content_sha256(text).substr(0, 16);
}

Session::UndistortDiskState Session::undistort_disk_state() const {
  UndistortDiskState state;
  state.frames = undistort_disk_usage().first;
  if (state.frames == 0 || !source_) {
    return state;
  }
  for (int f = source_->first_frame(); f <= source_->last_frame(); ++f) {
    std::error_code ec;
    if (std::filesystem::exists(undistort_cache_file(f), ec)) {
      state.current = undistort_cached(f);
      if (std::unique_ptr<OIIO::ImageInput> in = OIIO::ImageInput::open(undistort_cache_file(f).string())) {
        state.this_plate = in->spec().get_string_attribute("LibreCam/plate", "") == spec_.filename().generic_string();
        in->close();
      }
      break;
    }
  }
  return state;
}

std::function<bool(double, double, double&, double&)> Session::pixel_distortion() const {
  const auto lens = active_lens(project_);
  if (!lens) {
    return {};
  }
  const Intrinsics k = camera_intrinsics(project_);
  return [model = lens->model, params = lens->params, k](double x, double y, double& sx, double& sy) {
    Vec2 d;
    if (!model->distort(params.data(), Vec2((x - k.cx) / k.fx, (y - k.cy) / k.fy), d)) {
      return false;
    }
    sx = k.fx * d.x() + k.cx;
    sy = k.fy * d.y() + k.cy;
    return true;
  };
}

std::filesystem::path Session::undistort_cache_file(int frame) const {
  if (!disk_cache_ || disk_cache_->folder.empty()) {
    return {};
  }
  char name[32];
  std::snprintf(name, sizeof(name), "undistort.%06d.exr", frame);
  return disk_cache_->folder / name;
}

bool Session::undistort_cached(int frame) const {
  const std::filesystem::path file = undistort_cache_file(frame);
  std::error_code ec;
  if (file.empty() || !std::filesystem::exists(file, ec)) {
    return false;
  }
  std::unique_ptr<OIIO::ImageInput> in = OIIO::ImageInput::open(file.string());
  if (!in) {
    return false;
  }
  const bool same = in->spec().get_string_attribute(kUndistortKeyAttr, "") == undistort_key();
  in->close();
  return same;
}

std::shared_ptr<const ImageFrame> Session::undistort_cache_read(int frame_number) const {
  const std::filesystem::path file = undistort_cache_file(frame_number);
  std::error_code ec;
  if (file.empty() || !active_lens(project_) || !std::filesystem::exists(file, ec)) {
    return nullptr;
  }
  const Overscan o = undistort_overscan();
  auto read = read_image_file(file);
  if (!read.ok() || read.value().metadata.value(kUndistortKeyAttr, std::string()) != undistort_key() ||
      read.value().width != static_cast<int>(project_.camera.image_width) + o.left + o.right ||
      read.value().height != static_cast<int>(project_.camera.image_height) + o.top + o.bottom) {
    return nullptr;
  }
  return std::make_shared<const ImageFrame>(std::move(read.value()));
}

Result<int> Session::fill_undistort_disk_cache(const Progress& progress, const std::atomic<bool>* cancel) {
  auto plan = undistort_cache_plan();
  if (!plan.ok()) {
    return plan.error();
  }
  return fill_undistort_disk_cache(
      plan.value(),
      [&progress](int, int done, int total) {
        if (progress) {
          progress("undistort cache", static_cast<double>(done) / static_cast<double>(std::max(1, total)));
        }
      },
      cancel);
}

Result<Session::UndistortCachePlan> Session::undistort_cache_plan() const {
  if (!source_) {
    return no_sequence();
  }
  if (!disk_cache_) {
    return Error{"choose a folder for the disk cache first"};
  }
  const auto lens = active_lens(project_);
  if (!lens) {
    return Error{"there is no lens to undistort with: adjust or solve one first"};
  }
  UndistortCachePlan plan;
  plan.first = source_->first_frame();
  plan.last = source_->last_frame();
  plan.key = undistort_key();
  plan.folder = disk_cache_->folder;
  plan.model = lens->model;
  plan.warp.model = plan.model.get();
  plan.warp.params = lens->params;
  plan.warp.kind = StmapKind::kUndistort;
  plan.warp.source = camera_intrinsics(project_);
  plan.warp.output = plan.warp.source;
  plan.warp.overscan = undistort_overscan();
  plan.zoom = zoom_curve();
  plan.options = undistort_write_options();
  return plan;
}

namespace {

/// Whether a cache file was made for `key` (its header only).
bool cache_file_has_key(const std::filesystem::path& file, const std::string& key) {
  std::error_code ec;
  if (!std::filesystem::exists(file, ec)) {
    return false;
  }
  std::unique_ptr<OIIO::ImageInput> in = OIIO::ImageInput::open(file.string());
  if (!in) {
    return false;
  }
  const bool same = in->spec().get_string_attribute(kUndistortKeyAttr, "") == key;
  in->close();
  return same;
}

}  // namespace

Result<int> Session::fill_undistort_disk_cache(const UndistortCachePlan& plan,
                                               const std::function<void(int, int, int)>& on_frame,
                                               const std::atomic<bool>* cancel) const {
  {
    const std::lock_guard<std::mutex> lock(disk_fill_mutex_);
    if (disk_fill_stop_.load() || !source_) {
      return cancelled_error();
    }
    ++disk_fills_;
  }
  struct Leave {
    const Session& s;
    ~Leave() {
      const std::lock_guard<std::mutex> lock(s.disk_fill_mutex_);
      --s.disk_fills_;
      s.disk_fill_idle_.notify_all();
    }
  } leave{*this};
  const auto file_of = [&plan](int frame) {
    char name[32];
    std::snprintf(name, sizeof(name), "undistort.%06d.exr", frame);
    return plan.folder / name;
  };
  std::vector<int> todo;
  for (int f = plan.first; f <= plan.last; ++f) {
    if (source_->has_frame(f)) {
      todo.push_back(f);
    }
  }
  const int total = static_cast<int>(todo.size());
  // Several frames at once: reading the plate, warping and writing the EXR of one frame overlap with the others'
  // (each warp also uses every core). A few in flight, so a large plate does not fill the memory.
  std::size_t in_flight = std::clamp<std::size_t>(std::thread::hardware_concurrency() / 2, 1, 4);
  if (const char* forced = std::getenv("LIBRECAM_CACHE_THREADS"); forced != nullptr && std::atoi(forced) > 0) {
    in_flight = static_cast<std::size_t>(std::atoi(forced));
  }
  std::mutex map_mutex;
  // One map for the shot (made from the first plate frame's size); on a zoom, one per focal length.
  std::map<long long, std::shared_ptr<const StmapGrid>> maps;
  const auto focal_key = [&plan](int f) {
    return plan.zoom.frames.empty() ? 0LL : std::llround(plan.zoom.at(f) * 1e4);
  };
  std::atomic<std::size_t> next{0};
  std::atomic<int> written{0};
  std::atomic<int> done{0};
  std::mutex failure_mutex;
  std::string failure;
  std::atomic<bool> failed{false};
  const auto stop = [&] { return failed.load() || disk_fill_stop_.load() || (cancel != nullptr && cancel->load()); };
  const auto work = [&] {
    for (std::size_t i = next++; i < todo.size() && !stop(); i = next++) {
      const int f = todo[i];
      const std::filesystem::path file = file_of(f);
      Status kept = ok_status();
      bool wrote = false;
      if (!cache_file_has_key(file, plan.key) && claim_disk_frame(f)) {
        auto plate = frame(f);
        if (!plate.ok()) {
          kept = Status(plate.error());
        } else {
          std::shared_ptr<const StmapGrid> use;
          {
            const std::lock_guard<std::mutex> lock(map_mutex);
            std::shared_ptr<const StmapGrid>& map = maps[focal_key(f)];
            if (!map) {
              LensWarp warp = plan.warp;
              if (!plan.zoom.frames.empty() && warp.source.fx > 0.0) {
                const double aspect = warp.source.fy / warp.source.fx;
                warp.source.fx = plan.zoom.at(f);
                warp.source.fy = warp.source.fx * aspect;
                warp.output = warp.source;
              }
              auto built = lens_warp_map(warp, plate.value()->width, plate.value()->height);
              if (built.ok()) {
                map = std::make_shared<const StmapGrid>(std::move(built.value()));
              } else {
                kept = Status(built.error());
              }
            }
            use = map;
            // A zoom makes many maps; the ones done with are let go so a long shot does not fill the memory.
            constexpr std::size_t kKeptMaps = 16;
            while (maps.size() > kKeptMaps) {
              maps.erase(maps.begin() == maps.find(focal_key(f)) ? std::next(maps.begin()) : maps.begin());
            }
          }
          if (use) {
            kept = write_tagged_image(file, apply_lens_map(*plate.value(), *use), plan.options);
            if (kept.ok() && !cache_file_has_key(file, plan.key)) {
              kept = Error{"it was not there afterwards"};
            }
            wrote = kept.ok();
          }
        }
        release_disk_frame(f);
      }
      if (!kept.ok()) {
        const std::lock_guard<std::mutex> lock(failure_mutex);
        if (failure.empty()) {
          failure = "could not write the cache file " + file.string() + ": " + kept.error().message;
        }
        failed = true;
        return;
      }
      if (wrote) {
        ++written;
      }
      const int now = ++done;
      if (on_frame) {
        on_frame(f, now, total);
      }
    }
  };
  std::vector<std::thread> pool;
  for (std::size_t t = 0; t < std::min(in_flight, todo.size()); ++t) {
    pool.emplace_back(work);
  }
  for (std::thread& t : pool) {
    t.join();
  }
  if (!failure.empty()) {
    return Error{failure};
  }
  if (disk_fill_stop_.load() || (cancel != nullptr && cancel->load())) {
    return cancelled_error();
  }
  return written.load();
}

bool Session::claim_disk_frame(int frame) const {
  const std::lock_guard<std::mutex> lock(disk_claim_mutex_);
  return disk_claimed_.insert(frame).second;
}

void Session::release_disk_frame(int frame) const {
  const std::lock_guard<std::mutex> lock(disk_claim_mutex_);
  disk_claimed_.erase(frame);
}

void Session::stop_disk_fills() {
  std::unique_lock<std::mutex> lock(disk_fill_mutex_);
  disk_fill_stop_ = true;
  disk_fill_idle_.wait(lock, [this] { return disk_fills_ == 0; });
  disk_fill_stop_ = false;
}

std::vector<FrameSpan> Session::untrackable_sections() const {
  std::vector<FrameSpan> out;
  const auto it = project_.extra.find("untrackable");
  if (it == project_.extra.end() || !it->is_array()) {
    return out;
  }
  for (const nlohmann::json& s : *it) {
    if (s.is_array() && s.size() == 2 && s[0].is_number_integer() && s[1].is_number_integer()) {
      out.push_back(FrameSpan{s[0].get<int>(), s[1].get<int>()});
    }
  }
  return normalised_spans(std::move(out));
}

namespace {

nlohmann::json spans_json(const std::vector<FrameSpan>& spans) {
  nlohmann::json out = nlohmann::json::array();
  for (const FrameSpan& s : spans) {
    out.push_back({s.first, s.last});
  }
  return out;
}

}  // namespace

Status Session::add_untrackable_section(int first, int last) {
  if (!source_) {
    return no_sequence();
  }
  if (first > last) {
    std::swap(first, last);
  }
  first = std::max(first, source_->first_frame());
  last = std::min(last, source_->last_frame());
  if (first > last) {
    return Error{"that section is outside the shot"};
  }
  if (first == source_->first_frame() && last == source_->last_frame()) {
    return Error{"the whole shot cannot be untrackable: the camera is solved on the frames around a section"};
  }
  std::vector<FrameSpan> spans = untrackable_sections();
  spans.push_back(FrameSpan{first, last});
  project_.extra["untrackable"] = spans_json(normalised_spans(std::move(spans)));
  edited_ = true;
  return ok_status();
}

bool Session::remove_untrackable_section_at(int frame) {
  std::vector<FrameSpan> spans = untrackable_sections();
  const auto before = spans.size();
  std::erase_if(spans, [frame](const FrameSpan& s) { return s.contains(frame); });
  if (spans.size() == before) {
    return false;
  }
  if (spans.empty()) {
    project_.extra.erase("untrackable");
  } else {
    project_.extra["untrackable"] = spans_json(spans);
  }
  edited_ = true;
  return true;
}

int Session::clear_untrackable_sections() {
  const int n = static_cast<int>(untrackable_sections().size());
  if (n > 0) {
    project_.extra.erase("untrackable");
    edited_ = true;
  }
  return n;
}

bool Session::camera_interpolated(int frame) const {
  if (!in_spans(untrackable_sections(), frame)) {
    return false;
  }
  return std::any_of(project_.poses.begin(), project_.poses.end(), [frame](const FramePose& p) { return p.frame == frame; });
}

Project Session::solvable(const Project& project) const {
  return without_spans(project, untrackable_sections());
}

std::vector<int> Session::fill_untrackable(Project& project) const {
  const std::vector<FrameSpan> spans = untrackable_sections();
  if (spans.empty() || project.poses.empty()) {
    return {};
  }
  return interpolate_span_poses(project.poses, spans);
}

void Session::note_untrackable(const Project& solved, const std::vector<int>& filled,
                               std::vector<std::string>& notes) const {
  const std::vector<FrameSpan> spans = untrackable_sections();
  if (spans.empty()) {
    return;
  }
  std::set<int> posed;
  for (const FramePose& p : solved.poses) {
    if (!in_spans(spans, p.frame)) {
      posed.insert(p.frame);
    }
  }
  if (!filled.empty()) {
    notes.push_back(std::to_string(filled.size()) + " frames in " + std::to_string(spans.size()) +
                    " untrackable section(s) were left out of the solve; the camera there is filled in from the motion "
                    "either side (an estimate)");
  }
  // A side with tracked frames but no solved camera next to the section: the two sides did not connect.
  const int first = source_ ? source_->first_frame() : 0;
  const int last = source_ ? source_->last_frame() : -1;
  for (const FrameSpan& s : spans) {
    const bool before_shot = s.first > first;
    const bool after_shot = s.last < last;
    const bool before_ok = !before_shot || posed.count(s.first - 1) != 0;
    const bool after_ok = !after_shot || posed.count(s.last + 1) != 0;
    if (!before_ok || !after_ok) {
      notes.push_back("the frames " + std::string(!before_ok ? "before" : "after") + " the untrackable section " +
                      std::to_string(s.first) + "-" + std::to_string(s.last) +
                      " could not be placed with the rest: the two sides share too few tracks. Track a few points "
                      "into both sides (they may be lost inside the section) and solve again");
    }
  }
}

std::shared_ptr<DepthTerm> Session::depth_cue(std::vector<std::string>& notes, std::string& used) const {
  // Opt-in, and only where it was measured to help (docs/future/depth-passes.md): say why when it is not used.
  const auto refuse = [&](const std::string& why) -> std::shared_ptr<DepthTerm> {
    notes.push_back("the depth pass was not used as a cue: " + why);
    return nullptr;
  };
  if (!depth_) {
    return refuse("no depth pass is loaded");
  }
  if (project_.camera.source != ParamSource::kKnown) {
    return refuse("it was only measured to help when the focal length is known; enter it first");
  }
  if (project_.points.empty() || project_.poses.empty()) {
    return refuse("it is aligned to an earlier solution: solve once without it, then solve or refine again");
  }
  auto aligned = align_depth_pass();
  if (aligned.ok() && aligned.value().likely_meaning) {
    // Set up as one meaning, it fits much better as another: use what it is (and say so).
    const DepthMeaning likely = *aligned.value().likely_meaning;
    DepthPassSpec as = depth_->spec();
    as.detect = true;
    auto relabelled = DepthPass::open(as);
    if (relabelled.ok()) {
      DepthAlignment again = detect_depth_meaning(solvable(project_), *relabelled.value(), project_.camera.image_width,
                                                  project_.camera.image_height);
      if (again.meaning == likely) {
        notes.push_back(std::string("the depth pass fits as ") + depth_meaning_name(likely) +
                        " much better than as it was set up; it was used as that");
        aligned = std::move(again);
      }
    }
  }
  if (!aligned.ok()) {
    return refuse(aligned.error().message);
  }
  if (const DepthTermCheck check = depth_term_allowed(aligned.value()); !check.allowed) {
    return refuse(check.reason);
  }
  // Any meaning (a depth model's inverse or relative output too): each frame's fit to the earlier solve, averaged over
  // its neighbours so flicker is ignored, makes the values proportional to depth. The term then compares only ratios
  // of depth, so it guides the points' relative spacing and never where anything is.
  const DepthAlignment& a = aligned.value();
  DepthTermOptions term_options;
  term_options.meaning = a.meaning == DepthMeaning::kRayDistance ? DepthMeaning::kRayDistance : DepthMeaning::kZ;
  auto observations = collect_depth_like_observations(solvable(project_), *depth_, project_.camera.image_width,
                                                      project_.camera.image_height, a);
  const std::size_t count = observations.size();
  if (count < 6) {
    return refuse("too few tracked points fall on usable pixels of the pass");
  }
  used = "the depth pass (" + std::string(depth_meaning_name(a.meaning)) + (depth_->spec().detect ? ", detected" : "") +
         ") was used as a weak cue on the points' relative depth (" + std::to_string(count) + " samples, about " +
         std::to_string(static_cast<int>(term_options.sigma_log * 100.0)) +
         " % sigma in log depth, its flicker averaged over 11 frames; an estimate)";
  return std::make_shared<DepthTerm>(std::move(observations), term_options);
}

bool Session::distortion_adjusted() const {
  const auto it = project_.extra.find("distortion_adjusted");
  return distortion_last_.has_value() || (it != project_.extra.end() && it->is_boolean() && it->get<bool>());
}

std::pair<int, std::uint64_t> Session::undistort_disk_usage() const {
  std::pair<int, std::uint64_t> usage{0, 0};
  if (!disk_cache_) {
    return usage;
  }
  std::error_code ec;
  for (const auto& entry : std::filesystem::directory_iterator(disk_cache_->folder, ec)) {
    const std::string name = entry.path().filename().string();
    if (entry.is_regular_file(ec) && name.rfind("undistort.", 0) == 0 && entry.path().extension() == ".exr") {
      ++usage.first;
      usage.second += entry.file_size(ec);
    }
  }
  return usage;
}

int Session::clear_undistort_disk_cache(std::uint64_t* bytes) {
  stop_disk_fills();
  int removed = 0;
  std::uint64_t freed = 0;
  if (!disk_cache_) {
    return 0;
  }
  std::vector<std::filesystem::path> files;
  std::error_code ec;
  for (const auto& entry : std::filesystem::directory_iterator(disk_cache_->folder, ec)) {
    const std::string name = entry.path().filename().string();
    if (entry.is_regular_file(ec) && name.rfind("undistort.", 0) == 0 && entry.path().extension() == ".exr") {
      files.push_back(entry.path());
    }
  }
  for (const auto& file : files) {
    std::error_code size_ec;
    const std::uint64_t size = std::filesystem::file_size(file, size_ec);
    if (remove_own_file(file, OutputKind::kImage).ok()) {  // only frames LibreCam wrote and nobody changed
      ++removed;
      freed += size_ec ? 0 : size;
    }
  }
  if (bytes != nullptr) {
    *bytes = freed;
  }
  return removed;
}

Vec2 Session::undistort_point(const Vec2& uv) const {
  const auto lens = active_lens(project_);
  if (!lens) {
    return uv;
  }
  const Intrinsics k = camera_intrinsics(project_);
  const Vec2 distorted((uv.x() - k.cx) / k.fx, (uv.y() - k.cy) / k.fy);
  Vec2 ideal;
  if (!invert_lens_model(*lens->model, lens->params.data(), distorted, ideal)) {
    return uv;
  }
  return Vec2(k.fx * ideal.x() + k.cx, k.fy * ideal.y() + k.cy);
}

std::optional<Vec2> Session::project_through_lens(const Sophus::SE3d& pose, const Vec3& point) const {
  const Intrinsics k = camera_intrinsics(project_);
  const auto lens = active_lens(project_);
  const auto ideal = librecam::project(Pose{pose}, k, point);
  if (!ideal.has_value()) {
    return std::nullopt;
  }
  if (!lens) {
    return ideal;
  }
  const Vec2 normalised((ideal->x() - k.cx) / k.fx, (ideal->y() - k.cy) / k.fy);
  Vec2 distorted;
  if (!lens->model->distort(lens->params.data(), normalised, distorted)) {
    return std::nullopt;
  }
  return Vec2(k.fx * distorted.x() + k.cx, k.fy * distorted.y() + k.cy);
}

Similarity Session::world_transform(const Vec3& translate, const Vec3& rotate_degrees, double scale) {
  constexpr double kRad = 3.14159265358979323846 / 180.0;
  const Eigen::Matrix3d r = (Eigen::AngleAxisd(rotate_degrees.z() * kRad, Vec3::UnitZ()) *
                             Eigen::AngleAxisd(rotate_degrees.y() * kRad, Vec3::UnitY()) *
                             Eigen::AngleAxisd(rotate_degrees.x() * kRad, Vec3::UnitX()))
                                .toRotationMatrix();
  Similarity out;
  out.scale = scale;
  out.rotation = r;
  out.translation = translate;
  return out;
}

namespace {
/// A project aligned before up was a stored setting has its ground at y = 0 with +Y up; it is left that way.
bool is_legacy_y_up(const Project& project) {
  return !project.extra.contains("world_up") && !alignment_history(project).empty();
}
}  // namespace

Status Session::transform_world(const Similarity& requested) {
  if (project_.poses.empty() || project_.points.empty()) {
    return Error{"nothing is solved yet: solve the shot first"};
  }
  // Whatever rotation comes in is made exactly orthonormal first: Sophus refuses (and aborts on) a matrix that
  // is only nearly one, as some constructions of a half turn give.
  Similarity move = requested;
  move.rotation = Eigen::Quaterniond(requested.rotation).normalized().toRotationMatrix();
  if (!(move.scale > 1e-9)) {
    return Error{"the scale must be above zero"};
  }
  world_undo_.push_back(WorldUndo{project_.poses, project_.points, project_.extra});
  std::vector<Dummy> moved = dummies_of(project_);
  const Vec3 up_before = up_direction();
  const bool legacy = is_legacy_y_up(project_);
  const bool refinement_current = mocap_refined();
  apply_alignment(project_, move);
  if (!legacy) {
    store_up(Vec3(move.rotation * up_before));  // up goes where the world goes, and stays chosen
  }
  for (Dummy& d : moved) {
    d.world_from_dummy = Sophus::SE3d(rotation_from_matrix(move.rotation * d.world_from_dummy.so3().matrix()),
                                      move.scale * (move.rotation * d.world_from_dummy.translation()) + move.translation);
    d.size *= move.scale;
  }
  set_dummies(project_, moved);
  move_fits(move, refinement_current);
  edited_ = true;
  return ok_status();
}

Status Session::load_scan(const std::filesystem::path& file, const ScanReadOptions& options, double voxel_m) {
  auto read = read_scan(file, options);
  if (!read.ok()) {
    return read.error();
  }
  ScanCloud thin = thin_scan(read.value(), voxel_m);
  std::error_code ec;
  const std::filesystem::path absolute = std::filesystem::absolute(file, ec);
  project_.extra["scan"] = {{"file", (ec ? file : absolute).generic_string()},
                            {"units", options.units},
                            {"up", std::string(1, options.up)},
                            {"voxel_m", voxel_m},
                            {"points", thin.size()}};
  scan_ = std::move(thin);
  return ok_status();  // the solve is untouched until the world is aligned to it
}

void Session::clear_scan() {
  scan_.reset();
  project_.extra.erase("scan");
}

const ScanCloud* Session::scan() const {
  if (scan_) {
    return &*scan_;
  }
  const auto it = project_.extra.find("scan");
  if (it == project_.extra.end() || !it->is_object() || !it->contains("file")) {
    return nullptr;
  }
  ScanReadOptions options;
  options.units = it->value("units", std::string("m"));
  const std::string up = it->value("up", std::string("z"));
  options.up = up.empty() ? 'z' : up[0];
  auto read = read_scan(std::filesystem::path(it->value("file", std::string())), options);
  if (!read.ok()) {
    return nullptr;  // the scan file is gone; the project keeps its record
  }
  scan_ = thin_scan(read.value(), it->value("voxel_m", 0.02));
  return &*scan_;
}

Result<ScanAlignment> Session::align_to_scan(const std::vector<std::pair<int, Vec3>>& pairs, bool refine) {
  const ScanCloud* cloud = scan();
  if (cloud == nullptr) {
    return Error{"no scan is loaded (or its file can no longer be read)"};
  }
  if (project_.points.empty()) {
    return Error{"nothing is solved yet: solve the shot first"};
  }
  std::map<int, Vec3> solved;
  for (const PointEntry& p : project_.points) {
    solved[p.track_id] = p.position;
  }
  nlohmann::json record = project_.extra.value("scan", nlohmann::json::object());
  ScanAlignment result;
  if (!pairs.empty()) {
    std::vector<Vec3> world;
    std::vector<Vec3> at;
    for (const auto& [track, point] : pairs) {
      const auto it = solved.find(track);
      if (it == solved.end()) {
        return Error{"point " + std::to_string(track) + " has no solved position"};
      }
      world.push_back(it->second);
      at.push_back(point);
    }
    auto aligned = align_scan_pairs(world, at);
    if (!aligned.ok()) {
      return aligned.error();
    }
    result = aligned.value();
  } else if (record.value("aligned", false)) {
    // Aligned before: the world is the scan's, about its origin.
    result.scan_from_world.translation = cloud->origin;
  } else {
    return Error{"mark three or more pairs first: registration needs a start"};
  }
  if (refine) {
    std::vector<Vec3> world;
    for (const auto& [track, p] : solved) {
      world.push_back(p);
    }
    auto registered = register_to_scan(world, *cloud, result.scan_from_world);
    if (!registered.ok()) {
      return registered.error();
    }
    const std::vector<double> residuals = result.pair_residuals;
    result = registered.value();
    result.pair_residuals = residuals;
  }
  // The world becomes the scan's, about the scan's own origin so the numbers stay small.
  Similarity move = result.scan_from_world;
  move.translation -= cloud->origin;
  if (const Status moved = transform_world(move); !moved.ok()) {
    return moved.error();
  }
  store_up(Vec3::UnitZ());
  (void)set_units("m", /*convert=*/false);
  record["aligned"] = true;
  record["origin_m"] = {cloud->origin.x(), cloud->origin.y(), cloud->origin.z()};
  record["rms_m"] = result.rms_m;
  record["matches"] = result.matches;
  record["provenance"] = refine ? "measured" : "estimated";
  project_.extra["scan"] = record;
  return result;
}

Status Session::set_camera_poses(const std::vector<FramePose>& poses) {
  if (project_.poses.empty()) {
    return Error{"nothing is solved yet: solve the shot first"};
  }
  std::map<int, const FramePose*> given;
  for (const FramePose& p : poses) {
    given[p.frame] = &p;
  }
  std::vector<FramePose> changed = project_.poses;
  bool any = false;
  for (FramePose& p : changed) {
    if (const auto it = given.find(p.frame); it != given.end()) {
      const double moved = (p.camera_from_world.log() - it->second->camera_from_world.log()).norm();
      if (moved > 1e-12) {
        p.camera_from_world = it->second->camera_from_world;
        any = true;
      }
    }
  }
  if (!any) {
    return Error{"the camera path is unchanged"};
  }
  world_undo_.push_back(WorldUndo{project_.poses, project_.points, project_.extra});
  project_.poses = std::move(changed);
  project_.extra["camera_path_edited"] = true;  // the solve's own path was edited by hand
  return ok_status();
}

std::vector<std::pair<Vec2, Vec2>> Session::proxy_lines_at(int frame, bool undistorted) const {
  std::vector<std::pair<Vec2, Vec2>> out;
  const auto pose = std::find_if(project_.poses.begin(), project_.poses.end(),
                                 [&](const FramePose& p) { return p.frame == frame; });
  if (pose == project_.poses.end()) {
    return out;
  }
  const auto edge = [&](const Vec3& a, const Vec3& b) {
    // In short pieces, so a lens bends the edge as it bends the plate.
    constexpr int kPieces = 12;
    std::optional<Vec2> last;
    for (int i = 0; i <= kPieces; ++i) {
      const Vec3 p = a + (b - a) * (static_cast<double>(i) / kPieces);
      std::optional<Vec2> uv = project_through_lens(pose->camera_from_world, p);
      if (uv && undistorted) {
        uv = undistort_point(*uv);
      }
      if (uv && last) {
        out.emplace_back(*last, *uv);
      }
      last = uv;
    }
  };
  for (const Dummy& d : dummies_of(project_)) {
    const auto at = [&](double x, double y, double z) {
      return d.world_from_dummy * Vec3(x * d.size.x() * 0.5, y * d.size.y() * 0.5, z * d.size.z() * 0.5);
    };
    if (d.kind == "box") {
      for (int i = 0; i < 8; ++i) {
        for (int axis = 0; axis < 3; ++axis) {
          if (((i >> axis) & 1) != 0) {
            continue;
          }
          const int j = i | (1 << axis);
          edge(at((i & 1) ? 1 : -1, (i & 2) ? 1 : -1, (i & 4) ? 1 : -1),
               at((j & 1) ? 1 : -1, (j & 2) ? 1 : -1, (j & 4) ? 1 : -1));
        }
      }
    } else if (d.kind == "plane") {
      // The outline and a 4 x 4 grid, so the plane's perspective reads against the plate.
      for (int k = 0; k <= 4; ++k) {
        const double t = -1.0 + 0.5 * k;
        edge(at(-1, 0, t), at(1, 0, t));
        edge(at(t, 0, -1), at(t, 0, 1));
      }
    } else {
      edge(at(-1, 0, 0), at(1, 0, 0));
      edge(at(0, -1, 0), at(0, 1, 0));
      edge(at(0, 0, -1), at(0, 0, 1));
    }
  }
  return out;
}

void Session::set_survey_points(nlohmann::json list) {
  if (!project_.extra.is_object()) {
    project_.extra = nlohmann::json::object();
  }
  if (!list.is_array() || list.empty()) {
    project_.extra.erase("survey_points");
  } else {
    project_.extra["survey_points"] = std::move(list);
  }
}

void Session::set_constraints(nlohmann::json constraints) {
  if (!project_.extra.is_object()) {
    project_.extra = nlohmann::json::object();
  }
  const auto count = [&](const char* key) { return constraints.contains(key) && constraints.at(key).is_array() ? constraints.at(key).size() : 0U; };
  if (!constraints.is_object() || count("distances") + count("planes") + count("axes") + count("coplanar") == 0) {
    project_.extra.erase("constraints");
  } else {
    project_.extra["constraints"] = std::move(constraints);
  }
  edited_ = true;
}

namespace {

/// Runs `change` and leaves the "edited since the solve" flag as it was: for changes that only guide the next solve
/// or refine (coplanar groups) and do not make the solve that exists out of date.
template <typename Change>
void keep_flag(bool& flag, Change&& change) {
  const bool was = flag;
  change();
  flag = was;
}

}  // namespace

Status Session::add_coplanar_group(const std::vector<int>& tracks) {
  std::vector<int> ids = tracks;
  std::sort(ids.begin(), ids.end());
  ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
  if (ids.size() < 4) {
    return Error{"select four or more points that lie on one plane (three always do)"};
  }
  nlohmann::json c = constraints();
  c["coplanar"].push_back({{"tracks", ids}, {"sigma_relative", 0.01}});
  keep_flag(edited_, [&] { set_constraints(std::move(c)); });
  return ok_status();
}

std::vector<std::vector<int>> Session::coplanar_groups() const {
  std::vector<std::vector<int>> out;
  for (const nlohmann::json& g : constraints().value("coplanar", nlohmann::json::array())) {
    if (g.is_object() && g.contains("tracks") && g.at("tracks").is_array()) {
      out.push_back(g.at("tracks").get<std::vector<int>>());
    }
  }
  return out;
}

bool Session::remove_coplanar_group(int index) {
  nlohmann::json c = constraints();
  if (!c.contains("coplanar") || !c.at("coplanar").is_array() || index < 0 ||
      index >= static_cast<int>(c.at("coplanar").size())) {
    return false;
  }
  c["coplanar"].erase(c["coplanar"].begin() + index);
  keep_flag(edited_, [&] { set_constraints(std::move(c)); });
  return true;
}

Status Session::set_coplanar_group(int index, const std::vector<int>& tracks) {
  std::vector<int> ids = tracks;
  std::sort(ids.begin(), ids.end());
  ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
  if (ids.size() < 4) {
    return Error{"a coplanar group needs four or more points (three always lie on a plane); remove the group instead"};
  }
  nlohmann::json c = constraints();
  if (!c.contains("coplanar") || !c.at("coplanar").is_array() || index < 0 ||
      index >= static_cast<int>(c.at("coplanar").size())) {
    return Error{"there is no such coplanar group"};
  }
  c["coplanar"][static_cast<std::size_t>(index)]["tracks"] = ids;
  keep_flag(edited_, [&] { set_constraints(std::move(c)); });
  return ok_status();
}

int Session::remove_from_coplanar_groups(const std::vector<int>& tracks, int* removed) {
  nlohmann::json c = constraints();
  if (removed != nullptr) {
    *removed = 0;
  }
  if (!c.contains("coplanar") || !c.at("coplanar").is_array() || tracks.empty()) {
    return 0;
  }
  const std::set<int> out(tracks.begin(), tracks.end());
  int changed = 0;
  nlohmann::json kept = nlohmann::json::array();
  for (nlohmann::json g : c.at("coplanar")) {
    if (!g.is_object() || !g.contains("tracks") || !g.at("tracks").is_array()) {
      kept.push_back(g);
      continue;
    }
    std::vector<int> ids = g.at("tracks").get<std::vector<int>>();
    const auto before = ids.size();
    std::erase_if(ids, [&](int id) { return out.contains(id); });
    if (ids.size() == before) {
      kept.push_back(g);
      continue;
    }
    ++changed;
    if (ids.size() < 4) {
      if (removed != nullptr) {
        ++*removed;
      }
      continue;
    }
    g["tracks"] = ids;
    kept.push_back(g);
  }
  if (changed > 0) {
    c["coplanar"] = kept;
    keep_flag(edited_, [&] { set_constraints(std::move(c)); });
  }
  return changed;
}

std::vector<CoplanarConstraint> Session::coplanar_constraints() const {
  std::vector<CoplanarConstraint> out;
  for (const nlohmann::json& g : constraints().value("coplanar", nlohmann::json::array())) {
    if (!g.is_object() || !g.contains("tracks") || !g.at("tracks").is_array()) {
      continue;
    }
    CoplanarConstraint group;
    group.tracks = g.at("tracks").get<std::vector<int>>();
    group.sigma_relative = g.value("sigma_relative", 0.01);
    out.push_back(std::move(group));
  }
  return out;
}

nlohmann::json Session::constraints() const {
  if (project_.extra.is_object() && project_.extra.contains("constraints") && project_.extra.at("constraints").is_object()) {
    return project_.extra.at("constraints");
  }
  return nlohmann::json::object();
}

nlohmann::json Session::survey_points() const {
  if (project_.extra.is_object() && project_.extra.contains("survey_points") &&
      project_.extra.at("survey_points").is_array()) {
    return project_.extra.at("survey_points");
  }
  return nlohmann::json::array();
}

std::vector<Session::PointCovariance> Session::point_covariances() const {
  std::vector<PointCovariance> out;
  if (project_.poses.empty() || project_.points.empty() || !(project_.camera.fx > 0.0)) {
    return out;
  }
  std::map<int, Sophus::SE3d> poses;
  for (const FramePose& p : project_.poses) {
    poses[p.frame] = p.camera_from_world;
  }
  std::map<int, double> rms;
  for (const TrackError& e : track_errors()) {
    double sum = 0.0;
    for (const auto& [frame, error] : e.by_frame) {
      sum += error * error;
    }
    rms[e.id] = e.by_frame.empty() ? 0.0 : std::sqrt(sum / static_cast<double>(e.by_frame.size()));
  }
  const double fx = project_.camera.fx;
  const double fy = project_.camera.fy > 0.0 ? project_.camera.fy : fx;
  for (const PointEntry& point : project_.points) {
    const auto track = std::find_if(project_.tracks.begin(), project_.tracks.end(),
                                    [&](const Track& t) { return t.id == point.track_id; });
    if (track == project_.tracks.end()) {
      continue;
    }
    // Information of the position from each ray: J^T J, J the pinhole projection Jacobian.
    Eigen::Matrix3d info = Eigen::Matrix3d::Zero();
    int rays = 0;
    for (const Observation& o : track->observations) {
      const auto pose = poses.find(o.frame);
      if (pose == poses.end()) {
        continue;
      }
      const Vec3 c = pose->second * point.position;
      if (!(c.z() > 1e-9)) {
        continue;
      }
      Eigen::Matrix<double, 2, 3> dproj;
      dproj << fx / c.z(), 0.0, -fx * c.x() / (c.z() * c.z()), 0.0, fy / c.z(), -fy * c.y() / (c.z() * c.z());
      const Eigen::Matrix<double, 2, 3> j = dproj * pose->second.rotationMatrix();
      info += j.transpose() * j;
      ++rays;
    }
    if (rays < 2) {
      continue;
    }
    const double sigma = std::max(0.1, rms.count(point.track_id) != 0 ? rms[point.track_id] : 0.5);
    const Eigen::JacobiSVD<Eigen::Matrix3d> svd(info, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const Eigen::Vector3d s = svd.singularValues();
    if (!(s(2) > s(0) * 1e-12)) {
      continue;  // a direction no ray pins: not a finite ellipsoid
    }
    const Eigen::Matrix3d inverse = svd.matrixV() * s.cwiseInverse().asDiagonal() * svd.matrixU().transpose();
    out.push_back(PointCovariance{point.track_id, point.position, sigma * sigma * inverse});
  }
  return out;
}

std::vector<std::pair<Vec2, Vec2>> Session::uncertainty_lines_at(int frame, bool undistorted, double sigmas) const {
  std::vector<std::pair<Vec2, Vec2>> out;
  const auto pose = std::find_if(project_.poses.begin(), project_.poses.end(),
                                 [&](const FramePose& p) { return p.frame == frame; });
  if (pose == project_.poses.end()) {
    return out;
  }
  const double fx = project_.camera.fx;
  const double fy = project_.camera.fy > 0.0 ? project_.camera.fy : fx;
  for (const PointCovariance& pc : point_covariances()) {
    auto centre = project_through_lens(pose->camera_from_world, pc.position);
    const Vec3 c = pose->camera_from_world * pc.position;
    if (!centre || !(c.z() > 1e-9)) {
      continue;
    }
    if (undistorted) {
      centre = undistort_point(*centre);
    }
    Eigen::Matrix<double, 2, 3> dproj;
    dproj << fx / c.z(), 0.0, -fx * c.x() / (c.z() * c.z()), 0.0, fy / c.z(), -fy * c.y() / (c.z() * c.z());
    const Eigen::Matrix<double, 2, 3> j = dproj * pose->camera_from_world.rotationMatrix();
    const Eigen::Matrix2d cov = j * pc.covariance * j.transpose();
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(cov);
    if (es.info() != Eigen::Success) {
      continue;
    }
    const Eigen::Vector2d radii = sigmas * es.eigenvalues().cwiseMax(0.0).cwiseSqrt();
    if (radii.maxCoeff() < 0.05 || radii.maxCoeff() > 5000.0) {
      continue;
    }
    constexpr int kSegments = 24;
    Vec2 last = *centre + radii(0) * es.eigenvectors().col(0);
    for (int i = 1; i <= kSegments; ++i) {
      const double a = 2.0 * 3.14159265358979323846 * i / kSegments;
      const Vec2 next = *centre + radii(0) * std::cos(a) * es.eigenvectors().col(0) +
                        radii(1) * std::sin(a) * es.eigenvectors().col(1);
      out.emplace_back(last, next);
      last = next;
    }
  }
  return out;
}

Status Session::align_world(const AlignmentSpec& spec) {
  const auto alignment = compute_alignment(project_, spec);
  if (!alignment.ok()) {
    return alignment.error();
  }
  if (const Status moved = transform_world(alignment.value()); !moved.ok()) {
    return moved;
  }
  // The ground's normal is +Z now, on the side the cameras are on: that is up, whatever was chosen before (else the
  // grid, new proxies and the export would follow the old up, tilted against the ground just set).
  store_up(Vec3::UnitZ());
  return ok_status();
}

Result<GroundGuess> Session::find_ground(bool cameras_one_side) {
  auto guess = librecam::find_ground(project_, 1, cameras_one_side);
  if (!guess.ok()) {
    return guess.error();
  }
  AlignmentSpec spec;
  spec.ground_tracks = guess.value().tracks;
  if (const Status aligned = align_world(spec); !aligned.ok()) {
    return aligned.error();
  }
  return guess;
}

Status Session::set_origin_at_point(int track_id) {
  for (const PointEntry& p : project_.points) {
    if (p.track_id == track_id) {
      Similarity move;
      move.translation = -p.position;
      return transform_world(move);
    }
  }
  return Error{"point " + std::to_string(track_id) + " is not solved: pick a point that has a 3D position"};
}

bool Session::undo_world() {
  if (world_undo_.empty()) {
    return false;
  }
  WorldUndo& u = world_undo_.back();
  project_.poses = std::move(u.poses);
  project_.points = std::move(u.points);
  project_.extra = std::move(u.extra);
  world_undo_.pop_back();
  edited_ = true;
  return true;
}

int Session::reset_world() {
  int steps = 0;
  while (undo_world()) {
    ++steps;
  }
  return steps;
}

std::vector<Dummy> Session::dummies() const {
  return dummies_of(project_);
}

Status Session::add_dummy_at_point(const std::string& kind, int track_id, const Vec3& size) {
  const auto added = add_proxy(kind, track_id, size);
  if (!added.ok()) {
    return added.error();
  }
  return ok_status();
}

Result<std::string> Session::add_proxy(const std::string& kind, int track_id, const Vec3& size,
                                       const std::string& asset) {
  if (kind != "locator" && kind != "plane" && kind != "box" && kind != "cone" && kind != "cylinder" && kind != "sphere" &&
      kind != "mesh") {
    return Error{"proxy geometry is a locator, a plane, a box, a cone, a cylinder, a sphere or a mesh"};
  }
  if (kind == "mesh" && asset.empty()) {
    return Error{"a mesh needs the file it comes from"};
  }
  Vec3 base = Vec3::Zero();  // a negative id: the origin
  if (track_id >= 0) {
    const PointEntry* at = nullptr;
    for (const PointEntry& p : project_.points) {
      if (p.track_id == track_id) {
        at = &p;
      }
    }
    if (at == nullptr) {
      return Error{"point " + std::to_string(track_id) + " is not solved: pick a point that has a 3D position"};
    }
    base = at->position;
  }
  std::vector<Dummy> all = dummies_of(project_);
  int n = 1;
  std::string name;
  do {
    name = kind + " " + std::to_string(n++);
  } while (std::any_of(all.begin(), all.end(), [&](const Dummy& d) { return d.name == name; }));
  Dummy d;
  d.name = name;
  d.kind = kind;
  d.size = size;
  d.asset = asset;
  // A box or a cone is centred on its transform, so it is raised by half its height to stand on the point;
  // a mesh has its origin at the middle of its base, a plane and a locator are flat or points already.
  // "Up" is the world's own (see up_direction): a proxy's +Y is turned to it, so a cone points down and a
  // box stands up whichever way the solve happens to be oriented.
  const Vec3 up = up_direction();
  const Vec3 axis = Vec3::UnitY().cross(up);
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  if (axis.norm() < 1e-9) {
    if (up.y() < 0.0) {
      rotation = Eigen::AngleAxisd(std::numbers::pi, Vec3::UnitX()).toRotationMatrix();
    }
  } else {
    rotation = Eigen::AngleAxisd(std::atan2(axis.norm(), Vec3::UnitY().dot(up)), axis.normalized()).toRotationMatrix();
  }
  const bool centred = d.kind == "box" || d.kind == "cone" || d.kind == "cylinder" || d.kind == "sphere";
  const Vec3 centre = centred ? Vec3(base + up * (0.5 * size.y())) : base;
  d.world_from_dummy = Sophus::SE3d(rotation_from_matrix(rotation), centre);
  all.push_back(std::move(d));
  set_dummies(project_, all);
  edited_ = true;
  return name;
}

int Session::point_in_view(int frame) const {
  const auto pose = std::find_if(project_.poses.begin(), project_.poses.end(), [&](const FramePose& p) { return p.frame == frame; });
  if (pose == project_.poses.end()) {
    return -1;
  }
  int best = -1;
  double best_offset = std::numeric_limits<double>::max();
  for (const PointEntry& p : project_.points) {
    const Vec3 c = pose->camera_from_world * p.position;
    if (c.z() <= 1e-9) {
      continue;
    }
    const double offset = (c.x() * c.x() + c.y() * c.y()) / (c.z() * c.z());  // how far off the axis
    if (offset < best_offset) {
      best_offset = offset;
      best = p.track_id;
    }
  }
  return best;
}

void Session::store_up(const Vec3& up) {
  const Vec3 unit = up.norm() > 1e-9 ? Vec3(up.normalized()) : Vec3(Vec3::UnitZ());
  project_.extra["world_up"] = {{"v", {unit.x(), unit.y(), unit.z()}}, {"history", alignment_history(project_).size()}};
}

Vec3 Session::up_direction() const {
  // A chosen up (Flip up, Up from cameras, or carried along by a world move) sticks, and is saved with the
  // project. It is stale if the world was moved by something that does not know about it (the alignment tools
  // add a step to the history), and then the older rules apply: +Y once aligned to a ground, else the cameras.
  const std::size_t steps = alignment_history(project_).size();
  const nlohmann::json stored = project_.extra.value("world_up", nlohmann::json());
  if (stored.is_object() && stored.value("history", std::size_t(-1)) == steps && stored.contains("v") &&
      stored["v"].is_array() && stored["v"].size() == 3) {
    const Vec3 v(stored["v"][0].get<double>(), stored["v"][1].get<double>(), stored["v"][2].get<double>());
    if (v.norm() > 1e-9) {
      return v.normalized();
    }
  }
  if (stored.is_object()) {
    return Vec3::UnitZ();  // the world was aligned to a ground since: Z is up there
  }
  if (steps != 0) {
    return Vec3::UnitY();  // aligned before up was stored: the old convention, +Y up
  }
  Vec3 up = Vec3::Zero();
  for (const FramePose& pose : project_.poses) {
    up += pose.camera_from_world.rotationMatrix().transpose() * -Vec3::UnitY();  // image y points down
  }
  return up.norm() > 1e-9 ? Vec3(up.normalized()) : Vec3(Vec3::UnitZ());
}

double Session::suggested_proxy_size() const {
  if (project_.points.empty() || project_.poses.empty()) {
    return 1.0;
  }
  const Vec3 eye = project_.poses.front().camera_from_world.inverse().translation();
  std::vector<double> distances;
  for (const PointEntry& p : project_.points) {
    distances.push_back((p.position - eye).norm());
  }
  std::nth_element(distances.begin(), distances.begin() + static_cast<std::ptrdiff_t>(distances.size() / 2), distances.end());
  const double median = distances[distances.size() / 2];
  return median > 1e-9 ? 0.05 * median : 1.0;
}

Result<std::string> Session::import_proxy(const std::filesystem::path& file, int track_id) {
  auto loaded = load_proxy_mesh(file);
  if (!loaded.ok()) {
    return loaded.error();
  }
  const ProxyMesh& mesh = loaded.value();
  Vec3 lo = mesh.vertices.front();
  Vec3 hi = mesh.vertices.front();
  for (const Vec3& v : mesh.vertices) {
    lo = lo.cwiseMin(v);
    hi = hi.cwiseMax(v);
  }
  const double mesh_extent = std::max({hi.x() - lo.x(), hi.y() - lo.y(), hi.z() - lo.z()});
  const double target = suggested_proxy_size();
  const double fit = mesh_extent > 1e-12 ? target / mesh_extent : 1.0;
  mesh_cache_[file.string()] = std::make_shared<const ProxyMesh>(std::move(loaded.value()));
  return add_proxy("mesh", track_id, Vec3(fit, fit, fit), file.string());
}

Status Session::scale_proxy(const std::string& name, double factor) {
  if (!(factor > 1e-9) || !std::isfinite(factor)) {
    return Error{"the scale must be above zero"};
  }
  std::vector<Dummy> all = dummies_of(project_);
  for (Dummy& d : all) {
    if (d.name != name) {
      continue;
    }
    const Vec3 up = d.world_from_dummy.so3() * Vec3::UnitY();
    if (d.kind == "box" || d.kind == "cone" || d.kind == "cylinder" || d.kind == "sphere") {
      // Centred on its transform: scale about the lowest face, so it keeps standing where it stood.
      const Vec3 base = d.world_from_dummy.translation() - up * (0.5 * d.size.y());
      d.size *= factor;
      d.world_from_dummy.translation() = base + up * (0.5 * d.size.y());
    } else {
      d.size *= factor;  // a mesh, a plane and a locator scale about their own origin
    }
    set_dummies(project_, all);
    edited_ = true;
    return ok_status();
  }
  return Error{"no proxy named " + name};
}

namespace {
bool stands_on_its_base(const Dummy& d) {
  return d.kind == "box" || d.kind == "cone" || d.kind == "cylinder" || d.kind == "sphere";
}
}  // namespace

std::optional<Vec3> Session::proxy_base(const std::string& name) const {
  for (const Dummy& d : dummies_of(project_)) {
    if (d.name == name) {
      const Vec3 up = d.world_from_dummy.so3() * Vec3::UnitY();
      return stands_on_its_base(d) ? Vec3(d.world_from_dummy.translation() - up * (0.5 * d.size.y()))
                                   : Vec3(d.world_from_dummy.translation());
    }
  }
  return std::nullopt;
}

Status Session::move_proxy(const std::string& name, const Vec3& base) {
  std::vector<Dummy> all = dummies_of(project_);
  for (Dummy& d : all) {
    if (d.name != name) {
      continue;
    }
    const Vec3 up = d.world_from_dummy.so3() * Vec3::UnitY();
    d.world_from_dummy.translation() = stands_on_its_base(d) ? Vec3(base + up * (0.5 * d.size.y())) : base;
    set_dummies(project_, all);
    edited_ = true;
    return ok_status();
  }
  return Error{"no proxy named " + name};
}

std::optional<Vec3> Session::proxy_rotation_degrees(const std::string& name) const {
  for (const Dummy& d : dummies_of(project_)) {
    if (d.name == name) {
      const Vec3 zyx = d.world_from_dummy.so3().matrix().eulerAngles(2, 1, 0);
      return Vec3(zyx.z(), zyx.y(), zyx.x()) * (180.0 / std::numbers::pi);
    }
  }
  return std::nullopt;
}

Status Session::set_proxy_rotation(const std::string& name, const Vec3& degrees) {
  const auto base = proxy_base(name);
  if (!base) {
    return Error{"no proxy named " + name};
  }
  std::vector<Dummy> all = dummies_of(project_);
  constexpr double k = std::numbers::pi / 180.0;
  const Eigen::Matrix3d r = (Eigen::AngleAxisd(degrees.z() * k, Vec3::UnitZ()) *
                             Eigen::AngleAxisd(degrees.y() * k, Vec3::UnitY()) *
                             Eigen::AngleAxisd(degrees.x() * k, Vec3::UnitX()))
                                .toRotationMatrix();
  for (Dummy& d : all) {
    if (d.name == name) {
      d.world_from_dummy.setRotationMatrix(r);
    }
  }
  set_dummies(project_, all);
  edited_ = true;
  return move_proxy(name, *base);  // about its base: the base goes back where it stood
}

Result<std::string> Session::duplicate_proxy(const std::string& name) {
  std::vector<Dummy> all = dummies_of(project_);
  const auto original = std::find_if(all.begin(), all.end(), [&](const Dummy& d) { return d.name == name; });
  if (original == all.end()) {
    return Error{"no proxy named " + name};
  }
  Dummy copy = *original;
  int n = 1;
  do {
    copy.name = copy.kind + " " + std::to_string(n++);
  } while (std::any_of(all.begin(), all.end(), [&](const Dummy& d) { return d.name == copy.name; }));
  const Vec3 side = copy.world_from_dummy.so3() * Vec3::UnitX();
  copy.world_from_dummy.translation() += side * (1.2 * std::max(copy.size.x(), 1e-9));
  const std::string made = copy.name;
  all.push_back(std::move(copy));
  set_dummies(project_, all);
  edited_ = true;
  return made;
}

Status Session::flip_up() {
  if (project_.points.empty()) {
    return Error{"nothing is solved yet: solve the shot first"};
  }
  // The world stays where it is: only which way is up changes, and the proxies standing on their points turn
  // over about their base to stand the other way (a cone's point stays on its point).
  world_undo_.push_back(WorldUndo{project_.poses, project_.points, project_.extra});
  const Vec3 old_up = up_direction();
  std::vector<Dummy> all = dummies_of(project_);
  for (Dummy& d : all) {
    const Eigen::Matrix3d r = d.world_from_dummy.so3().matrix();
    const Vec3 axis_up = r * Vec3::UnitY();
    const Vec3 side = r * Vec3::UnitX();
    const bool standing = d.kind == "box" || d.kind == "cone" || d.kind == "cylinder" || d.kind == "sphere";
    const Vec3 base = standing ? Vec3(d.world_from_dummy.translation() - axis_up * (0.5 * d.size.y()))
                               : Vec3(d.world_from_dummy.translation());
    const Eigen::Matrix3d turned = Eigen::AngleAxisd(std::numbers::pi, side).toRotationMatrix() * r;
    const Vec3 new_up = turned * Vec3::UnitY();
    d.world_from_dummy = Sophus::SE3d(rotation_from_matrix(turned),
                                      standing ? Vec3(base + new_up * (0.5 * d.size.y())) : base);
  }
  set_dummies(project_, all);
  store_up(-old_up);
  edited_ = true;
  return ok_status();
}

Status Session::up_from_cameras() {
  if (project_.poses.empty()) {
    return Error{"nothing is solved yet: solve the shot first"};
  }
  Vec3 up = Vec3::Zero();
  for (const FramePose& pose : project_.poses) {
    up += pose.camera_from_world.rotationMatrix().transpose() * -Vec3::UnitY();  // image y points down
  }
  if (up.norm() < 1e-9) {
    return Error{"the cameras do not agree on which way is up"};
  }
  // The rotation taking the cameras' up to +Z, from an axis and an angle: exactly orthonormal, also for
  // the turn of half a circle when the cameras are exactly upside down (the usual constructions are not).
  const Vec3 from = up.normalized();
  const Vec3 axis = from.cross(Vec3::UnitZ());
  Similarity move;
  if (axis.norm() < 1e-9) {
    move.rotation = from.dot(Vec3::UnitZ()) > 0.0
                        ? Eigen::Matrix3d(Eigen::Matrix3d::Identity())
                        : Eigen::Matrix3d(Eigen::AngleAxisd(std::numbers::pi, Vec3::UnitX()).toRotationMatrix());
  } else {
    const double angle = std::atan2(axis.norm(), from.dot(Vec3::UnitZ()));
    move.rotation = Eigen::AngleAxisd(angle, axis.normalized()).toRotationMatrix();
  }
  const auto done = transform_world(move);
  if (done.ok()) {
    store_up(Vec3::UnitZ());
  }
  return done;
}

namespace {
// The rotation taking unit vector `from` to +Z, from an axis and an angle: exactly orthonormal, also for the turn of
// half a circle (the usual constructions are not).
Eigen::Matrix3d rotation_to_z(const Vec3& from) {
  const Vec3 axis = from.cross(Vec3::UnitZ());
  if (axis.norm() < 1e-12) {
    return from.dot(Vec3::UnitZ()) > 0.0 ? Eigen::Matrix3d(Eigen::Matrix3d::Identity())
                                          : Eigen::Matrix3d(Eigen::AngleAxisd(std::numbers::pi, Vec3::UnitX()).toRotationMatrix());
  }
  const double angle = std::atan2(axis.norm(), from.dot(Vec3::UnitZ()));
  return Eigen::AngleAxisd(angle, axis.normalized()).toRotationMatrix();
}
}  // namespace

std::optional<double> Session::up_against_cameras_degrees() const {
  Vec3 held = Vec3::Zero();
  for (const FramePose& pose : project_.poses) {
    held += pose.camera_from_world.rotationMatrix().transpose() * -Vec3::UnitY();  // image y points down
  }
  if (held.norm() < 1e-9) {
    return std::nullopt;
  }
  return std::acos(std::clamp(held.normalized().dot(up_direction()), -1.0, 1.0)) * 180.0 / std::numbers::pi;
}

Status Session::make_up(const Vec3& direction) {
  if (project_.poses.empty()) {
    return Error{"nothing is solved yet: solve the shot first"};
  }
  if (!(direction.norm() > 1e-9) || !direction.allFinite()) {
    return Error{"up needs a direction"};
  }
  Similarity move;
  move.rotation = rotation_to_z(direction.normalized());
  const auto done = transform_world(move);
  if (done.ok()) {
    store_up(Vec3::UnitZ());
  }
  return done;
}

Status Session::set_units(const std::string& unit, bool convert) {
  const double to = meters_per_unit(unit);
  if (!(to > 0.0)) {
    return Error{"unknown units \"" + unit + "\" (m, cm, mm, ft or in)"};
  }
  const double from = meters_per_unit(units());
  if (convert && std::abs(from - to) > 0.0 && (!project_.poses.empty() || !project_.points.empty())) {
    Similarity move;
    move.scale = from / to;  // 1 m is 100 cm: the numbers grow by 100
    if (const auto done = transform_world(move); !done.ok()) {
      return done;
    }
  } else if (convert && std::abs(from - to) > 0.0) {
    // Nothing solved: only proxies, if any, are in the world.
    std::vector<Dummy> all = dummies_of(project_);
    for (Dummy& d : all) {
      d.size *= from / to;
      d.world_from_dummy.translation() *= from / to;
    }
    set_dummies(project_, all);
  }
  project_.extra["units"] = unit;
  edited_ = true;
  return ok_status();
}

Status Session::set_proxy_size(const std::string& name, const Vec3& size) {
  if (!size.allFinite() || !(size.minCoeff() > 1e-12)) {
    return Error{"a proxy's size must be above zero on every axis"};
  }
  std::vector<Dummy> all = dummies_of(project_);
  for (Dummy& d : all) {
    if (d.name != name) {
      continue;
    }
    if (d.kind == "box" || d.kind == "cone" || d.kind == "cylinder" || d.kind == "sphere") {
      // Centred on its transform: sized about the lowest face, so it keeps standing where it stood.
      const Vec3 up = d.world_from_dummy.so3() * Vec3::UnitY();
      const Vec3 base = d.world_from_dummy.translation() - up * (0.5 * d.size.y());
      d.size = size;
      d.world_from_dummy.translation() = base + up * (0.5 * d.size.y());
    } else {
      d.size = size;  // a mesh, a plane and a locator size about their own origin
    }
    set_dummies(project_, all);
    edited_ = true;
    return ok_status();
  }
  return Error{"no proxy named " + name};
}

Status Session::rotate_world(const Vec3& degrees_xyz) {
  const double to_rad = std::numbers::pi / 180.0;
  Similarity move;
  move.rotation = (Eigen::AngleAxisd(degrees_xyz.z() * to_rad, Vec3::UnitZ()) *
                   Eigen::AngleAxisd(degrees_xyz.y() * to_rad, Vec3::UnitY()) *
                   Eigen::AngleAxisd(degrees_xyz.x() * to_rad, Vec3::UnitX()))
                      .toRotationMatrix();
  return transform_world(move);
}

Status Session::remove_dummy(const std::string& name) {
  std::vector<Dummy> all = dummies_of(project_);
  const auto it = std::remove_if(all.begin(), all.end(), [&](const Dummy& d) { return d.name == name; });
  if (it == all.end()) {
    return Error{"no proxy named " + name};
  }
  all.erase(it, all.end());
  set_dummies(project_, all);
  edited_ = true;
  return ok_status();
}

std::vector<Session::TrackError> Session::track_errors() const {
  std::map<int, Vec3> points;
  for (const PointEntry& p : project_.points) {
    points[p.track_id] = p.position;
  }
  std::map<int, Sophus::SE3d> poses;
  for (const FramePose& p : project_.poses) {
    poses[p.frame] = p.camera_from_world;
  }
  std::vector<TrackError> out;
  for (const Track& t : project_.tracks) {
    const auto point = points.find(t.id);
    if (point == points.end()) {
      continue;
    }
    TrackError e;
    e.id = t.id;
    for (const Observation& o : t.observations) {
      const auto pose = poses.find(o.frame);
      if (pose == poses.end()) {
        continue;
      }
      if (const auto at = project_through_lens(pose->second, point->second)) {
        e.by_frame.emplace_back(o.frame, (*at - o.uv).norm());
      }
    }
    if (!e.by_frame.empty()) {
      out.push_back(std::move(e));
    }
  }
  return out;
}

double Session::error_limit(const ErrorCurve& curve, double frame) {
  if (curve.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  if (frame <= curve.front().first) {
    return curve.front().second;
  }
  for (std::size_t i = 1; i < curve.size(); ++i) {
    if (frame <= curve[i].first) {
      const double span = curve[i].first - curve[i - 1].first;
      const double t = span > 0.0 ? (frame - curve[i - 1].first) / span : 1.0;
      return curve[i - 1].second + t * (curve[i].second - curve[i - 1].second);
    }
  }
  return curve.back().second;
}

std::vector<int> Session::tracks_over_error(const ErrorCurve& curve) const {
  std::vector<int> out;
  for (const TrackError& t : track_errors()) {
    for (const auto& [frame, px] : t.by_frame) {
      if (px > error_limit(curve, frame)) {
        out.push_back(t.id);
        break;
      }
    }
  }
  return out;
}

Session::TrimReport Session::trim_by_error(const ErrorCurve& curve, const std::vector<int>& ids) {
  TrimReport report;
  const std::set<int> only(ids.begin(), ids.end());
  begin_edit_group();  // the whole trim undoes as one step
  for (const TrackError& t : track_errors()) {
    if (!only.empty() && !only.contains(t.id)) {
      continue;
    }
    std::vector<int> over;
    for (const auto& [frame, px] : t.by_frame) {
      if (px > error_limit(curve, frame)) {
        over.push_back(frame);
      }
    }
    int off = 0;
    if (!over.empty()) {
      if (set_frames_enabled_at(t.id, over, false).ok()) {
        off = static_cast<int>(over.size());
      }
    }
    if (off > 0) {
      ++report.tracks;
      report.frames += off;
    }
  }
  end_edit_group();
  return report;
}

Result<int> Session::retrack_with_camera(const Progress& progress, const std::atomic<bool>* cancel) {
  if (!source_) {
    return no_sequence();
  }
  if (project_.poses.size() < 2 || project_.points.size() < 4) {
    return Error{"nothing is solved yet: solve the shot first, then the camera can say where each point should be"};
  }
  const int first = source_->first_frame();
  const int last = source_->last_frame();
  if (auto read = load_gray(first, last, progress, 0.0, 0.5, cancel); !read.ok()) {
    return read.error();
  }
  std::map<int, Sophus::SE3d> poses;
  for (const FramePose& p : project_.poses) {
    poses[p.frame] = p.camera_from_world;
  }
  std::map<int, Vec3> points;
  for (const PointEntry& p : project_.points) {
    points[p.track_id] = p.position;
  }
  const Intrinsics k = camera_intrinsics(project_);
  const auto lens = active_lens(project_);
  const double scale = std::max(1.0, project_.camera.image_width / 1920.0);
  const double near_px = 2.5 * scale;  // how close to the prediction a recovered position must be
  // Where the camera says a point is on a frame: projected on the ideal plate, then through the lens.
  const auto predict = [&](const Sophus::SE3d& pose, const Vec3& x) { return project_through_lens(pose, x); };
  std::vector<Tracker> work = project_.trackers;
  int recovered = 0;
  for (std::size_t n = 0; n < work.size(); ++n) {
    if (cancel != nullptr && cancel->load()) {
      return cancelled_error();
    }
    Tracker& t = work[n];
    if (progress) {
      progress("recovering", 0.5 + 0.5 * (static_cast<double>(n) + 1.0) / static_cast<double>(work.size()));
    }
    const auto point = points.find(t.id);
    if (point == points.end() || t.mode != TrackerMode::kPattern) {
      continue;
    }
    // Frames the tracker holds well: its keys, and frames it matched at a score of 0.9 or more.
    std::vector<int> good;
    for (const auto& [frame, sample] : t.samples()) {
      const auto q = t.quality.find(frame);
      const bool anchor = sample.state == TrackerState::kStart || sample.state == TrackerState::kUserKey ||
                          sample.state == TrackerState::kEnd;
      if (t.usable(frame) && (anchor || q == t.quality.end() || q->second >= 0.9) && frame >= first && frame <= last &&
          !gray_[static_cast<std::size_t>(frame)].pixels.empty()) {
        good.push_back(frame);
      }
    }
    if (good.empty()) {
      continue;
    }
    track::ZnccOptions z;
    z.pattern_half_width = std::max(2, static_cast<int>(std::lround(t.pattern.half_width)));
    z.pattern_half_height = std::max(2, static_cast<int>(std::lround(t.pattern.half_height)));
    z.search_half_width = static_cast<int>(std::ceil(1.5 * near_px));
    z.search_half_height = z.search_half_width;
    z.min_score = 0.8;
    for (const auto& [frame, pose] : poses) {
      if (frame < first || frame > last || gray_[static_cast<std::size_t>(frame)].pixels.empty()) {
        continue;
      }
      const auto predicted = predict(pose, point->second);
      if (!predicted.has_value()) {
        continue;
      }
      const auto here = t.sample(frame);
      const auto q = t.quality.find(frame);
      const bool held = here.has_value() && t.usable(frame);
      const bool by_hand = here.has_value() && (here->state == TrackerState::kStart || here->state == TrackerState::kUserKey ||
                                                here->state == TrackerState::kEnd);
      if (by_hand) {
        continue;  // what a person placed stays
      }
      const bool weak = held && ((here->position - *predicted).norm() > 1.5 * near_px ||
                                 (q != t.quality.end() && q->second < 0.85));
      if (held && !weak) {
        continue;
      }
      // The reference is the nearest frame the tracker held well, so the pattern looks as alike as can be.
      int reference = good.front();
      for (const int g : good) {
        if (std::abs(g - frame) < std::abs(reference - frame)) {
          reference = g;
        }
      }
      const auto ref_sample = t.sample(reference);
      const track::ZnccMatch m = track::match_zncc(gray_[static_cast<std::size_t>(reference)], ref_sample->position,
                                                   gray_[static_cast<std::size_t>(frame)], *predicted, z);
      if (!m.found || m.score < 0.85 || (m.position - *predicted).norm() > near_px) {
        continue;
      }
      t.set_tracked(frame, m.position);
      t.quality[frame] = m.score;
      t.sigma_px[frame] = 0.12 + 2.5 * (1.0 - m.score);
      ++recovered;
    }
  }
  project_.trackers = std::move(work);
  for (const Tracker& tracker : project_.trackers) {
    refresh_track(tracker);
  }
  if (recovered > 0) {
    edited_ = true;  // the solve does not cover what was recovered
  }
  clear_undo();
  return recovered;
}

Result<ImageFrame> Session::redistort(const ImageFrame& render, const Overscan& overscan) const {
  const auto lens = active_lens(project_);
  if (!lens) {
    return render;
  }
  LensWarp warp;
  warp.model = lens->model.get();
  warp.params = lens->params;
  warp.kind = StmapKind::kRedistort;
  warp.source = camera_intrinsics(project_);
  warp.output = warp.source;
  warp.overscan = overscan;
  return warp_with_lens(render, warp);
}

namespace {

std::filesystem::path exr_name_of(const std::filesystem::path& original) {
  std::filesystem::path name = original.filename();
  name.replace_extension(".exr");
  return name;
}

}  // namespace

Result<int> Session::write_undistorted_plate(const std::filesystem::path& directory,
                                             const Progress& progress,
                                             const std::atomic<bool>* cancel, const Overscan& overscan) const {
  if (!source_) {
    return no_sequence();
  }
  if (!active_lens(project_)) {
    return Error{"there is no lens to remove: solve with a lens, or load a lens profile and solve"};
  }
  int written = 0;
  const int first = source_->first_frame();
  const int last = source_->last_frame();
  {
    // Output is named like the plate's own files, so the plate's folder would be overwritten.
    std::error_code same;
    if (std::filesystem::equivalent(source_->path_of(first).parent_path(), directory, same) &&
        !same) {
      return Error{
          "the output folder is the plate's own folder; choose another so the plate is not "
          "overwritten"};
    }
  }
  for (int f = first; f <= last; ++f) {
    if (cancel != nullptr && cancel->load()) {
      return cancelled_error();
    }
    if (!source_->has_frame(f)) {
      continue;
    }
    std::shared_ptr<const ImageFrame> straight;
    if (overscan.none()) {
      auto view = frame_view(f, true);
      if (!view.ok()) {
        return view.error();
      }
      straight = view.value();
    } else {
      // With overscan: the straight image is bigger than the plate, so it is made here rather than viewed.
      auto original = frame(f);
      if (!original.ok()) {
        return original.error();
      }
      const auto lens = active_lens(project_);
      LensWarp warp;
      warp.model = lens->model.get();
      warp.params = lens->params;
      warp.kind = StmapKind::kUndistort;
      warp.source = camera_intrinsics(project_);
      warp.output = warp.source;
      warp.overscan = overscan;
      auto warped = warp_with_lens(*original.value(), warp);
      if (!warped.ok()) {
        return warped.error();
      }
      straight = std::make_shared<const ImageFrame>(std::move(warped.value()));
    }
    if (auto status = write_image(directory / exr_name_of(source_->path_of(f)), *straight); !status.ok()) {
      return status.error();
    }
    ++written;
    if (progress) {
      progress("writing", (f - first + 1.0) / (last - first + 1.0));
    }
  }
  return written;
}

Result<int> Session::write_redistorted(const std::filesystem::path& render_spec,
                                       const std::filesystem::path& directory,
                                       const Progress& progress,
                                       const std::atomic<bool>* cancel, const Overscan& overscan) const {
  if (!source_) {
    return no_sequence();
  }
  if (!active_lens(project_)) {
    return Error{
        "there is no lens to put back: solve with a lens, or load a lens profile and solve"};
  }
  auto render = open_image_source(render_spec);
  if (!render.ok()) {
    return render.error();
  }
  std::error_code ec;
  const std::filesystem::path first_file = render.value()->path_of(render.value()->first_frame());
  if (std::filesystem::equivalent(first_file.parent_path(), directory, ec) && !ec) {
    return Error{
        "the output folder is the render's own folder; choose another so nothing is overwritten"};
  }
  ec.clear();
  if (std::filesystem::equivalent(source_->path_of(source_->first_frame()).parent_path(), directory,
                                  ec) &&
      !ec) {
    return Error{
        "the output folder is the plate's own folder; choose another so the plate is not "
        "overwritten"};
  }
  int written = 0;
  const int first = render.value()->first_frame();
  const int last = render.value()->last_frame();
  for (int f = first; f <= last; ++f) {
    if (cancel != nullptr && cancel->load()) {
      return cancelled_error();
    }
    if (!render.value()->has_frame(f)) {
      continue;
    }
    auto image = render.value()->frame(f);
    if (!image.ok()) {
      return image.error();
    }
    // The render is the plate's size, or the plate plus the overscan the undistorted plate was written with.
    const int over_w = project_.camera.image_width + overscan.left + overscan.right;
    const int over_h = project_.camera.image_height + overscan.top + overscan.bottom;
    const bool plate_sized =
        image.value()->width == project_.camera.image_width && image.value()->height == project_.camera.image_height;
    if (!plate_sized && (image.value()->width != over_w || image.value()->height != over_h)) {
      return Error{"frame " + std::to_string(f) + " of the render is " + std::to_string(image.value()->width) +
                   " x " + std::to_string(image.value()->height) + " but the undistorted plate is " +
                   std::to_string(over_w) + " x " + std::to_string(over_h) +
                   "; render at that size (the overscan set here must match the one the undistorted plate was "
                   "written with) so the lens lines up"};
    }
    auto warped = redistort(*image.value(), plate_sized ? Overscan{} : overscan);
    if (!warped.ok()) {
      return warped.error();
    }
    if (auto status =
            write_image(directory / exr_name_of(render.value()->path_of(f)), warped.value());
        !status.ok()) {
      return status.error();
    }
    ++written;
    if (progress) {
      progress("writing", (f - first + 1.0) / (last - first + 1.0));
    }
  }
  return written;
}

SceneData Session::scene() const {
  SceneData out;
  std::vector<FramePose> poses = project_.poses;
  std::sort(poses.begin(), poses.end(),
            [](const FramePose& a, const FramePose& b) { return a.frame < b.frame; });
  for (const FramePose& pose : poses) {
    const Eigen::Matrix3d r = pose.camera_from_world.rotationMatrix();
    const Vec3 t = pose.camera_from_world.translation();
    SceneData::Camera cam;
    cam.frame = pose.frame;
    cam.centre = -(r.transpose() * t);
    cam.forward = r.transpose() * Vec3::UnitZ();
    cam.up = r.transpose() * -Vec3::UnitY();  // image y points down
    out.cameras.push_back(cam);
  }
  std::set<int> bad;
  if (health_) {
    for (const TrackVerdict& v : health_->bad_tracks) {
      bad.insert(v.track_id);
    }
  }
  for (const PointEntry& point : project_.points) {
    out.points.push_back(point.position);
    out.point_bad.push_back(bad.contains(point.track_id));
    out.point_track.push_back(point.track_id);
  }
  for (const ObjectSolution& o : object_solutions()) {
    SceneData::Object obj;
    obj.name = o.name;
    obj.scale_known = o.scale_known;
    for (const ObjectMotionFrame& m : o.motion) {
      obj.motion.emplace_back(m.frame, m.world_from_object);
    }
    for (const PointEntry& p : o.points) {
      obj.points.push_back(p.position);
    }
    out.objects.push_back(std::move(obj));
  }
  out.dummies = dummies_of(project_);
  for (const Dummy& d : out.dummies) {
    if (d.kind != "mesh" || d.asset.empty() || out.meshes.count(d.asset) != 0) {
      continue;
    }
    auto cached = mesh_cache_.find(d.asset);
    if (cached == mesh_cache_.end()) {
      auto loaded = load_proxy_mesh(std::filesystem::path(d.asset));
      cached = mesh_cache_
                   .emplace(d.asset, loaded.ok() ? std::make_shared<const ProxyMesh>(std::move(loaded.value())) : nullptr)
                   .first;
    }
    if (cached->second) {
      out.meshes[d.asset] = cached->second;
    }
  }
  out.up = up_direction();
  add_fits_to_scene(out);
  return out;
}

std::vector<std::string> Session::exporter_ids() {
  ExporterRegistry registry;
  (void)register_basic_exporters(registry);
  (void)register_dcc_exporters(registry);
  (void)register_usd_exporter(registry);
  (void)register_alembic_exporter(registry);
  (void)register_nuke_exporter(registry);
  (void)register_lens_exporter(registry);
  (void)register_colmap_exporter(registry);
  return registry.ids();
}

std::vector<ExportGeometry> Session::export_geometry(const Eigen::Matrix3d& level, bool ground, double ground_scale,
                                                     int ground_lines) const {
  std::vector<ExportGeometry> out;
  std::set<std::string> taken;
  const auto unique_name = [&taken](const std::string& wanted) {
    std::string name;
    for (const char c : wanted) {
      name += std::isalnum(static_cast<unsigned char>(c)) != 0 ? c : '_';
    }
    if (name.empty() || std::isdigit(static_cast<unsigned char>(name.front())) != 0) {
      name = "proxy_" + name;
    }
    std::string candidate = name;
    for (int n = 2; taken.contains(candidate); ++n) {
      candidate = name + "_" + std::to_string(n);
    }
    taken.insert(candidate);
    return candidate;
  };
  // A rigid placement in the exported world: the level turn after the object's own place.
  const auto placed = [&level](const Eigen::Matrix3d& rotation, const Vec3& translation) {
    Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
    m.topLeftCorner<3, 3>() = level * rotation;
    m.topRightCorner<3, 1>() = level * translation;
    return m;
  };
  const SceneData scene_data = scene();
  if (ground && !project_.poses.empty()) {
    // The grid the 3D view draws: through the origin, under up, over 1.6 times the scene's half-size (times the
    // Ground menu's size), with its lines (or the automatic number).
    Vec3 lo = Vec3::Constant(1e300);
    Vec3 hi = Vec3::Constant(-1e300);
    for (const auto& c : scene_data.cameras) {
      lo = lo.cwiseMin(c.centre);
      hi = hi.cwiseMax(c.centre);
    }
    for (const Vec3& p : scene_data.points) {
      lo = lo.cwiseMin(p);
      hi = hi.cwiseMax(p);
    }
    const double radius = lo.x() > hi.x() ? 1.0 : std::max(0.5 * (hi - lo).norm(), 1e-9);
    const double extent = 1.6 * radius * std::clamp(ground_scale, 0.05, 100.0);
    const double automatic = std::pow(10.0, std::floor(std::log10(std::max(radius, 1e-6) / 2.0)));
    const int cells = ground_lines > 0 ? std::clamp(ground_lines, 1, 200)
                                       : std::clamp(static_cast<int>(std::ceil(extent / automatic)), 2, 20);
    const ProxyShape grid = ground_grid(extent, cells);
    ExportGeometry g;
    g.name = unique_name("ground");
    g.kind = "ground";
    g.world_from_local = placed(Eigen::Matrix3d(Eigen::Quaterniond::FromTwoVectors(Vec3::UnitY(), up_direction())),
                                Vec3::Zero());
    g.vertices = grid.v;
    g.triangles = grid.t;
    out.push_back(std::move(g));
  }
  for (const Dummy& d : scene_data.dummies) {
    ExportGeometry g;
    g.name = unique_name(d.name);
    g.kind = d.kind;
    g.world_from_local = placed(d.world_from_dummy.so3().matrix(), d.world_from_dummy.translation());
    const ProxyShape* shape = proxy_shape(d.kind);
    std::vector<Vec3> local;
    if (shape != nullptr) {
      local = shape->v;
      g.triangles = shape->t;
    } else if (d.kind == "mesh") {
      const auto found = scene_data.meshes.find(d.asset);
      if (found == scene_data.meshes.end() || !found->second) {
        continue;  // the file could not be read: the 3D view shows nothing either
      }
      local = found->second->vertices;
      g.triangles = found->second->triangles;
    }
    for (const Vec3& v : local) {
      g.vertices.push_back(v.cwiseProduct(d.size));  // the proxy's size, on its own axes
    }
    out.push_back(std::move(g));
  }
  return out;
}

Result<std::vector<std::filesystem::path>> Session::export_to(
    const std::string& exporter_id, const std::filesystem::path& directory, const nlohmann::json& settings) const {
  // The lens maps need the lens, not a solve (unless the lens changes from frame to frame).
  if (project_.poses.empty() && exporter_id != "lens") {
    return Error{"nothing is solved yet"};
  }
  ExporterRegistry registry;
  if (auto s = register_basic_exporters(registry); !s.ok()) {
    return s.error();
  }
  if (auto s = register_usd_exporter(registry); !s.ok()) {
    return s.error();
  }
  if (auto s = register_alembic_exporter(registry); !s.ok()) {
    return s.error();
  }
  if (auto s = register_nuke_exporter(registry); !s.ok()) {
    return s.error();
  }
  if (auto s = register_lens_exporter(registry); !s.ok()) {
    return s.error();
  }
  if (auto s = register_dcc_exporters(registry); !s.ok()) {
    return s.error();
  }
  if (auto s = register_colmap_exporter(registry); !s.ok()) {
    return s.error();
  }
  // The world here is Z up; the exporters (and the packages they write for) take a Y-up world, so they are handed
  // a copy turned a quarter circle about X: (x, y, z) becomes (x, z, -y), ground still at the bottom.
  // settings["up_axis"] = "z" hands them the Z-up world as it is (for a package that is Z up, such as Blender).
  nlohmann::json passed = settings.is_object() ? settings : nlohmann::json::object();
  const bool keep_z_up = passed.value("up_axis", std::string("y")) == "z";
  passed.erase("up_axis");
  // First the scene's own up (Flip, Up menu, ground alignment, or the cameras) is made +Z: a world that was turned
  // without being levelled, or that was aligned under the old +Y-up convention, goes out the right way up. A world
  // whose up is +Z already is not touched by this step.
  Project y_up = project_;
  Similarity level;
  level.rotation = rotation_to_z(up_direction());
  if (!keep_z_up) {
    level.rotation = Eigen::AngleAxisd(-0.5 * std::numbers::pi, Vec3::UnitX()).toRotationMatrix() * level.rotation;
  }
  if (!level.rotation.isIdentity(1e-15)) {
    apply_alignment(y_up, level);
  }
  // The ground and the proxies go with the camera (settings "geometry": false leaves them out, "ground": false
  // the ground only; "ground_scale" and "ground_lines" size it as the 3D view's Ground menu does).
  const bool with_geometry = passed.value("geometry", true);
  const bool with_ground = passed.value("ground", true);
  const double ground_scale = passed.value("ground_scale", 1.0);
  const int ground_lines = passed.value("ground_lines", 0);
  // "name": what every file of the export is called (astro_v004.nk, astro_v004_undistort.exr); left out, the fixed
  // names. Only letters, digits, '.', '-' and '_' are kept, so it is always a plain file name.
  std::string file_stem;
  if (passed.contains("name") && passed["name"].is_string()) {
    for (const char ch : passed["name"].get<std::string>()) {
      const bool plain = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') || ch == '.' ||
                         ch == '-' || ch == '_';
      file_stem += plain ? ch : '_';
    }
    while (!file_stem.empty() && file_stem.front() == '.') {
      file_stem.erase(file_stem.begin());  // never a hidden file, never ".."
    }
  }
  for (const char* key : {"geometry", "ground", "ground_scale", "ground_lines", "name"}) {
    passed.erase(key);
  }
  // A squeezed (anamorphic) plate is exported desqueezed unless settings["desqueeze"] is false: the image is taken as
  // stretched horizontally by the squeeze, so the picture is square-pixel (width times the squeeze, same height), the
  // camera is the spherical equivalent (fx = fy), tracks and lens maps are in that stretched picture. Poses and points
  // do not change; every exporter then works as for any square plate. The report says it was done.
  const double squeeze_ratio = camera_pixel_aspect(project_.camera);
  const bool desqueeze = passed.value("desqueeze", true);
  passed.erase("desqueeze");
  double applied_squeeze = 1.0;
  if (desqueeze && std::abs(squeeze_ratio - 1.0) > 1e-9) {
    applied_squeeze = squeeze_ratio;
    y_up.camera.image_width = static_cast<int>(std::lround(static_cast<double>(project_.camera.image_width) * squeeze_ratio));
    y_up.camera.fx = project_.camera.fx * squeeze_ratio;  // equals fy for a squeeze that was solved as fy / fx
    y_up.camera.cx = project_.camera.cx * squeeze_ratio;
    set_camera_pixel_aspect(y_up.camera, 1.0);
    for (Track& t : y_up.tracks) {
      for (Observation& o : t.observations) {
        o.uv.x() *= squeeze_ratio;
      }
    }
  }
  // "frame_offset": the numbers the files carry are the plate's plus this (a shot that starts at 1001 in the comp,
  // and 0 here). The "frames" range is in the plate's own numbers, so it moves with them.
  if (passed.contains("frame_offset")) {
    const int offset = passed.value("frame_offset", 0);
    passed.erase("frame_offset");
    if (offset != 0) {
      for (FramePose& p : y_up.poses) {
        p.frame += offset;
      }
      for (Track& t : y_up.tracks) {
        for (Observation& o : t.observations) {
          o.frame += offset;
        }
      }
      if (passed.contains("frames") && passed["frames"].is_array() && passed["frames"].size() == 2 &&
          passed["frames"][0].is_number_integer() && passed["frames"][1].is_number_integer()) {
        passed["frames"] = {passed["frames"][0].get<int>() + offset, passed["frames"][1].get<int>() + offset};
      }
    }
  }
  ExportInput input;
  input.project = &y_up;
  input.up_axis = keep_z_up ? 'z' : 'y';
  input.file_stem = file_stem;
  // A zoom (or focus breathing): the focal length of every frame, in the exported frame numbers and picture.
  if (ZoomCurve zoom = zoom_curve(); !zoom.frames.empty()) {
    const int offset = y_up.poses.empty() || project_.poses.empty()
                           ? 0
                           : y_up.poses.front().frame - project_.poses.front().frame;
    for (std::size_t i = 0; i < zoom.frames.size(); ++i) {
      zoom.frames[i] += offset;
      zoom.focal[i] *= applied_squeeze;  // fx of the stretched picture
    }
    input.zoom = std::move(zoom);
  }
  if (with_geometry) {
    input.geometry = export_geometry(level.rotation, with_ground, ground_scale, ground_lines);
  }
  // The solved moving objects (hard surfaces in object groups) go with the camera, turned and renumbered as it is.
  {
    const int offset = y_up.poses.empty() || project_.poses.empty()
                           ? 0
                           : y_up.poses.front().frame - project_.poses.front().frame;
    std::set<std::string> names;
    for (const ObjectSolution& o : object_solutions()) {
      ExportMovingObject m;
      for (const char ch : o.name) {
        const bool plain = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') || ch == '_';
        m.name += plain ? ch : '_';
      }
      if (m.name.empty()) {
        m.name = "object";
      }
      const std::string base = m.name;
      for (int n = 2; names.contains(m.name); ++n) {
        m.name = base + "_" + std::to_string(n);
      }
      names.insert(m.name);
      for (const ObjectMotionFrame& f : o.motion) {
        Eigen::Matrix4d w = Eigen::Matrix4d::Identity();
        w.topLeftCorner<3, 3>() = level.rotation * f.world_from_object.rotationMatrix();
        w.topRightCorner<3, 1>() = level.rotation * f.world_from_object.translation();
        m.world_from_object[f.frame + offset] = w;
      }
      for (const PointEntry& p : o.points) {
        m.points.emplace_back(p.track_id, p.position);
      }
      if (!m.world_from_object.empty()) {
        input.moving_objects.push_back(std::move(m));
      }
    }
  }
  if (const auto against = up_against_cameras_degrees(); against.has_value() && *against > 90.0) {
    input.notes.push_back("The chosen up points " + std::to_string(static_cast<int>(std::lround(*against))) +
                          " degrees away from the way the camera is held, so the camera comes out upside down. If the "
                          "shot was not filmed upside down, set up again (QC > Up > Up from the cameras) and export again.");
  }
  if (applied_squeeze != 1.0) {
    input.notes.push_back("This plate is anamorphic (squeeze " + std::to_string(applied_squeeze) +
                          "x) and was exported desqueezed: every pixel value in these files is for the plate stretched "
                          "horizontally to " + std::to_string(y_up.camera.image_width) + " x " +
                          std::to_string(y_up.camera.image_height) +
                          " with square pixels. Desqueeze the plate to that size (a Reformat in Nuke) before using the "
                          "camera, the tracks or the lens maps. The focal length is the vertical (nominal) one and the "
                          "horizontal aperture is the sensor width times the squeeze.");
  }
  if (const auto lens = active_lens(project_)) {
    input.lens = lens->model;
    input.lens_params = lens->params;
    // Only a given lens is not an estimate; a fit or a profile adjusted on this shot stays flagged.
    input.lens_provenance = project_.lens.value_or(ProjectLens{}).source == ParamSource::kKnown
                                ? Provenance::kMeasured
                                : Provenance::kEstimated;
  }
  FilmbackHints hints;
  hints.image_width = y_up.camera.image_width;  // the picture as exported (stretched, for a squeezed plate)
  hints.image_height = y_up.camera.image_height;
  auto candidates = candidate_filmbacks(hints);
  if (candidates.ok() && !candidates.value().empty()) {
    input.filmback = candidates.value().front().filmback;  // a guess from the image shape: flagged estimated
  }
  // The sensor the user entered is used as given, never a guess. For a desqueezed export the entered sensor is the
  // gate the plate was recorded on, and the spherical-equivalent camera sees it stretched by the squeeze: the
  // horizontal aperture is the sensor width times the squeeze, the vertical one is unchanged.
  if (const CameraEntry entry = camera_entry(); entry.sensor_width_mm > 0.0) {
    const double aspect = y_up.camera.image_height > 0
                              ? static_cast<double>(y_up.camera.image_width) / y_up.camera.image_height
                              : 1.0;
    const double width_mm = entry.sensor_width_mm * applied_squeeze;
    input.filmback = Filmback::user(width_mm, entry.sensor_height_mm > 0.0 ? entry.sensor_height_mm : width_mm / aspect);
  }
  // Renders from a 3D package are made undistorted with overscan, and the lens is put back in compositing with the
  // redistort STMap. The overscan is settings["overscan"] when given (the Export tab's), else the project's
  // (Distortion page). Two ways to render it, so with a lens solved a 3D package gets two cameras:
  //  - the plate camera (the files as named), for renderers that put the overscan in the EXR data window around the
  //    plate-sized display window (the preferred way);
  //  - the overscan camera (the files named _overscan), the same lens (focal length in pixels) seeing the wider frame:
  //    image and film back grown by the margins, centre moved by the left and top ones, for renderers that can only
  //    render the overscan as a bigger image.
  // The Nuke scripts build their render camera from the overscan themselves. Every camera export gets a setup sheet
  // (settings["setup_sheet"] false leaves it out) with the values filled in.
  const bool nuke_or_lens = exporter_id == "nuke" || exporter_id == "nuke15" || exporter_id == "lens";
  const bool package_camera = exporter_id == "usd" || exporter_id == "alembic" || exporter_id == "maya" ||
                              exporter_id == "houdini" || exporter_id == "blender";
  input.setup_sheet = passed.value("setup_sheet", true);
  passed.erase("setup_sheet");
  if (input.lens) {
    Overscan fallback = undistort_overscan();  // the plate's pixels; a desqueezed export is wider by the squeeze
    fallback.left = static_cast<int>(std::lround(fallback.left * applied_squeeze));
    fallback.right = static_cast<int>(std::lround(fallback.right * applied_squeeze));
    const auto margins = overscan_setting(passed, y_up.camera.image_width, y_up.camera.image_height, fallback);
    if (!margins.ok()) {
      return margins.error();
    }
    input.overscan = margins.value();
  }
  if (!nuke_or_lens) {
    passed.erase("overscan");  // used up here: the other exporters do not take it
  }
  // COLMAP "masks": true writes masks/<image name>.png beside the model from the exclusion matte (black where
  // something moves in front of the scene, which COLMAP then ignores).
  const bool colmap_masks = exporter_id == "colmap" && passed.value("masks", false);
  passed.erase("masks");
  if (colmap_masks && matte_.empty()) {
    return Error{"COLMAP masks come from the exclusion matte, and none is loaded (Track > Exclusion Matte)"};
  }
  if (colmap_masks && std::abs(applied_squeeze - 1.0) > 1e-9) {
    return Error{"COLMAP masks are not made for a desqueezed export yet; export with \"desqueeze\": false"};
  }
  std::vector<std::filesystem::path> written;
  if (input.lens && package_camera && !input.overscan.none()) {
    const Overscan& o = input.overscan;
    const int plate_w = y_up.camera.image_width;
    const int plate_h = y_up.camera.image_height;
    Project grown = y_up;
    grown.camera.image_width = plate_w + o.left + o.right;
    grown.camera.image_height = plate_h + o.top + o.bottom;
    grown.camera.cx += o.left;
    grown.camera.cy += o.top;
    ExportInput wide = input;
    wide.project = &grown;
    wide.setup_sheet = false;  // the plate camera's sheet covers both
    wide.file_stem = (input.file_stem.empty() ? std::string("camera") : input.file_stem) + "_overscan";
    wide.filmback = input.filmback.resized(input.filmback.width_mm() * grown.camera.image_width / plate_w,
                                           input.filmback.height_mm() * grown.camera.image_height / plate_h);
    const std::string margins_text = std::to_string(o.left) + " px left, " + std::to_string(o.top) + " top, " +
                                     std::to_string(o.right) + " right, " + std::to_string(o.bottom) + " bottom";
    wide.notes.push_back("OVERSCAN CAMERA: the plate camera grown to " + std::to_string(grown.camera.image_width) +
                         " x " + std::to_string(grown.camera.image_height) + " (" + margins_text +
                         "), no lens distortion. Render at that size where the renderer cannot put the overscan in "
                         "the EXR data window, then redistort with the redistort STMap.");
    auto wide_outcome = run_export(registry, exporter_id, wide, passed, directory);
    if (!wide_outcome.ok()) {
      return wide_outcome.error();
    }
    for (const auto& f : wide_outcome.value().files) {
      input.overscan_camera_files.push_back(f.filename().string());
    }
    written = wide_outcome.value().files;
    input.notes.push_back("PLATE CAMERA: " + std::to_string(plate_w) + " x " + std::to_string(plate_h) +
                          ", no lens distortion. Render undistorted with the overscan (" + margins_text +
                          ") in the EXR data window, then redistort with the redistort STMap. The _overscan files "
                          "hold the camera grown to the overscan, for renderers without a data window.");
  }
  auto outcome = run_export(registry, exporter_id, input, passed, directory);
  if (!outcome.ok()) {
    return outcome.error();
  }
  written.insert(written.begin(), outcome.value().files.begin(), outcome.value().files.end());
  if (colmap_masks) {
    const int frame_shift = y_up.poses.empty() || project_.poses.empty()
                                ? 0
                                : y_up.poses.front().frame - project_.poses.front().frame;
    const std::string pattern = passed.value("image_pattern", std::string("frame.####.png"));
    const int w = project_.camera.image_width;
    const int h = project_.camera.image_height;
    const auto lens = input.lens ? active_lens(project_) : std::nullopt;
    for (const FramePose& pose : project_.poses) {
      const int exported = pose.frame + frame_shift;
      if (passed.contains("frames") && passed["frames"].is_array() && passed["frames"].size() == 2 &&
          (exported < passed["frames"][0].get<int>() || exported > passed["frames"][1].get<int>())) {
        continue;
      }
      // White keeps, black is ignored: the matte's inverse, sampled from its reduced copy.
      ImageFrame mask;
      mask.width = w;
      mask.height = h;
      mask.rgba.assign(static_cast<std::size_t>(w) * h * 4, 1.0F);
      for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
          if (matte_covers(matte_, pose.frame, Vec2(x, y), w, h)) {
            float* px = mask.rgba.data() + (static_cast<std::size_t>(y) * w + x) * 4;
            px[0] = px[1] = px[2] = 0.0F;
          }
        }
      }
      if (lens) {
        // The model describes the undistorted, overscanned plate: the mask goes the same way.
        LensWarp warp;
        warp.model = lens->model.get();
        warp.params = lens->params;
        warp.kind = StmapKind::kUndistort;
        warp.source = camera_intrinsics(project_);
        warp.output = warp.source;
        warp.overscan = input.overscan;
        auto warped = warp_with_lens(mask, warp);
        if (!warped.ok()) {
          return warped.error();
        }
        mask = std::move(warped.value());
        for (std::size_t i = 0; i < mask.rgba.size(); i += 4) {
          const float v = mask.rgba[i] >= 0.5F ? 1.0F : 0.0F;  // no grey edges: a pixel is kept or not
          mask.rgba[i] = mask.rgba[i + 1] = mask.rgba[i + 2] = v;
          mask.rgba[i + 3] = 1.0F;
        }
      }
      const std::filesystem::path file = directory / "masks" / (colmap_image_name(pattern, exported) + ".png");
      std::error_code ec;
      std::filesystem::create_directories(file.parent_path(), ec);
      if (const Status done = write_tagged_image(file, mask); !done.ok()) {
        return done.error();
      }
      written.push_back(file);
    }
  }
  return written;
}

}  // namespace librecam

namespace librecam {

void Session::set_focal_plane(const FocalPlaneInput& in) {
  project_.extra["focal_plane"] = {{"frame", in.frame}, {"x0", in.x0}, {"y0", in.y0},
                                   {"x1", in.x1},       {"y1", in.y1}, {"focus_distance_m", in.focus_distance_m},
                                   {"tolerance", in.tolerance}};
  edited_ = true;
}

void Session::clear_focal_plane() {
  if (project_.extra.erase("focal_plane") > 0) {
    edited_ = true;
  }
}

void Session::set_depth_cue_in_solve(bool on) {
  const bool was = depth_cue_in_solve();
  if (on) {
    project_.extra["depth_cue_in_solve"] = true;
  } else {
    project_.extra.erase("depth_cue_in_solve");
  }
  (void)was;  // a choice for the next solve or refine: the solve that exists stays current
}

bool Session::depth_cue_in_solve() const {
  const auto it = project_.extra.find("depth_cue_in_solve");
  return it != project_.extra.end() && it->is_boolean() && it->get<bool>();
}

std::optional<FocalPlaneInput> Session::focal_plane() const {
  const auto it = project_.extra.find("focal_plane");
  if (it == project_.extra.end() || !it->is_object()) {
    return std::nullopt;
  }
  try {
    FocalPlaneInput in;
    in.frame = it->at("frame").get<int>();
    in.x0 = it->at("x0").get<double>();
    in.y0 = it->at("y0").get<double>();
    in.x1 = it->at("x1").get<double>();
    in.y1 = it->at("y1").get<double>();
    in.focus_distance_m = it->at("focus_distance_m").get<double>();
    in.tolerance = it->value("tolerance", 0.05);
    return in;
  } catch (const nlohmann::json::exception&) {
    return std::nullopt;
  }
}

ScaleReport Session::scale_report() const {
  std::vector<KnownDistance> distances;
  std::vector<SurveyPoint> survey;
  try {
    for (const nlohmann::json& d : constraints().value("distances", nlohmann::json::array())) {
      distances.push_back({d.at("a").get<int>(), d.at("b").get<int>(), d.at("distance").get<double>(),
                           d.value("sigma", 0.01)});
    }
    for (const nlohmann::json& entry : survey_points()) {
      if (!entry.is_object() || !entry.contains("track_id") || !entry.contains("position") ||
          !entry.at("position").is_array() || entry.at("position").size() != 3) {
        continue;
      }
      SurveyPoint s;
      s.track_id = entry.at("track_id").get<int>();
      s.position = Vec3(entry.at("position")[0].get<double>(), entry.at("position")[1].get<double>(),
                        entry.at("position")[2].get<double>());
      s.sigma = entry.value("sigma", 0.01);
      survey.push_back(s);
    }
  } catch (const nlohmann::json::exception&) {
    distances.clear();  // unreadable saved facts: report the source as unavailable rather than guess
    survey.clear();
  }
  std::vector<ScaleEstimate> sources;
  sources.push_back(scale_from_distances(project_, distances, survey));
  if (const auto focal = focal_plane()) {
    sources.push_back(scale_from_focal_plane(project_, *focal));
  } else {
    ScaleEstimate none;
    none.kind = ScaleSourceKind::kFocalPlane;
    none.unavailable_reason = "no focus distance and in-focus region were given";
    sources.push_back(none);
  }
  if (depth_ != nullptr) {
    const auto aligned = align_depth_pass();
    if (aligned.ok()) {
      sources.push_back(scale_from_depth_pass(aligned.value()));
    } else {
      ScaleEstimate none;
      none.kind = ScaleSourceKind::kDepthPass;
      none.unavailable_reason = aligned.error().message;
      sources.push_back(none);
    }
  } else {
    ScaleEstimate none;
    none.kind = ScaleSourceKind::kDepthPass;
    none.unavailable_reason = "no depth pass is loaded";
    sources.push_back(none);
  }
  sources.push_back(scale_inferred_unavailable());
  return compare_scale_sources(std::move(sources));
}

}  // namespace librecam
