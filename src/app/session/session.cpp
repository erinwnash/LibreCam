#include "session/session.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <optional>
#include <set>
#include <utility>

#include "librecam/bad_tracks.hpp"
#include "librecam/export/alembic.hpp"
#include "librecam/export/basic.hpp"
#include "librecam/export/dcc.hpp"
#include "librecam/export/exporter.hpp"
#include "librecam/export/nuke.hpp"
#include "librecam/export/usd.hpp"
#include "librecam/filmback.hpp"
#include "librecam/lens_inverse.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/lens_stage.hpp"
#include "librecam/lens_warp.hpp"
#include "librecam/track/driver.hpp"
#include "librecam/track/modes.hpp"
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

Status Session::open_sequence(const std::filesystem::path& spec,
                              std::optional<std::pair<int, int>> frame_range) {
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
  // No focal length is known: a moderate lens is assumed and carried as an estimate.
  fresh.camera.fx = std::max(first.value()->width, first.value()->height);
  fresh.camera.fy = fresh.camera.fx;
  fresh.camera.cx = 0.5 * (first.value()->width - 1.0);
  fresh.camera.cy = 0.5 * (first.value()->height - 1.0);
  fresh.camera.source = ParamSource::kEstimated;
  source_ = std::move(opened.value());
  project_ = std::move(fresh);
  health_.reset();
  gray_.clear();
  undo_.clear();
  track_range_.reset();  // a work range and a region belonged to the sequence that was open
  region_outline_.clear();
  edited_ = false;
  return ok_status();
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
  return source_->frame(frame);
}

Status Session::load_gray(int first, int last, const Progress& progress, double from, double to,
                          const std::atomic<bool>* cancel) {
  // About a gigabyte of read frames is kept for the next track or retrack; past that the frames
  // outside the wanted range are let go first.
  constexpr std::size_t kBudgetFloats = std::size_t{256} * 1024 * 1024;
  if (gray_.size() < static_cast<std::size_t>(last) + 1) {
    gray_.resize(static_cast<std::size_t>(last) + 1);
  }
  std::size_t held = 0;
  for (const track::GrayImage& g : gray_) {
    held += g.pixels.size();
  }
  const std::size_t per_frame = static_cast<std::size_t>(project_.camera.image_width) *
                                static_cast<std::size_t>(project_.camera.image_height);
  const std::size_t wanted = per_frame * static_cast<std::size_t>(std::max(last - first + 1, 0));
  for (int f = 0; held + wanted > kBudgetFloats && f < static_cast<int>(gray_.size()); ++f) {
    if ((f < first || f > last) && !gray_[static_cast<std::size_t>(f)].pixels.empty()) {
      held -= gray_[static_cast<std::size_t>(f)].pixels.size();
      gray_[static_cast<std::size_t>(f)] = track::GrayImage();
    }
  }
  for (int f = first; f <= last; ++f) {
    if (cancel != nullptr && cancel->load()) {
      return cancelled_error();
    }
    if (source_->has_frame(f) && gray_[static_cast<std::size_t>(f)].pixels.empty()) {
      auto image = source_->frame(f);
      if (!image.ok()) {
        return image.error();
      }
      if (image.value()->width != project_.camera.image_width ||
          image.value()->height != project_.camera.image_height) {
        return Error{"frame " + std::to_string(f) + " differs in size from the first frame"};
      }
      if (proxy_maker_.has_value()) {
        track::GrayImage seen(image.value()->width, image.value()->height);
        seen.pixels = proxy_maker_->make(*image.value()).pixels;
        gray_[static_cast<std::size_t>(f)] = std::move(seen);
      } else {
        gray_[static_cast<std::size_t>(f)] = to_gray(*image.value());
      }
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
  return ok_status();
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
  gray_.clear();  // what was read looked different; it is read again as needed
  return ok_status();
}

void Session::set_autotrack_region(std::vector<Vec2> outline) {
  region_outline_ = outline.size() >= 3 ? std::move(outline) : std::vector<Vec2>();
}

Result<TrackSummary> Session::track(const track::AutotrackSettings& settings, unsigned seed,
                                    const Progress& progress, const std::atomic<bool>* cancel) {
  if (!source_) {
    return no_sequence();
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
  options.regions.push_back(region);
  options.seed = seed;
  options.cancel = cancel;
  for (const Track& track : project_.tracks) {
    options.first_id = std::max(options.first_id, track.id + 1);
  }
  options.progress = [&](int frame, int frame_count, int) {
    if (progress) {
      progress("tracking", 0.3 + 0.7 * (frame + 1.0) / std::max(frame_count, 1));
    }
  };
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
  std::sort(project_.tracks.begin(), project_.tracks.end(),
            [](const Track& a, const Track& b) { return a.id < b.id; });
  project_.trackers = std::move(report.trackers);
  // A new track set makes any earlier solve stale.
  project_.poses.clear();
  project_.points.clear();
  health_.reset();
  edited_ = false;
  undo_.clear();
  return TrackSummary{static_cast<int>(project_.tracks.size()), report.discarded_short};
}

Result<SolveReport> Session::solve(const PipelineOptions& options, bool fit_lens) {
  if (!source_) {
    return no_sequence();
  }
  if (project_.tracks.empty()) {
    return Error{"nothing is tracked yet"};
  }
  // Tracks the user weighted 0 stay in the project but take no part in the solve.
  Project input = project_;
  std::vector<Track> left_out;
  for (auto it = input.tracks.begin(); it != input.tracks.end();) {
    if (it->weight <= 0.0) {
      left_out.push_back(std::move(*it));
      it = input.tracks.erase(it);
    } else {
      ++it;
    }
  }
  if (input.tracks.empty()) {
    return Error{"every track is switched off (weight 0)"};
  }
  auto solved = solve_pipeline(input, options);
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
    LensStageOptions stage;
    stage.solver.cancel = options.cancel;
    auto lens = calibrate_lens(working, stage);
    if (!lens.ok() && is_cancelled(lens.error())) {
      return lens.error();
    }
    if (!lens.ok()) {
      report.notes.push_back("lens fit skipped: " + lens.error().message);
    } else if (lens.value().applied) {
      report.rms_px = lens.value().rms_px;
      working = std::move(lens.value().project);
      report.lens = lens.value().chosen;
      report.notes.push_back("lens distortion estimated (" + lens.value().chosen +
                             "); it is a fit from the tracks, not a measurement");
    } else {
      report.notes.push_back("no lens distortion needed to explain the tracks");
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
  for (Track& t : left_out) {
    working.tracks.push_back(std::move(t));
  }
  std::sort(working.tracks.begin(), working.tracks.end(),
            [](const Track& a, const Track& b) { return a.id < b.id; });
  project_ = std::move(working);
  health_ = std::move(working_health);
  edited_ = false;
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
  int id = 1;
  for (const Tracker& t : project_.trackers) {
    id = std::max(id, t.id + 1);
  }
  for (const Track& t : project_.tracks) {
    id = std::max(id, t.id + 1);
  }
  Tracker tracker;
  tracker.id = id;
  tracker.name = "manual " + std::to_string(id);
  tracker.set_start(frame, Vec2(x, y));
  project_.trackers.push_back(std::move(tracker));
  return id;
}

Status Session::remove_tracker(int id) {
  const auto has_id = [&](const auto& item) { return item.id == id; };
  const std::size_t before = project_.trackers.size() + project_.tracks.size();
  std::erase_if(project_.trackers, has_id);
  std::erase_if(project_.tracks, has_id);
  std::erase_if(project_.points, [&](const PointEntry& p) { return p.track_id == id; });
  std::erase_if(undo_, [&](const Undo& u) { return u.id == id; });
  if (project_.trackers.size() + project_.tracks.size() == before) {
    return Error{"no tracker " + std::to_string(id)};
  }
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
            ++row.invalid;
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

void Session::remember(int id) {
  Undo u;
  u.id = id;
  if (const Tracker* t = tracker(id)) {
    u.before = *t;
  }
  undo_.push_back(std::move(u));
  constexpr std::size_t kUndoDepth = 200;
  if (undo_.size() > kUndoDepth) {
    undo_.erase(undo_.begin());
  }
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
  const bool existed = tracker(id) != nullptr;
  if (!existed && ensure_tracker(id) == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  Tracker* t = ensure_tracker(id);
  // Undo returns to the state before: the tracker as it was, or none when it was made for this
  // edit.
  Undo u;
  u.id = id;
  if (existed) {
    u.before = *t;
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
  undo_.push_back(std::move(u));
  refresh_track(*t);
  edited_ = true;
  return ok_status();
}

Status Session::clear_tracker_key(int id, int frame) {
  Tracker* t = ensure_tracker(id);
  if (t == nullptr) {
    return Error{"no tracker " + std::to_string(id)};
  }
  const Tracker before = *t;
  if (!t->remove_key(frame)) {
    return Error{"frame " + std::to_string(frame) + " holds no key of tracker " +
                 std::to_string(id)};
  }
  Undo u;
  u.id = id;
  u.before = before;
  undo_.push_back(std::move(u));
  refresh_track(*t);
  edited_ = true;
  return ok_status();
}

bool Session::undo_edit() {
  if (undo_.empty()) {
    return false;
  }
  Undo u = std::move(undo_.back());
  undo_.pop_back();
  if (u.before) {
    for (Tracker& t : project_.trackers) {
      if (t.id == u.id) {
        t = *u.before;
        refresh_track(t);
        edited_ = true;
        return true;
      }
    }
    project_.trackers.push_back(*u.before);
    refresh_track(project_.trackers.back());
  } else {
    std::erase_if(project_.trackers, [&](const Tracker& t) { return t.id == u.id; });
  }
  edited_ = true;
  return true;
}

Result<int> Session::retrack(int id, const Progress& progress, const std::atomic<bool>* cancel) {
  if (!source_) {
    return no_sequence();
  }
  Tracker* found = ensure_tracker(id);
  if (found == nullptr || found->samples().empty()) {
    return Error{"no tracker " + std::to_string(id)};
  }
  // Work on a copy and commit at the end, so a cancel or a failure leaves the tracker as it was.
  Tracker work = *found;
  const int first = work.samples().begin()->first;
  const int last = work.samples().rbegin()->second.state == TrackerState::kEnd
                       ? work.samples().rbegin()->first
                       : source_->last_frame();
  if (auto read = load_gray(first, last, progress, 0.0, 0.9, cancel); !read.ok()) {
    return read.error();
  }
  if (cancel != nullptr && cancel->load()) {
    return cancelled_error();
  }
  auto run = track::run_tracker(work, gray_);
  if (!run.ok()) {
    return run.error();
  }
  Undo u;
  u.id = id;
  u.before = *found;
  undo_.push_back(std::move(u));
  *found = std::move(work);
  refresh_track(*found);
  edited_ = true;
  if (progress) {
    progress("tracking", 1.0);
  }
  return run.value().tracked;
}

Status Session::set_track_weight(int id, double weight) {
  if (!(weight >= 0.0) || !std::isfinite(weight)) {
    return Error{"a weight is 0 or more"};
  }
  for (Track& t : project_.tracks) {
    if (t.id == id) {
      t.weight = weight;
      edited_ = true;
      return ok_status();
    }
  }
  return Error{"no track " + std::to_string(id)};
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
  if (t->pattern.half_width == pattern.half_width && t->pattern.half_height == pattern.half_height &&
      t->search.half_width == search.half_width && t->search.half_height == search.half_height) {
    return ok_status();  // nothing changed: no undo step
  }
  remember(id);
  t->pattern = pattern;
  t->search = search;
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
  for (const Track& track : project_.tracks) {
    for (const Observation& o : track.observations) {
      if (o.frame == frame) {
        out.push_back(Marker{track.id, o.uv.x(), o.uv.y(), with_point.contains(track.id)});
        break;
      }
    }
  }
  // A tracker placed by hand shows from the moment it exists, before any tracking.
  for (const Tracker& tracker : project_.trackers) {
    const bool shown = std::any_of(out.begin(), out.end(),
                                   [&](const Marker& m) { return m.track_id == tracker.id; });
    const auto sample = shown ? std::nullopt : tracker.sample(frame);
    if (sample.has_value()) {
      out.push_back(Marker{tracker.id, sample->position.x(), sample->position.y(), false,
                           sample->state == TrackerState::kInvalid});
    }
  }
  return out;
}

Status Session::save(const std::filesystem::path& path) const {
  return save_project(path, project_);
}

Status Session::load(const std::filesystem::path& path) {
  auto loaded = load_project(path);
  if (!loaded.ok()) {
    return loaded.error();
  }
  project_ = std::move(loaded.value());
  health_.reset();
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
  auto made = make_lens_model(project.lens->model);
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

Result<std::shared_ptr<const ImageFrame>> Session::frame_view(int frame_number,
                                                              bool undistorted) const {
  auto original = frame(frame_number);
  const auto lens = active_lens(project_);
  if (!original.ok() || !undistorted || !lens) {
    return original;
  }
  LensWarp warp;
  warp.model = lens->model.get();
  warp.params = lens->params;
  warp.kind = StmapKind::kUndistort;
  warp.source = camera_intrinsics(project_);
  warp.output = warp.source;
  auto warped = warp_with_lens(*original.value(), warp);
  if (!warped.ok()) {
    return warped.error();
  }
  return std::shared_ptr<const ImageFrame>(
      std::make_shared<const ImageFrame>(std::move(warped.value())));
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

Result<ImageFrame> Session::redistort(const ImageFrame& render) const {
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
                                             const std::atomic<bool>* cancel) const {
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
    auto view = frame_view(f, true);
    if (!view.ok()) {
      return view.error();
    }
    if (auto status = write_image(directory / exr_name_of(source_->path_of(f)), *view.value());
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

Result<int> Session::write_redistorted(const std::filesystem::path& render_spec,
                                       const std::filesystem::path& directory,
                                       const Progress& progress,
                                       const std::atomic<bool>* cancel) const {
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
    if (image.value()->width != project_.camera.image_width ||
        image.value()->height != project_.camera.image_height) {
      return Error{"frame " + std::to_string(f) + " of the render is " +
                   std::to_string(image.value()->width) + " x " +
                   std::to_string(image.value()->height) + " but the plate is " +
                   std::to_string(project_.camera.image_width) + " x " +
                   std::to_string(project_.camera.image_height) +
                   "; render at the plate's size so the lens lines up"};
    }
    auto warped = redistort(*image.value());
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
  }
  return out;
}

std::vector<std::string> Session::exporter_ids() {
  ExporterRegistry registry;
  (void)register_basic_exporters(registry);
  (void)register_dcc_exporters(registry);
  (void)register_usd_exporter(registry);
  (void)register_alembic_exporter(registry);
  (void)register_nuke_exporter(registry);
  return registry.ids();
}

Result<std::vector<std::filesystem::path>> Session::export_to(
    const std::string& exporter_id, const std::filesystem::path& directory) const {
  if (project_.poses.empty()) {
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
  if (auto s = register_dcc_exporters(registry); !s.ok()) {
    return s.error();
  }
  ExportInput input;
  input.project = &project_;
  if (const auto lens = active_lens(project_)) {
    input.lens = lens->model;
    input.lens_params = lens->params;
    // Only a given lens is not an estimate; a fit or a profile adjusted on this shot stays flagged.
    input.lens_provenance = project_.lens.value_or(ProjectLens{}).source == ParamSource::kKnown
                                ? Provenance::kMeasured
                                : Provenance::kEstimated;
  }
  FilmbackHints hints;
  hints.image_width = project_.camera.image_width;
  hints.image_height = project_.camera.image_height;
  auto candidates = candidate_filmbacks(hints);
  if (candidates.ok() && !candidates.value().empty()) {
    input.filmback = candidates.value().front().filmback;
  }
  auto outcome = run_export(registry, exporter_id, input, nlohmann::json::object(), directory);
  if (!outcome.ok()) {
    return outcome.error();
  }
  return outcome.value().files;
}

}  // namespace librecam
