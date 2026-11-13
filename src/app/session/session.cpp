#include "session/session.hpp"

#include <algorithm>
#include <cstddef>
#include <optional>
#include <set>
#include <utility>

#include "librecam/lens_stage.hpp"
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

Status Session::open_sequence(const std::filesystem::path& spec) {
  auto opened = open_image_source(spec);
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
  return ok_status();
}

bool Session::has_sequence() const noexcept {
  return source_ != nullptr;
}

int Session::first_frame() const {
  return source_ ? source_->first_frame() : 0;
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

Result<TrackSummary> Session::track(const track::AutotrackSettings& settings, unsigned seed,
                                    const Progress& progress) {
  if (!source_) {
    return no_sequence();
  }
  const int first = source_->first_frame();
  const int last = source_->last_frame();
  std::vector<track::GrayImage> frames(static_cast<std::size_t>(last) + 1);
  for (int f = first; f <= last; ++f) {
    if (!source_->has_frame(f)) {
      continue;
    }
    auto image = source_->frame(f);
    if (!image.ok()) {
      return image.error();
    }
    if (image.value()->width != project_.camera.image_width ||
        image.value()->height != project_.camera.image_height) {
      return Error{"frame " + std::to_string(f) + " differs in size from the first frame"};
    }
    frames[static_cast<std::size_t>(f)] = to_gray(*image.value());
    if (progress) {
      progress("reading", 0.3 * (f - first + 1.0) / (last - first + 1.0));
    }
  }

  track::AutotrackOptions options;
  track::AutotrackRegion region;
  region.settings = settings;
  options.regions.push_back(region);
  options.seed = seed;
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
  std::erase_if(project_.tracks, [&](const Track& t) { return ids.contains(t.id); });
  for (const Tracker& tracker : report.trackers) {
    Track track = to_track(tracker);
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
  return TrackSummary{static_cast<int>(project_.tracks.size()), report.discarded_short};
}

Result<SolveReport> Session::solve(const PipelineOptions& options, bool fit_lens) {
  if (!source_) {
    return no_sequence();
  }
  if (project_.tracks.empty()) {
    return Error{"nothing is tracked yet"};
  }
  auto solved = solve_pipeline(project_, options);
  if (!solved.ok()) {
    return solved.error();
  }
  const HealthReport& health = solved.value().health;
  SolveReport report{health.frames, health.registered_frames, health.points, health.rms_px,
                     health.notes};
  project_ = std::move(solved.value().project);
  health_ = solved.value().health;
  if (fit_lens) {
    auto lens = calibrate_lens(project_);
    if (!lens.ok()) {
      report.notes.push_back("lens fit skipped: " + lens.error().message);
    } else if (lens.value().applied) {
      report.rms_px = lens.value().rms_px;
      project_ = std::move(lens.value().project);
      report.lens = lens.value().chosen;
      report.notes.push_back("lens distortion estimated (" + lens.value().chosen +
                             "); it is a fit from the tracks, not a measurement");
    } else {
      report.notes.push_back("no lens distortion needed to explain the tracks");
    }
  }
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
  if (project_.trackers.size() + project_.tracks.size() == before) {
    return Error{"no tracker " + std::to_string(id)};
  }
  return ok_status();
}

std::vector<TrackRow> Session::track_rows() const {
  std::set<int> solved;
  for (const PointEntry& p : project_.points) {
    solved.insert(p.track_id);
  }
  std::set<int> manual;
  for (const Tracker& t : project_.trackers) {
    if (t.name.rfind("manual", 0) == 0) {
      manual.insert(t.id);
    }
  }
  std::vector<TrackRow> rows;
  for (const Track& t : project_.tracks) {
    TrackRow row;
    row.id = t.id;
    row.length = static_cast<int>(t.observations.size());
    row.solved = solved.contains(t.id);
    row.manual = manual.contains(t.id);
    if (health_) {
      for (const TrackVerdict& v : health_->bad_tracks) {
        if (v.track_id == t.id) {
          row.bad = v.bad;
          row.rms_px = v.rms_px;
        }
      }
    }
    rows.push_back(row);
  }
  return rows;
}

std::vector<Marker> Session::markers_at(int frame) const {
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
      out.push_back(Marker{tracker.id, sample->position.x(), sample->position.y(), false});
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

}  // namespace librecam
