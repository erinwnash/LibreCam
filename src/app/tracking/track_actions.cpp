#include "tracking/track_actions.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <utility>

#include "tracking/tracker_tool.hpp"

namespace librecam {

namespace {

struct StepResult {
  bool found = false;
  Vec2 position = Vec2::Zero();
  double score = 0.0;
  double forward_backward_px = -1.0;
  std::optional<StopReason> stop_reason = std::nullopt;
};

struct PatternSource {
  int frame = 0;
  Vec2 position = Vec2::Zero();
};

struct TrackerContext {
  PatternSource original;
  PatternSource latest;
  Vec2 previous = Vec2::Zero();
  Vec2 velocity = Vec2::Zero();
  std::optional<double> previous_score;
  track::PatternWarp warp;
  int since_update = 0;
  int hw = 8;
  int hh = 8;
  track::ZnccOptions matcher;
  track::ZnccOptions confirm_options;
  track::KltOptions klt_options;
};

TrackerContext init_context(const Tracker& tracker, int start_frame, const Vec2& start_pos,
                            const TrackOptions& options) {
  TrackerContext ctx;
  ctx.original = PatternSource{.frame = start_frame, .position = start_pos};
  ctx.latest = ctx.original;
  ctx.previous = start_pos;
  ctx.velocity = options.sequence.initial_velocity;
  ctx.since_update = 0;
  ctx.warp = track::PatternWarp{
      .linear = Eigen::Matrix2d::Identity(), .translation = start_pos, .perspective = Vec2::Zero()};

  const track::ModeOptions sizes = track::mode_options_for(tracker);
  ctx.hw = sizes.half_width;
  ctx.hh = sizes.half_height;

  ctx.matcher = options.sequence.matcher;
  ctx.matcher.pattern_half_width = ctx.hw;
  ctx.matcher.pattern_half_height = ctx.hh;
  ctx.matcher.search_half_width = sizes.search_half_width;
  ctx.matcher.search_half_height = sizes.search_half_height;
  ctx.matcher.min_score = std::max(ctx.matcher.min_score, options.min_correlation);

  ctx.confirm_options = ctx.matcher;
  ctx.confirm_options.search_half_width = options.sequence.confirm_search;
  ctx.confirm_options.search_half_height = options.sequence.confirm_search;

  ctx.klt_options.half_width = ctx.hw;
  ctx.klt_options.half_height = ctx.hh;
  ctx.klt_options.model = options.sequence.warp;
  ctx.klt_options.max_iterations = options.sequence.warp_max_iterations;

  return ctx;
}

StepResult step_pattern(TrackerContext& ctx, std::span<const GrayImage> frames, int curr_frame,
                        int next_frame, const TrackOptions& options) {
  const Vec2 pattern_centre(ctx.hw, ctx.hh);
  const Vec2 blur =
      options.sequence.motion_blur ? Vec2(ctx.velocity * options.sequence.shutter) : Vec2::Zero();
  const GrayImage pattern =
      track::extract_pattern(frames[static_cast<std::size_t>(ctx.latest.frame)],
                             ctx.latest.position, ctx.hw, ctx.hh, blur);

  if (pattern.width == 0) {
    return StepResult{.found = false, .stop_reason = StopReason::kLost};
  }

  const Vec2 predicted = ctx.previous + ctx.velocity;
  const track::ZnccMatch match =
      track::match_zncc(pattern, pattern_centre, frames[static_cast<std::size_t>(next_frame)],
                        predicted, ctx.matcher);

  if (!match.found) {
    const StopReason reason = (match.score >= 0.0 && match.score < options.min_correlation)
                                  ? StopReason::kLowCorrelation
                                  : StopReason::kLost;
    return StepResult{.found = false, .score = match.score, .stop_reason = reason};
  }

  Vec2 pos = match.position;
  double score = match.score;
  bool warp_refined = false;

  const bool periodic = options.sequence.update == track::TemplateUpdate::kPeriodic;
  if (options.sequence.warp != track::WarpModel::kTranslation && blur.norm() <= 1.0) {
    const PatternSource& anchor = periodic ? ctx.latest : ctx.original;
    track::PatternWarp initial = ctx.warp;
    initial.translation = match.position;
    const track::KltResult refined =
        track::track_klt(frames[static_cast<std::size_t>(anchor.frame)], anchor.position,
                         frames[static_cast<std::size_t>(next_frame)], initial, ctx.klt_options);
    if (refined.converged && refined.score >= ctx.matcher.min_score &&
        refined.score >= match.score - 1e-3 &&
        (refined.warp.translation - match.position).norm() <= 0.5 * std::min(ctx.hw, ctx.hh)) {
      ctx.warp = refined.warp;
      pos = refined.warp.translation;
      score = refined.score;
      warp_refined = true;
    }
  }

  if (!match.refined && !warp_refined) {
    return StepResult{.found = false, .stop_reason = StopReason::kLost};
  }

  ctx.warp.translation = pos;

  bool template_updated = false;
  ++ctx.since_update;
  switch (options.sequence.update) {
    case track::TemplateUpdate::kNone:
      break;
    case track::TemplateUpdate::kPeriodic:
      if (options.sequence.update_period > 0 &&
          ctx.since_update >= options.sequence.update_period) {
        template_updated = true;
      }
      break;
    case track::TemplateUpdate::kDriftBounded: {
      if (warp_refined) {
        template_updated = true;
      } else {
        const GrayImage first_pat =
            track::extract_pattern(frames[static_cast<std::size_t>(ctx.original.frame)],
                                   ctx.original.position, ctx.hw, ctx.hh, blur);
        if (first_pat.width > 0) {
          const track::ZnccMatch confirm = track::match_zncc(
              first_pat, pattern_centre, frames[static_cast<std::size_t>(next_frame)],
              match.position, ctx.confirm_options);
          if (confirm.found &&
              (confirm.position - match.position).norm() <= options.sequence.drift_bound_px) {
            pos = confirm.position;
            score = confirm.score;
            template_updated = true;
          }
        }
      }
      break;
    }
  }

  if (template_updated) {
    ctx.latest = PatternSource{.frame = next_frame, .position = pos};
    ctx.since_update = 0;
    if (periodic) {
      ctx.warp.linear = Eigen::Matrix2d::Identity();
      ctx.warp.perspective = Vec2::Zero();
    }
  }

  double forward_backward_px = -1.0;
  if (options.sequence.forward_backward || options.max_forward_backward_px < 100.0) {
    const GrayImage here =
        track::extract_pattern(frames[static_cast<std::size_t>(next_frame)], pos, ctx.hw, ctx.hh);
    const track::ZnccMatch back =
        here.width == 0
            ? track::ZnccMatch{}
            : track::match_zncc(here, pattern_centre, frames[static_cast<std::size_t>(curr_frame)],
                                pos - ctx.velocity, ctx.matcher);
    forward_backward_px = back.found ? (back.position - ctx.previous).norm()
                                     : std::numeric_limits<double>::infinity();
  }

  if (score < options.min_correlation) {
    return StepResult{.found = true,
                      .position = pos,
                      .score = score,
                      .forward_backward_px = forward_backward_px,
                      .stop_reason = StopReason::kLowCorrelation};
  }

  if (forward_backward_px > options.max_forward_backward_px) {
    return StepResult{.found = true,
                      .position = pos,
                      .score = score,
                      .forward_backward_px = forward_backward_px,
                      .stop_reason = StopReason::kForwardBackward};
  }

  if (ctx.previous_score && (*ctx.previous_score - score > options.max_residual_jump)) {
    return StepResult{.found = true,
                      .position = pos,
                      .score = score,
                      .forward_backward_px = forward_backward_px,
                      .stop_reason = StopReason::kResidualJump};
  }

  const int step = std::abs(next_frame - curr_frame);
  ctx.velocity = (pos - ctx.previous) / static_cast<double>(step > 0 ? step : 1);
  ctx.previous = pos;
  ctx.previous_score = score;

  return StepResult{.found = true,
                    .position = pos,
                    .score = score,
                    .forward_backward_px = forward_backward_px,
                    .stop_reason = std::nullopt};
}

StepResult step_feature(const Tracker& tracker, TrackerContext& ctx,
                        std::span<const GrayImage> frames, int curr_frame, int next_frame,
                        const TrackOptions& options) {
  const int step = std::abs(next_frame - curr_frame);
  const Vec2 predicted = ctx.previous + ctx.velocity * static_cast<double>(step);
  const track::FeatureLocation found =
      track::locate_feature(tracker, frames[static_cast<std::size_t>(next_frame)], predicted);

  if (!found.found) {
    return StepResult{.found = false, .score = found.score, .stop_reason = StopReason::kLost};
  }

  if (found.score < options.min_correlation) {
    return StepResult{.found = true,
                      .position = found.position,
                      .score = found.score,
                      .forward_backward_px = -1.0,
                      .stop_reason = StopReason::kLowCorrelation};
  }

  if (ctx.previous_score && (*ctx.previous_score - found.score > options.max_residual_jump)) {
    return StepResult{.found = true,
                      .position = found.position,
                      .score = found.score,
                      .forward_backward_px = -1.0,
                      .stop_reason = StopReason::kResidualJump};
  }

  ctx.velocity = (found.position - ctx.previous) / static_cast<double>(step > 0 ? step : 1);
  ctx.previous = found.position;
  ctx.previous_score = found.score;

  return StepResult{.found = true,
                    .position = found.position,
                    .score = found.score,
                    .forward_backward_px = -1.0,
                    .stop_reason = std::nullopt};
}

StepResult step_tracker(const Tracker& tracker, TrackerContext& ctx,
                        std::span<const GrayImage> frames, int curr_frame, int next_frame,
                        const TrackOptions& options) {
  if (tracker.mode == TrackerMode::kPattern) {
    return step_pattern(ctx, frames, curr_frame, next_frame, options);
  }
  return step_feature(tracker, ctx, frames, curr_frame, next_frame, options);
}

bool is_anchor_state(TrackerState state) {
  return state == TrackerState::kStart || state == TrackerState::kUserKey ||
         state == TrackerState::kEnd;
}

struct PassRange {
  int from_frame = 0;
  Vec2 from_pos = Vec2::Zero();
  int to_frame = 0;
  std::optional<Vec2> to_anchor = std::nullopt;
};

}  // namespace

TrackActions::TrackActions(Project& project, EditStack* edit_stack, SelectionModel* selection,
                           LibreCam::JobSystem* job_system)
    : project_(project), edit_stack_(edit_stack), selection_(selection), job_system_(job_system) {}

TrackActions::~TrackActions() {
  stop();
}

TrackActions::TrackActions(TrackActions&& other) noexcept
    : project_(other.project_),
      edit_stack_(other.edit_stack_),
      selection_(other.selection_),
      job_system_(other.job_system_),
      frames_(other.frames_),
      options_(other.options_),
      feedback_callback_(std::move(other.feedback_callback_)),
      stop_requested_(other.stop_requested_.load()),
      is_running_(other.is_running_.load()),
      active_job_id_(other.active_job_id_) {
  other.active_job_id_ = std::nullopt;
}

TrackActions& TrackActions::operator=(TrackActions&& other) noexcept {
  if (this != &other) {
    stop();
    edit_stack_ = other.edit_stack_;
    selection_ = other.selection_;
    job_system_ = other.job_system_;
    frames_ = other.frames_;
    options_ = other.options_;
    feedback_callback_ = std::move(other.feedback_callback_);
    stop_requested_.store(other.stop_requested_.load());
    is_running_.store(other.is_running_.load());
    active_job_id_ = other.active_job_id_;
    other.active_job_id_ = std::nullopt;
  }
  return *this;
}

void TrackActions::set_frames(std::span<const GrayImage> frames) {
  frames_ = frames;
}

void TrackActions::set_options(const TrackOptions& options) {
  options_ = options;
}

std::vector<int> TrackActions::target_tracker_ids() const {
  if (selection_ != nullptr) {
    if (const auto st = selection_->selected_track()) {
      return {*st};
    }
  }
  if (!project_.trackers.empty()) {
    return {project_.trackers.front().id};
  }
  return {};
}

Tracker* TrackActions::find_tracker_mut(int id) {
  for (auto& t : project_.trackers) {
    if (t.id == id) {
      return &t;
    }
  }
  return nullptr;
}

const Tracker* TrackActions::find_tracker_const(int id) const {
  for (const auto& t : project_.trackers) {
    if (t.id == id) {
      return &t;
    }
  }
  return nullptr;
}

Result<TrackResult> TrackActions::run_tracker_impl(Tracker& tracker,
                                                   std::span<const GrayImage> frames,
                                                   const TrackOptions& options,
                                                   LibreCam::CancellationToken* token,
                                                   LibreCam::Job* job) {
  if (frames.empty()) {
    return Error{"no frames to track through"};
  }
  const int frame_count = static_cast<int>(frames.size());

  const Tracker before_state = tracker;
  TrackResult result;
  result.ok = true;

  const auto check_cancelled = [&]() -> bool {
    if (token != nullptr && token->isCancellationRequested()) {
      return true;
    }
    return stop_requested_.load();
  };

  // Build the list of passes based on direction and anchors or explicit ranges
  std::vector<PassRange> forward_passes;
  std::vector<PassRange> backward_passes;
  std::vector<std::pair<PassRange, PassRange>> bidirectional_passes;

  if (options.start_frame.has_value() && options.stop_frame.has_value()) {
    const int sf = *options.start_frame;
    const int ef = *options.stop_frame;
    const auto samp = tracker.sample(sf);
    if (!samp.has_value()) {
      return Error{"tracker " + std::to_string(tracker.id) + " has no sample at start frame " +
                   std::to_string(sf)};
    }
    PassRange pr{
        .from_frame = sf, .from_pos = samp->position, .to_frame = ef, .to_anchor = std::nullopt};
    if (ef >= sf) {
      forward_passes.push_back(pr);
    } else {
      backward_passes.push_back(pr);
    }
  } else {
    // Collect all anchors
    std::vector<std::pair<int, Vec2>> anchors;
    bool has_start = false;
    bool has_end = false;
    for (const auto& [frame, sample] : tracker.samples()) {
      if (!is_anchor_state(sample.state)) {
        continue;
      }
      if (frame < 0 || frame >= frame_count) {
        return Error{"tracker " + std::to_string(tracker.id) + " has anchor on frame " +
                     std::to_string(frame) + " outside frame count"};
      }
      has_start = has_start || sample.state == TrackerState::kStart;
      has_end = has_end || sample.state == TrackerState::kEnd;
      anchors.emplace_back(frame, sample.position);
    }

    if (anchors.empty()) {
      // Check if current selection has a sample to track from
      if (selection_ != nullptr) {
        const auto sel_opt = selection_->selected_frame();
        if (sel_opt.has_value()) {
          const int sel_frame = sel_opt.value();
          const auto samp = tracker.sample(sel_frame);
          if (samp.has_value() && sel_frame >= 0 && sel_frame < frame_count) {
            anchors.emplace_back(sel_frame, samp.value().position);
          }
        }
      }
    }

    if (anchors.empty()) {
      return Error{"tracker " + std::to_string(tracker.id) +
                   " has no start, key, or end to track from"};
    }

    const TrackDirection dir = options.direction;
    if (dir == TrackDirection::kForward) {
      for (std::size_t i = 0; i < anchors.size(); ++i) {
        const int from = anchors[i].first;
        const Vec2 from_pos = anchors[i].second;
        if (i + 1 < anchors.size()) {
          forward_passes.push_back(PassRange{.from_frame = from,
                                             .from_pos = from_pos,
                                             .to_frame = anchors[i + 1].first,
                                             .to_anchor = anchors[i + 1].second});
        } else if (!has_end && from < frame_count - 1) {
          forward_passes.push_back(PassRange{.from_frame = from,
                                             .from_pos = from_pos,
                                             .to_frame = frame_count - 1,
                                             .to_anchor = std::nullopt});
        }
      }
    } else if (dir == TrackDirection::kBackward) {
      if (!has_start && anchors.front().first > 0) {
        backward_passes.push_back(PassRange{.from_frame = anchors.front().first,
                                            .from_pos = anchors.front().second,
                                            .to_frame = 0,
                                            .to_anchor = std::nullopt});
      }
      for (std::size_t i = anchors.size(); i > 1; --i) {
        const int from = anchors[i - 1].first;
        const Vec2 from_pos = anchors[i - 1].second;
        backward_passes.push_back(PassRange{.from_frame = from,
                                            .from_pos = from_pos,
                                            .to_frame = anchors[i - 2].first,
                                            .to_anchor = anchors[i - 2].second});
      }
    } else if (dir == TrackDirection::kBoth) {
      if (!has_start && anchors.front().first > 0) {
        backward_passes.push_back(PassRange{.from_frame = anchors.front().first,
                                            .from_pos = anchors.front().second,
                                            .to_frame = 0,
                                            .to_anchor = std::nullopt});
      }
      for (std::size_t i = 0; i + 1 < anchors.size(); ++i) {
        PassRange fwd{.from_frame = anchors[i].first,
                      .from_pos = anchors[i].second,
                      .to_frame = anchors[i + 1].first,
                      .to_anchor = anchors[i + 1].second};
        PassRange bwd{.from_frame = anchors[i + 1].first,
                      .from_pos = anchors[i + 1].second,
                      .to_frame = anchors[i].first,
                      .to_anchor = anchors[i].second};
        bidirectional_passes.emplace_back(fwd, bwd);
      }
      if (!has_end && anchors.back().first < frame_count - 1) {
        forward_passes.push_back(PassRange{.from_frame = anchors.back().first,
                                           .from_pos = anchors.back().second,
                                           .to_frame = frame_count - 1,
                                           .to_anchor = std::nullopt});
      }
    }
  }

  // Count total frames expected for progress estimation
  int total_expected_frames = 0;
  for (const auto& p : forward_passes) {
    total_expected_frames += std::abs(p.to_frame - p.from_frame);
  }
  for (const auto& p : backward_passes) {
    total_expected_frames += std::abs(p.to_frame - p.from_frame);
  }
  for (const auto& [fwd, bwd] : bidirectional_passes) {
    total_expected_frames += std::abs(fwd.to_frame - fwd.from_frame) * 2;
  }
  if (total_expected_frames == 0) {
    total_expected_frames = 1;
  }

  int completed_frames_count = 0;

  // Single directional pass runner
  const auto run_single_pass = [&](const PassRange& plan, bool forward,
                                   std::map<int, Vec2>& written_positions,
                                   bool write_to_tracker) -> bool {
    const int step = forward ? 1 : -1;
    TrackerContext ctx = init_context(tracker, plan.from_frame, plan.from_pos, options);

    int curr_frame = plan.from_frame;
    int next_frame = curr_frame + step;

    while (true) {
      if (check_cancelled()) {
        result.cancelled = true;
        return false;
      }

      if ((next_frame - plan.to_frame) * step > 0) {
        // Reached or passed target
        break;
      }

      // Check if target is an anchor frame
      if (plan.to_anchor.has_value() && next_frame == plan.to_frame) {
        StopEvent stop_ev{.anchor_frame = plan.from_frame,
                          .forward = forward,
                          .frame = next_frame,
                          .reason = StopReason::kReachedAnchor,
                          .reacquired_frame = -1,
                          .closure_px = (ctx.previous - *plan.to_anchor).norm()};
        result.stops.push_back(stop_ev);
        break;
      }

      StepResult step_res = step_tracker(tracker, ctx, frames, curr_frame, next_frame, options);

      if (step_res.stop_reason.has_value()) {
        // Stop condition met
        StopEvent stop_ev{.anchor_frame = plan.from_frame,
                          .forward = forward,
                          .frame = next_frame,
                          .reason = *step_res.stop_reason,
                          .reacquired_frame = -1,
                          .closure_px = -1.0};

        bool reacquired = false;
        if (options.reacquire) {
          for (int gap = 1; gap <= options.reacquire_max_gap; ++gap) {
            if (check_cancelled()) {
              result.cancelled = true;
              result.stops.push_back(stop_ev);
              return false;
            }
            const int f_gap = next_frame + gap * step;
            if (f_gap < 0 || f_gap >= frame_count) {
              break;
            }
            if ((f_gap - plan.to_frame) * step > 0) {
              break;
            }
            const Vec2 pred_gap = ctx.previous + ctx.velocity * static_cast<double>(gap);
            if (tracker.mode == TrackerMode::kPattern) {
              const GrayImage pat =
                  track::extract_pattern(frames[static_cast<std::size_t>(ctx.latest.frame)],
                                         ctx.latest.position, ctx.hw, ctx.hh);
              if (pat.width > 0) {
                const track::ZnccMatch m = track::match_zncc(
                    pat, Vec2(ctx.hw, ctx.hh), frames[static_cast<std::size_t>(f_gap)], pred_gap,
                    ctx.matcher);
                if (m.found && m.score >= options.reacquire_min_correlation) {
                  reacquired = true;
                  stop_ev.reacquired_frame = f_gap;
                  ctx.previous = m.position;
                  ctx.velocity = Vec2::Zero();
                  ctx.previous_score = m.score;
                  curr_frame = f_gap;
                  next_frame = f_gap + step;
                  break;
                }
              }
            } else {
              const track::FeatureLocation loc =
                  track::locate_feature(tracker, frames[static_cast<std::size_t>(f_gap)], pred_gap);
              if (loc.found && loc.score >= options.min_correlation) {
                reacquired = true;
                stop_ev.reacquired_frame = f_gap;
                ctx.previous = loc.position;
                ctx.velocity = Vec2::Zero();
                ctx.previous_score = loc.score;
                curr_frame = f_gap;
                next_frame = f_gap + step;
                break;
              }
            }
          }
        }

        result.stops.push_back(stop_ev);
        if (!reacquired) {
          break;
        }
        continue;
      }

      // Successful step
      written_positions[next_frame] = step_res.position;
      if (write_to_tracker) {
        tracker.set_tracked(next_frame, step_res.position);
        tracker.quality[next_frame] = step_res.score;
      }

      ++completed_frames_count;
      ++result.frames_tracked;
      if (result.first_frame < 0 || next_frame < result.first_frame) {
        result.first_frame = next_frame;
      }
      if (next_frame > result.last_frame) {
        result.last_frame = next_frame;
      }

      // Live feedback at least every frame during tracking
      if (feedback_callback_) {
        TrackFeedback fb{.tracker_id = tracker.id,
                         .frame = next_frame,
                         .position = step_res.position,
                         .score = step_res.score,
                         .found = true,
                         .stop_reason = std::nullopt,
                         .cancelled = false,
                         .completed_steps = completed_frames_count,
                         .total_steps = total_expected_frames};
        feedback_callback_(fb);
      }

      if (selection_ != nullptr && options.update_selection_frame) {
        selection_->select_frame(next_frame);
      }

      if (job != nullptr) {
        job->progress = LibreCam::Progress{.fraction = static_cast<double>(completed_frames_count) /
                                                       static_cast<double>(total_expected_frames),
                                           .completedSteps = completed_frames_count,
                                           .totalSteps = total_expected_frames};
      }

      curr_frame = next_frame;
      next_frame += step;
    }

    return true;
  };

  // Run forward passes
  for (const auto& pass : forward_passes) {
    std::map<int, Vec2> written;
    if (!run_single_pass(pass, true, written, true)) {
      break;
    }
  }

  // Run backward passes
  if (!result.cancelled) {
    for (const auto& pass : backward_passes) {
      std::map<int, Vec2> written;
      if (!run_single_pass(pass, false, written, true)) {
        break;
      }
    }
  }

  // Run bidirectional passes
  if (!result.cancelled) {
    for (const auto& [fwd_plan, bwd_plan] : bidirectional_passes) {
      std::map<int, Vec2> fwd_positions;
      std::map<int, Vec2> bwd_positions;

      // Forward pass
      if (!run_single_pass(fwd_plan, true, fwd_positions, true)) {
        break;
      }

      // Backward pass
      if (!run_single_pass(bwd_plan, false, bwd_positions, false)) {
        break;
      }

      // Blend results strictly between the anchors
      const int lo = fwd_plan.from_frame + 1;
      const int hi = fwd_plan.to_frame - 1;
      const double span = static_cast<double>(fwd_plan.to_frame - fwd_plan.from_frame);

      for (int f = lo; f <= hi; ++f) {
        const auto it_f = fwd_positions.find(f);
        const auto it_b = bwd_positions.find(f);

        if (it_f != fwd_positions.end() && it_b != bwd_positions.end()) {
          const double w = static_cast<double>(fwd_plan.to_frame - f) / span;
          const Vec2 blended = w * it_f->second + (1.0 - w) * it_b->second;
          tracker.set_tracked(f, blended);
          if (feedback_callback_) {
            feedback_callback_(TrackFeedback{.tracker_id = tracker.id,
                                             .frame = f,
                                             .position = blended,
                                             .score = 1.0,
                                             .found = true,
                                             .stop_reason = std::nullopt,
                                             .cancelled = false,
                                             .completed_steps = completed_frames_count,
                                             .total_steps = total_expected_frames});
          }
        } else if (it_f != fwd_positions.end()) {
          tracker.set_tracked(f, it_f->second);
        } else if (it_b != bwd_positions.end()) {
          tracker.set_tracked(f, it_b->second);
        } else {
          // Neither reached: mark invalid
          const double t = static_cast<double>(f - fwd_plan.from_frame) / span;
          const Vec2 hint =
              (1.0 - t) * fwd_plan.from_pos + t * fwd_plan.to_anchor.value_or(fwd_plan.from_pos);
          tracker.set_tracked(f, hint);
          tracker.invalidate(f);
        }
      }
    }
  }

  // Consistent state: commit undo command if any frames were tracked
  if (edit_stack_ != nullptr && result.frames_tracked > 0) {
    edit_stack_->record(
        project_, std::make_unique<TrackerEditCommand>(tracker.id, before_state, tracker, nullptr));
  }

  return result;
}

Result<TrackResult> TrackActions::track_sync(TrackDirection direction,
                                             std::span<const GrayImage> frames) {
  if (frames.empty()) {
    return Error{"no frames to track through"};
  }
  const std::vector<int> tracker_ids = target_tracker_ids();
  if (tracker_ids.empty()) {
    return Error{"no tracker selected"};
  }

  stop_requested_.store(false);
  is_running_.store(true);
  TrackOptions opts = options_;
  opts.direction = direction;

  TrackResult combined;
  combined.ok = true;

  for (const int tid : tracker_ids) {
    if (stop_requested_.load()) {
      combined.cancelled = true;
      break;
    }
    Tracker* tracker = find_tracker_mut(tid);
    if (tracker == nullptr) {
      continue;
    }
    auto res = run_tracker_impl(*tracker, frames, opts, nullptr, nullptr);
    if (!res.ok()) {
      is_running_.store(false);
      return res;
    }
    const TrackResult& tr = res.value();
    combined.frames_tracked += tr.frames_tracked;
    combined.cancelled = combined.cancelled || tr.cancelled;
    combined.stops.insert(combined.stops.end(), tr.stops.begin(), tr.stops.end());
    if (tr.first_frame >= 0 &&
        (combined.first_frame < 0 || tr.first_frame < combined.first_frame)) {
      combined.first_frame = tr.first_frame;
    }
    if (tr.last_frame > combined.last_frame) {
      combined.last_frame = tr.last_frame;
    }
  }

  is_running_.store(false);
  return combined;
}

Result<TrackResult> TrackActions::track_sync(TrackDirection direction) {
  return track_sync(direction, frames_);
}

Result<TrackResult> TrackActions::track_tracker_sync(int tracker_id, TrackDirection direction,
                                                     std::span<const GrayImage> frames) {
  if (frames.empty()) {
    return Error{"no frames to track through"};
  }
  Tracker* t = find_tracker_mut(tracker_id);
  if (t == nullptr) {
    return Error{"tracker " + std::to_string(tracker_id) + " not found"};
  }

  stop_requested_.store(false);
  is_running_.store(true);
  TrackOptions opts = options_;
  opts.direction = direction;

  auto res = run_tracker_impl(*t, frames, opts, nullptr, nullptr);
  is_running_.store(false);
  return res;
}

Result<TrackResult> TrackActions::step_forward_sync(std::span<const GrayImage> frames) {
  if (frames.empty()) {
    return Error{"no frames to track through"};
  }
  const std::vector<int> ids = target_tracker_ids();
  if (ids.empty()) {
    return Error{"no tracker selected to step"};
  }
  Tracker* t = find_tracker_mut(ids.front());
  if (t == nullptr) {
    return Error{"tracker not found"};
  }

  int curr = 0;
  if (selection_ != nullptr) {
    const auto sel = selection_->selected_frame();
    if (sel.has_value()) {
      curr = sel.value();
    } else if (!t->samples().empty()) {
      curr = t->samples().rbegin()->first;
    }
  } else if (!t->samples().empty()) {
    curr = t->samples().rbegin()->first;
  }

  if (curr + 1 >= static_cast<int>(frames.size())) {
    return TrackResult{.ok = true, .frames_tracked = 0, .message = "already at last frame"};
  }

  TrackOptions step_opts = options_;
  step_opts.direction = TrackDirection::kForward;
  step_opts.start_frame = curr;
  step_opts.stop_frame = curr + 1;

  stop_requested_.store(false);
  is_running_.store(true);
  auto res = run_tracker_impl(*t, frames, step_opts, nullptr, nullptr);
  is_running_.store(false);
  return res;
}

Result<TrackResult> TrackActions::step_backward_sync(std::span<const GrayImage> frames) {
  if (frames.empty()) {
    return Error{"no frames to track through"};
  }
  const std::vector<int> ids = target_tracker_ids();
  if (ids.empty()) {
    return Error{"no tracker selected to step"};
  }
  Tracker* t = find_tracker_mut(ids.front());
  if (t == nullptr) {
    return Error{"tracker not found"};
  }

  int curr = 0;
  if (selection_ != nullptr) {
    const auto sel = selection_->selected_frame();
    if (sel.has_value()) {
      curr = sel.value();
    } else if (!t->samples().empty()) {
      curr = t->samples().begin()->first;
    }
  } else if (!t->samples().empty()) {
    curr = t->samples().begin()->first;
  }

  if (curr - 1 < 0) {
    return TrackResult{.ok = true, .frames_tracked = 0, .message = "already at first frame"};
  }

  TrackOptions step_opts = options_;
  step_opts.direction = TrackDirection::kBackward;
  step_opts.start_frame = curr;
  step_opts.stop_frame = curr - 1;

  stop_requested_.store(false);
  is_running_.store(true);
  auto res = run_tracker_impl(*t, frames, step_opts, nullptr, nullptr);
  is_running_.store(false);
  return res;
}

bool TrackActions::track_forward() {
  if (job_system_ != nullptr) {
    return track_forward_async().has_value();
  }
  return track_forward_sync().ok();
}

bool TrackActions::track_backward() {
  if (job_system_ != nullptr) {
    return track_backward_async().has_value();
  }
  return track_backward_sync().ok();
}

bool TrackActions::track_both() {
  if (job_system_ != nullptr) {
    return track_both_async().has_value();
  }
  return track_both_sync().ok();
}

bool TrackActions::step_forward() {
  return step_forward_sync().ok();
}

bool TrackActions::step_backward() {
  return step_backward_sync().ok();
}

std::optional<LibreCam::JobId> TrackActions::track_async(TrackDirection direction,
                                                         std::span<const GrayImage> frames) {
  if (job_system_ == nullptr || frames.empty()) {
    return std::nullopt;
  }

  const std::vector<int> tracker_ids = target_tracker_ids();
  if (tracker_ids.empty()) {
    return std::nullopt;
  }

  stop_requested_.store(false);
  is_running_.store(true);
  TrackOptions opts = options_;
  opts.direction = direction;

  const LibreCam::JobId id = job_system_->submit(
      [this, tracker_ids, frames, opts](LibreCam::Job& job, LibreCam::CancellationToken& token) {
        for (const int tid : tracker_ids) {
          if (token.isCancellationRequested() || stop_requested_.load()) {
            break;
          }
          Tracker* tracker = find_tracker_mut(tid);
          if (tracker == nullptr) {
            continue;
          }
          (void)run_tracker_impl(*tracker, frames, opts, &token, &job);
        }
        is_running_.store(false);
        active_job_id_ = std::nullopt;
      });

  active_job_id_ = id;
  return id;
}

void TrackActions::stop() {
  stop_requested_.store(true);
  if (active_job_id_.has_value() && job_system_ != nullptr) {
    (void)job_system_->cancel(*active_job_id_);
  }
}

bool TrackActions::is_running() const noexcept {
  return is_running_.load();
}

std::optional<LibreCam::JobId> TrackActions::active_job_id() const noexcept {
  return active_job_id_;
}

void TrackActions::wait() {
  if (job_system_ != nullptr) {
    job_system_->quiesce();
  }
}

}  // namespace librecam
