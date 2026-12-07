#pragma once

#include <atomic>
#include <functional>
#include <optional>

#include <span>
#include <vector>

#include "librecam/result.hpp"
#include "librecam/track/template_update.hpp"
#include "librecam/tracker.hpp"

namespace librecam::track {

enum class TrackDirection { kForward, kBackward, kBoth };

/// Why a pass stopped at a frame.
enum class StopReason {
  kReachedAnchor,    ///< Arrived at the next start, key or end: nothing went wrong.
  kEndOfRange,       ///< Ran out of frames: nothing went wrong.
  kLost,             ///< The matcher found nothing (no match, or the pattern left the image).
  kLowCorrelation,   ///< Score under `min_correlation`.
  kForwardBackward,  ///< Forward-backward error over `max_forward_backward_px`.
  kResidualJump,     ///< Residual (1 - score) rose by more than `max_residual_jump` in one frame.
};

const char* to_string(StopReason reason);

struct DriverOptions {
  TrackDirection direction = TrackDirection::kBoth;
  /// Pattern-mode settings. The pattern and search sizes are taken from the tracker's regions.
  SequenceOptions sequence;
  double min_correlation = 0.75;
  double max_forward_backward_px = 1.0;
  double max_residual_jump = 0.15;
  /// See SequenceOptions::follow_motion: off (the default, every manual track) holds every result, including a
  /// feature picked up again after a stop, inside the search box around the last good position. On, only extreme
  /// motion may take a track beyond it.
  bool follow_motion = false;
  /// After an error stop keep looking in later frames, around the position extrapolated at the
  /// last known velocity, and carry on from the first frame where the feature is seen again.
  bool reacquire = false;
  int reacquire_max_gap = 40;              ///< Frames searched after a stop before giving up.
  /// Where the feature should be on `frame` from something that knows more than the track itself: a rigid object's
  /// solved motion carrying the tracker's object point (predict_object_track). When set and it answers, a feature
  /// lost behind something is looked for around the prediction instead of around its last good position, with the
  /// same search box. Unset (the default) or answering nothing leaves re-acquisition as it was.
  std::function<std::optional<Vec2>(int tracker, int frame)> predict;
  double reacquire_min_correlation = 0.9;  ///< Pattern mode: score needed to pick the track up.
  /// Called with each position the moment it is found: tracker id, frame, position. It may be
  /// called from several threads at once, so it must be thread safe. Only for watching progress.
  std::function<void(int tracker, int frame, const Vec2& position)> on_frame;
  /// Called with the quality of each frame as it is matched: tracker id, frame, position, the
  /// match score (1 is perfect; below `min_correlation` the pass stops) and the forward-backward
  /// error in pixels (-1 when not measured). Same threading as `on_frame`. Fires for a frame the
  /// pass then rejects too, so a failing track can be seen going bad.
  std::function<void(int tracker, int frame, const Vec2& position, double score, double forward_backward_px)>
      on_sample;
  /// Polled once per frame; true stops every pass where it is, keeping the frames reached.
  const std::atomic<bool>* cancel = nullptr;
  /// Called just before each frame is first looked at (on the tracking thread), so frames can be read
  /// as the track reaches them: the first position then shows after one frame is read, not after all.
  /// The anchors (start, keys, end) must already be in `frames`. Unset: every frame is there already.
  std::function<void(int frame)> before_frame;
};

/// One stop of one pass. A pass that is picked up again after a stop reports each stop.
struct StopEvent {
  int anchor_frame = 0;  ///< The start, key or end the pass set out from.
  bool forward = true;
  int frame = 0;  ///< The frame the pass stopped at; that frame holds no result from this pass.
  StopReason reason = StopReason::kEndOfRange;
  int reacquired_frame = -1;  ///< Where the pass picked the feature up again, or -1.
  /// kReachedAnchor in pattern mode: distance between the tracked and the anchored position.
  double closure_px = -1.0;
};

struct DriverReport {
  std::vector<StopEvent> stops;     ///< In pass order: per segment, forward then backward.
  std::vector<FrameRange> invalid;  ///< Ranges left without a result, marked invalid.
  int tracked = 0;                  ///< Frames given a result.
  /// Largest distance between the forward and the backward result on a frame both reached.
  double max_pass_disagreement_px = 0.0;
};

/// Track `tracker` through `frames` (indexed by frame number) from its anchors: forward from
/// each towards the next, backward from each towards the one before, or both. Where both passes
/// reach a frame the results are blended by distance to their anchors, so the track meets each
/// anchor without a step. Frames between anchors that no pass reached are marked invalid.
/// A tracker with no end (or start) is tracked to the last (or first) frame.
[[nodiscard]] Result<DriverReport> run_tracker(Tracker& tracker, std::span<const GrayImage> frames,
                                               const DriverOptions& options = {});

/// What one step found on the next (or previous) frame.
struct StepResult {
  bool found = false;  ///< The match was good enough to accept.
  Vec2 position = Vec2::Zero();
  double score = 0.0;  ///< The match score on that frame (1 is perfect), also when not accepted.
  /// The good frame ahead (in the direction of the step) the result was checked against, or -1 when
  /// there was none or it could not be matched. A step that disagrees with it is not accepted:
  /// `found` is false and `validated` is false, rather than leaving a bump in the track.
  int validated_against = -1;
  bool validated = true;
  double disagreement_px = 0.0;  ///< Distance between the step's result and the match from that frame.
};

/// The good frame a step onto `to` is checked against: the nearest frame beyond it (in the direction of
/// the step) holding a usable position. Nothing when there is none within `max_distance` frames.
[[nodiscard]] std::optional<int> validation_frame(const Tracker& tracker, int to, bool forward,
                                                  int max_distance = 60);

/// What tracking from one frame towards the next key did.
struct SpanResult {
  std::map<int, Vec2> positions;  ///< The frames strictly between `from` and the key (or the stop), matched.
  std::map<int, double> scores;
  int next_anchor = -1;           ///< The key (start, key or end) tracked towards, or -1 when there is none.
  bool reached_anchor = false;
  double closure_px = -1.0;       ///< Distance between where the track arrived and the key; keys are not moved.
  StopReason stop = StopReason::kEndOfRange;
  int stop_frame = -1;
};

/// Follows `tracker` from its position on `from` forward (or backward) until the next key in that
/// direction, or the end of `frames`, and no further. Nothing outside the frames strictly between is
/// reported, and nothing is written to `tracker`, so the keys on either side stay as they are; the key
/// ahead is used to check where the track arrives (`closure_px`). An error when the tracker has no usable
/// position on `from`.
[[nodiscard]] Result<SpanResult> track_span(const Tracker& tracker, int from, bool forward,
                                            std::span<const GrayImage> frames, const DriverOptions& options = {});

/// What `fill_dead_frames` did.
struct FillReport {
  std::vector<int> filled;  ///< Frames matched again and kept.
  std::vector<int> left;    ///< Frames looked at and left dead: the two sides did not find the same place.
};

struct FillOptions {
  int max_run = 3;             ///< Dead stretches up to this many frames long are looked at; longer ones are left.
  int search_half_px = 4;      ///< How far round the straight-line guess each side looks, pixels.
  double min_score = 0.85;     ///< Each side's match must score at least this.
  double max_disagreement_px = 1.0;  ///< The two sides' matches must agree this closely.
};

/// Mends frames a pass left dead between good ones (a frame lost for a moment, a back-check that failed). For each
/// dead frame with a good frame on each side, the pattern on the frame before and the pattern on the frame after are
/// each matched into it, around the straight line between them. When both find it, well, and agree, the frame takes
/// their average (weighted by score); otherwise it stays dead. Frames that are switched off by hand stay as they are.
/// `frames` is indexed by frame number and must hold the frames needed (the dead ones and their neighbours).
/// Pattern mode only; for a marker or corner point nothing is done.
[[nodiscard]] FillReport fill_dead_frames(Tracker& tracker, std::span<const GrayImage> frames,
                                          const FillOptions& options = {});

/// The frames `fill_dead_frames` would look at, with the good frames beside them: what must be read first.
[[nodiscard]] std::vector<int> dead_frame_needs(const Tracker& tracker, const FillOptions& options = {});

/// Follows `tracker` from its position on `from` to the next frame (`forward`) or the previous one,
/// and no further. The tracker is only read; the caller keeps the result or not. An error when the
/// tracker has no position on `from`, or there is no frame to step to in `frames`.
[[nodiscard]] Result<StepResult> step_tracker(const Tracker& tracker, int from, bool forward,
                                              std::span<const GrayImage> frames,
                                              const DriverOptions& options = {});

struct ExtendReport {
  int added_before = 0;  ///< Frames added before the tracker's start.
  int added_after = 0;   ///< Frames added after its last result.
};

/// Only the backward half of `extend_tracker`: follows a tracker whose first sample is a start or a
/// key back towards frame 0. Returns how many frames were added (0 when nothing could be). A
/// feature hidden for a while and found again keeps its later matches; the hidden frames get no
/// result. The first matched frame becomes the start and the old start a key.
[[nodiscard]] Result<int> extend_tracker_backward(Tracker& tracker, std::span<const GrayImage> frames,
                                                  const DriverOptions& options = {});

/// Carries a tracker into frames its results do not reach: the frame range grew, or more frames
/// were read. `frames` is indexed by frame number and must hold the new frames.
///   Backward: a tracker starting at frame S (its start anchor) is followed from S towards frame 0
///   until the feature is lost. The new first frame becomes the start and the old start a key, so
///   the track passes through it and keeps what the user (or the first run) decided there.
///   Forward: a tracker with no user-set end, whose last result is a match, is followed on from it
///   until the feature is lost or the frames end.
/// Nothing is changed where nothing can be added; a lost tracker is left as it is.
[[nodiscard]] Result<ExtendReport> extend_tracker(Tracker& tracker, std::span<const GrayImage> frames,
                                                  const DriverOptions& options = {});

}  // namespace librecam::track
