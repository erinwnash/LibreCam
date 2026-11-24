#pragma once

#include <array>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// State of a tracker on one frame.
///
/// Anchors are frames the user decided: kStart, kUserKey and kEnd. The tracking engine never
/// writes to an anchor. The other states are results the engine wrote between anchors.
///
///   (no sample) --set_start-----> kStart      first frame of the tracker; nothing earlier is kept
///   (no sample) --set_key-------> kUserKey    a position the user placed or corrected
///   (no sample) --set_end-------> kEnd        last frame; nothing later is kept
///   (no sample) --set_tracked---> kTracked    matched by the engine
///   (no sample) --set_interpolated-> kInterpolated   filled in between two good frames
///   kTracked / kInterpolated --invalidate, or a neighbouring anchor edited--> kInvalid
///   kInvalid --set_tracked / set_interpolated--> kTracked / kInterpolated  (tracked again)
///   any non-anchor --set_key--> kUserKey      the user took the frame over
///   kUserKey --remove_key--> (no sample)
///
/// Editing an anchor (placing, moving or removing it) invalidates the engine results between
/// the anchor before it and the anchor after it, and nothing beyond: results on the far side of
/// either neighbouring anchor were pinned by that anchor and stay valid.
enum class TrackerState { kStart, kUserKey, kTracked, kInterpolated, kInvalid, kEnd };

const char* to_string(TrackerState state);

struct TrackerSample {
  Vec2 position = Vec2::Zero();  ///< Pattern centre, pixels. Kept as a hint when invalid.
  TrackerState state = TrackerState::kInvalid;
};

/// Axis-aligned rectangle, pixels. It is centred on the tracker position plus an offset: a box
/// with one edge pulled out is a box of another size whose centre has moved, so one-sided edits
/// and an offset pattern (matched away from the point, which stays where it is) are the same thing.
struct TrackerRegion {
  double half_width = 0.0;
  double half_height = 0.0;
  double offset_x = 0.0;  ///< Centre of the box relative to the tracked point.
  double offset_y = 0.0;
  [[nodiscard]] bool offset_is_zero() const { return offset_x == 0.0 && offset_y == 0.0; }
};

/// Pattern and search boxes a key carries when they differ from the tracker's own.
struct KeyBoxes {
  TrackerRegion pattern;
  TrackerRegion search;
};

/// Inclusive frame range.
struct FrameRange {
  int first = 0;
  int last = 0;
};

/// How the engine finds the feature in each frame.
///   kPattern  a reference pattern is matched from frame to frame (ZNCC, warp refinement).
///   kMarker   a symmetric uniform spot; its centre is found afresh in every frame.
///   kCorner   a corner or saddle; its apex is found afresh in every frame.
enum class TrackerMode { kPattern, kMarker, kCorner };

const char* to_string(TrackerMode mode);

/// Per-tracker channel mix producing the single-channel image the matcher sees.
struct ChannelFilter {
  std::array<double, 3> rgb_weights = {0.2126, 0.7152, 0.0722};
};

class Tracker {
 public:
  int id = 0;
  std::string name;
  TrackerRegion pattern{.half_width = 8.0, .half_height = 8.0};
  TrackerRegion search{.half_width = 32.0, .half_height = 32.0};
  ChannelFilter channel;
  TrackerMode mode = TrackerMode::kPattern;
  int point_group = 0;  ///< The point group (camera or object solve) the tracker belongs to.
  /// Per-frame quality score in [0, 1] (1 is best), for frames that have been scored.
  std::map<int, double> quality;
  /// Per-frame one-sigma position uncertainty in pixels, for frames a tracking run measured. The
  /// solve leans less on the frames that are less certain.
  std::map<int, double> sigma_px;

  // --- User edits (anchors). Each invalidates only the neighbouring engine results. ---

  /// Make `frame` the first frame: samples before it are dropped.
  void set_start(int frame, const Vec2& position);
  /// Make `frame` the last frame: samples after it are dropped.
  void set_end(int frame, const Vec2& position);
  /// Place or move a key. On the start or end frame the position moves and the role stays.
  void set_key(int frame, const Vec2& position);
  /// Remove a user key (not a start or end). False when the frame holds none.
  bool remove_key(int frame);

 private:
  /// A usable sample already sits on `frame` at `position`: making it a start or end moves nothing.
  [[nodiscard]] bool holds_result_at(int frame, const Vec2& position) const;

 public:
  /// Drop everything after `frame`: keys, results and an end. The frame itself stays and becomes
  /// a key (a start stays a start), so tracking can carry on from it. False when it holds no sample.
  bool clear_after(int frame);
  /// Drop everything before `frame`, the mirror of `clear_after` (an end stays an end).
  bool clear_before(int frame);
  /// Turn the end into an ordinary key so tracking can run past it. False when there is no end.
  bool clear_end();
  /// Turn the start into an ordinary key so tracking can run before it. False when there is no start.
  bool clear_start();

  // --- Per-key boxes. A key may carry its own pattern and search boxes; from that frame on (until
  // the next key that carries some) they replace the tracker's own. ---

  /// Give the key at `frame` its own boxes. False when `frame` is not a start, key or end.
  bool set_key_boxes(int frame, const TrackerRegion& pattern_box, const TrackerRegion& search_box);
  /// Drop the key's own boxes. False when it had none.
  bool clear_key_boxes(int frame);
  /// Give every key the boxes `pattern_box` and `search_box` ("copy the box size to every key").
  void apply_boxes_to_all_keys(const TrackerRegion& pattern_box, const TrackerRegion& search_box);
  [[nodiscard]] std::optional<KeyBoxes> key_boxes(int frame) const;
  /// The pattern / search box in force on `frame`: the latest key at or before it that carries
  /// boxes, else the tracker's own.
  [[nodiscard]] TrackerRegion pattern_at(int frame) const;
  [[nodiscard]] TrackerRegion search_at(int frame) const;
  /// The key whose boxes are in force on `frame`, or nothing when the tracker's own are.
  [[nodiscard]] std::optional<int> boxes_frame_at(int frame) const;
  [[nodiscard]] const std::map<int, KeyBoxes>& all_key_boxes() const {
    return key_boxes_;
  }

  // --- Whole-curve edits (merge, split, shift in time). Nothing is replayed or invalidated. ---

  /// Replaces every sample as given. Only the first frame may be a start and only the last an end;
  /// a start or end anywhere else becomes a key.
  void assign_samples(std::map<int, TrackerSample> samples);
  /// Replaces the switched-off ranges and the human decisions about them.
  void assign_ranges(const std::vector<FrameRange>& disabled, const std::vector<FrameRange>& forced_disabled,
                     const std::vector<FrameRange>& forced_enabled);

  // --- Engine results. False (and no change) on an anchor or outside start..end. ---

  bool set_tracked(int frame, const Vec2& position);
  bool set_interpolated(int frame, const Vec2& position);
  /// Mark an engine result invalid, keeping its position. False when the frame has none.
  bool invalidate(int frame);

  // --- Enable / disable ranges: disabled frames keep their samples but are not used. ---

  void disable(FrameRange range);
  void enable(FrameRange range);
  [[nodiscard]] bool is_enabled(int frame) const;
  /// Disabled ranges, sorted, merged, non-overlapping.
  [[nodiscard]] const std::vector<FrameRange>& disabled() const {
    return disabled_;
  }

  // --- Manual range decisions held by a human and beating any proposal until the user clears them.
  void force_disable(FrameRange range);
  void force_enable(FrameRange range);
  void clear_overrides();
  /// Ranges a human decided must stay off no matter what a proposal claims there.
  [[nodiscard]] const std::vector<FrameRange>& forced_disabled() const {
    return forced_disabled_;
  }
  /// Ranges a human decided must stay usable no matter what a proposal leaves off.
  [[nodiscard]] const std::vector<FrameRange>& forced_enabled() const {
    return forced_enabled_;
  }
  [[nodiscard]] bool is_forced_disabled(int frame) const;
  [[nodiscard]] bool is_forced_enabled(int frame) const;

  // --- Queries. ---

  [[nodiscard]] std::optional<TrackerSample> sample(int frame) const;
  [[nodiscard]] const std::map<int, TrackerSample>& samples() const {
    return samples_;
  }
  /// True when the frame holds a position a solve may use: any state but invalid, and enabled.
  [[nodiscard]] bool usable(int frame) const;
  /// True when the frame is invalid because an anchor next to it was edited after it was tracked
  /// (its old position is kept as a hint), as opposed to lost or marked invalid by hand. Not saved:
  /// a reloaded project shows such frames as plain invalid.
  [[nodiscard]] bool is_outdated(int frame) const;
  /// Where to show the tracker on `frame`, or nothing when the frame holds no sample. A result is shown where it is.
  /// A frame left without one (lost for a frame, or outside the tracked stretch) is shown on the straight line between
  /// the nearest results on each side, or at the nearest one when there is only one side: its stored hint can be far
  /// away (an old pass's guess), and a mark drawn there jumps. A frame made stale by an anchor edit keeps its own.
  [[nodiscard]] std::optional<Vec2> shown_position(int frame) const;
  /// The straight-line estimate above for `frame` from the nearest usable-state results (not invalid) on each side;
  /// nothing when the tracker has none.
  [[nodiscard]] std::optional<Vec2> between_results(int frame) const;

  [[nodiscard]] nlohmann::json to_json() const;
  [[nodiscard]] static Result<Tracker> from_json(const nlohmann::json& json);

 private:
  void invalidate_around(int frame);
  [[nodiscard]] const KeyBoxes* boxes_in_force(int frame) const;
  bool set_result(int frame, const Vec2& position, TrackerState state);

  std::map<int, TrackerSample> samples_;
  std::map<int, KeyBoxes> key_boxes_;  ///< Per-key boxes; only anchors have them.
  std::set<int> outdated_;  ///< Frames invalidated by an anchor edit; see is_outdated.
  std::vector<FrameRange> disabled_;
  /// Ranges decided by a human and beating every proposal until cleared by hand.
  std::vector<FrameRange> forced_disabled_;
  /// Ranges decided usable again against the same proposals above.
  std::vector<FrameRange> forced_enabled_;
};

}  // namespace librecam
