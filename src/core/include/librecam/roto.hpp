#pragma once

// Roto masks: closed bezier shapes drawn over the plate to say "ignore the points in here" (a person walking
// through, a car, a reflection). Each control point carries its own keyframes, so one point can be fixed on a
// frame without touching the others; between a point's keys its position and tangents are interpolated smoothly,
// and outside them the nearest key holds. A shape can be tracked to the object it covers (see
// librecam/track/roto_track.hpp), which keys every point on every tracked frame.
//
// Everything is in plate pixels as tracked. Masks are kept in the project (extra["roto_masks"]) as JSON.

#include <map>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "librecam/geometry.hpp"
#include "librecam/result.hpp"
#include "librecam/tracker.hpp"

namespace librecam {

/// A control point on one frame: where it is, and its two bezier handles as offsets from it (zero: a corner).
/// `in` shapes the segment arriving from the previous point, `out` the one leaving towards the next.
struct RotoVertex {
  Vec2 point = Vec2::Zero();
  Vec2 in = Vec2::Zero();
  Vec2 out = Vec2::Zero();
};

/// One control point of a shape: its keys by frame. Never empty in a valid shape.
struct RotoPoint {
  std::map<int, RotoVertex> keys;
};

struct RotoShape {
  int id = 0;
  std::string name;
  bool enabled = true;
  /// Covers everything outside the outline instead of inside it.
  bool inverted = false;
  /// The covered area reaches this far past the outline (pixels), so a point at the edge of an object counts as
  /// on it. Zero: the outline itself.
  double grow_px = 0.0;
  /// Frames the mask works on; unset: every frame.
  std::optional<FrameRange> life;
  std::vector<RotoPoint> points;  ///< In order around the outline; it closes from the last back to the first.
};

/// A point's place and handles on `frame`: interpolated between its keys (smooth when it has three or more, along a
/// straight line with two), the nearest key outside them.
[[nodiscard]] RotoVertex point_at(const RotoPoint& point, int frame);
/// Every point of the shape on `frame`.
[[nodiscard]] std::vector<RotoVertex> shape_at(const RotoShape& shape, int frame);

/// Keys every point of the shape on `frame`. A shape with no points takes as many as `vertices` has; otherwise the
/// count must match (false and nothing changed when it does not).
bool key_shape(RotoShape& shape, int frame, std::span<const RotoVertex> vertices);
/// Keys one point on `frame`. False when there is no such point.
bool key_point(RotoShape& shape, std::size_t index, int frame, const RotoVertex& vertex);
/// Moves every point by `delta` on `frame`, keying them all there.
void move_shape(RotoShape& shape, int frame, const Vec2& delta);
/// Removes one point's key on `frame`. False when it has none there, or it is the point's only key.
bool remove_point_key(RotoShape& shape, std::size_t index, int frame);
/// Removes every point's key on `frame` (a point whose only key it is keeps it). Returns how many were removed.
int remove_shape_key(RotoShape& shape, int frame);
/// Removes the keys of every point on the frames from `first` to `last` (each point keeps at least one).
int remove_shape_keys(RotoShape& shape, int first, int last);
[[nodiscard]] std::set<int> point_key_frames(const RotoShape& shape, std::size_t index);
/// Frames where at least one point has a key.
[[nodiscard]] std::set<int> shape_key_frames(const RotoShape& shape);

/// Adds a point on the segment leaving point `segment`, at curve parameter `t` (0..1), splitting the bezier so the
/// outline is unchanged. The new point is keyed on every frame any point of the shape is keyed, and the handles of
/// its neighbours are keyed there too. False when the segment does not exist or `t` is not inside (0, 1).
bool insert_point(RotoShape& shape, std::size_t segment, double t);
/// Removes a point. False when there is no such point.
bool remove_point(RotoShape& shape, std::size_t index);

/// The outline as a closed polygon: `steps` samples on each segment, starting at each point.
[[nodiscard]] std::vector<Vec2> roto_outline(std::span<const RotoVertex> vertices, int steps = 16);
/// Point on segment `segment` (leaving that point) at parameter `t`.
[[nodiscard]] Vec2 roto_segment_point(std::span<const RotoVertex> vertices, std::size_t segment, double t);
/// Whether `p` is inside a closed polygon (even-odd).
[[nodiscard]] bool outline_contains(std::span<const Vec2> outline, const Vec2& p);
/// Distance from `p` to the nearest edge of a closed polygon.
[[nodiscard]] double distance_to_outline(std::span<const Vec2> outline, const Vec2& p);
/// The segment of a shape nearest to `p` on `frame`, its parameter there and the distance: for inserting a point
/// where the user clicked. Unset for a shape of fewer than two points.
struct RotoSegmentHit {
  std::size_t segment = 0;
  double t = 0.0;
  double distance = 0.0;
};
[[nodiscard]] std::optional<RotoSegmentHit> nearest_segment(std::span<const RotoVertex> vertices, const Vec2& p);

/// Whether the mask covers `p` on `frame`: switched on, in its life, at least three points, and `p` inside the
/// outline grown by `grow_px` (outside it, when inverted).
[[nodiscard]] bool roto_covers(const RotoShape& shape, int frame, const Vec2& p);
/// Whether any of the masks covers `p` on `frame`.
[[nodiscard]] bool any_roto_covers(std::span<const RotoShape> shapes, int frame, const Vec2& p);

[[nodiscard]] int next_roto_id(std::span<const RotoShape> shapes);

/// JSON array of masks, as kept in the project.
[[nodiscard]] nlohmann::json roto_to_json(std::span<const RotoShape> shapes);
/// Reads what `roto_to_json` wrote. An error, with what is wrong, for anything else.
[[nodiscard]] Result<std::vector<RotoShape>> roto_from_json(const nlohmann::json& j);

}  // namespace librecam
