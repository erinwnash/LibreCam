#pragma once

// The 3D view's transform manipulator (Qt-free): move, rotate and scale handles on a selected proxy, in world, local
// or view space, with snapping. Everything is worked out on the screen from where the view puts world points
// (`ManipView::project`), so it stays right in every view the 3D view draws: perspective or straight-on,
// through the camera with the picture zoomed, or through the lens.
//
//  - Move: an arrow per axis drags along that axis; the centre square drags in the screen's plane.
//  - Rotate: a ring per axis turns about it; the outer ring turns about the line of sight.
//  - Scale: a handle per axis of the object's own frame scales that axis (scale is always local: a proxy's size
//    is along its own axes); the centre scales all three together.
//
// Snapping rounds the move to a step along each axis, the turn to a number of degrees, the scale to a step.

#include <Eigen/Core>
#include <array>
#include <functional>
#include <optional>
#include <vector>

#include "librecam/geometry.hpp"

namespace librecam {

enum class ManipMode { kMove, kRotate, kScale };
enum class ManipSpace { kWorld, kLocal, kView };
enum class ManipHandle { kNone, kX, kY, kZ, kFree };

[[nodiscard]] const char* to_string(ManipMode mode);
[[nodiscard]] const char* to_string(ManipSpace space);

/// What the manipulator needs of the view: where a world point lands on the widget (nothing behind the eye), and the
/// view's own axes in the world (right, down, and forward: from the eye into the scene).
struct ManipView {
  std::function<std::optional<Vec2>(const Vec3&)> project;
  Vec3 right = Vec3::UnitX();
  Vec3 down = -Vec3::UnitY();
  Vec3 forward = -Vec3::UnitZ();
};

/// The object handled: where its handles sit (the proxy's base), its turn, its size along its own axes.
struct ManipState {
  Vec3 origin = Vec3::Zero();
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  Vec3 size = Vec3::Ones();
};

struct ManipSnap {
  double move = 0.0;     ///< World units; 0: no snapping.
  double degrees = 0.0;  ///< 0: no snapping.
  double scale = 0.0;    ///< Factor step (0.1 rounds to 1.0, 1.1, ...); 0: no snapping.
};

/// The handle axes in the world (columns X, Y, Z) for a space. Scale always uses the object's own axes.
[[nodiscard]] Eigen::Matrix3d manip_axes(ManipMode mode, ManipSpace space, const ManipState& state,
                                         const ManipView& view);

/// The handles' length in world units for them to be `pixels` long on the widget at the origin (1 when the origin
/// cannot be seen).
[[nodiscard]] double manip_length(const ManipState& state, const ManipView& view, double pixels);

/// The ring a rotate handle is drawn as: `segments` points about `axis` (world) through the origin, on the widget.
/// Points behind the eye are left out.
[[nodiscard]] std::vector<Vec2> manip_ring(const Vec3& origin, const Vec3& axis, double radius, const ManipView& view,
                                           int segments = 64);

/// The handle under the mouse, within `tolerance` pixels; kNone when there is none.
[[nodiscard]] ManipHandle pick_manip_handle(ManipMode mode, ManipSpace space, const ManipState& state,
                                            const ManipView& view, double length, const Vec2& mouse,
                                            double tolerance = 8.0);

/// The state after dragging `handle` from `press` to `now` (widget pixels), starting from `start`. The axes are
/// those of `start`, so a drag does not chase its own turn.
[[nodiscard]] ManipState manip_drag(ManipMode mode, ManipSpace space, ManipHandle handle, const ManipState& start,
                                    const ManipView& view, double length, const Vec2& press, const Vec2& now,
                                    const ManipSnap& snap = {});

/// Angles about world X, then Y, then Z, in degrees, for R = Rz * Ry * Rx (as Session::set_proxy_rotation takes),
/// and back.
[[nodiscard]] Vec3 manip_xyz_degrees(const Eigen::Matrix3d& rotation);
[[nodiscard]] Eigen::Matrix3d manip_rotation_from_xyz(const Vec3& degrees);

}  // namespace librecam
