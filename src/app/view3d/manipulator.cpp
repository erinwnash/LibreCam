#include "view3d/manipulator.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace librecam {

namespace {

constexpr double kToRad = std::numbers::pi / 180.0;
constexpr double kFreeSquare = 0.18;  // the centre handle's half size, as a share of the handle length
constexpr double kOuterRing = 1.25;   // the view ring's radius, as a share of the handle length

double snapped(double v, double step) {
  return step > 0.0 ? step * std::round(v / step) : v;
}

double segment_distance(const Vec2& p, const Vec2& a, const Vec2& b) {
  const Vec2 ab = b - a;
  const double len2 = ab.squaredNorm();
  const double t = len2 > 1e-12 ? std::clamp((p - a).dot(ab) / len2, 0.0, 1.0) : 0.0;
  return (p - (a + t * ab)).norm();
}

double polyline_distance(const Vec2& p, const std::vector<Vec2>& ring) {
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i + 1 < ring.size(); ++i) {
    best = std::min(best, segment_distance(p, ring[i], ring[i + 1]));
  }
  if (ring.size() > 2) {
    best = std::min(best, segment_distance(p, ring.back(), ring.front()));
  }
  return best;
}

int axis_index(ManipHandle h) {
  switch (h) {
    case ManipHandle::kX:
      return 0;
    case ManipHandle::kY:
      return 1;
    case ManipHandle::kZ:
      return 2;
    default:
      return -1;
  }
}

/// Signed angle from a to b on the widget (y down), radians.
double screen_angle(const Vec2& a, const Vec2& b) {
  return std::atan2(a.x() * b.y() - a.y() * b.x(), a.dot(b));
}

}  // namespace

const char* to_string(ManipMode mode) {
  switch (mode) {
    case ManipMode::kMove:
      return "move";
    case ManipMode::kRotate:
      return "rotate";
    case ManipMode::kScale:
      return "scale";
  }
  return "move";
}

const char* to_string(ManipSpace space) {
  switch (space) {
    case ManipSpace::kWorld:
      return "world";
    case ManipSpace::kLocal:
      return "local";
    case ManipSpace::kView:
      return "view";
  }
  return "world";
}

Eigen::Matrix3d manip_axes(ManipMode mode, ManipSpace space, const ManipState& state, const ManipView& view) {
  if (mode == ManipMode::kScale || space == ManipSpace::kLocal) {
    return state.rotation;
  }
  if (space == ManipSpace::kView) {
    // X right, Y up on the screen, Z towards the viewer: a right-handed frame.
    Eigen::Matrix3d m;
    m.col(0) = view.right.normalized();
    m.col(1) = -view.down.normalized();
    m.col(2) = -view.forward.normalized();
    return m;
  }
  return Eigen::Matrix3d::Identity();
}

double manip_length(const ManipState& state, const ManipView& view, double pixels) {
  const auto o = view.project(state.origin);
  const auto r = view.project(state.origin + view.right.normalized());
  if (!o || !r) {
    return 1.0;
  }
  const double per_unit = (*r - *o).norm();
  return per_unit > 1e-9 ? pixels / per_unit : 1.0;
}

std::vector<Vec2> manip_ring(const Vec3& origin, const Vec3& axis, double radius, const ManipView& view,
                             int segments) {
  const Vec3 a = axis.normalized();
  Vec3 u = a.cross(std::abs(a.x()) < 0.9 ? Vec3::UnitX() : Vec3::UnitY()).normalized();
  const Vec3 v = a.cross(u);
  std::vector<Vec2> out;
  for (int i = 0; i < segments; ++i) {
    const double t = 2.0 * std::numbers::pi * i / segments;
    if (const auto p = view.project(origin + radius * (std::cos(t) * u + std::sin(t) * v))) {
      out.push_back(*p);
    }
  }
  return out;
}

ManipHandle pick_manip_handle(ManipMode mode, ManipSpace space, const ManipState& state, const ManipView& view,
                              double length, const Vec2& mouse, double tolerance) {
  const auto o = view.project(state.origin);
  if (!o) {
    return ManipHandle::kNone;
  }
  const Eigen::Matrix3d axes = manip_axes(mode, space, state, view);
  ManipHandle best = ManipHandle::kNone;
  double best_d = tolerance;
  const auto consider = [&](ManipHandle h, double d) {
    if (d <= best_d) {
      best_d = d;
      best = h;
    }
  };
  if (mode == ManipMode::kRotate) {
    for (int k = 0; k < 3; ++k) {
      consider(static_cast<ManipHandle>(k + 1), polyline_distance(mouse, manip_ring(state.origin, axes.col(k), length,
                                                                                   view)));
    }
    consider(ManipHandle::kFree,
             polyline_distance(mouse, manip_ring(state.origin, view.forward, kOuterRing * length, view)));
    return best;
  }
  // The centre square wins over the arrows where they meet.
  const auto edge = view.project(state.origin + kFreeSquare * length * view.right.normalized());
  const double half = edge ? (*edge - *o).norm() : tolerance;
  if ((mouse - *o).cwiseAbs().maxCoeff() <= std::max(half, tolerance)) {
    return ManipHandle::kFree;
  }
  for (int k = 0; k < 3; ++k) {
    if (const auto tip = view.project(state.origin + length * axes.col(k))) {
      consider(static_cast<ManipHandle>(k + 1), segment_distance(mouse, *o, *tip));
    }
  }
  return best;
}

ManipState manip_drag(ManipMode mode, ManipSpace space, ManipHandle handle, const ManipState& start,
                      const ManipView& view, double length, const Vec2& press, const Vec2& now,
                      const ManipSnap& snap) {
  ManipState out = start;
  const auto o = view.project(start.origin);
  if (!o || handle == ManipHandle::kNone || !(length > 0.0)) {
    return out;
  }
  const Eigen::Matrix3d axes = manip_axes(mode, space, start, view);
  const int k = axis_index(handle);
  const Vec2 moved = now - press;

  // The handle's axis on the widget: pixels per `length` along it.
  const auto screen_axis = [&](int axis) -> std::optional<Vec2> {
    const auto tip = view.project(start.origin + length * axes.col(axis));
    if (!tip) {
      return std::nullopt;
    }
    const Vec2 d = *tip - *o;
    return d.norm() > 1e-6 ? std::optional<Vec2>(d) : std::nullopt;
  };

  switch (mode) {
    case ManipMode::kMove: {
      if (k >= 0) {
        const auto d = screen_axis(k);
        if (!d) {
          return out;  // the axis points at the viewer: no way to drag along it here
        }
        const double t = snapped(moved.dot(*d) / d->squaredNorm() * length, snap.move);
        out.origin = start.origin + t * axes.col(k);
      } else {
        // In the screen's plane through the origin, world units per pixel at its depth.
        const auto r = view.project(start.origin + length * view.right.normalized());
        if (!r || (*r - *o).norm() < 1e-9) {
          return out;
        }
        const double per_pixel = length / (*r - *o).norm();
        Vec3 delta = per_pixel * (moved.x() * view.right.normalized() + moved.y() * view.down.normalized());
        if (snap.move > 0.0) {
          // Snapped along the space's axes, so a snapped move lands on the grid of the space shown.
          const Vec3 local = axes.transpose() * delta;
          delta = axes * Vec3(snapped(local.x(), snap.move), snapped(local.y(), snap.move),
                              snapped(local.z(), snap.move));
        }
        out.origin = start.origin + delta;
      }
      return out;
    }
    case ManipMode::kRotate: {
      const Vec3 axis = k >= 0 ? Vec3(axes.col(k)) : view.forward.normalized();
      const Vec2 a = press - *o;
      const Vec2 b = now - *o;
      if (a.norm() < 1.0 || b.norm() < 1.0) {
        return out;
      }
      // A right-handed turn about an axis pointing at the viewer is anticlockwise as seen, which on a y-down widget
      // is a negative screen angle; about one pointing away, a positive one.
      const double facing = axis.dot(view.forward.normalized());
      double theta = screen_angle(a, b) * (facing < 0.0 ? -1.0 : 1.0);
      if (std::abs(facing) < 0.05) {
        // The axis lies in the screen: the ring is seen edge on, so the drag across it turns instead.
        const auto d = screen_axis(k >= 0 ? k : 0);
        if (d) {
          const Vec2 across(-d->y(), d->x());
          theta = moved.dot(across.normalized()) / std::max(1.0, d->norm()) * 0.5 * std::numbers::pi;
        }
      }
      theta = snapped(theta / kToRad, snap.degrees) * kToRad;
      out.rotation = Eigen::AngleAxisd(theta, axis.normalized()).toRotationMatrix() * start.rotation;
      return out;
    }
    case ManipMode::kScale: {
      constexpr double kMinFactor = 0.01;
      if (k >= 0) {
        const auto d = screen_axis(k);
        if (!d) {
          return out;
        }
        double factor = 1.0 + moved.dot(*d) / d->squaredNorm();
        factor = std::max(kMinFactor, snapped(factor, snap.scale));
        out.size[k] = start.size[k] * factor;
      } else {
        const double from = (press - *o).norm();
        if (from < 1.0) {
          return out;
        }
        const double factor = std::max(kMinFactor, snapped((now - *o).norm() / from, snap.scale));
        out.size = start.size * factor;
      }
      return out;
    }
  }
  return out;
}

Vec3 manip_xyz_degrees(const Eigen::Matrix3d& r) {
  // R = Rz(c) * Ry(b) * Rx(a): r(2,0) = -sin b, r(2,1) = cos b sin a, r(2,2) = cos b cos a, r(1,0) = sin c cos b,
  // r(0,0) = cos c cos b.
  const double sb = std::clamp(-r(2, 0), -1.0, 1.0);
  const double b = std::asin(sb);
  double a = 0.0;
  double c = 0.0;
  if (std::abs(sb) < 1.0 - 1e-9) {
    a = std::atan2(r(2, 1), r(2, 2));
    c = std::atan2(r(1, 0), r(0, 0));
  } else {
    // Gimbal lock: only a - c (or a + c) is known; put it all in a.
    a = std::atan2(-r(1, 2), r(1, 1));
  }
  return Vec3(a, b, c) / kToRad;
}

Eigen::Matrix3d manip_rotation_from_xyz(const Vec3& d) {
  return (Eigen::AngleAxisd(d.z() * kToRad, Vec3::UnitZ()) * Eigen::AngleAxisd(d.y() * kToRad, Vec3::UnitY()) *
          Eigen::AngleAxisd(d.x() * kToRad, Vec3::UnitX()))
      .toRotationMatrix();
}

}  // namespace librecam
