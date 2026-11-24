#include "librecam/proxy_shapes.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace librecam {

namespace {

const ProxyShape& unit_box() {
  static const ProxyShape m = [] {
    ProxyShape out;
    for (int i = 0; i < 8; ++i) {
      out.v.emplace_back((i & 1) ? 0.5 : -0.5, (i & 2) ? 0.5 : -0.5, (i & 4) ? 0.5 : -0.5);
    }
    const int quads[6][4] = {{0, 1, 3, 2}, {4, 6, 7, 5}, {0, 2, 6, 4}, {1, 5, 7, 3}, {0, 4, 5, 1}, {2, 3, 7, 6}};
    for (const auto& q : quads) {
      out.t.push_back({q[0], q[1], q[2]});
      out.t.push_back({q[0], q[2], q[3]});
    }
    for (int i = 0; i < 8; ++i) {
      for (int axis = 0; axis < 3; ++axis) {
        if (((i >> axis) & 1) == 0) {
          out.e.push_back({i, i | (1 << axis)});
        }
      }
    }
    return out;
  }();
  return m;
}

// A cone standing on its point: the apex at the bottom (y = -0.5), the circle at the top (y = +0.5).
const ProxyShape& unit_cone() {
  static const ProxyShape m = [] {
    ProxyShape out;
    constexpr int kSides = 28;
    out.v.emplace_back(0.0, -0.5, 0.0);  // 0: the apex
    out.v.emplace_back(0.0, 0.5, 0.0);   // 1: the middle of the circle
    for (int i = 0; i < kSides; ++i) {
      const double a = 2.0 * 3.14159265358979323846 * i / kSides;
      out.v.emplace_back(0.5 * std::cos(a), 0.5, 0.5 * std::sin(a));
    }
    for (int i = 0; i < kSides; ++i) {
      const int a = 2 + i;
      const int b = 2 + (i + 1) % kSides;
      out.t.push_back({0, b, a});
      out.t.push_back({1, a, b});
      out.e.push_back({a, b});
      if (i % 4 == 0) {
        out.e.push_back({0, a});
      }
    }
    return out;
  }();
  return m;
}

// A cylinder standing on its base: y from -0.5 to +0.5, radius 0.5.
const ProxyShape& unit_cylinder() {
  static const ProxyShape m = [] {
    ProxyShape out;
    constexpr int kSides = 28;
    out.v.emplace_back(0.0, -0.5, 0.0);  // 0: middle of the bottom
    out.v.emplace_back(0.0, 0.5, 0.0);   // 1: middle of the top
    for (int i = 0; i < kSides; ++i) {
      const double a = 2.0 * 3.14159265358979323846 * i / kSides;
      out.v.emplace_back(0.5 * std::cos(a), -0.5, 0.5 * std::sin(a));  // 2 + i: bottom ring
      out.v.emplace_back(0.5 * std::cos(a), 0.5, 0.5 * std::sin(a));   // 2 + kSides + i: top ring
    }
    for (int i = 0; i < kSides; ++i) {
      const int b0 = 2 + i;
      const int t0 = 2 + kSides + i;
      const int b1 = 2 + (i + 1) % kSides;
      const int t1 = 2 + kSides + (i + 1) % kSides;
      out.t.push_back({0, b1, b0});
      out.t.push_back({1, t0, t1});
      out.t.push_back({b0, b1, t1});
      out.t.push_back({b0, t1, t0});
      out.e.push_back({b0, b1});
      out.e.push_back({t0, t1});
      if (i % 4 == 0) {
        out.e.push_back({b0, t0});
      }
    }
    return out;
  }();
  return m;
}

// A sphere of diameter 1 around the origin, from rings of latitude.
const ProxyShape& unit_sphere() {
  static const ProxyShape m = [] {
    ProxyShape out;
    constexpr int kRings = 10;  // latitudes between the poles
    constexpr int kSides = 20;
    out.v.emplace_back(0.0, -0.5, 0.0);  // 0: south pole
    out.v.emplace_back(0.0, 0.5, 0.0);   // 1: north pole
    const auto ring_vertex = [&](int ring, int i) { return 2 + (ring - 1) * kSides + (i % kSides); };
    for (int ring = 1; ring <= kRings; ++ring) {
      const double lat = -3.14159265358979323846 / 2.0 + 3.14159265358979323846 * ring / (kRings + 1);
      for (int i = 0; i < kSides; ++i) {
        const double a = 2.0 * 3.14159265358979323846 * i / kSides;
        out.v.emplace_back(0.5 * std::cos(lat) * std::cos(a), 0.5 * std::sin(lat), 0.5 * std::cos(lat) * std::sin(a));
      }
    }
    for (int i = 0; i < kSides; ++i) {
      out.t.push_back({0, ring_vertex(1, i + 1), ring_vertex(1, i)});
      out.t.push_back({1, ring_vertex(kRings, i), ring_vertex(kRings, i + 1)});
      for (int ring = 1; ring < kRings; ++ring) {
        out.t.push_back({ring_vertex(ring, i), ring_vertex(ring, i + 1), ring_vertex(ring + 1, i + 1)});
        out.t.push_back({ring_vertex(ring, i), ring_vertex(ring + 1, i + 1), ring_vertex(ring + 1, i)});
      }
    }
    for (int ring = 1; ring <= kRings; ring += 3) {
      for (int i = 0; i < kSides; ++i) {
        out.e.push_back({ring_vertex(ring, i), ring_vertex(ring, i + 1)});
      }
    }
    for (int i = 0; i < kSides; i += 5) {
      out.e.push_back({0, ring_vertex(1, i)});
      for (int ring = 1; ring < kRings; ++ring) {
        out.e.push_back({ring_vertex(ring, i), ring_vertex(ring + 1, i)});
      }
      out.e.push_back({ring_vertex(kRings, i), 1});
    }
    return out;
  }();
  return m;
}

const ProxyShape& unit_plane() {
  static const ProxyShape m = [] {
    ProxyShape out;
    out.v = {{-0.5, 0.0, -0.5}, {0.5, 0.0, -0.5}, {0.5, 0.0, 0.5}, {-0.5, 0.0, 0.5}};
    out.t = {{0, 1, 2}, {0, 2, 3}};
    out.e = {{0, 1}, {1, 2}, {2, 3}, {3, 0}};
    return out;
  }();
  return m;
}

// Each triangle turned to face outwards (anticlockwise seen from outside): away from the middle for the solids,
// which are all convex around the origin, and up (+Y) for the plane.
ProxyShape outward(ProxyShape shape, bool flat) {
  for (auto& tri : shape.t) {
    const Vec3& a = shape.v[static_cast<std::size_t>(tri[0])];
    const Vec3& b = shape.v[static_cast<std::size_t>(tri[1])];
    const Vec3& c = shape.v[static_cast<std::size_t>(tri[2])];
    const Vec3 normal = (b - a).cross(c - a);
    const Vec3 out = flat ? Vec3::UnitY() : Vec3((a + b + c) / 3.0);
    if (normal.dot(out) < 0.0) {
      std::swap(tri[1], tri[2]);
    }
  }
  return shape;
}

}  // namespace

const ProxyShape* proxy_shape(std::string_view kind) {
  static const ProxyShape box = outward(unit_box(), false);
  static const ProxyShape cone = outward(unit_cone(), false);
  static const ProxyShape cylinder = outward(unit_cylinder(), false);
  static const ProxyShape sphere = outward(unit_sphere(), false);
  static const ProxyShape plane = outward(unit_plane(), true);
  if (kind == "box") {
    return &box;
  }
  if (kind == "cone") {
    return &cone;
  }
  if (kind == "cylinder") {
    return &cylinder;
  }
  if (kind == "sphere") {
    return &sphere;
  }
  if (kind == "plane") {
    return &plane;
  }
  return nullptr;
}

ProxyShape ground_grid(double half_size, int cells_per_side) {
  ProxyShape out;
  const int n = std::max(1, cells_per_side);
  const double step = half_size / n;
  for (int j = -n; j <= n; ++j) {
    for (int i = -n; i <= n; ++i) {
      out.v.emplace_back(i * step, 0.0, j * step);
    }
  }
  const int row = 2 * n + 1;
  for (int j = 0; j < 2 * n; ++j) {
    for (int i = 0; i < 2 * n; ++i) {
      const int a = j * row + i;
      // Wound so the face looks up (+Y): (a, a + row, a + 1) turns anticlockwise seen from above.
      out.t.push_back({a, a + row, a + 1});
      out.t.push_back({a + 1, a + row, a + row + 1});
    }
  }
  return out;
}

}  // namespace librecam
