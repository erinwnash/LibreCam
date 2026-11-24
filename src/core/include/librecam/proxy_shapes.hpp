#pragma once

// The built-in proxy shapes, in their own space: y up, size 1 on each axis (scaled by a proxy's size), centred on
// the origin (a box, cone, cylinder or sphere; it is raised by half its height to stand on its point) or lying in
// y = 0 (a plane). The 3D view draws them and the exporters write them, so a proxy is the same shape in both.

#include <array>
#include <string_view>
#include <vector>

#include "librecam/geometry.hpp"

namespace librecam {

struct ProxyShape {
  std::vector<Vec3> v;
  std::vector<std::array<int, 3>> t;  ///< Triangles, wound anticlockwise seen from outside.
  std::vector<std::array<int, 2>> e;  ///< Lines for a wire view; empty: take the triangle edges.
};

/// "box", "cone" (point down, circle up), "cylinder", "sphere" or "plane"; null for any other kind.
[[nodiscard]] const ProxyShape* proxy_shape(std::string_view kind);

/// The ground as a mesh: a square grid in y = 0 from -half_size to +half_size on x and z, `cells_per_side` cells
/// from the middle to each edge (at least one), facing +Y.
[[nodiscard]] ProxyShape ground_grid(double half_size, int cells_per_side);

}  // namespace librecam
