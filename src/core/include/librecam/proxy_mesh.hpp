#pragma once

// Imported proxy geometry: triangles, in the mesh's own units, y up, with its origin at the middle of
// its base (the lowest point on y = 0, centred on x and z), so a proxy sits on the point it is placed on.

#include <array>
#include <vector>

#include "librecam/geometry.hpp"

namespace librecam {

struct ProxyMesh {
  std::vector<Vec3> vertices;
  std::vector<std::array<int, 3>> triangles;
};

}  // namespace librecam
