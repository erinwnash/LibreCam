#pragma once

// Reading triangle geometry for proxies from OBJ, FBX and Alembic files. Whatever the file holds is
// triangulated, put in one mesh, and moved so its origin is the middle of its base: x and z centred, the
// lowest point on y = 0 (y is up). Scale is the file's own; the proxy's size scales it.

#include <filesystem>

#include "librecam/proxy_mesh.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// By extension: .obj, .fbx (ufbx, MIT) or .abc (Ogawa archives, through the Alembic library).
[[nodiscard]] Result<ProxyMesh> load_proxy_mesh(const std::filesystem::path& path);

/// The mesh of an OBJ file's text; negative indices and polygons are handled.
[[nodiscard]] Result<ProxyMesh> parse_obj(const std::string& text);

/// Moves the mesh so its base is on y = 0 and its middle on x = z = 0.
[[nodiscard]] ProxyMesh with_base_origin(ProxyMesh mesh);

}  // namespace librecam
