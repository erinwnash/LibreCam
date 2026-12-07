#include "librecam/export/proxy_mesh_io.hpp"

#include <Alembic/Abc/All.h>
#include <Alembic/AbcCoreOgawa/All.h>
#include <Alembic/AbcGeom/All.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>

#include "ufbx.h"

namespace librecam {

namespace {

namespace Abc = Alembic::Abc;
namespace Geom = Alembic::AbcGeom;

std::string lower(std::string text) {
  std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return text;
}

// ----- Alembic -----------------------------------------------------------------------------------

using Matrix4 = Eigen::Matrix<double, 4, 4, Eigen::RowMajor>;

void collect_abc(const Abc::IObject& object, const Matrix4& parent, ProxyMesh& out) {
  Matrix4 here = parent;
  if (Geom::IXform::matches(object.getHeader())) {
    Geom::IXform xform(object, Abc::kWrapExisting);
    Geom::XformSample sample;
    xform.getSchema().get(sample, Abc::ISampleSelector(Abc::index_t{0}));
    const Imath::M44d m = sample.getMatrix();
    Matrix4 local;
    for (int r = 0; r < 4; ++r) {
      for (int c = 0; c < 4; ++c) {
        local(r, c) = m[r][c];
      }
    }
    // Alembic matrices act on row vectors: v' = v * M, so the column-vector form is the transpose.
    here = parent * local.transpose();
  } else if (Geom::IPolyMesh::matches(object.getHeader())) {
    Geom::IPolyMesh mesh(object, Abc::kWrapExisting);
    Geom::IPolyMeshSchema::Sample sample;
    mesh.getSchema().get(sample, Abc::ISampleSelector(Abc::index_t{0}));
    const Abc::P3fArraySamplePtr positions = sample.getPositions();
    const Abc::Int32ArraySamplePtr indices = sample.getFaceIndices();
    const Abc::Int32ArraySamplePtr counts = sample.getFaceCounts();
    if (positions && indices && counts) {
      const int base = static_cast<int>(out.vertices.size());
      for (std::size_t i = 0; i < positions->size(); ++i) {
        const Imath::V3f& p = (*positions)[i];
        const Eigen::Vector4d world = parent * Eigen::Vector4d(p.x, p.y, p.z, 1.0);
        out.vertices.emplace_back(world.x(), world.y(), world.z());
      }
      std::size_t at = 0;
      for (std::size_t f = 0; f < counts->size(); ++f) {
        const int n = (*counts)[f];
        for (int k = 1; k + 1 < n; ++k) {
          out.triangles.push_back({base + (*indices)[at], base + (*indices)[at + static_cast<std::size_t>(k)],
                                   base + (*indices)[at + static_cast<std::size_t>(k) + 1]});
        }
        at += static_cast<std::size_t>(std::max(n, 0));
      }
    }
  }
  for (std::size_t i = 0; i < object.getNumChildren(); ++i) {
    collect_abc(object.getChild(i), here, out);
  }
}

Result<ProxyMesh> load_abc(const std::filesystem::path& path) {
  try {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
      return Error{"The Alembic file could not be opened: " + path.string()};
    }
    std::vector<std::istream*> streams{&file};
    Abc::IArchive archive(Alembic::AbcCoreOgawa::ReadArchive(streams), path.string(), Abc::ErrorHandler::kThrowPolicy);
    ProxyMesh mesh;
    collect_abc(archive.getTop(), Matrix4::Identity(), mesh);
    if (mesh.triangles.empty()) {
      return Error{"The Alembic file holds no polygon mesh (only Ogawa archives with meshes are read)."};
    }
    return mesh;
  } catch (const std::exception& e) {
    return Error{std::string("Alembic could not read the file: ") + e.what()};
  }
}

// ----- FBX ---------------------------------------------------------------------------------------

Result<ProxyMesh> load_fbx(const std::filesystem::path& path) {
  ufbx_load_opts options = {};
  options.target_axes = ufbx_axes_right_handed_y_up;
  options.target_unit_meters = 1.0;
  ufbx_error error;
  ufbx_scene* scene = ufbx_load_file(path.string().c_str(), &options, &error);
  if (scene == nullptr) {
    return Error{std::string("The FBX file could not be read: ") + error.description.data};
  }
  ProxyMesh out;
  for (std::size_t n = 0; n < scene->nodes.count; ++n) {
    const ufbx_node* node = scene->nodes.data[n];
    const ufbx_mesh* mesh = node->mesh;
    if (mesh == nullptr) {
      continue;
    }
    const int base = static_cast<int>(out.vertices.size());
    for (std::size_t i = 0; i < mesh->num_vertices; ++i) {
      const ufbx_vec3 p = ufbx_transform_position(&node->geometry_to_world, mesh->vertices.data[i]);
      out.vertices.emplace_back(p.x, p.y, p.z);
    }
    std::vector<uint32_t> corners(static_cast<std::size_t>(mesh->max_face_triangles) * 3);
    for (std::size_t f = 0; f < mesh->faces.count; ++f) {
      const std::size_t triangles = ufbx_triangulate_face(corners.data(), corners.size(), mesh, mesh->faces.data[f]);
      for (std::size_t t = 0; t < triangles; ++t) {
        out.triangles.push_back({base + static_cast<int>(mesh->vertex_indices.data[corners[3 * t]]),
                                 base + static_cast<int>(mesh->vertex_indices.data[corners[3 * t + 1]]),
                                 base + static_cast<int>(mesh->vertex_indices.data[corners[3 * t + 2]])});
      }
    }
  }
  ufbx_free_scene(scene);
  if (out.triangles.empty()) {
    return Error{"The FBX file holds no polygon mesh."};
  }
  return out;
}

std::string read_file(const std::filesystem::path& path, bool& ok) {
  std::ifstream file(path, std::ios::binary);
  ok = static_cast<bool>(file);
  std::ostringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

// ----- PLY ---------------------------------------------------------------------------------------

enum class PlyFormat { kAscii, kLittle, kBig };

struct PlyProperty {
  std::string name;
  std::string type;        ///< Scalar type, or the item type of a list.
  std::string count_type;  ///< Non-empty for a list.
};

struct PlyElement {
  std::string name;
  std::size_t count = 0;
  std::vector<PlyProperty> properties;
};

int ply_type_size(const std::string& t) {
  if (t == "char" || t == "uchar" || t == "int8" || t == "uint8") {
    return 1;
  }
  if (t == "short" || t == "ushort" || t == "int16" || t == "uint16") {
    return 2;
  }
  if (t == "int" || t == "uint" || t == "float" || t == "int32" || t == "uint32" || t == "float32") {
    return 4;
  }
  if (t == "double" || t == "float64") {
    return 8;
  }
  return 0;
}

/// Reads PLY values from the body: ASCII words or binary in either byte order.
class PlyReader {
 public:
  PlyReader(const std::string& bytes, std::size_t at, PlyFormat format) : bytes_(bytes), at_(at), format_(format) {}

  bool read(const std::string& type, double& out) {
    if (format_ == PlyFormat::kAscii) {
      while (at_ < bytes_.size() && std::isspace(static_cast<unsigned char>(bytes_[at_])) != 0) {
        ++at_;
      }
      if (at_ >= bytes_.size()) {
        return false;
      }
      const char* start = bytes_.c_str() + at_;
      char* end = nullptr;
      out = std::strtod(start, &end);
      if (end == start) {
        return false;
      }
      at_ += static_cast<std::size_t>(end - start);
      return true;
    }
    const int size = ply_type_size(type);
    if (size == 0 || at_ + static_cast<std::size_t>(size) > bytes_.size()) {
      return false;
    }
    std::array<unsigned char, 8> raw{};
    for (int i = 0; i < size; ++i) {
      raw[static_cast<std::size_t>(i)] = static_cast<unsigned char>(bytes_[at_ + static_cast<std::size_t>(i)]);
    }
    at_ += static_cast<std::size_t>(size);
    if (format_ == PlyFormat::kBig) {
      std::reverse(raw.begin(), raw.begin() + size);
    }
    // Little-endian bytes into a value, independent of the machine's own order.
    std::uint64_t bits = 0;
    for (int i = size - 1; i >= 0; --i) {
      bits = (bits << 8U) | raw[static_cast<std::size_t>(i)];
    }
    if (type == "float" || type == "float32") {
      const auto b32 = static_cast<std::uint32_t>(bits);
      float f = 0.0F;
      std::memcpy(&f, &b32, sizeof f);
      out = f;
    } else if (type == "double" || type == "float64") {
      double d = 0.0;
      std::memcpy(&d, &bits, sizeof d);
      out = d;
    } else if (type == "char" || type == "int8") {
      out = static_cast<std::int8_t>(bits);
    } else if (type == "short" || type == "int16") {
      out = static_cast<std::int16_t>(bits);
    } else if (type == "int" || type == "int32") {
      out = static_cast<std::int32_t>(bits);
    } else {
      out = static_cast<double>(bits);  // unsigned
    }
    return true;
  }

 private:
  const std::string& bytes_;
  std::size_t at_;
  PlyFormat format_;
};

}  // namespace

Result<ProxyMesh> parse_ply(const std::string& bytes) {
  // Header: text lines up to "end_header".
  std::size_t at = 0;
  const auto next_line = [&](std::string& line) {
    if (at >= bytes.size()) {
      return false;
    }
    const std::size_t end = bytes.find('\n', at);
    line = bytes.substr(at, end == std::string::npos ? std::string::npos : end - at);
    at = end == std::string::npos ? bytes.size() : end + 1;
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    return true;
  };
  std::string line;
  if (!next_line(line) || line != "ply") {
    return Error{"This is not a PLY file (it does not start with \"ply\")."};
  }
  PlyFormat format = PlyFormat::kAscii;
  bool have_format = false;
  std::vector<PlyElement> elements;
  bool ended = false;
  while (next_line(line)) {
    std::istringstream words(line);
    std::string tag;
    words >> tag;
    if (tag == "format") {
      std::string kind;
      words >> kind;
      if (kind == "ascii") {
        format = PlyFormat::kAscii;
      } else if (kind == "binary_little_endian") {
        format = PlyFormat::kLittle;
      } else if (kind == "binary_big_endian") {
        format = PlyFormat::kBig;
      } else {
        return Error{"The PLY format \"" + kind + "\" is not known."};
      }
      have_format = true;
    } else if (tag == "element") {
      PlyElement e;
      long long count = -1;
      words >> e.name >> count;
      if (count < 0) {
        return Error{"A PLY element has no count."};
      }
      e.count = static_cast<std::size_t>(count);
      elements.push_back(std::move(e));
    } else if (tag == "property") {
      if (elements.empty()) {
        return Error{"A PLY property comes before any element."};
      }
      PlyProperty p;
      std::string type;
      words >> type;
      if (type == "list") {
        words >> p.count_type >> p.type >> p.name;
        if (ply_type_size(p.count_type) == 0 || ply_type_size(p.type) == 0) {
          return Error{"A PLY list property has an unknown type."};
        }
      } else {
        p.type = type;
        words >> p.name;
        if (ply_type_size(p.type) == 0) {
          return Error{"The PLY property type \"" + type + "\" is not known."};
        }
      }
      elements.back().properties.push_back(std::move(p));
    } else if (tag == "end_header") {
      ended = true;
      break;
    }
    // "comment" and "obj_info" lines are skipped.
  }
  if (!ended || !have_format) {
    return Error{"The PLY header is incomplete."};
  }

  ProxyMesh mesh;
  PlyReader reader(bytes, at, format);
  // A file can list far more than it holds; never reserve on its word alone.
  constexpr std::size_t kMaxItems = 50'000'000;
  for (const PlyElement& e : elements) {
    if (e.count > kMaxItems) {
      return Error{"The PLY file lists more " + e.name + " entries than LibreCam reads."};
    }
    const bool vertex = e.name == "vertex";
    const bool face = e.name == "face";
    int ix = -1;
    int iy = -1;
    int iz = -1;
    int indices = -1;
    for (std::size_t i = 0; i < e.properties.size(); ++i) {
      const PlyProperty& p = e.properties[i];
      const int k = static_cast<int>(i);
      if (vertex && p.count_type.empty()) {
        ix = p.name == "x" ? k : ix;
        iy = p.name == "y" ? k : iy;
        iz = p.name == "z" ? k : iz;
      }
      if (face && !p.count_type.empty() && (p.name == "vertex_indices" || p.name == "vertex_index")) {
        indices = k;
      }
    }
    if (vertex && (ix < 0 || iy < 0 || iz < 0)) {
      return Error{"The PLY vertices have no x, y and z."};
    }
    for (std::size_t n = 0; n < e.count; ++n) {
      Vec3 v = Vec3::Zero();
      for (std::size_t i = 0; i < e.properties.size(); ++i) {
        const PlyProperty& p = e.properties[i];
        const int k = static_cast<int>(i);
        if (p.count_type.empty()) {
          double value = 0.0;
          if (!reader.read(p.type, value)) {
            return Error{"The PLY file ends early, in the " + e.name + " entries."};
          }
          if (vertex && (k == ix || k == iy || k == iz)) {
            v[k == ix ? 0 : k == iy ? 1 : 2] = value;
          }
          continue;
        }
        double count = 0.0;
        if (!reader.read(p.count_type, count) || count < 0.0 || count > 1e6) {
          return Error{"The PLY file has a bad list in the " + e.name + " entries."};
        }
        std::vector<int> polygon;
        for (int c = 0; c < static_cast<int>(count); ++c) {
          double value = 0.0;
          if (!reader.read(p.type, value)) {
            return Error{"The PLY file ends early, in the " + e.name + " entries."};
          }
          polygon.push_back(static_cast<int>(value));
        }
        if (face && k == indices) {
          for (std::size_t t = 1; t + 1 < polygon.size(); ++t) {
            mesh.triangles.push_back({polygon[0], polygon[t], polygon[t + 1]});
          }
        }
      }
      if (vertex) {
        mesh.vertices.push_back(v);
      }
    }
  }
  for (const auto& t : mesh.triangles) {
    for (const int i : t) {
      if (i < 0 || i >= static_cast<int>(mesh.vertices.size())) {
        return Error{"The PLY file refers to a vertex that does not exist."};
      }
    }
  }
  if (mesh.triangles.empty()) {
    return Error{"The PLY file holds no faces (a point cloud cannot be a proxy)."};
  }
  return mesh;
}

Result<ProxyMesh> parse_obj(const std::string& text) {
  ProxyMesh mesh;
  std::istringstream lines(text);
  std::string line;
  while (std::getline(lines, line)) {
    std::istringstream words(line);
    std::string tag;
    words >> tag;
    if (tag == "v") {
      double x = 0.0;
      double y = 0.0;
      double z = 0.0;
      if (words >> x >> y >> z) {
        mesh.vertices.emplace_back(x, y, z);
      }
    } else if (tag == "f") {
      std::vector<int> face;
      std::string item;
      while (words >> item) {
        // "v", "v/t", "v//n" or "v/t/n": the first number, 1-based, negative counting from the end
        const int raw = std::atoi(item.c_str());
        if (raw == 0) {
          continue;
        }
        face.push_back(raw > 0 ? raw - 1 : static_cast<int>(mesh.vertices.size()) + raw);
      }
      for (std::size_t k = 1; k + 1 < face.size(); ++k) {
        mesh.triangles.push_back({face[0], face[k], face[k + 1]});
      }
    }
  }
  for (const auto& t : mesh.triangles) {
    for (const int i : t) {
      if (i < 0 || i >= static_cast<int>(mesh.vertices.size())) {
        return Error{"The OBJ file refers to a vertex that does not exist."};
      }
    }
  }
  if (mesh.triangles.empty()) {
    return Error{"The OBJ file holds no faces."};
  }
  return mesh;
}

ProxyMesh with_base_origin(ProxyMesh mesh) {
  if (mesh.vertices.empty()) {
    return mesh;
  }
  Vec3 lo = mesh.vertices.front();
  Vec3 hi = mesh.vertices.front();
  for (const Vec3& v : mesh.vertices) {
    lo = lo.cwiseMin(v);
    hi = hi.cwiseMax(v);
  }
  const Vec3 shift(0.5 * (lo.x() + hi.x()), lo.y(), 0.5 * (lo.z() + hi.z()));
  for (Vec3& v : mesh.vertices) {
    v -= shift;
  }
  return mesh;
}

Result<ProxyMesh> load_proxy_mesh(const std::filesystem::path& path) {
  const std::string extension = lower(path.extension().string());
  Result<ProxyMesh> mesh =
      Error{"unsupported geometry file: " + path.string() + " (OBJ, PLY, FBX and Alembic are read)"};
  if (extension == ".ply") {
    bool ok = false;
    const std::string bytes = read_file(path, ok);
    if (!ok) {
      return Error{"The PLY file could not be opened: " + path.string()};
    }
    mesh = parse_ply(bytes);
  } else if (extension == ".obj") {
    bool ok = false;
    const std::string text = read_file(path, ok);
    if (!ok) {
      return Error{"The OBJ file could not be opened: " + path.string()};
    }
    mesh = parse_obj(text);
  } else if (extension == ".fbx") {
    mesh = load_fbx(path);
  } else if (extension == ".abc") {
    mesh = load_abc(path);
  }
  if (!mesh.ok()) {
    return mesh;
  }
  return with_base_origin(std::move(mesh.value()));
}

}  // namespace librecam
