#include "librecam/export/proxy_mesh_io.hpp"

#include <Alembic/Abc/All.h>
#include <Alembic/AbcCoreOgawa/All.h>
#include <Alembic/AbcGeom/All.h>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>

using namespace librecam;
namespace fs = std::filesystem;

namespace {

constexpr const char* kCube = R"(# a unit cube, quads, off the origin
v 2 5 3
v 3 5 3
v 3 6 3
v 2 6 3
v 2 5 4
v 3 5 4
v 3 6 4
v 2 6 4
f 1 2 3 4
f 5 8 7 6
f 1 5 6 2
f 2 6 7 3
f 3 7 8 4
f 5 1 4 8
)";

}  // namespace

TEST_CASE("proxy mesh: an OBJ is triangulated and stands on its base", "[export][proxy_mesh]") {
  auto parsed = parse_obj(kCube);
  REQUIRE(parsed.ok());
  CHECK(parsed.value().vertices.size() == 8);
  CHECK(parsed.value().triangles.size() == 12);  // six quads
  const ProxyMesh mesh = with_base_origin(parsed.value());
  Vec3 lo = mesh.vertices.front();
  Vec3 hi = mesh.vertices.front();
  for (const Vec3& v : mesh.vertices) {
    lo = lo.cwiseMin(v);
    hi = hi.cwiseMax(v);
  }
  CHECK(lo.y() == Catch::Approx(0.0));  // the lowest point is on y = 0
  CHECK(hi.y() == Catch::Approx(1.0));
  CHECK((0.5 * (lo.x() + hi.x())) == Catch::Approx(0.0));  // centred on x and z
  CHECK((0.5 * (lo.z() + hi.z())) == Catch::Approx(0.0));
}

TEST_CASE("proxy mesh: negative indices, slashes and bad references", "[export][proxy_mesh]") {
  const auto relative = parse_obj("v 0 0 0\nv 1 0 0\nv 0 1 0\nf -3/1/1 -2//2 -1\n");
  REQUIRE(relative.ok());
  CHECK(relative.value().triangles.size() == 1);
  CHECK(relative.value().triangles[0] == std::array<int, 3>{0, 1, 2});
  CHECK_FALSE(parse_obj("v 0 0 0\nf 1 2 3\n").ok());  // vertices that do not exist
  CHECK_FALSE(parse_obj("v 0 0 0\n").ok());           // no faces
}

TEST_CASE("proxy mesh: an ASCII PLY with a quad and extra properties", "[export][proxy_mesh][ply]") {
  const std::string text =
      "ply\nformat ascii 1.0\ncomment made by hand\n"
      "element vertex 4\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\n"
      "element face 1\nproperty list uchar int vertex_indices\nend_header\n"
      "0 0 0 255\n1 0 0 0\n1 1 0 0\n0 1 0 0\n4 0 1 2 3\n";
  const auto mesh = parse_ply(text);
  REQUIRE(mesh.ok());
  CHECK(mesh.value().vertices.size() == 4);
  CHECK(mesh.value().triangles.size() == 2);
  CHECK(mesh.value().vertices[2].x() == Catch::Approx(1.0));
  CHECK(mesh.value().triangles[1] == std::array<int, 3>{0, 2, 3});
}

TEST_CASE("proxy mesh: binary PLY in both byte orders", "[export][proxy_mesh][ply]") {
  const auto make = [](bool big) {
    std::string out = std::string("ply\nformat ") + (big ? "binary_big_endian" : "binary_little_endian") +
                      " 1.0\nelement vertex 3\nproperty double x\nproperty double y\nproperty double z\n"
                      "element face 1\nproperty list uchar uint vertex_index\nend_header\n";
    const auto put = [&](const void* p, std::size_t n) {
      std::string bytes(static_cast<const char*>(p), n);
      if (big) {  // the test machine is little-endian (x86-64, arm64)
        std::reverse(bytes.begin(), bytes.end());
      }
      out += bytes;
    };
    for (const double v : {0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 3.0, -1.5}) {
      put(&v, sizeof v);
    }
    out += static_cast<char>(3);
    for (const std::uint32_t i : {0U, 1U, 2U}) {
      put(&i, sizeof i);
    }
    return out;
  };
  for (const bool big : {false, true}) {
    INFO(big);
    const auto mesh = parse_ply(make(big));
    REQUIRE(mesh.ok());
    CHECK(mesh.value().triangles.size() == 1);
    CHECK(mesh.value().vertices[1].x() == Catch::Approx(2.0));
    CHECK(mesh.value().vertices[2].z() == Catch::Approx(-1.5));
  }
}

TEST_CASE("proxy mesh: bad PLY files are refused", "[export][proxy_mesh][ply]") {
  CHECK_FALSE(parse_ply("solid cube\n").ok());
  CHECK_FALSE(parse_ply("ply\nelement vertex 1\nproperty float x\nend_header\n0\n").ok());  // no format
  CHECK_FALSE(parse_ply("ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\n"
                        "property float z\nend_header\n0 0 0\n1 0 0\n0 1 0\n")
                  .ok());  // a point cloud
  CHECK_FALSE(parse_ply("ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\n"
                        "property float z\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n"
                        "0 0 0\n3 0 1 2\n")
                  .ok());  // a face on vertices that do not exist
  CHECK_FALSE(parse_ply("ply\nformat ascii 1.0\nelement vertex 2\nproperty float x\nproperty float y\n"
                        "property float z\nend_header\n0 0 0\n").ok());  // ends early
}

TEST_CASE("proxy mesh: files are read by extension, and a missing or unknown one is an error", "[export][proxy_mesh]") {
  const fs::path dir = fs::temp_directory_path() / "librecam_proxy_mesh_test";
  fs::create_directories(dir);
  const fs::path obj = dir / "cube.OBJ";
  std::ofstream(obj) << kCube;
  const auto loaded = load_proxy_mesh(obj);
  REQUIRE(loaded.ok());
  CHECK(loaded.value().triangles.size() == 12);
  CHECK_FALSE(load_proxy_mesh(dir / "missing.obj").ok());
  CHECK_FALSE(load_proxy_mesh(dir / "thing.stl").ok());
  CHECK_FALSE(load_proxy_mesh(dir / "missing.fbx").ok());
  CHECK_FALSE(load_proxy_mesh(dir / "missing.abc").ok());
  std::error_code ec;
  fs::remove_all(dir, ec);
}

TEST_CASE("proxy mesh: an Alembic polygon mesh under a transform is read back in world space", "[export][proxy_mesh][alembic]") {
  namespace Abc = Alembic::Abc;
  namespace Geom = Alembic::AbcGeom;
  const fs::path dir = fs::temp_directory_path() / "librecam_proxy_abc_test";
  fs::create_directories(dir);
  const fs::path file = dir / "cube.abc";
  {
    Abc::OArchive archive(Alembic::AbcCoreOgawa::WriteArchive(), file.string());
    Geom::OXform xform(archive.getTop(), "group");
    Geom::XformSample xs;
    xs.setTranslation(Abc::V3d(10.0, 0.0, 0.0));
    xform.getSchema().set(xs);
    Geom::OPolyMesh mesh(xform, "cube");
    const std::vector<Abc::V3f> p = {{0, 0, 0}, {1, 0, 0}, {1, 2, 0}, {0, 2, 0}};
    const std::vector<int> counts = {4};
    const std::vector<int> indices = {0, 1, 2, 3};
    const Geom::V3fArraySample positions(p);
    const Geom::Int32ArraySample face_indices(indices);
    const Geom::Int32ArraySample face_counts(counts);
    Geom::OPolyMeshSchema::Sample sample(positions, face_indices, face_counts);
    mesh.getSchema().set(sample);
  }
  const auto loaded = load_proxy_mesh(file);
  REQUIRE(loaded.ok());
  CHECK(loaded.value().triangles.size() == 2);
  // The base is centred on x (the +10 translation is only the position in the file) and sits on y = 0.
  Vec3 lo = loaded.value().vertices.front();
  Vec3 hi = lo;
  for (const Vec3& v : loaded.value().vertices) {
    lo = lo.cwiseMin(v);
    hi = hi.cwiseMax(v);
  }
  CHECK(lo.y() == Catch::Approx(0.0));
  CHECK(hi.y() == Catch::Approx(2.0));
  CHECK((0.5 * (lo.x() + hi.x())) == Catch::Approx(0.0));
  std::error_code ec;
  fs::remove_all(dir, ec);
}
