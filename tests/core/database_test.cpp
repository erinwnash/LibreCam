// Database loader with SQLite cache (S04 chunk 04N).

#include <chrono>
#include "librecam/database.hpp"

#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

using namespace librecam;

namespace {

namespace fs = std::filesystem;

// Fresh empty directory under the system temp directory, removed on destruction.
struct TempDir {
  fs::path path;
  explicit TempDir(const std::string& name)
      : path(fs::temp_directory_path() / ("librecam_database_test_" + name)) {
    fs::remove_all(path);
    fs::create_directories(path / "sensors");
    fs::create_directories(path / "lenses");
  }
  TempDir(const TempDir&) = delete;
  TempDir& operator=(const TempDir&) = delete;
  ~TempDir() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
};

void write(const fs::path& path, const std::string& text) {
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  out << text;
}

const char* const kSensors = R"(schema_version: "0.1"
records:
  - id: acme-one
    maker: Acme
    model: One Mk II
    kind: cine
    sensor:
      active_area_mm: {width: 24.0, height: 12.0}
      photosite_pitch_um: 6.0
      resolution: {width: 4000, height: 2000}
      shutter: rolling
    modes:
      - name: full
        resolution: {width: 4000, height: 2000}
        filmback_mm: {width: 24.0, height: 12.0}
    sources: ["https://example.org/one"]
  - id: acme-pocket
    maker: Acme
    model: Pocket
    kind: phone
    sensor:
      active_area_mm: {width: 8.0, height: 6.0}
      photosite_pitch_um: 2.0
      resolution: {width: 4000, height: 3000}
      shutter: rolling
    modes:
      - name: video
        resolution: {width: 3840, height: 2160}
        filmback_mm: {width: 8.0, height: 4.5}
    sources: ["https://example.org/pocket"]
)";

std::string lenses(const std::string& k1) {
  return R"(schema_version: "0.1"
records:
  - id: acme-prime-35
    maker: Acme
    model: Prime 35
    mount: PL
    focal_length_mm: {min: 35.0, max: 35.0}
    distortion:
      model: {id: brown_conrady, version: 1}
      samples:
        - at: {focal_mm: 35.0}
          parameters: [)" +
         k1 + R"(, 0.0, 0.0, 0.0]
          sigma: [0.02, 0.01, 0.001, 0.001]
    provenance: measured
    licence: CC0-1.0
    sources: ["https://example.org/prime"]
  - id: other-zoom
    maker: Other
    model: Zoom 24-70
    mount: EF
    focal_length_mm: {min: 24.0, max: 70.0}
    provenance: generic
    licence: CC0-1.0
    sources: ["https://example.org/zoom"]
)";
}

std::vector<fs::path> roots(const TempDir& dir) {
  return {dir.path / "sensors", dir.path / "lenses"};
}

std::vector<DbRecord> find(const Database& db, DbQuery query) {
  auto found = db.query(query);
  REQUIRE(found.ok());
  return std::move(found.value());
}

}  // namespace

TEST_CASE("database: loads YAML records and answers queries", "[core][database]") {
  const TempDir dir("query");
  write(dir.path / "sensors" / "a.yaml", kSensors);
  write(dir.path / "lenses" / "a.yaml", lenses("-0.05"));
  auto opened = Database::open(dir.path / "cache.sqlite");
  REQUIRE(opened.ok());
  Database& db = opened.value();
  const auto report = db.sync(roots(dir));
  REQUIRE(report.ok());
  CHECK(report.value().rebuilt);
  CHECK(report.value().files_scanned == 2);
  CHECK(report.value().files_reloaded == 2);
  CHECK(report.value().warnings.empty());

  CHECK(find(db, DbQuery{}).size() == 4);
  CHECK(find(db, DbQuery{.kind = "sensor"}).size() == 2);

  // By name: case-insensitive words over maker and model.
  const auto by_name = find(db, DbQuery{.name = "acme one"});
  REQUIRE(by_name.size() == 1);
  CHECK(by_name[0].id == "acme-one");
  CHECK(by_name[0].kind == "sensor");
  CHECK(by_name[0].data["sensor"]["photosite_pitch_um"].get<double>() == 6.0);
  CHECK(by_name[0].data["modes"][0]["resolution"]["width"].get<int>() == 4000);
  CHECK(find(db, DbQuery{.name = "ACME"}).size() == 3);
  CHECK(find(db, DbQuery{.name = "nothing"}).empty());

  // By mount.
  const auto by_mount = find(db, DbQuery{.mount = "pl"});
  REQUIRE(by_mount.size() == 1);
  CHECK(by_mount[0].id == "acme-prime-35");
  CHECK(by_mount[0].data["distortion"]["samples"][0]["parameters"][0].get<double>() == -0.05);

  // By metadata.
  DbQuery phones;
  phones.metadata["kind"] = "phone";
  const auto by_kind = find(db, phones);
  REQUIRE(by_kind.size() == 1);
  CHECK(by_kind[0].id == "acme-pocket");
  DbQuery measured;
  measured.kind = "lens";
  measured.metadata["provenance"] = "measured";
  CHECK(find(db, measured).size() == 1);
}

TEST_CASE("database: rebuild is incremental on file hash change", "[core][database]") {
  const TempDir dir("incremental");
  write(dir.path / "sensors" / "a.yaml", kSensors);
  write(dir.path / "lenses" / "a.yaml", lenses("-0.05"));
  const fs::path cache = dir.path / "nested_cache.sqlite";
  {
    auto opened = Database::open(cache);
    REQUIRE(opened.ok());
    REQUIRE(opened.value().sync(roots(dir)).ok());
  }

  // A new instance on the same cache: nothing changed, nothing parsed.
  auto opened = Database::open(cache);
  REQUIRE(opened.ok());
  Database& db = opened.value();
  auto report = db.sync(roots(dir));
  REQUIRE(report.ok());
  CHECK_FALSE(report.value().rebuilt);
  CHECK(report.value().files_reloaded == 0);
  CHECK(report.value().files_unchanged == 2);

  // One file edited: only that one is reloaded and its records replaced.
  write(dir.path / "lenses" / "a.yaml", lenses("-0.09"));
  report = db.sync(roots(dir));
  REQUIRE(report.ok());
  CHECK(report.value().files_reloaded == 1);
  CHECK(report.value().files_unchanged == 1);
  const auto prime = find(db, DbQuery{.name = "prime"});
  REQUIRE(prime.size() == 1);
  CHECK(prime[0].data["distortion"]["samples"][0]["parameters"][0].get<double>() == -0.09);
  CHECK(find(db, DbQuery{}).size() == 4);

  // A file removed: its records go.
  fs::remove(dir.path / "sensors" / "a.yaml");
  report = db.sync(roots(dir));
  REQUIRE(report.ok());
  CHECK(report.value().files_removed == 1);
  CHECK(find(db, DbQuery{.kind = "sensor"}).empty());
  CHECK(find(db, DbQuery{}).size() == 2);
}

TEST_CASE("database: a bad file warns and does not block the rest", "[core][database]") {
  const TempDir dir("bad");
  write(dir.path / "sensors" / "a.yaml", kSensors);
  write(dir.path / "sensors" / "broken.yaml", "records: [unclosed\n  - {");
  write(dir.path / "lenses" / "empty.yaml", "schema_version: \"0.1\"\n");
  auto opened = Database::open(dir.path / "cache.sqlite");
  REQUIRE(opened.ok());
  const auto report =
      opened.value().sync({dir.path / "sensors", dir.path / "lenses", dir.path / "does_not_exist"});
  REQUIRE(report.ok());
  CHECK(report.value().warnings.size() == 3);
  CHECK(find(opened.value(), DbQuery{}).size() == 2);
}

TEST_CASE("database: nested aliases do not expand without limit", "[core][database][security]") {
  const TempDir dir("alias_bomb");
  write(dir.path / "sensors" / "a.yaml", kSensors);
  // Each level lists the one before it ten times: 10^9 nodes once expanded, 600 bytes on disk.
  std::string bomb = "records: []\nl0: &l0 [x, x, x, x, x, x, x, x, x, x]\n";
  for (int i = 1; i <= 9; ++i) {
    bomb += "l" + std::to_string(i) + ": &l" + std::to_string(i) + " [";
    for (int k = 0; k < 10; ++k) {
      bomb += std::string(k ? ", " : "") + "*l" + std::to_string(i - 1);
    }
    bomb += "]\n";
  }
  write(dir.path / "sensors" / "bomb.yaml", bomb);
  auto opened = Database::open(dir.path / "cache.sqlite");
  REQUIRE(opened.ok());
  const auto started = std::chrono::steady_clock::now();
  const auto report = opened.value().sync({dir.path / "sensors"});
  REQUIRE(report.ok());
  CHECK(std::chrono::steady_clock::now() - started < std::chrono::seconds(30));
  CHECK(report.value().warnings.size() == 1);  // the bomb is refused, the good file is kept
  CHECK(find(opened.value(), DbQuery{}).size() == 2);
}

TEST_CASE("database: the cache location is the caller's choice", "[core][database]") {
  const TempDir dir("location");
  write(dir.path / "sensors" / "a.yaml", kSensors);
  const fs::path first = dir.path / "one.sqlite";
  const fs::path second = dir.path / "lenses" / "two.sqlite";
  for (const fs::path& cache : {first, second}) {
    auto opened = Database::open(cache);
    REQUIRE(opened.ok());
    REQUIRE(opened.value().sync({dir.path / "sensors"}).ok());
    CHECK(fs::exists(cache));
  }
  CHECK_FALSE(Database::open(dir.path / "no_such_dir" / "cache.sqlite").ok());
}
