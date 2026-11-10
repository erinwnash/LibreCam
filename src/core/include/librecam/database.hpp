#pragma once

#include <filesystem>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

#include "librecam/result.hpp"

namespace librecam {

/// Bumped whenever the cache layout or the way records are derived changes. A cache written by a
/// different version is rebuilt from the source files.
inline constexpr int kDatabaseCacheVersion = 1;

/// One sensor or lens record as loaded from a YAML file (see `data/sensors`, `data/lenses`).
struct DbRecord {
  std::string kind;  ///< "sensor" or "lens".
  std::string id;
  std::string maker;
  std::string model;
  std::string mount;    ///< Empty for sensors.
  std::string file;     ///< Source file the record came from.
  nlohmann::json data;  ///< The whole record.
};

/// All conditions must hold. Empty fields are not tested.
struct DbQuery {
  std::string kind;
  /// Case-insensitive; every whitespace-separated word must occur in "maker model".
  std::string name;
  std::string mount;  ///< Case-insensitive exact match.
  /// Top-level fields of the record that must equal the given text, e.g. {"kind", "phone"} or
  /// {"provenance", "measured"}. Numbers and booleans are compared by their JSON text.
  std::map<std::string, std::string> metadata;
};

struct SyncReport {
  int files_scanned = 0;
  int files_reloaded = 0;  ///< New files and files whose content hash changed.
  int files_unchanged = 0;
  int files_removed = 0;  ///< In the cache but no longer on disk.
  bool rebuilt = false;   ///< The cache was created or its version did not match.
  /// Files that could not be used, with the reason. A bad file never blocks the rest.
  std::vector<std::string> warnings;
};

/// Runtime cache of the YAML databases in an SQLite file. The YAML files stay the source of
/// truth; the cache can be deleted at any time. One instance must not be used from two threads at
/// once; separate instances on the same cache file are safe.
class Database {
 public:
  /// Open or create the cache at `cache_path` (the caller chooses the location).
  [[nodiscard]] static Result<Database> open(const std::filesystem::path& cache_path);

  Database(Database&&) noexcept;
  Database& operator=(Database&&) noexcept;
  Database(const Database&) = delete;
  Database& operator=(const Database&) = delete;
  ~Database();

  /// Bring the cache in line with the `.yaml` files directly inside `directories`. Only files
  /// whose SHA-256 changed are parsed again.
  [[nodiscard]] Result<SyncReport> sync(const std::vector<std::filesystem::path>& directories);

  /// Matching records ordered by kind, maker, model.
  [[nodiscard]] Result<std::vector<DbRecord>> query(const DbQuery& query) const;

 private:
  struct Impl;
  explicit Database(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

}  // namespace librecam
