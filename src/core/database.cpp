#include "librecam/database.hpp"

#include <picosha2.h>
#include <sqlite3.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <stdexcept>
#include <cctype>
#include <charconv>
#include <exception>
#include <fstream>
#include <set>
#include <sstream>
#include <system_error>
#include <utility>

namespace librecam {

namespace {

using nlohmann::json;

std::string lower(std::string text) {
  std::transform(text.begin(), text.end(), text.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return text;
}

template <typename T>
bool parse_number(const std::string& text, T& out) {
  const char* const end = text.data() + text.size();
  const auto parsed = std::from_chars(text.data(), end, out);
  return parsed.ec == std::errc() && parsed.ptr == end;
}

// YAML to JSON. Plain scalars become null, booleans or numbers where they read as such; quoted
// scalars stay strings.
// A node that is an alias is expanded each time it is reached, so a few hundred bytes of nested
// aliases can mean billions of nodes; `budget` bounds the work and the depth bounds the recursion.
constexpr std::size_t kMaxYamlNodes = 2000000;
constexpr int kMaxYamlDepth = 64;

json to_json(const YAML::Node& node, std::size_t& budget, int depth = 0) {
  if (budget == 0 || depth > kMaxYamlDepth) {
    throw std::runtime_error("the file is too large or too deeply nested once aliases are expanded");
  }
  --budget;
  if (node.IsMap()) {
    json out = json::object();
    for (const auto& item : node) {
      out[item.first.as<std::string>()] = to_json(item.second, budget, depth + 1);
    }
    return out;
  }
  if (node.IsSequence()) {
    json out = json::array();
    for (const auto& item : node) {
      out.push_back(to_json(item, budget, depth + 1));
    }
    return out;
  }
  if (!node.IsScalar()) {
    return nullptr;
  }
  const std::string text = node.Scalar();
  if (node.Tag() == "!") {  // Quoted.
    return text;
  }
  if (text == "true" || text == "false") {
    return text == "true";
  }
  if (text == "null" || text == "~") {
    return nullptr;
  }
  long long integer = 0;
  if (parse_number(text, integer)) {
    return integer;
  }
  double real = 0.0;
  if (parse_number(text, real)) {
    return real;
  }
  return text;
}

struct Statement {
  sqlite3_stmt* handle = nullptr;
  Statement() = default;
  Statement(const Statement&) = delete;
  Statement& operator=(const Statement&) = delete;
  ~Statement() {
    sqlite3_finalize(handle);
  }
};

std::string column_text(sqlite3_stmt* statement, int column) {
  const unsigned char* text = sqlite3_column_text(statement, column);
  return text == nullptr ? std::string() : std::string(reinterpret_cast<const char*>(text));
}

std::string json_text(const json& value) {
  return value.is_string() ? value.get<std::string>() : value.dump();
}

}  // namespace

struct Database::Impl {
  sqlite3* db = nullptr;

  Impl() = default;
  Impl(const Impl&) = delete;
  Impl& operator=(const Impl&) = delete;
  ~Impl() {
    sqlite3_close(db);
  }

  [[nodiscard]] Error failure(const std::string& what) const {
    return Error{"database cache: " + what + ": " + sqlite3_errmsg(db)};
  }

  [[nodiscard]] Status exec(const char* sql) const {
    if (sqlite3_exec(db, sql, nullptr, nullptr, nullptr) != SQLITE_OK) {
      return failure("statement failed");
    }
    return ok_status();
  }

  // Run a statement with text parameters and no result rows.
  [[nodiscard]] Status run(const char* sql, const std::vector<std::string>& values) const {
    Statement statement;
    if (sqlite3_prepare_v2(db, sql, -1, &statement.handle, nullptr) != SQLITE_OK) {
      return failure("cannot prepare statement");
    }
    for (std::size_t i = 0; i < values.size(); ++i) {
      sqlite3_bind_text(statement.handle, static_cast<int>(i) + 1, values[i].c_str(), -1,
                        SQLITE_TRANSIENT);
    }
    if (sqlite3_step(statement.handle) != SQLITE_DONE) {
      return failure("cannot write");
    }
    return ok_status();
  }

  [[nodiscard]] Status create_tables() const {
    return exec(
        "CREATE TABLE IF NOT EXISTS meta(key TEXT PRIMARY KEY, value TEXT NOT NULL);"
        "CREATE TABLE IF NOT EXISTS files(path TEXT PRIMARY KEY, hash TEXT NOT NULL);"
        "CREATE TABLE IF NOT EXISTS records(kind TEXT NOT NULL, id TEXT NOT NULL,"
        " maker TEXT NOT NULL, model TEXT NOT NULL, mount TEXT NOT NULL,"
        " file TEXT NOT NULL, json TEXT NOT NULL, PRIMARY KEY(kind, id));");
  }

  [[nodiscard]] bool version_matches() const {
    Statement statement;
    if (sqlite3_prepare_v2(db, "SELECT value FROM meta WHERE key = 'cache_version'", -1,
                           &statement.handle, nullptr) != SQLITE_OK) {
      return false;
    }
    return sqlite3_step(statement.handle) == SQLITE_ROW &&
           column_text(statement.handle, 0) == std::to_string(kDatabaseCacheVersion);
  }

  [[nodiscard]] Result<std::map<std::string, std::string>> cached_files() const {
    Statement statement;
    if (sqlite3_prepare_v2(db, "SELECT path, hash FROM files", -1, &statement.handle, nullptr) !=
        SQLITE_OK) {
      return failure("cannot read file list");
    }
    std::map<std::string, std::string> out;
    while (sqlite3_step(statement.handle) == SQLITE_ROW) {
      out.emplace(column_text(statement.handle, 0), column_text(statement.handle, 1));
    }
    return out;
  }

  [[nodiscard]] Status forget_file(const std::string& path) const {
    if (const Status s = run("DELETE FROM records WHERE file = ?1", {path}); !s.ok()) {
      return s;
    }
    return run("DELETE FROM files WHERE path = ?1", {path});
  }

  // Replace the records of one file. A parse problem is returned as a warning text, not an error.
  [[nodiscard]] Status load_file(const std::string& path, const std::string& text,
                                 const std::string& hash, std::string& warning) const {
    json document;
    try {
      std::size_t budget = kMaxYamlNodes;
      document = to_json(YAML::Load(text), budget);
    } catch (const std::exception& e) {
      warning = path + ": not valid YAML: " + e.what();
      return ok_status();
    }
    if (!document.is_object() || !document.contains("records") || !document["records"].is_array()) {
      warning = path + ": no records list";
      return ok_status();
    }
    if (const Status s = forget_file(path); !s.ok()) {
      return s;
    }
    for (const json& record : document["records"]) {
      if (!record.is_object() || !record.contains("id") || !record["id"].is_string()) {
        warning = path + ": a record without an id was skipped";
        continue;
      }
      const std::string kind = record.contains("sensor") ? "sensor" : "lens";
      const auto field = [&](const char* key) {
        return record.contains(key) ? json_text(record[key]) : std::string();
      };
      if (const Status s = run("INSERT OR REPLACE INTO records(kind, id, maker, model, mount, "
                               "file, json) VALUES(?1, ?2, ?3, ?4, ?5, ?6, ?7)",
                               {kind, field("id"), field("maker"), field("model"), field("mount"),
                                path, record.dump()});
          !s.ok()) {
        return s;
      }
    }
    return run("INSERT OR REPLACE INTO files(path, hash) VALUES(?1, ?2)", {path, hash});
  }
};

Database::Database(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
Database::Database(Database&&) noexcept = default;
Database& Database::operator=(Database&&) noexcept = default;
Database::~Database() = default;

Result<Database> Database::open(const std::filesystem::path& cache_path) {
  auto impl = std::make_unique<Impl>();
  const std::u8string utf8 = cache_path.u8string();
  const std::string name(utf8.begin(), utf8.end());
  if (sqlite3_open(name.c_str(), &impl->db) != SQLITE_OK) {
    return impl->failure("cannot open " + cache_path.string());
  }
  return Database(std::move(impl));
}

Result<SyncReport> Database::sync(const std::vector<std::filesystem::path>& directories) {
  SyncReport report;
  if (const Status s = impl_->exec("BEGIN IMMEDIATE"); !s.ok()) {
    return s.error();
  }
  // Any failure below leaves the transaction to be rolled back here.
  const auto body = [&]() -> Status {
    if (const Status s = impl_->create_tables(); !s.ok()) {
      return s;
    }
    if (!impl_->version_matches()) {
      report.rebuilt = true;
      if (const Status s = impl_->exec("DELETE FROM records; DELETE FROM files;"); !s.ok()) {
        return s;
      }
      if (const Status s =
              impl_->run("INSERT OR REPLACE INTO meta(key, value) VALUES('cache_version', ?1)",
                         {std::to_string(kDatabaseCacheVersion)});
          !s.ok()) {
        return s;
      }
    }
    auto cached = impl_->cached_files();
    if (!cached.ok()) {
      return cached.error();
    }

    std::set<std::string> present;
    for (const std::filesystem::path& directory : directories) {
      std::error_code ec;
      std::vector<std::filesystem::path> files;
      for (std::filesystem::directory_iterator it(directory, ec), end; !ec && it != end;
           it.increment(ec)) {
        if (it->is_regular_file(ec) && it->path().extension() == ".yaml") {
          files.push_back(it->path());
        }
      }
      if (ec) {
        report.warnings.push_back(directory.generic_string() + ": " + ec.message());
        continue;
      }
      std::sort(files.begin(), files.end());
      for (const std::filesystem::path& file : files) {
        const std::string key = file.lexically_normal().generic_string();
        std::ifstream in(file, std::ios::binary);
        if (!in) {
          report.warnings.push_back(key + ": cannot open");
          continue;
        }
        std::ostringstream buffer;
        buffer << in.rdbuf();
        const std::string text = buffer.str();
        const std::string hash = picosha2::hash256_hex_string(text.begin(), text.end());
        ++report.files_scanned;
        present.insert(key);
        const auto known = cached.value().find(key);
        if (known != cached.value().end() && known->second == hash) {
          ++report.files_unchanged;
          continue;
        }
        std::string warning;
        if (const Status s = impl_->load_file(key, text, hash, warning); !s.ok()) {
          return s;
        }
        if (!warning.empty()) {
          report.warnings.push_back(warning);
        }
        ++report.files_reloaded;
      }
    }
    for (const auto& [path, hash] : cached.value()) {
      if (present.count(path) == 0) {
        if (const Status s = impl_->forget_file(path); !s.ok()) {
          return s;
        }
        ++report.files_removed;
      }
    }
    return ok_status();
  };
  if (const Status s = body(); !s.ok()) {
    (void)impl_->exec("ROLLBACK");
    return s.error();
  }
  if (const Status s = impl_->exec("COMMIT"); !s.ok()) {
    return s.error();
  }
  return report;
}

Result<std::vector<DbRecord>> Database::query(const DbQuery& query) const {
  Statement statement;
  if (sqlite3_prepare_v2(impl_->db,
                         "SELECT kind, id, maker, model, mount, file, json FROM records "
                         "WHERE (?1 = '' OR kind = ?1) AND (?2 = '' OR lower(mount) = ?2) "
                         "ORDER BY kind, maker, model, id",
                         -1, &statement.handle, nullptr) != SQLITE_OK) {
    return impl_->failure("cannot query (has the cache been synced?)");
  }
  const std::string mount = lower(query.mount);
  sqlite3_bind_text(statement.handle, 1, query.kind.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(statement.handle, 2, mount.c_str(), -1, SQLITE_TRANSIENT);

  std::vector<std::string> words;
  std::istringstream split(lower(query.name));
  for (std::string word; split >> word;) {
    words.push_back(word);
  }

  std::vector<DbRecord> out;
  while (sqlite3_step(statement.handle) == SQLITE_ROW) {
    DbRecord record;
    record.kind = column_text(statement.handle, 0);
    record.id = column_text(statement.handle, 1);
    record.maker = column_text(statement.handle, 2);
    record.model = column_text(statement.handle, 3);
    record.mount = column_text(statement.handle, 4);
    record.file = column_text(statement.handle, 5);
    record.data = json::parse(column_text(statement.handle, 6), nullptr, false);
    if (record.data.is_discarded()) {
      continue;
    }
    const std::string name = lower(record.maker + " " + record.model);
    const bool name_ok = std::all_of(words.begin(), words.end(), [&](const std::string& word) {
      return name.find(word) != std::string::npos;
    });
    const bool metadata_ok =
        std::all_of(query.metadata.begin(), query.metadata.end(), [&](const auto& item) {
          return record.data.contains(item.first) &&
                 json_text(record.data[item.first]) == item.second;
        });
    if (name_ok && metadata_ok) {
      out.push_back(std::move(record));
    }
  }
  return out;
}

}  // namespace librecam
