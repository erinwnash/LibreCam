// Nothing in the sources writes, moves or deletes a file except through the output guard (librecam/output_guard.hpp).
// This test reads the sources and fails, naming the file and line, when a raw file operation turns up outside the short
// list of places that are allowed to have one. It is what keeps "no tool can overwrite production data" true as the
// code changes.

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <regex>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>

namespace fs = std::filesystem;

namespace {

// Files that may touch the disk directly, and why.
const std::vector<std::string>& allowed() {
  static const std::vector<std::string> kAllowed = {
      // The guard itself: every write the application makes ends here.
      "src/core/output_guard.cpp",
      // The crash handler writes one fixed file next to the executable from inside an exception filter, where
      // nothing may allocate or take a lock; it cannot call the guard.
      "src/app/crash_report.cpp",
  };
  return kAllowed;
}

struct Finding {
  std::string file;
  int line;
  std::string text;
};

std::string trim(const std::string& s) {
  const auto a = s.find_first_not_of(" \t");
  return a == std::string::npos ? std::string() : s.substr(a);
}

}  // namespace

TEST_CASE("audit: no source writes, moves or deletes a file except through the output guard", "[core][guard][audit]") {
  const fs::path root = fs::path(LIBRECAM_SOURCE_DIR);
  const fs::path src = root / "src";
  REQUIRE(fs::exists(src));

  const std::vector<std::regex> forbidden = {
      std::regex(R"(\b(std::)?(ofstream|fstream|wofstream)\b)"),
      std::regex(R"(\b(fopen|freopen|_wfopen|fwrite)\s*\()"),
      std::regex(R"(OIIO::ImageOutput)"),
      std::regex(R"(\bQSaveFile\b|\bQImageWriter\b)"),
      std::regex(R"(QFile::(remove|copy|rename|moveToTrash))"),
      std::regex(R"(QIODevice::(WriteOnly|ReadWrite|Append|Truncate))"),
      std::regex(R"(\b(std::)?(filesystem|fs)::(rename|remove|remove_all|copy|copy_file|copy_symlink|create_symlink|create_hard_link|resize_file)\s*\()"),
      std::regex(R"(\b(MoveFile|MoveFileEx|DeleteFile|CreateFile|ReplaceFile)[AW]?\s*\()"),
      std::regex(R"(\b(unlink|rename)\s*\()"),
      std::regex(R"(grab\(\)\.save|\.toImage\(\)\.save|QPixmap::save)"),
  };

  std::vector<Finding> found;
  int scanned = 0;
  for (const auto& entry : fs::recursive_directory_iterator(src)) {
    if (!entry.is_regular_file()) {
      continue;
    }
    const std::string ext = entry.path().extension().string();
    if (ext != ".cpp" && ext != ".hpp" && ext != ".mm" && ext != ".cu" && ext != ".h") {
      continue;
    }
    const std::string rel = fs::relative(entry.path(), root).generic_string();
    if (std::ranges::find(allowed(), rel) != allowed().end()) {
      continue;
    }
    ++scanned;
    std::ifstream in(entry.path());
    std::string line;
    int number = 0;
    bool in_block = false;
    while (std::getline(in, line)) {
      ++number;
      const std::string t = trim(line);
      if (in_block) {
        in_block = t.find("*/") == std::string::npos;
        continue;
      }
      if (t.rfind("/*", 0) == 0) {
        in_block = t.find("*/") == std::string::npos;
        continue;
      }
      if (t.rfind("//", 0) == 0 || t.rfind("#include", 0) == 0) {
        continue;
      }
      // Code before a trailing comment only.
      const std::string code = line.substr(0, line.find("//"));
      for (const std::regex& re : forbidden) {
        if (std::regex_search(code, re)) {
          found.push_back({rel, number, t});
          break;
        }
      }
    }
  }
  CHECK(scanned > 100);  // the scan really looked at the tree
  std::string report;
  for (const Finding& f : found) {
    report += "  " + f.file + ":" + std::to_string(f.line) + "  " + f.text + "\n";
  }
  INFO("raw file operations outside the output guard:\n" << report);
  CHECK(found.empty());
}
