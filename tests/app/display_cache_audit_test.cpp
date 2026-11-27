// The undistorted display cache (disk frames in half float, usually lossy DWAA) is for the eye only: it must never
// reach tracking, the solve, measurements or exports. Those read the plate. This audit fails when the display path
// is called from anywhere but the two places that show pictures.
#include <filesystem>
#include <fstream>
#include <regex>
#include <set>
#include <sstream>
#include <string>

#include <catch2/catch_test_macros.hpp>

namespace fs = std::filesystem;

TEST_CASE("display cache: undistorted_for_display is called only to show pictures", "[audit][undistort_cache]") {
  const fs::path root = fs::path(LIBRECAM_SOURCE_DIR);
  const fs::path src = root / "src";
  REQUIRE(fs::exists(src));
  // Where it is defined and declared, and the viewer's plate path (which fills the disk cache too).
  const std::set<std::string> allowed = {
      "src/app/session/session.hpp",
      "src/app/session/session.cpp",
      "src/app/main_window.cpp",
  };
  const std::regex call(R"(undistorted_for_display\s*\()");
  std::string found;
  for (const auto& entry : fs::recursive_directory_iterator(src)) {
    if (!entry.is_regular_file()) {
      continue;
    }
    const std::string ext = entry.path().extension().string();
    if (ext != ".cpp" && ext != ".hpp" && ext != ".h" && ext != ".py") {
      continue;
    }
    std::ifstream in(entry.path());
    std::stringstream text;
    text << in.rdbuf();
    const std::string rel = fs::relative(entry.path(), root).generic_string();
    if (std::regex_search(text.str(), call) && allowed.count(rel) == 0) {
      found += rel + "\n";
    }
  }
  INFO("the display cache is used outside the display path in:\n" << found);
  CHECK(found.empty());

  // In the session nothing but its definition: the cache fill makes frames with undistort_frame and writes them with
  // write_undistort_cache_file; the tracker and the solve read frame() / load_gray().
  std::ifstream session(root / "src/app/session/session.cpp");
  std::stringstream body;
  body << session.rdbuf();
  const std::string text = body.str();
  std::size_t uses = 0;
  for (auto it = std::sregex_iterator(text.begin(), text.end(), call); it != std::sregex_iterator(); ++it) {
    ++uses;
  }
  CHECK(uses == 1);  // its definition
}
