// Every test process gets a temporary folder of its own.
//
// CTest runs each test case as a separate process, many at once (ctest -j). Many tests keep their scratch files under
// std::filesystem::temp_directory_path() with a fixed name, so two of them running at the same time wrote into and
// deleted each other's files. This listener points the temporary folder (TMPDIR; TMP and TEMP on Windows, which is what
// temp_directory_path reads) at a folder unique to this process when the run starts, and removes it when the run ends.
// No test needs to change, and a run is the same whether the tests go one by one or all at once.

#include <catch2/reporters/catch_reporter_event_listener.hpp>
#include <catch2/reporters/catch_reporter_registrars.hpp>

#include <cstdlib>
#include <filesystem>
#include <string>
#include <system_error>

#ifdef _WIN32
#include <process.h>
#define LIBRECAM_GETPID _getpid
#else
#include <unistd.h>
#define LIBRECAM_GETPID getpid
#endif

namespace {

namespace fs = std::filesystem;

void set_temp_environment(const fs::path& folder) {
  const std::string value = folder.string();
#ifdef _WIN32
  _putenv_s("TMP", value.c_str());
  _putenv_s("TEMP", value.c_str());
#else
  setenv("TMPDIR", value.c_str(), 1);
#endif
}

class IsolatedTemp final : public Catch::EventListenerBase {
 public:
  using Catch::EventListenerBase::EventListenerBase;

  void testRunStarting(const Catch::TestRunInfo& /*info*/) override {
    std::error_code ec;
    const fs::path base = fs::temp_directory_path(ec);
    if (ec) {
      return;  // no temporary folder at all: leave things as they are
    }
    folder_ = base / ("librecam-tests-" + std::to_string(LIBRECAM_GETPID()));
    fs::remove_all(folder_, ec);  // left over from an earlier process with the same id
    if (!fs::create_directories(folder_, ec) && ec) {
      folder_.clear();
      return;
    }
    set_temp_environment(folder_);
  }

  void testRunEnded(const Catch::TestRunStats& /*stats*/) override {
    if (folder_.empty()) {
      return;
    }
    std::error_code ec;
    fs::remove_all(folder_, ec);
  }

 private:
  fs::path folder_;
};

}  // namespace

CATCH_REGISTER_LISTENER(IsolatedTemp)
