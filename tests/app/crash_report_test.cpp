// The crash handler writes a trace a problem report can carry, on every platform (src/app/crash_report.cpp), and the
// report reads each platform's format (librecam/report/crash_trace.hpp).

#include "crash_report.hpp"

#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

#include "librecam/report/crash_trace.hpp"
#include "librecam/report/report.hpp"

#ifndef _WIN32
#include <csignal>
#include <cstdlib>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace {
using librecam::report::parse_crash_trace;
}

TEST_CASE("crash traces of Windows, macOS and Linux read alike, with no folders", "[report][crash]") {
  const auto win = parse_crash_trace(
      "LibreCam crashed: exception 0xc0000005 at 00007FF6A1B2C3D4\n"
      "  #00 librecam_gui!librecam::Session::solve +0x1a  (C:\\Users\\someone\\src\\session.cpp:1140)  [0x7ff6a1b2c3d4]\n"
      "  #01 KERNEL32!BaseThreadInitThunk +0x14  [0x7ffb00001234]\n");
  CHECK(win["platform"] == "windows");
  REQUIRE(win["frames"].size() == 2);
  CHECK(win["frames"][0] == "librecam_gui!librecam::Session::solve+0x1a (session.cpp:1140)");

  const auto mac = parse_crash_trace(
      "LibreCam crashed: signal SIGSEGV (bad memory access)\n"
      "0   librecam_gui                        0x0000000104f3c1a8 __ZN8librecam7Session5solveEv + 120\n"
      "1   libsystem_platform.dylib            0x000000018a3b2a24 _sigtramp + 56\n");
  CHECK(mac["platform"] == "macos");
  REQUIRE(mac["frames"].size() == 2);
  CHECK(mac["frames"][1] == "libsystem_platform.dylib!_sigtramp+56");

  const auto lin = parse_crash_trace(
      "LibreCam crashed: signal SIGSEGV (bad memory access)\n"
      "/home/someone/build/librecam_gui(_ZN8librecam7Session5solveEv+0x1a) [0x55d0c0ffee00]\n"
      "/lib64/libc.so.6(+0x3e6f0) [0x7f00deadbeef]\n"
      "./build/librecam_gui[0xc7f9ac]\n");
  CHECK(lin["platform"] == "linux");
  REQUIRE(lin["frames"].size() == 3);
  CHECK(lin["frames"][2] == "librecam_gui!?");
  CHECK(lin["frames"][1] == "libc.so.6!?+0x3e6f0");
#if defined(__GNUC__) || defined(__clang__)
  CHECK(mac["frames"][0] == "librecam_gui!librecam::Session::solve()+120");
  CHECK(lin["frames"][0] == "librecam_gui!librecam::Session::solve()+0x1a");
#endif
  for (const auto* t : {&win, &mac, &lin}) {
    CHECK(librecam::report::find_identifying(*t).empty());
  }
}

#ifndef _WIN32
TEST_CASE("a crash leaves a trace in the cache folder (macOS, Linux)", "[report][crash]") {
  namespace fs = std::filesystem;
  const fs::path cache = fs::temp_directory_path() / "librecam_crash_test";
  fs::create_directories(cache);
  const pid_t child = fork();
  REQUIRE(child >= 0);
  if (child == 0) {
    setenv("XDG_CACHE_HOME", cache.c_str(), 1);  // Linux
    setenv("HOME", cache.c_str(), 1);            // macOS: ~/Library/Caches
    LibreCam::install_crash_report();
    std::raise(SIGSEGV);
    _exit(0);  // not reached
  }
  int status = 0;
  REQUIRE(waitpid(child, &status, 0) == child);
  CHECK(WIFSIGNALED(status));  // the handler hands the crash back to the system
#ifdef __APPLE__
  const fs::path trace = cache / "Library" / "Caches" / "LibreCam" / "librecam-crash.txt";
#else
  const fs::path trace = cache / "LibreCam" / "librecam-crash.txt";
#endif
  REQUIRE(fs::is_regular_file(trace));
  std::ifstream in(trace);
  const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  const auto parsed = parse_crash_trace(text);
  CHECK(parsed["what"].get<std::string>().find("SIGSEGV") != std::string::npos);
  CHECK_FALSE(parsed["frames"].empty());
  fs::remove_all(cache);
}
#endif
