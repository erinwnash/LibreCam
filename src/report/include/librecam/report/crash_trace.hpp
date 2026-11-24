#pragma once

// A crash trace as a problem report carries it. The window application's crash handler (src/app/crash_report.cpp)
// writes a plain text trace on Windows, macOS and Linux; this reads any of the three into
// {"what": ..., "platform": "windows" | "macos" | "linux", "frames": ["module!function+offset (file.cpp:line)", ...]}
// with folders taken off every module and source file, C++ names demangled, and addresses left out.

#include <nlohmann/json.hpp>
#include <string>
#include <string_view>

namespace librecam::report {

[[nodiscard]] nlohmann::json parse_crash_trace(std::string_view text);

/// A C++ symbol name made readable ("_ZN8librecam7Session5solveEv" to "librecam::Session::solve()"); the name as it
/// is when it is not a mangled one or this compiler cannot demangle.
[[nodiscard]] std::string demangle(const std::string& name);

}  // namespace librecam::report
