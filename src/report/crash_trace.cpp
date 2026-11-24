#include "librecam/report/crash_trace.hpp"

#include <cstdlib>
#include <regex>
#include <sstream>

#include "librecam/report/report.hpp"

#if defined(__GNUC__) || defined(__clang__)
#include <cxxabi.h>
#define LIBRECAM_HAVE_CXXABI 1
#endif

namespace librecam::report {

namespace {

std::string base_name(std::string path) {
  const auto slash = path.find_last_of("/\\");
  return slash == std::string::npos ? path : path.substr(slash + 1);
}

std::string trim(const std::string& s) {
  const auto a = s.find_first_not_of(" \t\r");
  const auto b = s.find_last_not_of(" \t\r");
  return a == std::string::npos ? std::string() : s.substr(a, b - a + 1);
}

}  // namespace

std::string demangle(const std::string& name) {
#ifdef LIBRECAM_HAVE_CXXABI
  // macOS puts one more underscore in front of every C symbol, so a mangled name may start "__Z".
  const std::string mangled = name.rfind("__Z", 0) == 0 ? name.substr(1) : name;
  if (mangled.rfind("_Z", 0) == 0) {
    int status = 0;
    char* out = abi::__cxa_demangle(mangled.c_str(), nullptr, nullptr, &status);
    if (status == 0 && out != nullptr) {
      std::string readable(out);
      std::free(out);
      return readable;
    }
    std::free(out);
  }
#endif
  return name;
}

nlohmann::json parse_crash_trace(std::string_view text) {
  // Windows (DbgHelp):  "  #03 module!Symbol +0x1a  (C:\src\file.cpp:123)  [0x7ff6...]"
  static const std::regex windows(R"(^\s*#\d+\s+([^!\s]+)!(\S+)\s*\+(0x[0-9a-fA-F]+)(?:\s+\((.+):(\d+)\))?)");
  // glibc backtrace_symbols:  "/path/to/module(symbol+0x1a) [0x55...]", "/path/module(+0x3e6f0)[0x...]", or a
  // function it has no name for, "/path/module[0x55...]"
  static const std::regex linux_frame(
      R"(^\s*([^\s(\[]+)(?:\(([^)+]*)\+?(0x[0-9a-fA-F]+)?\))?\s*\[0x[0-9a-fA-F]+\])");
  // macOS backtrace_symbols:  "3   module   0x0000000104f3c1a8 symbol + 120"
  static const std::regex macos(R"(^\s*\d+\s+(\S+)\s+0x[0-9a-fA-F]+\s+(\S+)\s*\+\s*(\d+))");

  nlohmann::json out = {{"frames", nlohmann::json::array()}};
  std::istringstream lines{std::string(text)};
  std::string line;
  std::string platform;
  while (std::getline(lines, line)) {
    line = trim(line);
    if (line.empty()) {
      continue;
    }
    if (line.rfind("LibreCam crashed:", 0) == 0) {
      out["what"] = scrub_text(trim(line.substr(17)));
      continue;
    }
    if (out["frames"].size() >= 64) {
      break;
    }
    std::smatch m;
    std::string frame;
    if (std::regex_search(line, m, windows)) {
      platform = "windows";
      frame = base_name(m[1].str()) + "!" + m[2].str() + "+" + m[3].str();
      if (m[4].matched) {
        frame += " (" + base_name(m[4].str()) + ":" + m[5].str() + ")";
      }
    } else if (std::regex_search(line, m, macos)) {
      platform = "macos";
      frame = base_name(m[1].str()) + "!" + demangle(m[2].str()) + "+" + m[3].str();
    } else if (std::regex_search(line, m, linux_frame)) {
      platform = "linux";
      const std::string symbol = m[2].str();
      frame = base_name(m[1].str()) + "!" + (symbol.empty() ? std::string("?") : demangle(symbol)) +
              (m[3].matched ? "+" + m[3].str() : std::string());
    } else {
      continue;
    }
    out["frames"].push_back(scrub_text(frame));
  }
  if (!platform.empty()) {
    out["platform"] = platform;
  }
  if (!out.contains("what")) {
    out["what"] = "unknown";
  }
  return out;
}

}  // namespace librecam::report
