#pragma once

#include <cstddef>
#include <string_view>

namespace librecam {

/// False when JSON text nests arrays or objects deeper than `max_depth`. The JSON parser recurses
/// on nesting, so a few hundred kilobytes of `[` from an untrusted file can exhaust the stack;
/// check this before parsing a file that did not come from us. Strings are skipped, so brackets
/// inside them do not count. Text that is not JSON is not judged here (the parser says so).
[[nodiscard]] inline bool json_depth_ok(std::string_view text, std::size_t max_depth = 128) {
  std::size_t depth = 0;
  bool in_string = false;
  bool escaped = false;
  for (const char c : text) {
    if (in_string) {
      if (escaped) {
        escaped = false;
      } else if (c == '\\') {
        escaped = true;
      } else if (c == '"') {
        in_string = false;
      }
      continue;
    }
    if (c == '"') {
      in_string = true;
    } else if (c == '[' || c == '{') {
      if (++depth > max_depth) {
        return false;
      }
    } else if ((c == ']' || c == '}') && depth > 0) {
      --depth;
    }
  }
  return true;
}

}  // namespace librecam
