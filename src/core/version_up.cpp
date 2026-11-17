#include "librecam/version_up.hpp"

#include <cctype>
#include <cstddef>

namespace librecam {

namespace {

bool is_digit(char c) {
  return std::isdigit(static_cast<unsigned char>(c)) != 0;
}

// The name with its stem's last version token raised by `step`, or the stem plus _v001 (raised
// likewise) when it has none.
std::string with_version(const std::string& file_name, int step) {
  const std::size_t dot = file_name.rfind('.');
  const std::size_t end = (dot == std::string::npos || dot == 0) ? file_name.size() : dot;
  const std::string stem = file_name.substr(0, end);
  const std::string extension = file_name.substr(end);
  // The last v/V + digits that is not the tail of a longer word (cover1 is not a version).
  std::size_t at = std::string::npos;
  std::size_t digits_end = 0;
  for (std::size_t i = 0; i < stem.size(); ++i) {
    if ((stem[i] == 'v' || stem[i] == 'V') && i + 1 < stem.size() && is_digit(stem[i + 1]) &&
        (i == 0 || !std::isalnum(static_cast<unsigned char>(stem[i - 1])))) {
      std::size_t j = i + 1;
      while (j < stem.size() && is_digit(stem[j])) {
        ++j;
      }
      at = i;
      digits_end = j;
      i = j - 1;
    }
  }
  if (at == std::string::npos) {
    std::string digits = std::to_string(step);  // _v001 is the first; each name taken is one more
    while (digits.size() < 3) {
      digits.insert(digits.begin(), '0');
    }
    return stem + "_v" + digits + extension;
  }
  const std::string old_digits = stem.substr(at + 1, digits_end - at - 1);
  // Digits can be longer than any integer: raise them as text.
  std::string digits = old_digits;
  for (int s = 0; s < step; ++s) {
    std::size_t k = digits.size();
    while (k > 0) {
      --k;
      if (digits[k] == '9') {
        digits[k] = '0';
      } else {
        ++digits[k];
        break;
      }
      if (k == 0) {
        digits.insert(digits.begin(), '1');
      }
    }
  }
  return stem.substr(0, at + 1) + digits + stem.substr(digits_end) + extension;
}

}  // namespace

std::string next_version_name(const std::string& file_name,
                              const std::function<bool(const std::string&)>& taken) {
  for (int step = 1; step < 100000; ++step) {
    std::string candidate = with_version(file_name, step);
    if (!taken(candidate)) {
      return candidate;
    }
  }
  return file_name;
}

}  // namespace librecam
