#include <cmath>
#include <cstdlib>
#include <cstring>

#include "theme/tokens.hpp"

namespace LibreCam {

// --- WCAG 2 contrast ----------------------------------------------------------------
//
// Relative luminance and wcagContrast() implement the WCAG 2.x text-contrast formula and are
// exercised directly by tests/app/theme_test.cpp.

// One hexadecimal digit as numeric value (-1 when not a valid hex char).
static int hexDigit(char c) noexcept {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// Two consecutive hex characters folded into a byte.
static int readByte(const char* p, int j) noexcept {
  const int a = hexDigit(p[j]);
  const int b = hexDigit(p[j + 1]);
  if (a < 0 || b < 0) return -1;
  return a * 16 + b;
}

static double srgbLinear(double c) {
  return c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4);
}

double relativeLuminance(const char* hex) noexcept {
  if (!hex) return -1.0;

  const char* p = hex;
  while (*p == '#') ++p;
  const std::size_t len = std::strlen(p);

  const bool three = (len == 3);  // shorthand #RGB
  const bool six = (len == 6);    // full       #RRGGBB
  if (!three && !six) return -1.0;

  double acc = 0.0;
  for (int i = 0; i < 3; ++i) {
    const int byteVal = three ? hexDigit(p[i]) * 17 : readByte(p, 2 * i);
    if (byteVal < 0) return -1.0;
    const double lin = srgbLinear(static_cast<double>(byteVal) / 255.0);
    const double weight = (i == 0) ? 0.2126 : ((i == 1) ? 0.7152 : 0.0722);
    acc += lin * weight;
  }
  return acc;
}

double wcagContrast(const char* foregroundHex, const char* backgroundHex) noexcept {
  const double lf = relativeLuminance(foregroundHex);
  const double lb = relativeLuminance(backgroundHex);
  if (lf < 0 || lb < 0) return -1.0;
  const double hi = lf > lb ? lf : lb;
  const double lo = lf > lb ? lb : lf;
  return (hi + 0.05) / (lo + 0.05);
}

}  // namespace LibreCam
