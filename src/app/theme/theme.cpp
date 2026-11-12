#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>

#include "theme/tokens.hpp"

namespace LibreCam {

namespace {

// Palette table, indexed by Theme::colourHex argument order:
// background, surface, surfaceAlt, border,
// textPrimary, textSecondary, textMuted, accent,
// stateIdle, stateTracked, stateWarning, stateError
constexpr std::array<const char*, Theme::kColourCount> kPalette{{
    Theme::kBackground,
    Theme::kSurface,
    Theme::kSurfaceAlt,
    Theme::kBorder,
    Theme::kTextPrimary,
    Theme::kTextSecondary,
    Theme::kTextMuted,
    Theme::kAccent,
    Theme::kStateIdle,
    Theme::kStateTracked,
    Theme::kStateWarning,
    Theme::kStateError,
}};

// State colours in the fixed order of TrackerState: Idle, Tracked, Warning, Failed.
constexpr const char* kStates[] = {
    Theme::kStateIdle,
    Theme::kStateTracked,
    Theme::kStateWarning,
    Theme::kStateError,
};

// Density settings (index follows Compact, Normal, Spacious).
constexpr int kMargins[] = {4, 8, 12};
constexpr int kGaps[] = {4, 6, 10};
constexpr float kBodySizes[] = {11.0f, 13.0f, 15.0f};
constexpr float kTitleSizes[] = {20.0f, 16.0f, 14.0f};
constexpr int kMinReadable[] = {8, 9, 10};

}  // namespace

// --- Density ------------------------------------------------------------------------
constexpr int kMarginFor(Density d) noexcept {
  return kMargins[static_cast<int>(d)];
}
constexpr int kGapFor(Density d) noexcept {
  return kGaps[static_cast<int>(d)];
}
constexpr float kBodySizeFor(Density d) noexcept {
  return kBodySizes[static_cast<int>(d)];
}
constexpr float kTitleSizeFor(Density d) noexcept {
  return kTitleSizes[static_cast<int>(d)];
}
constexpr int kMinReadablePt(Density d) noexcept {
  return kMinReadable[static_cast<int>(d)];
}

// --- Tracker state and error severity ----------------------------------------------
constexpr const char* stateHex(TrackerState s) noexcept {
  return kStates[static_cast<int>(s)];
}

[[nodiscard]] constexpr const char* colourHex(std::size_t index) noexcept {
  return index < kPalette.size() ? kPalette[index] : "";
}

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
