#pragma once

#include <cstddef>
#include <cstdint>

// LibreCam theme tokens -----------------------------------------------------------
//
// This is the single source of truth for colour, spacing and type used in the GUI.
// Widgets reference these constants; nothing else may define a colour in the system.
//
// Rules encoded here (see docs/ui/design-language.md):
//   1. Calm low-chroma dark surfaces: every non-accent neutral keeps its channel spread within
//      a modest bound so the interface stays quiet and never competes with the imagery on screen.
//   2. Exactly one restrained accent (#6F86AE) is used for interaction only: selected tab
//      indicator, focus ring, pressed button edge and the "active" tracker swatch.
//   3. Colour carries meaning only: TrackerState and error severity draw from the colour-blind
//      safe state palette below (Okabe-Ito BluishGreen for success, Okabe-Ito Vermillion for
//      error, a mid grey in between), never decoration.
//   4. Every text-on-surface pairing was checked against WCAG 2 AA (>= 4.5:1 for normal text)
//      using the sRGB relative luminance formulas and reasserted by tests/app/theme_test.cpp.

namespace LibreCam {

enum class Density : std::uint8_t {
  Compact = 0,   // dense data views (timeline, curves)
  Normal = 1,    // default workspace density
  Spacious = 2,  // presentation / review panes
};

// Density settings (index follows Compact, Normal, Spacious).
inline constexpr int kMargins[] = {4, 8, 12};
inline constexpr int kGaps[] = {4, 6, 10};
inline constexpr float kBodySizes[] = {11.0F, 13.0F, 15.0F};
inline constexpr float kTitleSizes[] = {20.0F, 16.0F, 14.0F};
inline constexpr int kMinReadable[] = {8, 9, 10};

[[nodiscard]] constexpr int kMarginFor(Density d) noexcept {  // widget outer margin (px)
  return kMargins[static_cast<int>(d)];
}
[[nodiscard]] constexpr int kGapFor(Density d) noexcept {  // gap between siblings (px)
  return kGaps[static_cast<int>(d)];
}
[[nodiscard]] constexpr float kBodySizeFor(Density d) noexcept {  // body text size (pt)
  return kBodySizes[static_cast<int>(d)];
}
[[nodiscard]] constexpr float kTitleSizeFor(Density d) noexcept {  // headings / titles (pt)
  return kTitleSizes[static_cast<int>(d)];
}
[[nodiscard]] constexpr int kMinReadablePt(Density d) noexcept {  // smallest allowed type size
  return kMinReadable[static_cast<int>(d)];
}

enum class TrackerState : std::uint8_t {
  Idle = 0,     // no tracking on this range
  Tracked = 1,  // residual inside tolerance -> success
  Warning = 2,  // marginal quality worth inspecting first
  Failed = 3,   // hard error surfaced as error severity
};

// Palette lives in its own named scope so no global clutter pollutes widgets that merely
// include this header.
namespace Theme {

inline constexpr const char* kBackground = "#16181C";
inline constexpr const char* kSurface = "#1F212A";
inline constexpr const char* kSurfaceAlt = "#262933";
inline constexpr const char* kBorder = "#787C86";

inline constexpr const char* kTextPrimary = "#EAECEF";
inline constexpr const char* kTextSecondary = "#ADB0B7";
inline constexpr const char* kTextMuted = "#999DA5";

// The one restrained accent colour (used by selection and interaction only).
inline constexpr const char* kAccent = "#6F86AE";

// State colours are colour-blind safe: Idle is a mid grey while Tracked reuses Okabe-Ito
// BluishGreen and Failed uses Okabe-Ito Vermillion, two hues that stay distinguishable under
// deuteranopia, protanopia and tritanopia alike.
inline constexpr const char* kStateIdle = "#7D8188";
inline constexpr const char* kStateTracked = "#009E73";
inline constexpr const char* kStateWarning = "#C2A35A";
inline constexpr const char* kStateError = "#D55E00";

inline constexpr std::size_t kColourCount = 12;

// Palette table, in declaration order: background, surface, surfaceAlt, border, textPrimary,
// textSecondary, textMuted, accent, stateIdle, stateTracked, stateWarning, stateError.
inline constexpr const char* kPalette[kColourCount] = {
    kBackground, kSurface, kSurfaceAlt, kBorder,       kTextPrimary,  kTextSecondary,
    kTextMuted,  kAccent,  kStateIdle,  kStateTracked, kStateWarning, kStateError,
};

[[nodiscard]] constexpr const char* colourHex(std::size_t index) noexcept {
  return index < kColourCount ? kPalette[index] : "";
}

}  // namespace Theme

// State colours in the fixed order of TrackerState: Idle, Tracked, Warning, Failed.
[[nodiscard]] constexpr const char* stateHex(TrackerState s) noexcept {
  switch (s) {
    case TrackerState::Idle:
      return Theme::kStateIdle;
    case TrackerState::Tracked:
      return Theme::kStateTracked;
    case TrackerState::Warning:
      return Theme::kStateWarning;
    case TrackerState::Failed:
      return Theme::kStateError;
  }
  return Theme::kStateIdle;
}

// Contrast utilities also used by the unit test suite to check text on surfaces (WCAG AA).
[[nodiscard]] double relativeLuminance(const char* hex) noexcept;
[[nodiscard]] double wcagContrast(const char* foregroundHex, const char* backgroundHex) noexcept;

}  // namespace LibreCam
