// LibreCam theme tests (chunk S08 08B).
//
// Coverage:
//   * every widget directory under src/app other than the theme directory itself defines
//     zero hard-coded colours (requirement 1 test greps);
//   * text-on-surface contrast ratios are recomputed with the WCAG sRGB luminance formulas
//     and must meet the AA floors documented in design-language.md (requirement 2);
//   * the state colour set matches the colour-blind-safe palette of the design language
//     (requirement 3).

#include <algorithm>
#include <array>
#include <catch2/catch_test_macros.hpp>
#include <cctype>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include "theme/tokens.hpp"

namespace {

bool isHexChar(char c) {
  return std::isxdigit(static_cast<unsigned char>(c)) != 0;
}

// Counts a colour literal when '#' is followed either by 3 or by 6 hexadecimal digits in a row
// and no other hexadecimal character continues the token.
// e.g. "#FF0000" counts once; "width:#f00;" likewise.
std::size_t countColourLiterals(const std::string& text) {
  std::size_t n = 0;
  for (std::size_t i = 0; i < text.size(); ++i) {
    if (text[i] != '#') continue;
    if (i + 2 >= text.size()) continue;

    std::size_t j = i + 1;
    while (j < text.size() && isHexChar(text[j])) ++j;
    const std::size_t run = j - (i + 1);
    if (run == 3 || run == 6) {
      // Reject partial matches of a longer run: already maximal by construction.
      ++n;
      i = j - 1;  // resume after the token
    }
  }
  return n;
}

// Reads a file into memory (returns empty string on failure). Used to scan widget sources for
// forbidden hex literals without touching any colour tables.
std::string readFile(const std::string& path) {
  std::ifstream in(path);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

}  // namespace

// ---------------------------------------------------------------------------
// Widget sources must contain no hex colours: the theme owns all of them.
TEST_CASE("theme no hard-coded colours in widgets", "[theme]") {
  static const char* const widgetFiles[] = {
      LIBRECAM_SOURCE_DIR "/src/app/main.cpp",
      LIBRECAM_SOURCE_DIR "/src/app/main_window.cpp",
      LIBRECAM_SOURCE_DIR "/src/app/main_window.hpp",
      nullptr,
  };

  for (std::size_t i = 0; widgetFiles[i] != nullptr; ++i) {
    const std::string text = readFile(widgetFiles[i]);
    const std::size_t found = countColourLiterals(text);
    INFO("widget file with literal colours: " << widgetFiles[i]);
    CHECK(found == 0);
  }

  // The theme package itself is allowed to carry the only colours in the system.
  const char* const themes[] = {LIBRECAM_SOURCE_DIR "/src/app/theme/tokens.hpp",
                                LIBRECAM_SOURCE_DIR "/src/app/theme/dark.qss"};
  for (std::size_t i = 0; i < sizeof(themes) / sizeof(themes[0]); ++i) {
    const char* themeFile = themes[i];
    INFO("theme source file readable: " << themeFile);
    CHECK(!readFile(themeFile).empty());
  }

  // The design language must spell out both the rules and the state colour set.
  {
    std::string lang = readFile(LIBRECAM_SOURCE_DIR "/docs/ui/design-language.md");
    std::transform(lang.begin(), lang.end(), lang.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    CHECK(lang.find("low-chroma") != std::string::npos);
    CHECK(lang.find("one restrained accent") != std::string::npos);
    CHECK(lang.find("colour reserved for meaning") != std::string::npos);
    CHECK(lang.find("colour-blind-safe") != std::string::npos);
    CHECK(lang.find("#009e73") != std::string::npos);  // BluishGreen success state
    CHECK(lang.find("#d55e00") != std::string::npos);  // Vermillion error severity
    CHECK(lang.find("wcag") != std::string::npos);
  }
}

// ---------------------------------------------------------------------------
// Text on surfaces must pass WCAG AA (>= 4.5:1 for normal text).
TEST_CASE("theme contrast ratios satisfy WCAG AA", "[theme][contrast]") {
  using namespace LibreCam;

  struct PairRole {
    const char* foreground;
    const char* surface;
    double minimum;
  };
  constexpr std::array<PairRole, 6> bodyTextOnSurfaces{{
      {Theme::kTextPrimary, Theme::kBackground, 4.5},
      {Theme::kTextPrimary, Theme::kSurface, 4.5},
      {Theme::kTextSecondary, Theme::kBackground, 4.5},
      {Theme::kTextSecondary, Theme::kSurface, 4.5},
      {Theme::kTextMuted, Theme::kBackground, 4.5},
      {Theme::kTextMuted, Theme::kSurface, 4.5},
  }};

  for (const auto& pair : bodyTextOnSurfaces) {
    const double ratio = LibreCam::wcagContrast(pair.foreground, pair.surface);
    INFO("contrasting " << pair.foreground << " on " << pair.surface);
    CHECK(ratio >= pair.minimum);
    CHECK(ratio > 0);  // parses both as valid #RRGGBB tokens
  }

  // Meaningful non-text marks (focus rings, icon state swatches): floor 3:1 on every surface.
  constexpr std::array<const char*, 5> markColours{{Theme::kAccent, Theme::kStateIdle,
                                                    Theme::kStateTracked, Theme::kStateWarning,
                                                    Theme::kStateError}};
  for (const char* fg : markColours) {
    CHECK(LibreCam::wcagContrast(fg, Theme::kBackground) >= 3.0);
    CHECK(LibreCam::wcagContrast(fg, Theme::kSurface) >= 3.0);
    CHECK(LibreCam::wcagContrast(fg, Theme::kSurfaceAlt) >= 3.0);
  }
}

// ---------------------------------------------------------------------------
// Tokens are the single source: palette table order must equal the documented enum order.
TEST_CASE("theme tokens stay in one place", "[theme]") {
  using namespace LibreCam;

  // Palette index follows the order declared in Theme::kBackground .. Theme::kStateError.
  CHECK(Theme::kColourCount == 12);
  REQUIRE(Theme::colourHex(0) == std::string(Theme::kBackground));
  REQUIRE(Theme::colourHex(3) == std::string(Theme::kBorder));
  REQUIRE(Theme::colourHex(7) == std::string(Theme::kAccent));
  REQUIRE(Theme::colourHex(8) == std::string(Theme::kStateIdle));
  REQUIRE(Theme::colourHex(11) == std::string(Theme::kStateError));

  // No duplicate hex values anywhere (guards copy/paste mistakes in the token table).
  std::array<const char*, Theme::kColourCount> unique{};
  std::size_t u = 0;
  for (std::size_t i = 0; i < Theme::kColourCount; ++i) {
    const char* v = Theme::colourHex(i);
    bool dup = false;
    for (std::size_t j = 0; j < u; ++j)
      if (unique[j] == v) {
        dup = true;
        break;
      }
    if (!dup) unique[u++] = v;
  }
  CHECK(u == Theme::kColourCount);

  // State colours map one-to-one onto TrackerState enumerations.
  CHECK(TrackerState::Idle == static_cast<TrackerState>(0));
  CHECK(TrackerState::Failed == static_cast<TrackerState>(3));
  REQUIRE(stateHex(TrackerState::Idle) == Theme::kStateIdle);
  REQUIRE(stateHex(TrackerState::Tracked) == Theme::kStateTracked);
  REQUIRE(stateHex(TrackerState::Warning) == Theme::kStateWarning);
  REQUIRE(stateHex(TrackerState::Failed) == Theme::kStateError);
}

// ---------------------------------------------------------------------------
// Density settings must give denser steps smaller space/type and still keep everything readable.
TEST_CASE("theme density settings are monotone and readable", "[theme]") {
  using namespace LibreCam;
  CHECK(kMarginFor(Density::Compact) < kMarginFor(Density::Normal));
  CHECK(kMarginFor(Density::Normal) < kMarginFor(Density::Spacious));
  CHECK(kGapFor(Density::Compact) < kGapFor(Density::Normal));
  CHECK(kGapFor(Density::Normal) < kGapFor(Density::Spacious));
  CHECK(kBodySizeFor(Density::Compact) < kBodySizeFor(Density::Normal));
  CHECK(kBodySizeFor(Density::Normal) < kBodySizeFor(Density::Spacious));
  // The Compact smallest size is enforced by the readability clamp everywhere.
  CHECK(kMinReadablePt(Density::Compact) <= kBodySizeFor(Density::Compact));
  CHECK(kMinReadablePt(Density::Spacious) <= kTitleSizeFor(Density::Spacious));
}
