# LibreCam design language

Status: draft for review (sprint S08, chunk 08B Theme and design tokens).

This document collects the rules every surface in this codebase obeys:

1. **Tokens in one place.** Every colour, spacing step and type size is defined in a header under
   `src/app/theme/` (`tokens.hpp`). Widgets reference those constants; there is no other place where a
   colour may be typed by hand.

2. **Calm low-chroma dark theme.** The neutral ramp stays nearly grey on purpose:
   each non-semantic token has a maximum channel difference of at most ~14 out of 255, so the interface
   is quiet and never competes with the tracked imagery. The exception is exactly **one restrained accent**,
   `#6F86AE`, reserved for interactive meaning only: selected tab indicator, focus ring, pressed button,
   tracker "active" swatch.

3. **Colour reserved for meaning.** Colours appear only where they encode data:
   - `TrackerState` carries tracker liveness and quality (see the state table below);
   - severity for solver / pipeline errors uses error tones from the same set;
   - UI decoration (backgrounds, separators, borders) uses only neutrals and the single accent.
   
   State hues deliberately avoid a red↔green pair (the classic failure mode of CVD viewers):
   success uses the Okabe-Ito BluishGreen `#009E73`, failure uses the Okabe-Ito Vermillion
   `#D55E00`, idle uses a mid grey `#7D8188`; together these form a colour-blind-safe palette that also
   survives monochrome printing.

4. **Readable type plus density settings.** Body sizes track the three `Density` modes (`Compact`
   timeline / curves, `Normal` default, `Spacious` review panes); the smallest allowed point size is
   enforced so nothing can become illegible when the user lowers the density slider.

5. **Contrast verified.** Each text-on-surface pairing was computed with the WCAG 2 sRGB relative
   luminance formulas and is asserted by `tests/app/theme_test.cpp`:
   normal text >= 4.5:1 (AA), large text and meaningful non-text marks >= 3:1.

## Surface and text tokens

| Token              | Hex      | Role                                                       |
|--------------------|----------|------------------------------------------------------------|
| `kBackground`      | `#16181C` App window background                              |
| `kSurface`         | `#1F212A` Panels and central workspace                      |
| `kSurfaceAlt`      | `#262933` Alternating rows / secondary panels               |
| `kBorder`          | `#787C86` Hairline separators and focus rings               |
| `kTextPrimary`     | `#EAECEF` Main labels, titles                               |
| `kTextSecondary`   | `#ADB0B7` Sub-labels, captions that are read frequently    |
| `kTextMuted`       | `#999DA5` Hints, disabled text, placeholder tone           |
| `kAccent`          | `#6F86AE` The one restrained accent (selection only)       |

## Tracker state and error severity colours (colour-blind-safe)

| State        | Hex      | Meaning                                                   |
|--------------|----------|-----------------------------------------------------------|
| `Idle`       | `#7D8188` No tracking on this range                       |
| `Tracked`    | `#009E73` Residual inside tolerance -> success            |
| `Warning`    | `#C2A35A` Marginal residual quality -> inspect first      |
| `Failed`     | `#D55E00` Hard error -> surfaced as error severity        |

Note: `Tracked` reuses the Okabe-Ito BluishGreen and `Failed` the Okabe-Ito Vermillion; both sit far apart
in the blue-orange hue axis so they remain distinguishable under deuteranopia, protanopia and tritanopia.
The idle grey is neutral by design and therefore readable by every type of colour-vision deficiency.

## Density steps

| Mode       | Outer margin (px) | Gap (px) | Body pt | Title pt | Min readable pt |
|------------|-------------------|----------|---------|----------|-----------------|
| Compact    | 4                 | 4        | 11      | 20       | 8               |
| Normal     | 8                 | 6        | 13      | 16       | 9               |
| Spacious   | 12                | 10       | 15      | 14       | 10              |
