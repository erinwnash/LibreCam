# Desktop UI walkthrough: workspaces

A headless run that opens each workspace offscreen and saves a screenshot for a person to review.

## Running
```
python tools/gate/run_s08_gate.py      # screenshots in out/gate/s08/
```

## What to check in each screenshot
- **Tracking workspace**: plate view, timeline and tracker list present; calm low-chroma background
  (`Theme::kBackground`), panel surfaces and hairline borders from `Theme`.
- **Camera workspace**: solve results and camera parameters; guessed values show the amber `[estimated]` badge
  (`Theme::kStateWarning`).
- **Lens workspace**: lens model, parameters with their origin, the distortion grid overlay.
- **Every screenshot**: no clipped text, no overlapping panels, keyboard focus visible, colours from `Theme` only
  (`docs/ui/design-language.md`).
