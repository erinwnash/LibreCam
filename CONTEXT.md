# Domain language

Terms used in code, docs, logs and the UI. Use these words and no synonyms.

## Process
- **Gate** - a script under `tools/gate/` that must pass before a milestone is done; S00 to S15 number the milestones.

## Tracking and solving
- **Plate** - the source image sequence. Movie files are tabled to a later version (`docs/future/movie-decoding.md`).
- **Tracker** - a 2D feature followed across frames; has a **pattern** and a **search area**.
- **Track** - the 2D positions a tracker produced. **Autotrack** - tracker created automatically.
- **Point** - the 3D position a solved tracker maps to. **Point group** - points tied to one rigid
  camera or object motion (camera point group, object point group).
- **Solve** - bundle adjustment producing camera path, points and lens parameters.
- **Deviation** - 2D distance between a tracker and the reprojection of its solved point.
- **Residual** - the same quantity as the optimiser sees it (per observation).
- **Filmback** - physical sensor area used to convert between pixels and millimetres.
- **Lens model** - parametric mapping behind one interface (project, unproject, Jacobians).
- **Prior** - a parameter value with covariance entering the solve as a soft constraint.
- **Provenance** - where a parameter value came from (measured, community, family, generic, solved).
- **Estimated** - a value the tool guessed because the user supplied none. Always flagged.
- **Profile** - a named effort level (fast, standard, thorough) for tracking or solving, with its
  algorithm choices; stored in the project.
- **Surface** - an optional geometric constraint (plane, sphere, cylinder, mesh) added to a point solve.
- **Gate (range)** - a disabled keyframe range on a tracker. Proposed from error, applied by the user;
  not to be confused with a validation or sprint gate.
- **STMap** - float EXR mapping output pixels to source UV, used for (un)distortion in compositing.

## Validation
- **Truth** - exact ground-truth data for a synthetic or calibrated shot.
- **Corpus** - a fixed set of shots plus truth. **Gate** (validation) - corpus subset CI must pass.

## UI
- **Pane** - a rectangular region of the window. **Panel** - the content type a pane hosts.
- **Workspace** - a saved arrangement of panes. **Overlay** - a toggleable drawing layer in a viewer.
