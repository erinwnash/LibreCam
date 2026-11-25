# Contributing to LibreCam

LibreCam is an open-source match-move tracker. Design: `docs/design.md`. Terms: `CONTEXT.md`. Building:
`docs/dev/building.md`. Testing: `docs/dev/testing.md`.

## Rules
- **Test first.** Every solver, lens or tracker change is checked against the synthetic validation harness.
- **Accuracy is measured, never asserted.** A change that regresses a gated metric does not merge.
- **CPU first.** Every GPU kernel has a CPU twin and a comparison test.
- **C++20 core with no UI dependencies.** Everything the GUI does is scriptable from Python.
- **Deterministic given a seed.** No global mutable state; thread-safe by default.
- **Guesses are labelled.** Any guessed value (sensor size, lens model, prior) is carried as `estimated` and shown as
  such.
- **Third-party code and data:** use existing open-source work where it fits, check each licence and record it in
  `THIRD_PARTY_NOTICES.md`. Bundle only MIT, BSD, Apache-2.0, ISC, Zlib, CC0 or OFL. LGPL and MPL need a recorded
  decision. No GPL, AGPL or non-commercial terms.
- **Own work only.** Commercial trackers may inform workflow ideas, never text, parameterisations, file formats or code.
- **Portable.** Windows and Linux must both build and pass unit tests. No symlinks, CRLF-safe, argv spawning only.
- **Never overwrite production data.** Every file the software writes goes through `librecam/output_guard.hpp`:
  inputs of an open sequence are never written, an existing file is replaced only if LibreCam made it and it is
  unchanged, links and folders are never targets. No raw `ofstream`, `fopen`, `ImageOutput`,
  `filesystem::rename/remove` or `QFile::remove` outside `output_guard.cpp` (an audit test enforces it). See
  `docs/security/output-safety.md`.
- **Small commits**, each with its tests.

## Reporting problems
See the README: open an issue and attach the file from **Help > Report a Problem...**.
