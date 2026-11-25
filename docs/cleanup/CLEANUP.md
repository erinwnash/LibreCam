# End-to-end gaps found on a real shot (2026-11-24)

A real project (223 frames, 2K, 24 mm lens, 115 trackers) was run end to end headlessly: load, reopen the footage,
measure the kept solve, solve fresh, refine, export. The harness is the hidden test
`tests/app/headless_solve_test.cpp`:

    LIBRECAM_HEADLESS_PROJECT=<copy of project.json> LIBRECAM_HEADLESS_OUT=<scratch folder> \
      build/<preset>/tests/librecam_tests "[headless_solve]"

It reads the project and writes only into the output folder. Run it on a copy.

## What it showed
- **Tracking and solve were sound**: 16,606 observations, median reprojection error 0.146 px, RMS 0.144 px with the
  focal length held at the known value and k1 fitted from the tracks. Refine brought it to 0.139 px.
- **A save had lost its tracking**: 108 of 115 trackers were cut back to their start key. Fixed; rotating backups are
  also kept before every save and autosave.
- **Exports came out on their side, then upside down**: the chosen up was far from +Z and against the camera. Fixed
  (QC > Up > Up from the cameras; exports are right way up; the report warns about up).

The other fixes from this pass (search box, staged re-acquire, single-frame spikes, colour space from the plate,
frame rate, the global-or-incremental solve choice) each have a test that failed before and passes after.

## Found, not fixed
- **The scripted UI walkthrough gate has never run**: the GUI has no driver mode for it.
- **The lens-recovery gate fails on uncertainty calibration**: division lenses are slightly over-confident, equisolid
  fisheyes over-cautious, and one equidistant fisheye shot does not converge.

## Worth knowing
- The solve flags doubtful tracks but never removes them; a person decides.
- A short synthetic shot has low error whatever the solve does. Run the real-shot harness on new shots before trusting a
  workflow change.
- On Linux the OFX plugin needs `libstdc++-static` to link. Two timing tests can fail on a busy machine.
