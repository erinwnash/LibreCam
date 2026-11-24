# Local probes

A probe is a check that needs the plate's pixels. It runs on the user's machine against their own project, and only
its results go into a problem report: numbers, never pixels. It is how a problem that cannot be replayed without the
plates (a tracker that jumps) can still be looked at by someone who does not have them.

Run one from the window (**Help > Report a Problem...**, "Also track those frames again with other settings") or
from the command line:

    librecam-report probe project.json -o probe.json        # results only, to read first
    librecam-report make project.json -o problem.lcreport --probe-results probe.json
    librecam-report make project.json -o problem.lcreport --probe   # both in one go

## retrack (version 1)

At up to 60 flagged frames (most telling first) the step onto the frame is tracked again (`step_tracker`, the same
code the Track buttons use) with each variant:

| Variant | What changes |
|---|---|
| `default` | nothing: today's settings |
| `exhaustive_scan` | the whole search box is scanned, no early stop near the prediction |
| `translation_only` | no affine refinement |
| `pattern_x1.5`, `pattern_x0.75` | a larger or smaller pattern |
| `search_x1.8` | a larger search box |
| `follow_motion` | the search box may follow fast motion |

Per frame and variant it records `found`, `validated`, `score`, `disagreement_px` and `dx`, `dy` (where the variant
put the frame, relative to what the track holds). A variant that finds a spike frame and moves it by more than a pixel
would have tracked it differently; one that finds the frame after a stop would have carried the track on.

## Writing another probe

A probe is a function in `src/report/probes.cpp` taking the project and a `FrameSource`, returning a JSON object with
`probe` (its name), `version` and its results. Its results must be numbers, booleans and short codes about what the
check found, never image values: the report's final check refuses anything that looks like a path, but only review
keeps pixels out of a new probe, so add a test like the "no pixels" one in `tests/report/report_test.cpp` for it. Add it to the dialog and to `librecam-report`, and teach
`tools/report_ingest/ingest.py` to summarise it.
