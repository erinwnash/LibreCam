# Likely failures

A watch-list kept while a batch of changes is made without building in between. If the next build or test run fails,
look here first. Remove an entry once a build has checked it.

## Open

- **Lost sample before the footage starts**: seen once, no reproduction recorded.
- **Wizard database-step test** failed once under `ctest -j8` and passed alone (a shared temporary folder; each test
  process now gets its own, so it should be gone).
- **Depth-pass alignment thresholds** (`src/core/depth_align.cpp`) are estimated, not measured on real plates.
- **Nuke exports** have golden-file tests but have not been compared with a scene saved by Nuke.

Earlier batches (UI work, constraints, the export panel, output safety, depth steps 1 to 6) have been built and
tested since and are removed.
