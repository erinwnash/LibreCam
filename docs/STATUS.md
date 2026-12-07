# Status

Updated 2026-12-08.

**0.0.3 alpha** (Windows portable zip; 0.0.1 also shipped as a Linux AppImage). New in 0.0.3: the thorough distortion adjustment, the anamorphic lens with terms that change around the image, Brown-Conrady with a third radial term. Tracking, solving, lens distortion, world setup and
export work end to end. Known problems: `docs/known-issues.md`. Next: `docs/future-roadmap.md`.

| Area | State |
|---|---|
| Pinhole solver, robust loss, covariance | Done; the synthetic solver gate passes 36/36 shots. |
| Lens library (radial, fisheye, anamorphic, tilt) | Done; the lens-recovery gate runs all 144 shots but fails on uncertainty calibration for division and equisolid lenses. |
| Tracking (manual, auto, re-acquire) | Done. |
| Desktop GUI | Done for the alpha; the scripted UI walkthroughs cannot run yet (no driver mode). |
| Export (USD, Alembic, Nuke, Maya, Blender, Houdini, STMaps, OFX plugin) | Done; the DCC scripts are not yet checked inside those applications. |
| Problem reports | Done (Help > Report a Problem, `librecam-report`). |
| Depth passes | Steps 1 to 6 built, opt-in (`docs/future/depth-passes.md`). |
| FRM branch (2026-12-08) | Coded, not built: hard-surface rigid and planar tracking, moving-object export, live connection and MCP, pipeline settings, COLMAP, PLY, ML landmark plugins (head tracking), camera table import, transform manipulator. See the roadmap's "Built on the FRM branch". |
| Platforms | Linux first. Windows builds and runs; unit tests not yet run on the release build. macOS not built. |

## Verification
```
cmake --preset linux-release && cmake --build --preset linux-release && ctest --preset linux-release
python tools/gate/run_release_gate.py
python -I -m pytest tools/synth tools/gate tools/hygiene
```
Slow and platform-specific checks are registered in `docs/finalTests.md`.

## Findings worth keeping
- With intrinsics free, long near-parallel dolly paths drift along a focal-length/depth ambiguity: reprojection error
  stays flat while point error grows. With the lens known the same shot solves to about 1 mm.
- Point RMSE is dominated by a few weakly constrained points, so gates cap the median point error instead.
- Use Release builds for gates; Debug solver tests are slow.
