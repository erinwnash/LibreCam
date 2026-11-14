# ADR 0003: Photometric refinement does not graduate

Status: **Accepted (2026-11-14): no-go for the default pipeline.** The prototype stays in the core
library, unintegrated, and is revisited only with evidence from real footage.

## Context
`librecam/photometric.hpp` refines the poses of a feature solve from the pixels around each 3D point
(chunk 13C, `docs/perf/photometric.md`). 13C asked that it improve the gated metrics by a stated margin
or be removed. 13D asks for the decision, tied to thresholds written before the experiment.

## Thresholds (written before the first run, in `tools/bench/photometric_eval.py`)
Graduate only if, over four rendered plates with known camera truth (clean, clean with lens
distortion, noisy, noisy with lens distortion):
1. in at least 3 of the 4, camera-path error falls by 20 % or more **and** orientation error falls by
   20 % or more; and
2. in none does either error rise by more than 10 %.

## Experiment
`python tools/bench/photometric_eval.py` (Release build). Each plate is rendered by
`tools/synth/render_plate.py`, solved by `librecam run`, refined by the hidden test
`[.photometric_eval]` (`tests/core/photometric_eval_test.cpp`: reference frame 0, patch radius 2, Huber
loss, exposure terms on, lens through its model), and both are scored against truth after aligning to
it. 16 frames, 320 x 240.

| Case | Path error before | after | Orientation max before | after |
|---|---|---|---|---|
| clean | 3.03 % | 2.99 % | 0.454 deg | 0.397 deg |
| clean + lens | 0.133 % | 0.298 % | 0.068 deg | 0.128 deg |
| noisy | not defined (the feature solve itself collapsed the path) | 23.7 % | 3.07 deg | 2.92 deg |
| noisy + lens | 0.758 % | 0.801 % | 0.056 deg | 0.078 deg |

Cases improving both errors by 20 %: **0 of 4** (needed 3). Cases made more than 10 % worse: **2**
(the two with a lens). The first run, `build/photometric-eval/result.json`, is reproducible; the rendering
uses a fixed seed.

## Decision
**No-go.** It does not improve the feature solve on this corpus and it makes the best solves (those
with a fitted lens, already at 0.1 % path error) worse. It is not added to the pipeline, the window or the
CLI.

## Why, and what would change it
* The feature solve on these plates is already accurate to well under the tracking noise; a direct
  method has little left to add, and its prototype limits cost accuracy: points and intrinsics are held
  fixed (so any error in them is pushed into the poses), the patch does not warp, and an image-gradient
  cost is noisy on a high-frequency synthetic texture.
* The corpus is rendered plates with a procedural texture, not real footage. A decision on real
  shots may differ, especially on low-texture, low-parallax or planar shots where tracked points are
  few. That needs rendered or real plates with truth for the hard cases (`tools/synth/corpus_hard.json`
  has tracks, not images).
* Reopen if: such plates exist and a refined solve beats the gate above on them; and the prototype
  gains point refinement and a per-patch warp (the work orders `13C` limits list).

## Consequences
`photometric.cpp` and its tests stay (they pass and document the method); nothing calls them outside the
evaluation harness. The S13 gate keeps its photometric suite to guard the prototype.
