# SfM strategies: incremental versus global

Measured with `librecam_tests "[bench]"` (a debug build, one thread, i7-2600K) on synthetic handheld
shots of 140 points and 0.25 px noise (`global_sfm_test.cpp`, `long_shot`). Both strategies finish
with the same triangulation and bundle adjustment; they differ in how the cameras are first placed.

| Frames | Incremental | Global | Speed-up | Rotation error (both) | Median point error (both) |
|---|---|---|---|---|---|
| 30 | 22.6 s | 11.0 s | 2.1x | 0.0088 deg | 0.0013 |
| 60 | 104.6 s | 32.6 s | 3.2x | 0.0063 deg | 0.0008 |
| 90 | 262.2 s | 52.5 s | 5.0x | 0.0065 deg | 0.0007 |

Accuracy is identical to the digits shown; the incremental cost grows roughly with the cube of the
frame count (it bundle adjusts every few registrations), the global one far more slowly.

## Choice

`solve_shot` with `SolveStrategy::kAuto` uses the global strategy from **30 frames** and the
incremental one below, and falls back to incremental when the global averaging cannot build a pair
graph (a weak shot). `kIncremental` and `kGlobal` override the choice. The incremental strategy
stays the default for short shots because it needs no pair graph and copes with sparse connections.

The global strategy tries frame pairs at strides 1, 2, 3, 5, 8, 13 and 21. Odd strides beyond 1
matter: with only even strides after stride 1, a shot whose neighbouring frames have too little
parallax for a two-view fit leaves every odd frame isolated (found by this benchmark).

## Not measured

Real plates, shots with heavy track turnover, and shots under a thousand frames. The hard-shot
corpus (`tools/synth/corpus_hard.json`) exercises both strategies through the pipeline.
