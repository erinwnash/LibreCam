# Final tests (deferred)

Checks too slow or too platform-specific for every change. They are excluded from the default `ctest` presets, so
**nothing runs them automatically**. Add a row whenever something is deferred; run the list at the end of a milestone,
on Windows as well as Linux, and before a release (`tools/gate/run_release_gate.py` reads this table).

## How to run the slow set
```
cmake --preset linux-release && cmake --build --preset linux-release
ctest --preset linux-slow          # Windows: windows-release build, then ctest --preset windows-slow
```
Deferred tests are tagged `[slow]` (CTest label `slow`). Never run them in Debug. Tag only what takes over about a
minute in Debug, and try to make it cheaper first.

## Register

| Item | Where | Why deferred | Run with | Last run |
|---|---|---|---|---|
| `lens_tilt: composed models pass the conformance suite` | `tests/core/lens_tilt_test.cpp` | Finite-difference Jacobian and round-trip sweeps over every family and stage; 50 min in Debug | `ctest --preset linux-slow` | 2026-11-10, linux-release: PASS (48 s with the next row) |
| `lens_tilt: composition nests` | `tests/core/lens_tilt_test.cpp` | The same sweep on nested composition | `ctest --preset linux-slow` | 2026-11-10, linux-release: PASS |
| Windows build + full default suite | all | Day-to-day work is on Linux | `ctest --preset windows-release` | 2026-11-15, windows-release: 896/901 (5 failures, not investigated) |
| Windows slow set | as above | As above | `ctest --preset windows-slow` | never |
| clang-tidy full sweep (style, modernize, naming) | whole tree (`docs/coding-standards.md`) | Style findings are cheap to batch; `bugprone` gates every build | `run-clang-tidy -p build/linux-debug -quiet '.*/(src\|tests)/.*\.cpp$'` | 2026-11-10: 145 findings, 0 bugprone |
| Focal initialisation on the solver corpus (within 10 % on 90 % of confident shots) | `tests/core/focal_init_test.cpp`, hidden tag `[focal_init_corpus]` | Needs the generated corpus (`python tools/synth/synth_v1.py --corpus tools/synth/corpus_v1.json --out-root <dir>`) | `LIBRECAM_CORPUS_V1=<dir> librecam_tests "[focal_init_corpus]"` | 2026-11-11, linux-debug: PASS (18 confident shots, all within 10 %, worst 2.3 %) |
| `solver_perf: a 2,000-frame banded solve and its covariance stay inside the budget` | `tests/core/solver_perf_test.cpp` | Release only (8 threads: solve 25 s, covariance 77 s) | `ctest --preset linux-slow` | 2026-11-14, linux-release: PASS (1 m 43 s) |
| Export gate: exporters re-read by independent readers | `tools/gate/run_s15_gate.py` | `pip install usd-core` for the USD row, else SKIPPED | `python tools/gate/run_s15_gate.py` | 2026-11-24, linux-release: PASS (83 tests, 4 readers agree; 5 SKIPPED, applications not installed) |
| Distortion-adjust gate: the thorough adjustment against the standard one | `tools/gate/run_distortion_adjust_gate.py` | Release build; minutes per shot for the thorough runs | `python tools/gate/run_distortion_adjust_gate.py` (and `--focal-known`) | 2026-11-27, windows-release: PASS. Median field error, standard / thorough: focal free, Brown-Conrady 8.23 / 0.18 px, anamorphic 2.76 / 0.30 px; focal known, 1.62 / 0.04 px and 1.72 / 0.04 px. Thorough took 5 to 8 times as long (64 to 202 s a shot, 60 frames x 200 tracks) |
| Real shot: solve, thorough distortion, refine with coplanar groups | `tests/app/real_shot_test.cpp`, hidden tag `[.realshot]` | Needs a tracked project of your own (never in the repository) | `LIBRECAM_REAL_SHOT=<project.json> librecam_tests "[.realshot]"` | 2026-11-27, windows-release, a 223-frame shot with 8 coplanar groups: PASS (tracks 0.106 / 0.110 / 0.110 px, camera moved under 0.05 % of the path, lens never folds) |
| Lens-recovery gate on the full corpus | `tools/gate/run_s03_gate.py` | Release build, whole corpus | `python tools/gate/run_s03_gate.py` | 2026-11-24, linux-release: **FAIL** on uncertainty calibration (144/144 shots run; see `docs/cleanup/CLEANUP.md`) |

Other gates, 2026-11-24, linux-release: S00, S01 (36/36), S04, S05, S07 (100 %), S10 (static), S11 and S13 pass. The
S09 walkthrough cannot run (no GUI driver mode). The GPU and OFX gates were not run.

Record a result by editing the "Last run" cell: date, platform, commit, PASS or FAIL.
