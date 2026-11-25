# Solver scale

Measured with a throwaway prototype, since removed (Release, 8 threads, synthetic lateral dolly,
0.5 px noise, Cauchy loss, intrinsics fixed, 30 iteration cap). Build:
`cmake --preset linux-release -DLIBRECAM_BUILD_SPIKES=ON && cmake --build build/linux-release --target solver_scale_bench`.
Arguments are `frames points threads step_mm`; `BENCH_SOLVER=dense|sparse|auto`, `BENCH_VERBOSE=1`
prints the linear solver and the coupling density, `BENCH_COVARIANCE=1` times the covariance.

## Dense or sparse Schur
Which camera pairs share a point decides. Coupling density is the fraction of camera pairs that do.
Seconds for the solve, same machine, nothing else running except where noted:

| Cameras | Density | Dense | Sparse | Faster |
|---|---|---|---|---|
| 300 | 1.00 | 7.9 | 32.7 | dense, 4x |
| 300 | 0.74 | 5.8 | 5.0 | equal |
| 600 | 0.44 | 33.4 | 31.0 | equal |
| 1000 | 0.27 | 98.3 | 8.7 | sparse, 11x |

(The 600 and 1000 rows ran while other work used the machine; the ratios are the finding, not the
absolute seconds.) The rule was "dense above 0.25". It sent a banded 1000-frame shot to the dense
solver, 11 times slower. It is now **dense above 0.6**: below that the sparse solver is equal or
better, above it the dense one is up to 4 times better. Small systems (up to 250 cameras) stay dense.

## The 2,000-frame budget
ADR 0002 sets one minute for a 2,000-frame solve. Banded, 2,000 frames, 2,000 tracks, 229,184
observations, sparse Schur: **25.5 s** and 16 iterations, RMS 0.490 px. The bespoke banded Cholesky of
the ADR's step 2c is not needed: Ceres' sparse Schur does the job once it is chosen. Analytic
Jacobians (step 2b) and BLAS (step 2a) were not tried because the budget is met without them.

## Covariance at scale
Ceres' covariance takes a dense SVD of the whole Jacobian: 526 s for 300 frames. It is replaced by
Schur marginalisation of the points (`covariance.cpp`): the point blocks are 3 x 3 and independent, so
the cameras, intrinsics and lens are eliminated against them, and a sparse Cholesky of the (banded)
reduced system gives the intrinsics and lens blocks and each point's block by a few solves. It equals
the Ceres result to 1e-6 relative on intrinsics and points (`[marginal]` test, which also checks the
fast path ran), and falls back to the Ceres path when a point is held, a term couples points together,
or the reduced system is not safely positive definite.

| Frames | Ceres (dense SVD) | Marginalised |
|---|---|---|
| 300 | 526 s | 4.8 s |
| 1000 | not run (cubic) | 38.8 s |
| 2000 | not run (cubic) | 246 s on one thread, **77 s on 8 threads** |

The per-point solves are independent and run on `SolverOptions::num_threads` threads; the result does
not depend on the split (tested). Camera pose covariance is not computed by either path.

## Accuracy
No accuracy regression: the sparse and dense solvers agree on the solution (`solver_perf` test,
points within 1e-5, RMS to 1e-6 relative), and the S01 and S07 corpora run through the same solve. The
covariance change affects no solve.

## Slow test
`solver_perf: a 2,000-frame banded solve and its covariance stay inside the budget` is tagged `[slow]`
(Release only; `ctest --preset linux-slow`). Register its last run in `docs/finalTests.md`.
