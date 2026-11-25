# ADR 0002: Solver backend and GPU backend

Status: **Partially accepted.** Solver part accepted (2026-11-10, evidence: spike 02D). GPU part
pending spike 02C.

## Part 1 - Solver: Ceres now, add a banded backend only if measurements demand it

### Context
The proposal asks whether to use Ceres (Apache-2.0, verified) or write a purpose-built sparse
Levenberg-Marquardt with Schur complement, because lens-in-the-loop, spline paths, parameter masking
and covariance extraction are central. Spike 02D (a throwaway prototype, since removed) measured the
S01 Ceres-based solver on lateral-dolly scenes up to 1000 frames x 1000 tracks (212k observations).

### Evidence
* Correctness and features are fine: robust losses, fixed / prior / free parameters, gauge, covariance
  validated by Monte Carlo, bit-for-bit reproducible with one thread.
* Two defects were found and fixed *in our code*, not in Ceres: a poorly conditioned scale gauge
  (30 iterations -> 9) and a linear-solver choice that ignored problem structure (now automatic).
* Remaining cost at 1000 frames is about 15 s per iteration, dominated by a dense 6000 x 6000
  Cholesky in Eigen without BLAS, plus autodiff Jacobians. Memory grows quadratically with frames
  in the dense path (1.2 GB at 2000 frames).

### Decision
1. **Keep Ceres** as the optimiser for sprints S01-S07. Nothing measured requires abandoning it.
2. Treat the reduced-camera-system solve as a replaceable **linear-solver backend**, not as a reason
   to rewrite the optimiser. In order, and re-measuring after each step:
   a. enable Ceres' `lapack` feature (OpenBLAS, BSD-3) for the dense Schur path;
   b. write analytic Jacobians for the reprojection residual (and every lens model, as already
      required by the S03 interface);
   c. only if a 2000-frame solve still exceeds one minute: a bespoke block-banded Cholesky for the
      reduced system (tracks are windowed, so the system is banded), selectable via
      `SolverOptions::linear_solver`.
3. Covariance for long shots is computed by Schur-marginalising the camera block, implemented in
   `covariance.cpp` when the 100-frame Ceres path becomes the limit (chunk 13F).

### Outcome (13F, measured; details in docs/perf/solver_scale.md)
* Step 2c was not needed: Ceres' sparse Schur solves a banded 2,000-frame shot in 25 s once it is
  chosen. The choice rule was wrong (dense above 0.25 coupling, which sent a banded 1,000-frame shot
  to the dense solver, 11 times slower); it is now dense above 0.6, measured.
* Covariance by Schur marginalisation of the points replaces the dense SVD: 526 s to 4.8 s at 300
  frames, 77 s at 2,000 frames on 8 threads, equal to the Ceres result to 1e-6.
* Steps 2a (BLAS) and 2b (analytic Jacobians) were not done; the budget is met without them.

### Triggers to reopen
* A required feature cannot be expressed as a Ceres cost function or manifold.
* Step 2c is reached and the banded backend would need most of the optimiser around it anyway.
* A Ceres licence or maintenance change.

### Consequences
Faster route to correctness now; accepts a heavier solver binary and uses autodiff until step 2b.

## Part 2 - GPU backend

Pending spike 02C (a throwaway prototype, since removed). The proposal's recommendation (Vulkan compute behind a thin
abstraction, CPU reference for every kernel) stands until evidence says otherwise.
