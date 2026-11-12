// Reference still frames (chunk 07F): photographs from other cameras that share points with the
// shot. Each still brings its own pose and its own intrinsics, so a different body and lens is
// fine. They constrain structure, which makes them the way to get depth for a nodal sequence.

#pragma once

#include <string>
#include <vector>

#include "librecam/problem.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/solver.hpp"

namespace librecam {

struct ReferenceStill {
  int frame = 0;          ///< Id of the still; must not collide with a frame of the shot.
  Intrinsics intrinsics;  ///< Its own camera, a guess is fine.
  std::vector<std::pair<int, Vec2>> observations;  ///< (track id, pixel) of the shared points.
};

/// Whether the stills share enough points with the solved structure. Each still needs about six
/// (the minimum to place a camera robustly); with none given the message says so.
struct ReferenceDataCheck {
  bool ok = false;
  std::string message;  ///< Plain language; names the still that falls short.
};

inline constexpr int kMinSharedPointsPerStill = 6;

[[nodiscard]] ReferenceDataCheck check_reference_data(const SolveProblem& problem,
                                                      const std::vector<ReferenceStill>& stills);

struct ReferenceSolveOptions {
  SolverOptions solver;
  /// Hold the sequence cameras' translations at their values (zero for a nodal sequence), so the
  /// stills alone give the points their depth.
  bool hold_sequence_translation = false;
  /// Solve each still's own intrinsics. Turn off when they are known: a nodal shot plus two
  /// stills with free intrinsics leaves depth ambiguous.
  bool refine_still_intrinsics = true;
};

/// Add the stills to the problem and solve: first the stills' own poses and intrinsics against the
/// fixed shot, then everything together. Returns the solution with the stills as extra cameras
/// (their frame ids appended after the shot's).
[[nodiscard]] Result<SolveOutput> solve_with_reference_stills(
    const SolveProblem& problem, const std::vector<ReferenceStill>& stills,
    const ReferenceSolveOptions& options);

}  // namespace librecam
