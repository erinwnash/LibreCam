// How well a shot really measures its focal length.
//
// The usual covariance (covariance.hpp) is the curvature of the fit at the solution. On a shot with little parallax, or
// a camera that moves without turning, the fit is flat along a long valley, and noise makes the curvature there look
// real: the claimed uncertainty can be fifty times too small. This holds the focal length at other values, solves
// everything else again, and reports every focal length the tracks cannot tell from the best one (a profile of the
// fit). A shot that does not measure it comes back unbounded.

#pragma once

#include "librecam/result.hpp"
#include "librecam/solver.hpp"

namespace librecam {

struct FocalConfidenceOptions {
  /// How much worse (twice the cost, over the noise variance) a focal length may fit and still be inside: 3.84 is 95 %.
  double threshold = 3.84;
  double range = 4.0;  ///< Focal lengths tried from focal / range to focal * range.
  /// A sample of the shot is enough, and keeps the solves quick; with fewer data the interval is a little wider.
  int max_points = 150;
  int max_frames = 30;
  int iterations = 40;
};

struct FocalConfidence {
  double focal_px = 0.0;  ///< The solved focal length (fx).
  double low_px = 0.0;
  double high_px = 0.0;
  bool bounded_low = true;  ///< False: still not ruled out at focal / range.
  bool bounded_high = true;
  int solves = 0;
  /// The interval's half width as a share of the focal length (the larger side).
  [[nodiscard]] double relative_half_width() const;
  /// True when the tracks pin it to within a few per cent.
  [[nodiscard]] bool measured() const {
    return bounded_low && bounded_high && relative_half_width() < 0.05;
  }
};

/// `solved` is a converged solve with the focal length free; an error when it was held.
[[nodiscard]] Result<FocalConfidence> focal_confidence(const SolveOutput& solved, const SolverOptions& options,
                                                       const FocalConfidenceOptions& confidence = {});

}  // namespace librecam
