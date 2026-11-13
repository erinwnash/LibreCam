#pragma once

#include <string>
#include <vector>

#include "librecam/model_select.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/solver.hpp"

namespace librecam {

struct LensStageOptions {
  SolverOptions solver;
  ModelSelectOptions select;  ///< BIC by default: a lens term must earn its place.
  /// A lens is stored only when it beats "no lens" by at least this much on the criterion (BIC
  /// units; 10 is the usual line for very strong evidence). A marginal win is usually tracking noise
  /// traded against the focal length, which would bend a good solve.
  double min_criterion_gain = 10.0;
  double pixel_aspect_sigma = 0.01;  ///< Square pixels are assumed softly while the lens is fitted.
};

struct LensStageResult {
  Project project;            ///< The input, or the input with the fitted lens and refined solve.
  bool applied = false;       ///< A lens was found and stored; false when none paid for itself.
  double rms_px = 0.0;        ///< Reprojection RMS of the stored solve; 0 when nothing was applied.
  std::string chosen;         ///< Candidate name: "pinhole", "radial1" or "radial2".
  std::vector<CandidateScore> scores;
};

/// Fit lens distortion from the tracks of a solved project: try no lens, k1, and k1+k2 by the
/// information criterion and keep the simplest that explains the tracks. A fitted lens is stored on
/// the project as an estimate. The principal point stays where the project has it. A project whose
/// lens is marked known is returned unchanged.
[[nodiscard]] Result<LensStageResult> calibrate_lens(const Project& solved,
                                                     const LensStageOptions& options = {});

}  // namespace librecam
