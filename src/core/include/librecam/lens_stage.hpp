#pragma once

#include <filesystem>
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
  std::vector<std::string> notes;  ///< Why a fitted lens was not used, when it was not.
};

/// Fit lens distortion from the tracks of a solved project: try no lens, k1, and k1+k2 by the
/// information criterion and keep the simplest that explains the tracks. A fitted lens is stored on
/// the project as an estimate. The principal point stays where the project has it. A project whose
/// lens is marked known is returned unchanged.
[[nodiscard]] Result<LensStageResult> calibrate_lens(const Project& solved,
                                                     const LensStageOptions& options = {});

struct ProfileRefineOptions {
  SolverOptions solver;
  /// A profile parameter may move by this fraction of its own size, or by `absolute_sigma`,
  /// whichever is larger, before the prior pushes back. A lens re-mounted since the grid was shot
  /// is rotated and decentred a little: radial terms hardly change, tangential ones do.
  double relative_sigma = 1.0;
  double absolute_sigma = 0.05;
  /// What counts as "the shot agrees with the profile": a move of this fraction of the parameter or
  /// this much absolute is one unit of `deviation_sigma`. Tighter than the prior on purpose: the
  /// prior must let the shot correct a stale profile; this decides whether to say it was stale.
  double agree_relative = 0.1;
  double agree_absolute = 0.002;
  /// How well the calibration itself pinned each parameter (standard deviations, model order),
  /// from the profile's covariance; empty when it had none. A parameter the grid could not tell
  /// (a higher radial term when the board never reached the corners) is allowed to move by this
  /// much without calling the profile stale: `agree_sigmas` of them count as one unit of
  /// `deviation_sigma`, and the prior is never tighter than it.
  std::vector<double> profile_sigma;
  double agree_sigmas = 2.0;
  double pixel_aspect_sigma = 0.01;
};

struct ProfileRefineResult {
  Project project;               ///< Input with the refined lens (source kSolved) and solve.
  double rms_px = 0.0;           ///< Reprojection RMS with the profile allowed to adjust.
  double rms_px_as_given = 0.0;  ///< Same, with every lens parameter held at the profile value.
  /// Largest move of any lens parameter from the profile, in units of its allowed sigma. Under 1
  /// the shot agrees with the profile; well over 1 the profile is stale for this shot.
  double deviation_sigma = 0.0;
  std::vector<double> deviations;  ///< Per parameter, same unit, in model order.
};

/// Solve with a measured lens profile as a starting point and soft prior, not as truth. The
/// profile's parameters are free to adjust within `ProfileRefineOptions`; the result says how far
/// the shot pulled them. The stored lens is flagged solved, never known.
[[nodiscard]] Result<ProfileRefineResult> refine_lens_from_profile(
    const Project& solved, const ProjectLens& profile, const ProfileRefineOptions& options = {});

/// A measured lens from a file: a calibration profile or a bare lens profile. The result is marked
/// given; `refine_lens_from_profile` decides how far to trust it for a particular shot.
[[nodiscard]] Result<ProjectLens> load_lens_profile_file(const std::filesystem::path& path);

/// A measured lens and how well each of its parameters was determined.
struct LoadedLensProfile {
  ProjectLens lens;
  std::vector<double> sigma;  ///< Per parameter, model order; empty when the file has no covariance.
};
[[nodiscard]] Result<LoadedLensProfile> load_lens_profile_with_sigma(const std::filesystem::path& path);

}  // namespace librecam
