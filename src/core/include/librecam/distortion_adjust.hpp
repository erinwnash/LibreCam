#pragma once

// Lens distortion from the tracks of the shot, with a rough lens as the start: the way a shot without a
// grid is calibrated. The distortion terms are unknowns of the same fit as the camera, and what the tracked
// 2D points disagree with the 3D points on is what tells the lens how to bend.
//
// Each lens parameter has one of three states (the same three the camera parameters have):
//   Fixed        held at the value given.
//   Fine adjust  roughly known: refined near the value given.
//   Unknown      searched for. A coarse scan over a range around the start comes first (every attempt is a
//                full camera fit with the lens held at the candidate, scored by the pixel deviation of the
//                tracks), then the best bracket is narrowed, then everything that is not fixed is adjusted
//                together.
// The focal length is held during the coarse scan (focal length and distortion trade against each other in
// a shot without much depth); the joint pass frees it only when it is not a given one.
//
// The same check runs on a lens from any source (this fit, a grid, drawn lines, a database record, typed):
// does the lens explain the tracks better than none does, where in the image, and is its map still
// increasing out to the corners.

#include <atomic>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/constraints.hpp"
#include "librecam/param_state.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/solver.hpp"

namespace librecam {

enum class DistortionLevel { kCoarse, kFine };

/// One try of the adjustment, in the order they were made.
struct DistortionAttempt {
  int number = 0;  ///< 1, 2, 3 ... across both levels.
  DistortionLevel level = DistortionLevel::kCoarse;
  std::vector<double> params;  ///< The lens parameters tried (model order).
  double rms_px = 0.0;         ///< Pixel deviation of the tracks; infinity when the attempt failed.
  double best_rms_px = 0.0;    ///< The best deviation so far.
};

struct DistortionAdjustOptions {
  std::string model = "brown_conrady";
  /// The rough start, one value per lens parameter (model order). Missing entries are the model's neutral
  /// value. Typical: 0 for a good film lens, 0.02 to 0.08 for a video camera, or a database record's value.
  std::vector<double> start;
  /// One state per lens parameter. Empty: the first radial term is Unknown, every other term is Fixed.
  std::vector<ParamPreset> states;
  /// The coarse scan covers the start plus and minus this much for the first Unknown term (half as much for
  /// each further one).
  double search_half_width = 0.4;
  int coarse_steps = 17;      ///< Candidates in the coarse scan of one term.
  int refine_attempts = 10;   ///< Attempts narrowing the best bracket.
  /// Solver settings; its cancel flag stops the adjustment, keeping the best attempt so far.
  SolverOptions solver;
  /// Called after every attempt (progress: "attempt, deviation, best").
  std::function<void(const DistortionAttempt&)> on_attempt;
  /// Points the user marked as lying on one plane: every camera fit of the adjustment pulls them onto it, as the
  /// solve and Refine do, so fitting the lens does not loosen the planes.
  std::vector<CoplanarConstraint> coplanar;
};

/// How the lens explains the tracks across the image.
struct DistortionBin {
  double radius_from = 0.0;  ///< As a fraction of the distance from the centre to a corner.
  double radius_to = 0.0;
  int count = 0;             ///< Observations in the ring.
  double rms_with_px = 0.0;     ///< Pixel deviation with the lens.
  double rms_without_px = 0.0;  ///< Pixel deviation with none.
};

enum class DistortionVerdict {
  kSupported,     ///< The tracks fit clearly better with the lens than without it.
  kNoEvidence,    ///< About the same: the tracks do not show this lens (or any) either way.
  kContradicted,  ///< The tracks fit worse with the lens: it does not belong to this shot.
};

struct DistortionCheck {
  double rms_with_px = 0.0;
  double rms_without_px = 0.0;
  double bic_gain = 0.0;  ///< Positive: the lens explains the tracks better, net of the terms it uses.
  int observations = 0;
  std::vector<DistortionBin> bins;
  double edge_share = 0.0;  ///< Share of the observations beyond 0.6 of the way to a corner.
  bool monotonic = true;    ///< The lens map keeps increasing out to the corners (no fold-back).
  DistortionVerdict verdict = DistortionVerdict::kNoEvidence;
  std::vector<std::string> notes;  ///< What to look at, in plain words.
};

struct DistortionAdjustResult {
  Project project;               ///< The input with the lens (an estimate) and the camera refitted to it.
  std::vector<double> params;    ///< The lens parameters chosen.
  double rms_px = 0.0;           ///< Deviation of the tracks with the lens chosen.
  double rms_pinhole_px = 0.0;   ///< Deviation with no lens, camera refitted.
  std::vector<DistortionAttempt> attempts;
  bool cancelled = false;        ///< Stopped by the caller; the best attempt so far is in the result.
  DistortionCheck check;
  std::vector<std::string> notes;
};

/// Adjusts the lens distortion of a solved project from its tracks. Fails when the project has no solved
/// points, or its lens is a given (measured) one, which an adjustment must not overwrite.
[[nodiscard]] Result<DistortionAdjustResult> adjust_distortion(const Project& solved,
                                                               const DistortionAdjustOptions& options = {});

/// The thorough adjustment (slow): the main terms scanned on the whole shot (every candidate solved until it settles,
/// the range widened while the best value lies on an end), the joint pass started from the best few candidates,
/// then the higher terms freed one group at a time, each kept when it brings the tracks closer. A higher term is
/// pulled towards zero in proportion to how little of the frame edge is tracked, and a step that would fold the
/// lens map anywhere in the overscan is shortened to the largest one that does not; every result is a usable lens.
/// Tracks that slip are weighed down by a robust loss. Models without ordered terms (smooth warp, tilt and shift)
/// get the standard adjustment. Same preconditions as adjust_distortion.
[[nodiscard]] Result<DistortionAdjustResult> adjust_distortion_thorough(const Project& solved,
                                                                        const DistortionAdjustOptions& options = {});

/// Solves `problem` (a refine of a solved shot whose lens was fitted) with the lens held the way the thorough
/// adjustment holds it: only distortion terms already in use (not at their neutral value) move, the higher ones
/// pulled towards zero in proportion to how little of the frame edge is tracked; the anamorphic lens's squeeze,
/// focus and focal values, cylinder axes and centre stay where they are. A result whose lens map folds anywhere in
/// the overscan is replaced by the largest step from the starting lens that does not, the cameras refitted to it.
/// Terms the problem already holds stay held. A starting lens that already folds in the overscan may move in every
/// distortion term, so Refine can repair it. With no lens it is a plain solve.
[[nodiscard]] Result<SolveOutput> solve_with_lens_safeguards(SolveProblem problem, const SolverOptions& options,
                                                             int image_width, int image_height);

/// True when the thorough adjustment frees the terms of the model `model_id` stage by stage.
[[nodiscard]] bool thorough_adjust_supported(std::string_view model_id);

/// Whether parameter `term` of lens model `model_id` is a distortion term (what the Distortion page shows and the
/// adjustment may search). Every term of a spherical model is; the anamorphic model's squeeze, focus and focal
/// slopes, cylinder axes and centre are not (the squeeze belongs to the camera).
[[nodiscard]] bool is_lens_distortion_term(std::string_view model_id, std::string_view term);

/// Checks the lens the project carries (or none) against its tracks: the camera and points are refitted
/// once with the lens held and once with no lens, and the two are compared overall and ring by ring.
[[nodiscard]] Result<DistortionCheck> check_distortion(const Project& solved, const SolverOptions& options = {});

}  // namespace librecam
