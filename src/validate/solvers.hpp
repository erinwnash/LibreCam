#pragma once

#include <memory>
#include <string>
#include <vector>

#include "librecam/lens_model.hpp"
#include "librecam/metrics.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam::validate {

struct SolverOptions {
  std::string name;
  unsigned seed = 1;
  /// Scale of the synthetic perturbation for perturbed-truth (metres of camera/point noise).
  double noise = 0.01;
  /// Robust loss for bundle-adjust: none, huber, cauchy or tukey, with its scale in pixels.
  std::string loss = "none";
  double loss_scale_px = 2.0;
  int max_iterations = 50;
  /// Hold fx, fy, cx, cy at the project values (typical when the lens is known).
  bool fix_intrinsics = false;
  /// robust-pipeline: the sequence is a zoom; rows are exposed over this many frame periods.
  bool variable_focal = false;
  double rolling_shutter_readout = 0.0;
};

/// One recovered lens parameter.
struct LensParameterResult {
  std::string name;
  double truth = 0.0;
  double estimate = 0.0;
  double sigma = 0.0;  ///< 1-sigma from compute_covariance; 0 for fixed parameters.
  bool free = true;
};

/// Result of a lens-recovery run.
struct LensRecovery {
  std::string lens_id;
  std::vector<LensParameterResult> parameters;
  double noise_sigma_px = 0.0;  ///< Observation noise estimated from the residuals.
  bool rank_deficient = false;
  int iterations = 0;
  bool converged = false;
};

/// Build a lens model by family id (identity, brown_conrady, division, fisheye_equidistant,
/// fisheye_equisolid) through the family factories; the registry only knows `identity` (see 03N).
Result<std::shared_ptr<const LensModel>> make_lens_by_id(const std::string& id);

/// Lens recovery: lens family and fixed parameters come from `truth.lens`, observations from
/// `input`, lens start = ideal (default parameters). Poses and points start from the perturbed
/// truth as in bundle-adjust; intrinsics are held at the project values. Reports the recovered
/// parameters with their 1-sigma values.
Result<LensRecovery> run_lens_recovery(const SolverOptions& options, const Project& input,
                                       const Truth& truth);

/// One identifiability warning of an unknown-lens run.
struct UnknownLensWarning {
  std::string code;
  std::string severity;
};

/// Result of a never-blocked unknown-lens run: nothing is entered by hand. The focal length comes
/// from the tracks, the lens is the generic Brown-Conrady family selected by information
/// criterion, principal point and everything else start estimated.
struct UnknownLensResult {
  bool converged = false;
  double rms_px = 0.0;
  double focal_truth_px = 0.0;
  double focal_estimate_px = 0.0;
  double focal_sigma_px = 0.0;  ///< 1-sigma of the focal length from the covariance.
  bool focal_low_confidence = true;
  std::string focal_note;
  std::string selected_model;                ///< Candidate chosen by model selection.
  std::vector<std::string> lens_parameters;  ///< Names, in model order.
  std::vector<double> lens_estimate;
  double field_error_max_px = 0.0;  ///< Against the true lens, over 90% of the image.
  double field_error_rms_px = 0.0;
  double oracle_field_error_max_px = 0.0;  ///< Same family as the truth, intrinsics known.
  bool oracle_available = false;
  std::vector<UnknownLensWarning> warnings;
  double median_parallax_deg = 0.0;
  std::vector<std::string> estimated;  ///< Everything that is a guess or an estimate, by name.
};

/// Runs the self-calibration pipeline on `input` without any lens or sensor data. The truth is
/// used only to score the result (and to start poses and points near the solution, as the other
/// validation modes do).
Result<UnknownLensResult> run_unknown_lens(const SolverOptions& options, const Project& input,
                                           const Truth& truth);

/// Result of an adjust-from-the-tracks run (the Distortion page's two buttons).
struct AdjustRun {
  std::string mode;                 ///< "fast" or "thorough".
  std::string lens_id;
  int lens_version = 1;
  std::vector<std::string> names;   ///< Lens parameter names, model order.
  std::vector<double> params;       ///< The lens chosen.
  double rms_px = 0.0;              ///< Deviation of the tracks with it.
  double rms_pinhole_px = 0.0;      ///< Deviation with no lens.
  double field_error_rms_px = 0.0;  ///< Against the true camera and lens, over 90% of the image.
  double field_error_max_px = 0.0;
  double focal_truth_px = 0.0;
  double focal_estimate_px = 0.0;
  int attempts = 0;
  double seconds = 0.0;
  std::vector<std::string> notes;
};

/// The distortion adjustment as the application runs it: the shot is first solved with no lens (poses and points
/// from the perturbed truth, the focal length free unless `fix_intrinsics`), then the lens of the truth's family is
/// adjusted from the tracks, `thorough` choosing the slow adjustment. Scored by the field error against the truth.
Result<AdjustRun> run_adjust(const SolverOptions& options, const Project& input, const Truth& truth, bool thorough);

/// Names of the built-in stand-in solvers, for help text.
std::vector<std::string> solver_names();

/// Run a stand-in solver. Real solvers arrive in sprint S01; these exist so the measuring
/// stick can be tested before any solver does.
///   identity-truth:  returns the ground truth (must score about zero).
///   perturbed-truth: returns the ground truth with seeded noise (scores a known nonzero value).
///   bundle-adjust:   perturbed-truth start, then the real bundle adjustment on the observations.
Result<Project> run_solver(const SolverOptions& options, const Project& input, const Truth& truth);

}  // namespace librecam::validate
