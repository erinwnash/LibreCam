#pragma once

#include <optional>
#include <string>
#include <vector>

#include "librecam/focal_init.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// Anamorphic squeeze estimation from tracks.
///
/// An anamorphic lens records the scene squeezed horizontally by a factor s, so in the recorded
/// pixels the camera behaves like a pinhole with fx = f / s and fy = f. The essential-matrix
/// singular value constraint used for focal initialisation (P. Mendonca and R. Cipolla, "A simple
/// technique for self-calibration", CVPR 1999) is evaluated with K = diag(f / s, f, 1) and
/// minimised over both f and s on the same frame pairs. Agreement between two disjoint halves of
/// the pairs gives the confidence.
struct SqueezeOptions {
  FocalInitOptions pairs;  ///< Frame pair selection and robust fitting.
  /// The value the user (or trusted metadata) gave. It always stands: detection then only reports
  /// whether it agrees.
  std::optional<double> user_squeeze;
  /// Ratios to snap to when confident, and how close (relative) the estimate must be.
  std::vector<double> standard_ratios = {1.0, 1.25, 1.33, 1.5, 1.8, 2.0};
  double snap_tolerance = 0.04;
  double min_squeeze = 0.7;  ///< Search range.
  double max_squeeze = 2.6;
  int min_pairs = 4;
  /// Largest relative disagreement between the two halves of the pairs that still counts as
  /// confident.
  double max_split = 0.06;
};

enum class SqueezeSource { kUser, kDetected, kDefault };

struct SqueezeEstimate {
  double squeeze = 1.0;  ///< The value to use.
  SqueezeSource source = SqueezeSource::kDefault;
  /// True unless the user gave the value: a detected or default squeeze is a guess.
  bool estimated = true;
  double detected = 1.0;    ///< Raw estimate from the scene, before snapping; 1.0 when none.
  bool snapped = false;     ///< `squeeze` is a standard ratio near `detected`.
  double confidence = 0.0;  ///< 0..1, of the detection.
  bool low_confidence = true;
  /// The detection is confident and differs from the user's value by more than the snap
  /// tolerance. A warning only: the user's value is still the one returned.
  bool disagrees_with_user = false;
  double focal_px = 0.0;  ///< Vertical focal length found alongside; 0 when none.
  int pairs_used = 0;
  std::string note;
};

/// Estimate the squeeze. Never fails for lack of signal: a weak detection returns the user's value
/// or, without one, 1.0 with `low_confidence` set. Fails only for an invalid image size, user
/// value or search range.
Result<SqueezeEstimate> detect_squeeze(const std::vector<Track>& tracks, int image_width,
                                       int image_height, const SqueezeOptions& options = {});

}  // namespace librecam
