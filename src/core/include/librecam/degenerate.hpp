// Planar and low-parallax handling (chunk 07E). Some shots cannot be solved the general way: a
// camera turning on the spot has no depth, a scene on one plane makes the usual two-view geometry
// ill-conditioned, and a camera that barely moves gives rays that are almost parallel. This
// classifies a shot from its tracks, decomposes plane homographies for the planar case, and turns
// the identifiability analysis of a solved problem into warnings with suggested fixes.

#pragma once

#include <string>
#include <vector>

#include "librecam/identifiability.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/two_view.hpp"

namespace librecam {

enum class ShotKind {
  kGeneral,  ///< Parallax and depth: solve incrementally.
  kPlanar,   ///< The tracked points lie on one plane: homography based.
  kNodal,    ///< The camera turns without moving: rotation only.
  kUnknown,  ///< Too few shared tracks to tell.
};

[[nodiscard]] const char* to_string(ShotKind kind);

struct ShotClassification {
  ShotKind kind = ShotKind::kUnknown;
  double homography_inlier_fraction = 0.0;  ///< Of the tracks shared by the widest pair.
  double rotation_inconsistency = 0.0;      ///< Of that homography against a pure rotation.
  int pair_first = -1;
  int pair_second = -1;
  std::string reason;
};

/// Classify a shot from its tracks alone (the camera's focal length may be a guess).
[[nodiscard]] ShotClassification classify_shot(const Project& project);

/// Relative pose of two views of one plane by decomposing their homography: rotation, unit
/// translation direction and the plane normal, with the physically valid candidate picked by
/// requiring the points to lie in front of both cameras. This is the planar counterpart of
/// `estimate_relative_pose`.
[[nodiscard]] Result<TwoViewResult> homography_relative_pose(const std::vector<Match>& matches,
                                                             const TwoViewOptions& options);

/// What identifiability analysis found, with a plain-language fix for each problem.
struct DegeneracyReport {
  bool near_planar = false;
  bool low_parallax = false;
  double median_parallax_degrees = 0.0;
  std::vector<IdentifiabilityWarning> warnings;  ///< Straight from the analysis.
};

/// Analyse a solved problem for planar and low-parallax weaknesses. The warnings are the
/// identifiability analysis's own, so every one has a code, a message and a capture suggestion.
[[nodiscard]] Result<DegeneracyReport> analyze_degeneracy(const SolveProblem& solved);

}  // namespace librecam
