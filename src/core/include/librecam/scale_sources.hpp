// Where the scale of the world can come from, side by side (docs/future/depth-passes.md, step 4). The solve's scale is
// arbitrary until something fixes it. Each source gives metres per current solve unit, how far to trust it, and whether
// it was measured or only estimated; the report uses the best one by default and shows where the sources disagree.
// Nothing here changes the solve or the world: it is a report.

#pragma once

#include <string>
#include <vector>

#include "librecam/constraints.hpp"
#include "librecam/depth_align.hpp"
#include "librecam/project.hpp"

namespace librecam {

/// Best first. The order is the order the report prefers.
enum class ScaleSourceKind {
  kSurvey,      ///< Measured distances between marked points (survey points or known distances).
  kFocalPlane,  ///< A known focus distance and the region that is in focus.
  kDepthPass,   ///< The side-loaded depth pass's own absolute scale.
  kInferred,    ///< Priors from the lens, the camera's height or known sizes. Not built yet: always unavailable.
};

[[nodiscard]] const char* scale_source_name(ScaleSourceKind kind);

struct ScaleEstimate {
  ScaleSourceKind kind = ScaleSourceKind::kSurvey;
  bool available = false;
  /// Why not, when it is not available.
  std::string unavailable_reason;
  /// Metres per one unit of the solve as it is now. 1 means the world is already in metres.
  double metres_per_unit = 0.0;
  /// One-sigma uncertainty as a fraction of `metres_per_unit` (0.05 = 5 %). Includes what the source cannot know.
  double relative_uncertainty = 0.0;
  /// Measured (a tape, a survey) or only estimated (everything derived from images, priors and stated pass units).
  bool measured = false;
  /// One line saying what it was made from.
  std::string basis;
};

/// Marked distances taken as metres. Uses the known distances and every pair of survey points, each against the same
/// two tracks' solved points. The spread of the ratios is part of the uncertainty. Measured.
[[nodiscard]] ScaleEstimate scale_from_distances(const Project& project, const std::vector<KnownDistance>& distances,
                                                 const std::vector<SurveyPoint>& survey);

/// A region of one frame that is in focus, and how far it is from the camera.
struct FocalPlaneInput {
  int frame = 0;
  /// The region in plate pixels (x0 < x1, y0 < y1).
  double x0 = 0.0;
  double y0 = 0.0;
  double x1 = 0.0;
  double y1 = 0.0;
  /// Distance from the camera to the plane of focus, in metres, measured along the optical axis (a tape from the
  /// sensor mark, a follow-focus reading).
  double focus_distance_m = 0.0;
  /// How sharp the focus is as a fraction of the distance: the depth of field, or how well the number is known.
  double tolerance = 0.05;
};

/// Needs at least 3 solved points in the region. Estimated: it assumes the region really is at the focus distance.
[[nodiscard]] ScaleEstimate scale_from_focal_plane(const Project& project, const FocalPlaneInput& input);

/// The pass's own scale, from its alignment to the solve. Only for the absolute meanings (Z, ray distance), and only
/// when the alignment is trustworthy: at least 3 fitted frames and no likely mislabel. The unit is what the user stated.
[[nodiscard]] ScaleEstimate scale_from_depth_pass(const DepthAlignment& alignment);

/// The inferred source is not built: this says so, so the report lists it.
[[nodiscard]] ScaleEstimate scale_inferred_unavailable();

struct ScaleReport {
  std::vector<ScaleEstimate> sources;  ///< As given, in the order of ScaleSourceKind.
  int best = -1;                       ///< Index into `sources` of the one used by default, or -1.
  /// Sentences for the user: disagreements, a world that is already metric, or what to do when nothing is available.
  std::vector<std::string> findings;
  std::string provenance = "estimated";  ///< Always; the best source's `measured` says whether it was measured.
};

/// Chooses the best available source (survey, then focal plane, then pass, then inferred) and compares every pair of
/// available ones. Two sources disagree when their ratio differs by more than 10 % and by more than twice their
/// combined uncertainty.
[[nodiscard]] ScaleReport compare_scale_sources(std::vector<ScaleEstimate> sources);

}  // namespace librecam
