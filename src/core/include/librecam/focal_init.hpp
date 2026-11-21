#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// Focal length initialisation from two-view geometry, to seed self-calibration.
///
/// Method (published work only):
///  - Fundamental matrices by the normalised eight-point algorithm: R. Hartley, "In defense of the
///    eight-point algorithm", IEEE TPAMI 19(6), 1997, inside a least-median-of-squares loop:
///    P. Rousseeuw, "Least median of squares regression", JASA 79(388), 1984.
///  - Focal length by the essential-matrix singular value constraint: with the right intrinsics
///    E = K^T F K has two equal singular values. P. Mendonca and R. Cipolla, "A simple technique
///    for self-calibration", CVPR 1999. Here K = diag(f, f, 1) about the image centre (square
///    pixels, centred principal point, one focal length for the shot) and the cost is summed over
///    several frame pairs.
///  - Degenerate motions (no rotation; optical axes meeting at a point equidistant from both
///    cameras, as in an orbit around a fixated target) follow P. Sturm, "On focal length
///    calibration from two views", CVPR 2001. They leave the cost flat or the pairs in
///    disagreement, which is reported as low confidence instead of a number to trust.
struct FocalInitOptions {
  int max_anchor_frames = 8;   ///< Frames used as the first view of a pair, spread over the shot.
  int min_shared_tracks = 16;  ///< A pair needs at least this many tracks seen in both frames.
  int lmeds_iterations = 200;
  std::uint64_t seed = 1;         ///< Sampling is deterministic for a given seed.
  int min_pairs = 4;              ///< Fewer informative pairs than this is low confidence.
  double max_pair_spread = 0.08;  ///< Robust relative spread of per-pair focals to trust.
};

struct FocalEstimate {
  double focal_px = 0.0;       ///< 0 when no pair was informative.
  double confidence = 0.0;     ///< 0 (none) to 1; falls with pair disagreement.
  bool low_confidence = true;  ///< True: treat `focal_px` as a rough guess at best.
  int pairs_tried = 0;
  int pairs_used = 0;        ///< Pairs with an interior cost minimum.
  double pair_spread = 0.0;  ///< Robust relative spread (scaled MAD of log focal) across pairs.
  std::string note;          ///< Plain-language reason when confidence is low.
};

/// Estimate the focal length in pixels from 2D tracks alone. Fails only on unusable input (no
/// image size); weak geometry returns an estimate flagged `low_confidence`.
Result<FocalEstimate> estimate_focal_from_tracks(const std::vector<Track>& tracks, int image_width,
                                                 int image_height,
                                                 const FocalInitOptions& options = {});

/// The same for a project's camera. An anamorphic plate (camera_pixel_aspect s not 1) is desqueezed first (the tracks
/// stretched horizontally by s about the lens centre), because the estimate assumes square pixels; the focal length
/// returned is then the vertical one, fy (and fx = fy / s).
Result<FocalEstimate> estimate_focal_from_project(const Project& project, const FocalInitOptions& options = {});

}  // namespace librecam
