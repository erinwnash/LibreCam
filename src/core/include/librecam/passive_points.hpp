// Passive points: tracks that take no part in the solve (weight 0) but still get a place in the
// scene. Once the cameras are solved, each is triangulated from them, so the artist can see where
// a point they chose not to trust would sit, and use it for survey checks or to place geometry.
// The cameras are never changed by a passive point.

#pragma once

#include <string>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

struct PassiveOptions {
  /// A point is kept only if it reprojects within this many pixels (RMS) over its observations.
  double max_rms_px = 3.0;
  /// Fewest frames (with solved cameras) a track needs.
  int min_views = 2;
};

struct PassivePoint {
  int track_id = 0;
  Vec3 position = Vec3::Zero();
  double rms_px = 0.0;  ///< Reprojection error through the solved cameras (pinhole).
  int views = 0;
};

struct PassiveSkip {
  int track_id = 0;
  std::string reason;
};

struct PassiveResult {
  std::vector<PassivePoint> points;
  std::vector<PassiveSkip> skipped;
};

/// Triangulate `passive` tracks through the cameras of `solved` (least-squares nearest point to all
/// the viewing rays, in the world the cameras are in). The projection is pinhole with the project's
/// camera; a lens distortion is not undone here, so the reported error says how well that holds.
[[nodiscard]] PassiveResult triangulate_passive(const Project& solved,
                                                const std::vector<Track>& passive,
                                                const PassiveOptions& options = {});

}  // namespace librecam
