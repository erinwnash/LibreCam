// Using a set scan after the world is aligned to it (scan.hpp): how far the solved points are from the scan (a QC check
// that also tests the lens and focal length), and a re-solve that pulls the points near the scan onto it. The scan
// carries depth and scale that the plate cannot, so it can settle a focal length the tracks leave open.

#pragma once

#include <map>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/scan.hpp"

namespace librecam {

struct ScanCheck {
  std::map<int, double> distance;  ///< Track -> distance to the nearest scan point (scene units), where within reach.
  int unmatched = 0;               ///< Solved points with no scan within reach (not in the scan, or moved).
  double median = 0.0;
  double p90 = 0.0;
};

/// `cloud` in the world's own coordinates (offsets about a zero origin). `reach` in scene units.
[[nodiscard]] ScanCheck check_against_scan(const std::vector<PointEntry>& points, const ScanCloud& cloud, double reach);

struct ScanSolveOptions {
  double sigma = 0.02;       ///< How closely a matched point should sit on the scan (scene units).
  double start_reach = 0.5;  ///< Matching distance in the first round, shrinking...
  double end_reach = 0.1;    ///< ...to this.
  int rounds = 4;
  int min_matches = 8;
  bool solve_focal = true;
};

struct ScanSolve {
  std::vector<FramePose> poses;
  std::vector<PointEntry> points;
  double focal_px = 0.0;
  int matches = 0;
  double rms_px_before = 0.0;
  double rms_px = 0.0;
  ScanCheck before;
  ScanCheck after;
};

/// `project` with undistorted tracks (no lens) and a solve in the scan's world.
[[nodiscard]] Result<ScanSolve> solve_with_scan(const Project& project, const ScanCloud& cloud,
                                                const ScanSolveOptions& options = {});

}  // namespace librecam
