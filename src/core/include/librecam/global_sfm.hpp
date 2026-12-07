// Global strategy for long shots (chunk 07C): relative poses between many frame pairs, rotation
// averaging, translation averaging, then the same triangulation and bundle adjustment as the
// incremental strategy. The two are selectable; `solve_shot` picks one automatically unless told
// otherwise.

#pragma once

#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/sfm.hpp"

namespace librecam {

enum class SolveStrategy { kAuto, kIncremental, kGlobal };

[[nodiscard]] const char* to_string(SolveStrategy strategy);

struct GlobalSfmOptions {
  SfmOptions sfm;
  int min_pair_matches = 20;  ///< Shared tracks for a frame pair to be used.
  std::vector<int> frame_strides = {1, 2, 3, 5, 8, 13, 21};  ///< Pairs (i, i + stride) are tried.
  /// Besides the strides, give every frame the nearest partner ahead whose parallax (what a homography cannot
  /// explain, as an angle) reaches `target_parallax_degrees`, looking up to `max_partner_gap` frames ahead. A slow,
  /// steady move shows a fraction of a degree at the strides, so without this nearly every pair is refused there.
  bool parallax_partners = true;
  double target_parallax_degrees = 1.0;
  int max_partner_gap = 150;
};

/// Rotation then translation averaging from pairwise relative poses.
[[nodiscard]] Result<SfmResult> solve_global(const Project& project,
                                             const GlobalSfmOptions& options);

struct StrategyOptions {
  SolveStrategy strategy = SolveStrategy::kAuto;
  SfmOptions sfm;
  /// Auto picks the global strategy from this many frames up (see docs/perf/sfm_strategies.md).
  int auto_global_min_frames = 30;
};

/// Solve a shot with the chosen strategy. With kAuto, a global solve that fails falls back to the
/// incremental one, and `used` (if given) says which produced the result.
[[nodiscard]] Result<SfmResult> solve_shot(const Project& project, const StrategyOptions& options,
                                           SolveStrategy* used = nullptr);

}  // namespace librecam
