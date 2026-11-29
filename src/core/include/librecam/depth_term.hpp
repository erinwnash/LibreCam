// A depth pass as a weak term in the solve (docs/future/depth-passes.md, step 6). Opt-in: the default solve never uses
// it. Where the pass has a value at a tracked pixel, the term compares its logarithm with the logarithm of the point's
// depth in that frame's camera, up to one fitted scale shared by the shot (so the pass may be in any unit). It leans
// on the ratios of depth between points and between frames, which is what a low-parallax shot cannot pin down from
// tracks alone. A pass is a cue: the residual is in log depth with a wide sigma and a robust loss, so a wrong value
// is outvoted rather than followed. Only passes proportional to depth (Z, ray distance) are supported.

#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "librecam/depth_align.hpp"
#include "librecam/depth_pass.hpp"
#include "librecam/problem.hpp"
#include "librecam/solve_terms.hpp"

namespace librecam {

/// The pass at one tracked point in one frame, in the pass's own numbers (> 0).
struct DepthObservation {
  int frame = 0;
  int track = 0;
  double value = 0.0;
};

struct DepthTermOptions {
  DepthMeaning meaning = DepthMeaning::kZ;
  /// One-sigma error of the pass in log depth (0.10 = 10 %). Wide on purpose: it is a cue.
  double sigma_log = 0.10;
  /// Residuals past this many sigmas count less and less (Huber).
  double huber_sigmas = 2.0;
  /// Scales the whole term (1 = as the sigma says; 0 adds nothing).
  double weight = 1.0;
};

/// The tracked points' samples of a pass: for every observation in a frame the pass covers, the nearest pixel's value,
/// left out where it is invalid or on a depth edge (a neighbour two pixels away differing by more than `edge_jump` of
/// its own value).
[[nodiscard]] std::vector<DepthObservation> collect_depth_observations(const Project& project, const DepthPass& pass,
                                                                       int plate_width, int plate_height,
                                                                       double edge_jump = 0.12);

/// One frame's line from the pass to the solve (value = scale * model + shift, as in DepthFit).
struct DepthFrameLine {
  double scale = 0.0;
  double shift = 0.0;
};

/// Each frame's fit averaged with its neighbours' (`window` frames either side, the frames whose scale jumps left
/// out), for every frame from the alignment's first to its last: a pass that flickers from frame to frame (a depth
/// model run frame by frame) follows the average instead. Frames with no good fit near them are left out.
[[nodiscard]] std::map<int, DepthFrameLine> smoothed_depth_lines(const DepthAlignment& alignment, int window = 5);

/// A pass value made proportional to depth (along the axis, or the ray for a ray-distance pass) through a frame's
/// line: Z and ray distance value / scale, relative (value - shift) / scale, inverse scale / (value - shift). None when
/// that is not a positive depth.
[[nodiscard]] std::optional<double> depth_like_value(DepthMeaning meaning, const DepthFrameLine& line, double value);

/// The observations of a pass of any meaning made proportional to depth, frame by frame through the smoothed lines.
/// The term then works on them as on a Z (or ray distance) pass: only the ratios of depth count, its scale is fitted
/// again, so the pass guides the points' relative spacing and never says where anything is.
[[nodiscard]] std::vector<DepthObservation> depth_like_observations(const std::vector<DepthObservation>& raw,
                                                                    const DepthAlignment& alignment, int window = 5);

/// collect_depth_observations for a pass of any meaning: every tracked point's sample made depth-like through the
/// alignment's smoothed lines, and left out on a depth edge (judged on the depth-like values).
[[nodiscard]] std::vector<DepthObservation> collect_depth_like_observations(const Project& project,
                                                                            const DepthPass& pass, int plate_width,
                                                                            int plate_height,
                                                                            const DepthAlignment& alignment,
                                                                            int window = 5, double edge_jump = 0.12);

/// Whether the term may be used with this pass, and why not: a trustworthy alignment (no likely mislabel, at least 3
/// fitted frames, a typical mismatch under 15 %). Any meaning: the observations go through depth_like_observations,
/// which follows a scale that wanders over the shot frame by frame.
struct DepthTermCheck {
  bool allowed = false;
  std::string reason;
};
[[nodiscard]] DepthTermCheck depth_term_allowed(const DepthAlignment& alignment);

/// The term itself; `scale_log()` is the shot's fitted ln(scale) after a solve that used it (0 before).
class DepthTerm final : public SolveTerm {
 public:
  DepthTerm(std::vector<DepthObservation> observations, DepthTermOptions options);
  [[nodiscard]] std::string name() const override;
  std::vector<ceres::ResidualBlockId> add_to(TermContext& context) const override;
  [[nodiscard]] double scale_log() const {
    return *scale_;
  }

 private:
  std::vector<DepthObservation> observations_;
  DepthTermOptions options_;
  /// The shared scale block, owned here so it outlives the ceres problem; set again at each solve.
  std::shared_ptr<double> scale_;
};

/// Adds the term to a problem and returns it (null when it adds nothing: no weight, an unsupported meaning, or fewer
/// than 6 observations).
std::shared_ptr<DepthTerm> add_depth_cue(SolveProblem& problem, std::vector<DepthObservation> observations,
                                         const DepthTermOptions& options = {});

}  // namespace librecam
