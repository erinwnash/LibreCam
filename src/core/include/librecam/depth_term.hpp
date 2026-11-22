// A depth pass as a weak term in the solve (docs/future/depth-passes.md, step 6). Opt-in: the default solve never uses
// it. Where the pass has a value at a tracked pixel, the term compares its logarithm with the logarithm of the point's
// depth in that frame's camera, up to one fitted scale shared by the shot (so the pass may be in any unit). It leans
// on the ratios of depth between points and between frames, which is what a low-parallax shot cannot pin down from
// tracks alone. A pass is a cue: the residual is in log depth with a wide sigma and a robust loss, so a wrong value
// is outvoted rather than followed. Only passes proportional to depth (Z, ray distance) are supported.

#pragma once

#include <memory>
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

/// Whether the term may be used with this pass, and why not. Needs a proportional meaning, a trustworthy alignment (no
/// likely mislabel, at least 3 fitted frames, a typical mismatch under 15 %) and a scale that does not wander.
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
