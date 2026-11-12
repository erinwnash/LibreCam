// Gravity/IMU soft priors (chunk 07N). A phone or camera that records its gravity direction says
// which way is down in the camera frame. That is a hint about roll and pitch, never evidence that
// outweighs the tracks: the weight is small by default and a prior that disagrees with the tracks
// loses.

#pragma once

#include "librecam/metadata.hpp"
#include "librecam/problem.hpp"
#include "librecam/prior.hpp"

namespace librecam {

struct GravityOptions {
  /// Down in the world, unit vector. The default matches a world whose +Y points down the image
  /// at zero roll, as the synthetic corpus and a camera at identity rotation do.
  Vec3 world_down = Vec3::UnitY();
  /// 0 ignores the prior; 1 trusts the measurement's own uncertainty. Small on purpose.
  double weight = 0.05;
};

/// Add a soft gravity term for every "gravity_<frame>" prior whose frame is in the problem.
/// Returns how many frames got one.
int add_gravity_prior(SolveProblem& problem, const PriorMap& gravity_priors,
                      const GravityOptions& options = {});

}  // namespace librecam
