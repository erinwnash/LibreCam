#pragma once

#include <vector>

#include "librecam/lens_profile.hpp"
#include "librecam/result.hpp"

namespace librecam {

struct PoolOptions {
  /// A shot is rejected when its parameters lie further than this from the pool of the other
  /// shots, in standard deviations per parameter (root mean square Mahalanobis distance).
  double outlier_threshold = 3.0;
  /// Rejection needs at least this many shots: with fewer there is no majority to disagree with.
  int min_shots_for_rejection = 3;
};

struct PooledShot {
  bool used = true;
  /// Distance of this shot from the pool of the other shots still in use, in standard deviations
  /// per parameter. 0 when there was nothing to compare against.
  double distance = 0.0;
};

struct PoolResult {
  /// Pooled parameters and covariance. Carries the fused belief as the "lens" prior as well, and
  /// the provenance of the shot that contributed the most information.
  LensProfile profile;
  std::vector<PooledShot> shots;  ///< One per input profile, same order.
  int used = 0;
};

/// Combine profiles of the same lens from several shots in information form: the pooled
/// information is the sum of the shots' inverse covariances, so the pooled covariance is smaller
/// than that of any shot used. Shots that disagree with the rest are rejected one at a time, worst
/// first. Fails for no profiles, mixed models, or a profile without a positive definite covariance.
[[nodiscard]] Result<PoolResult> pool_profiles(const std::vector<LensProfile>& profiles,
                                               const PoolOptions& options = {});

}  // namespace librecam
