#pragma once

// Generic smooth-warp lens: the fallback for what a parametric lens model misses.
//
// A displacement field D over normalised image coordinates, a uniform cubic B-spline on an
// N x N grid of control values per axis (tensor product, N >= 4), clamped outside the box
// [-extent, extent]^2:
//   distort(u) = u + D(u),   D(u) = sum over the 4 x 4 nearest controls of B_a(s_x) B_b(s_y) c.
// Parameters are the controls, x displacements first then y, row-major: 2 N^2 values in normalised
// units. All zero is the identity. The model is linear in its parameters, so a field is fitted by
// regularised linear least squares (`fit_smooth_warp`), and the regularisation is a zero-mean
// `Prior` on the controls whose default is strong: the warp only moves where the data insists.
//
// Used on top of a parametric lens: fit it to what is left after that lens (the residual
// displacement), so the parametric parameters stay untouched.
//
// Validity domain: the largest disc, shrunk by a safety factor, on which the determinant of
// (I + dD/du) stays positive, which is where distort is invertible.

#include <memory>
#include <span>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/prior.hpp"
#include "librecam/result.hpp"

namespace librecam {

inline constexpr int kSmoothWarpMinGrid = 4;
inline constexpr int kSmoothWarpDefaultGrid = 10;
inline constexpr int kSmoothWarpMaxGrid = 12;
inline constexpr double kSmoothWarpDefaultExtent = 1.2;
/// Default prior sigma of a control, in normalised units (about 1.5 px at a focal length of
/// 1500 px).
inline constexpr double kSmoothWarpDefaultPriorSigma = 1e-3;

/// A grid of `grid` x `grid` controls over [-extent, extent]^2. Fails if `grid` is outside
/// 4..12 or `extent` is not positive.
Result<std::unique_ptr<LensModel>> make_smooth_warp_lens_model(
    int grid = kSmoothWarpDefaultGrid, double extent = kSmoothWarpDefaultExtent);

/// The regularisation: zero mean, independent controls of standard deviation `sigma`.
Result<Prior> smooth_warp_prior(int grid = kSmoothWarpDefaultGrid,
                                double sigma = kSmoothWarpDefaultPriorSigma);

/// Maximum a posteriori controls for the displacements `target[i] - base[i]` observed at the
/// normalised points `at[i]` (`base` is what the parametric lens gives there, or the points
/// themselves for no lens), given Gaussian noise of `noise_sigma` on each coordinate.
Result<std::vector<double>> fit_smooth_warp(int grid, double extent, std::span<const Vec2> at,
                                            std::span<const Vec2> base,
                                            std::span<const Vec2> target, const Prior& prior,
                                            double noise_sigma);

}  // namespace librecam
