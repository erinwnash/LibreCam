#pragma once

// Rational radial lens distortion (OpenCV-style CALIB_RATIONAL_MODEL, radial part).
//
// For an undistorted normalised point u with s = |u|^2 the distorted point is
//   d = u * (1 + k1 s + k2 s^2 + k3 s^3) / (1 + k4 s + k5 s^2 + k6 s^3)
// Parameter layout: [k1 k2 k3 k4 k5 k6]. Distort is closed-form; undistort uses a bracketed
// Newton solve on the radial profile.
//
// Validity domain: the undistorted radius up to which the denominator and gain stay positive and
// the radial profile r * g(r^2) is strictly increasing, shrunk by a safety factor.

#include <memory>

#include "librecam/lens_model.hpp"

namespace librecam {

inline constexpr int kRationalParameterCount = 6;

/// Create the rational radial lens model (6 parameters).
std::unique_ptr<LensModel> make_rational_lens_model();

}  // namespace librecam
