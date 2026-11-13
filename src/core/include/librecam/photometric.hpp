#pragma once

// Photometric (direct-method) refinement of camera poses (chunk 13C). PROTOTYPE.
//
// The feature solve works from where tracked points are in each image. This works from the
// pixels themselves: given the 3D points the feature solve found and their appearance in a
// reference frame, it moves every other camera until the intensities seen at the points'
// projections match, which uses all the texture around a feature and not only its position.
//
//   r = rho( I_f(project(pose_f, X) + o) - (gain_f * I_ref(o) + bias_f) )     over points X and
//                                                                               patch offsets o
//
// * The projection goes through the lens model (distortion included) when one is given.
// * `gain` and `bias` per frame absorb exposure and white-level changes. Turning them off shows
//   what happens when exposure drifts.
// * rho is a Huber loss, so highlights and specular blobs that do not follow the surface count as
//   outliers instead of dragging a pose.
// * The 3D points and the intrinsics are held fixed; only poses, gains and biases move. The
//   reference frame is the gauge: pose fixed, gain 1, bias 0.
//
// The patch around a point is a square of samples in the image, assumed to move rigidly with the
// point (no per-patch warp), so it suits small motion between frames and surfaces facing the
// camera. That is a limit of the prototype.
//
// Status. This has been tested on synthetic textured scenes with exposure change, specular
// outliers and lens distortion (tests/core/photometric_test.cpp). Whether it improves the gated
// metrics of the real corpus is not known: the corpus holds no images yet. Until it does, the
// go/no-go decision of 13D cannot be taken on evidence (docs/perf/photometric.md).

#include <memory>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/proxy.hpp"
#include "librecam/result.hpp"

namespace librecam {

struct PhotometricFrame {
  ProxyImage image;  ///< Single-channel intensities, about 0 to 1.
  Sophus::SE3d camera_from_world;
};

struct PhotometricOptions {
  int reference = 0;     ///< Index of the reference frame.
  int patch_radius = 2;  ///< Samples at offsets -r..r in each direction: (2r+1)^2 per point.
  double patch_spacing_px = 1.0;
  double huber_delta = 0.05;  ///< Intensity units; a huge value switches robustness off.
  bool exposure = true;       ///< Solve a gain and bias per frame.
  int max_iterations = 60;
  /// Lens model and parameters the images were taken through; null means pinhole.
  std::shared_ptr<const LensModel> lens;
  std::vector<double> lens_params;
};

struct PhotometricResult {
  std::vector<Sophus::SE3d> poses;  ///< camera_from_world per frame.
  std::vector<double> gain;
  std::vector<double> bias;
  double initial_rms = 0.0;  ///< Intensity residual RMS before and after.
  double final_rms = 0.0;
  int points_used = 0;  ///< Points whose whole reference patch lies in the reference image.
  bool converged = false;
};

[[nodiscard]] Result<PhotometricResult> refine_photometric(
    const std::vector<PhotometricFrame>& frames, const std::vector<Vec3>& points,
    const Intrinsics& intrinsics, const PhotometricOptions& options);

}  // namespace librecam
