#pragma once

#include <map>
#include <string_view>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// Exact ground truth for a synthetic or calibrated shot.
struct Truth {
  Intrinsics intrinsics;
  std::map<int, Sophus::SE3d> poses;  ///< frame -> camera_from_world
  std::map<int, Vec3> points;         ///< track id -> world position
};

Result<Truth> parse_truth(std::string_view json_text);
Result<Truth> load_truth(const std::filesystem::path& path);

/// World-to-world similarity: x' = scale * rotation * x + translation.
struct Similarity {
  double scale = 1.0;
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  Vec3 translation = Vec3::Zero();
};

/// Best-fit similarity mapping src onto dst in the least-squares sense (Umeyama 1991).
Result<Similarity> align_similarity(const std::vector<Vec3>& src, const std::vector<Vec3>& dst);

struct Metrics {
  double reprojection_rms_px = 0.0;
  double abs_translation_rmse = 0.0;   ///< Camera centres after alignment, truth units.
  double abs_rotation_mean_deg = 0.0;  ///< Camera orientation after alignment.
  double rel_translation_rmse = 0.0;   ///< Frame-to-frame displacement error after alignment.
  double rel_rotation_mean_deg = 0.0;  ///< Frame-to-frame rotation error (alignment free).
  double point_rmse = 0.0;             ///< 3D points after alignment, truth units.
  double point_median_error = 0.0;     ///< Median 3D point distance after alignment (robust).
  int frames = 0;
  int points = 0;
  int observations = 0;
};

/// RMS pixel distance between observations and the projection of the estimated points.
/// Uses only the cameras of the estimate itself, so it is invariant to the world gauge.
Result<double> reprojection_rms(const Project& estimate);

/// All metrics of an estimate against the truth. Alignment uses camera centres and points
/// together so that near-collinear camera paths do not make the rotation ambiguous.
Result<Metrics> evaluate(const Project& estimate, const Truth& truth);

}  // namespace librecam
