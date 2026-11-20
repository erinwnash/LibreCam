// Survey points and the constraint system (chunk 07G). Every constraint is a weighted residual
// block with a name, so the solve summary says which one pulls and how hard. Weights are 1/sigma:
// a constraint with a small sigma is a hard fact, a large one a hint.

#pragma once

#include <memory>
#include <string>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/problem.hpp"
#include "librecam/solve_terms.hpp"

namespace librecam {

/// A track whose world position was measured.
struct SurveyPoint {
  int track_id = 0;
  Vec3 position = Vec3::Zero();
  double sigma = 0.01;  ///< Accuracy of the survey, world units.
};

/// The distance between two tracks is known.
struct KnownDistance {
  int track_a = 0;
  int track_b = 0;
  double distance = 1.0;
  double sigma = 0.01;
};

/// Tracks lie on a plane (unit normal, offset: normal . x = offset).
struct PlaneConstraint {
  std::vector<int> tracks;
  Vec3 normal = Vec3::UnitZ();  ///< The ground in a Z-up world.
  double offset = 0.0;
  double sigma = 0.01;
};

/// The line through two tracks is parallel to a world axis direction.
struct AxisConstraint {
  int track_a = 0;
  int track_b = 0;
  Vec3 direction = Vec3::UnitX();
  double sigma_degrees = 0.5;
};

/// A camera's centre is known (world units).
struct CameraPositionConstraint {
  int frame = 0;
  Vec3 position = Vec3::Zero();
  double sigma = 0.01;
};

/// A camera's orientation is known (camera_from_world rotation).
struct CameraOrientationConstraint {
  int frame = 0;
  Sophus::SO3d camera_from_world;
  double sigma_degrees = 0.1;
};

/// The listed frames are one locked-off camera: the same rotation and, unless `rotation_only`,
/// the same centre. Tight sigmas make it a lock; larger ones a gentle prior.
struct LockOffConstraint {
  std::vector<int> frames;
  bool rotation_only = false;
  double sigma_degrees = 0.01;
  double sigma_position = 0.001;
};

struct ConstraintSet {
  std::vector<SurveyPoint> survey_points;
  std::vector<KnownDistance> distances;
  std::vector<PlaneConstraint> planes;
  std::vector<AxisConstraint> axes;
  std::vector<CameraPositionConstraint> camera_positions;
  std::vector<CameraOrientationConstraint> camera_orientations;
  std::vector<LockOffConstraint> lock_offs;

  [[nodiscard]] bool empty() const;
  /// Whether these constraints alone fix scale, orientation and position of the world, so the
  /// solver may run with GaugeKind::kNone. Conservative: false when unsure.
  [[nodiscard]] bool pins_world() const;
};

/// Append one named term per constraint to `problem`. Constraints that mention a track or frame
/// the problem does not contain are skipped (they appear with zero blocks in the summary).
void add_constraints(SolveProblem& problem, const ConstraintSet& constraints);

}  // namespace librecam
