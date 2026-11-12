// Geometric surfaces as an add-in to point solves (chunk 07S). Point tracking is the base of every
// solve and works with nothing else known about the shot. A surface (a plane, sphere, cylinder or a
// user mesh) is optional extra knowledge that fine-tunes it: points assigned to the surface lie on
// it, and a tracked patch on a planar surface contributes its homography. With no surface the
// solve is exactly the point-only solve. Auto-defined surfaces are only ever suggestions; applying
// one is the user's decision, and a surface the tracks disagree with raises a warning instead of
// bending the solve silently.

#pragma once

#include <array>
#include <string>
#include <vector>

#include "librecam/identifiability.hpp"
#include "librecam/problem.hpp"
#include "librecam/solve_terms.hpp"
#include "librecam/solver.hpp"

namespace librecam {

enum class SurfaceKind { kPlane, kSphere, kCylinder, kMesh };

[[nodiscard]] const char* to_string(SurfaceKind kind);

/// How the surface came to exist. Anything but kAuto was supplied by the user.
enum class SurfaceOrigin { kPickedPoints, kTyped, kTrackedRegion, kAuto };

[[nodiscard]] const char* to_string(SurfaceOrigin origin);

struct Surface {
  std::string name;
  SurfaceKind kind = SurfaceKind::kPlane;
  SurfaceOrigin origin = SurfaceOrigin::kTyped;
  /// Auto-defined surfaces are guesses and stay flagged until the user confirms them.
  bool estimated = false;
  std::string provenance;  ///< One line saying where the numbers came from.

  Vec3 normal = Vec3::UnitY();  ///< Plane: unit normal; plane is normal . x = offset.
  double offset = 0.0;
  Vec3 centre = Vec3::Zero();  ///< Sphere centre, or a point on the cylinder axis.
  double radius = 1.0;         ///< Sphere or cylinder.
  Vec3 axis = Vec3::UnitY();   ///< Cylinder axis direction (unit).
  std::vector<Vec3> vertices;  ///< Mesh.
  std::vector<std::array<int, 3>> triangles;

  std::vector<int> tracks;  ///< Tracks assigned to the surface.
  double sigma = 0.01;      ///< How far a point may sit off the surface, world units.

  /// Signed distance of a point from the surface (mesh: distance to the nearest triangle's plane).
  [[nodiscard]] double distance(const Vec3& x) const;
};

/// A plane through picked points (least squares, at least three non-collinear).
[[nodiscard]] Result<Surface> plane_from_points(const std::string& name,
                                                const std::vector<Vec3>& points,
                                                double sigma = 0.01);

/// A tracked planar patch seen in two frames: the homography maps its pixels in `frame_a` to
/// `frame_b`. It is an observation of the plane the patch lies on.
struct PlanarPatch {
  int surface = 0;  ///< Index into the surfaces handed to add_surfaces (must be a plane).
  int frame_a = 0;
  int frame_b = 0;
  std::array<double, 9> homography{};  ///< Row-major, pixels a to pixels b.
  double sigma = 0.002;                ///< On the normalised homography elements.
};

/// Add one named term per surface (and per patch). Surfaces with no tracks that are in the
/// problem add nothing. An empty list leaves the problem untouched.
void add_surfaces(SolveProblem& problem, const std::vector<Surface>& surfaces,
                  const std::vector<PlanarPatch>& patches = {});

/// A surface the shot suggests. Never applied by the library.
struct SurfaceSuggestion {
  Surface surface;             ///< origin kAuto, estimated true.
  double inlier_fraction = 0;  ///< Of the solved points.
  int inliers = 0;
};

/// Robust plane and sphere fits to the solved points. A candidate is offered only when it explains
/// a clear share of the points (at least `min_fraction`, and at least `min_inliers` of them) and
/// the fit is tight (inlier distance under `tolerance_fraction` of the cloud's extent).
[[nodiscard]] std::vector<SurfaceSuggestion> suggest_surfaces(const SolveProblem& solved,
                                                              double min_fraction = 0.4,
                                                              int min_inliers = 12,
                                                              double tolerance_fraction = 0.01,
                                                              unsigned seed = 1);

/// Check surfaces against a point-only solution before they are applied: the RMS distance of each
/// surface's assigned points, in sigmas, above `max_rms_sigmas` means the surface and the tracks
/// disagree. The warning names the surface. This is the check to run first; a surface that fails
/// it should not be added, because a confident surface can pull the whole solve towards itself.
[[nodiscard]] std::vector<IdentifiabilityWarning> surface_conflicts(
    const SolveProblem& solved, const std::vector<Surface>& surfaces, double max_rms_sigmas = 3.0);

/// Warnings for surfaces whose assigned points disagree with them after a solve: the RMS of a
/// surface's residuals (in sigmas) is far above 1. The warning names the surface.
[[nodiscard]] std::vector<IdentifiabilityWarning> surface_warnings(
    const SolveSummary& summary, const std::vector<Surface>& surfaces, double max_rms_sigmas = 3.0);

}  // namespace librecam
