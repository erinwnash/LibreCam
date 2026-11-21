#pragma once

#include <memory>
#include <vector>

#include "librecam/camera_model.hpp"
#include "librecam/geometry.hpp"
#include "librecam/lens_block.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

class SolveTerm;

struct ProblemObservation {
  int camera_index = 0;  ///< Index into SolveProblem::cameras.
  int point_index = 0;   ///< Index into SolveProblem::points.
  Vec2 uv = Vec2::Zero();
  double weight = 1.0;
};

struct ObservationStats {
  int observation_count = 0;
  int track_count = 0;
  int min_track_length = 0;
  int max_track_length = 0;
  double mean_track_length = 0.0;
};

/// In-memory bundle adjustment problem built from a project. Indices are assigned in ascending
/// frame / track id order, so the layout is deterministic for a given project.
struct SolveProblem {
  std::vector<int> frames;            ///< Sorted frame ids; position = camera index.
  std::vector<int> track_ids;         ///< Sorted track ids; position = point index.
  std::vector<Sophus::SE3d> cameras;  ///< Initial camera_from_world per frame.
  std::vector<Vec3> points;           ///< Initial world position per track.
  ParamBlock intrinsics;              ///< Pinhole [fx, fy, cx, cy] with parameter states.
  /// Further pinhole intrinsic sets for cameras that are not the main camera (zoom steps, reference
  /// stills from other bodies). `camera_intrinsics[i]` is 0 for the main set or k for
  /// `extra_intrinsics[k - 1]`; empty means every camera uses the main set.
  std::vector<ParamBlock> extra_intrinsics;
  std::vector<int> camera_intrinsics;
  LensBlock lens;  ///< Lens distortion applied to the projection; null/empty model = ideal plate.
  /// Soft square-pixel constraint: when positive, (fy / fx - 1) / sigma is a residual. Cameras with
  /// unknown sensors are assumed to have square pixels; this keeps fx and fy from absorbing noise.
  double pixel_aspect_sigma = 0.0;
  /// The ratio fy / fx the square-pixel constraint pulls towards: 1 for square pixels, the squeeze for an anamorphic
  /// plate (see camera_pixel_aspect). Set by build_problem from the project's camera.
  double pixel_aspect = 1.0;
  std::vector<ProblemObservation> observations;
  /// Rolling shutter: rows are exposed at different times (see RollingShutterReprojectionCost).
  /// Not combined with a lens block.
  struct RollingShutter {
    bool enabled = false;
    double readout = 0.0;  ///< Frame periods from the first to the last row.
    bool solve_readout = false;
    int image_height = 0;
  } rolling_shutter;
  /// Parallax-free (nodal) mode: camera translations are held at their initial values and points
  /// are directions on the unit sphere, so the solver cannot trade depth for motion. Points in
  /// `points` are normalised on entry.
  bool nodal = false;
  /// Extra named residual terms (see solve_terms.hpp). Empty = the point-only solve.
  std::vector<std::shared_ptr<const SolveTerm>> terms;
  ObservationStats stats;
};

/// Build a solve problem. The project must carry an initial pose per observed frame and an
/// initial point per track (initialisation from scratch arrives in sprint S07).
/// Fades a track's pull on the fit towards the places where it is least reliable: near the frame
/// edge (lens distortion and vignetting grow there) and at either end of its life (so a track
/// starting or stopping does not make the solve pop). Both are off at 0. A faded observation never
/// weighs less than `floor`, so a track is not silenced by being short or near the edge.
struct WeightBlend {
  double edge_px = 0.0;           ///< Full weight this far in from the nearest image edge; linear fade to the edge.
  int lifetime_frames = 0;        ///< Frames over which a track ramps up from its first and down to its last frame.
  double floor = 0.1;
  [[nodiscard]] bool active() const { return edge_px > 0.0 || lifetime_frames > 0; }
};

/// The factor (floor..1) the blend gives an observation at `uv`, `frames_from_end` frames from the
/// nearer end of its track, in an image of `width` x `height`.
[[nodiscard]] double blend_factor(const WeightBlend& blend, const Vec2& uv, int frames_from_end, int width,
                                  int height);

struct ProblemOptions {
  /// Edge and lifetime weight blending (see WeightBlend); uses the project's image size.
  WeightBlend blend;
  /// A solve can leave frames without a pose (a slate, a held or weak start) while tracks still
  /// observe them; such an observation has no camera to project through. False (the default): it is
  /// an error, as for any malformed project. True: it takes no part, which is what code that works
  /// on a solved project wants.
  bool ignore_unplaced_frames = false;
};

Result<SolveProblem> build_problem(const Project& project, const ProblemOptions& options = {});

}  // namespace librecam
