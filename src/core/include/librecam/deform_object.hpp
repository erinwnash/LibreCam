// Deforming objects (face tracking and the like): an object whose points move with it AND move on it. The object's
// rigid motion comes from the hard-surface solve (rigid_object.hpp, object_group.hpp), from all its tracks or from the
// ones marked rigid (a skull's eye corners and nose bridge); on top of that each point's place in the object's frame
// changes from frame to frame, as a rest position plus a few shared modes of deformation:
//
//     X(track, frame) = rest(track) + sum over k of coefficient(frame, k) * mode(track, k)
//
// A low-rank shape model of this kind is the classic answer to non-rigid structure from motion; here the camera and
// the object's rigid motion are already solved, which leaves a far better conditioned problem: the rest shape, the
// modes and the per-frame coefficients, fitted to the tracks with the camera held. Rigid tracks keep no modes.
//
// What one camera can and cannot tell. A point's movement along its own ray does not change the picture; it is pinned
// only by the modes being shared across points and frames (the object turning shows each mode from several sides) and
// by the priors: smooth coefficients over time and small ones overall. Positions are measured across the ray and
// modelled along it; the report says so, and `estimated` stays set on the depth of the deformation.
//
// The start is deterministic: the modes come from a principal-component analysis of each point's offset to its ray,
// frame by frame. Nothing is random and the solve runs single-threaded, so the same input gives the same answer.

#pragma once

#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/loss.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

struct DeformOptions {
  /// Modes of deformation shared by all points (K). 0 makes the object rigid (useful as a check).
  int modes = 3;
  /// Weight of the second difference of the coefficients from frame to frame (in pixels per unit). Larger is smoother.
  double coefficient_smoothness = 2.0;
  /// Weight pulling every coefficient towards 0, so the rest shape carries the mean and the depth along each ray is
  /// not left free.
  double coefficient_prior = 0.05;
  /// Weight pulling the modes towards 0 (in pixels per world unit): fixes the trade between a mode's size and its
  /// coefficients and keeps unseen directions small.
  double mode_prior = 0.5;
  /// Tracks that do not deform (they keep their rest position on every frame).
  std::set<int> rigid_tracks;
  /// Refine the rest shape too (true), or hold it where the rigid solve put it (false).
  bool refine_rest = true;
  LossConfig loss{LossKind::kCauchy, 1.0};
  int iterations = 100;
};

struct DeformSolution {
  int modes = 0;
  /// Track -> rest position, in the object's frame.
  std::map<int, Vec3> rest;
  /// Track -> its K mode vectors, in the object's frame. Rigid tracks have zero vectors.
  std::map<int, std::vector<Vec3>> mode_vectors;
  /// Frame -> its K coefficients. Only frames where the object is placed.
  std::map<int, std::vector<double>> coefficients;
  /// The rigid motion the deformation rides on (as given).
  std::map<int, Sophus::SE3d> world_from_object;
  double rms_px = 0.0;
  std::map<int, double> track_rms_px;
  std::map<int, double> frame_rms_px;
  /// Root-mean-square distance each track moves away from its rest position over the shot (object units).
  std::map<int, double> track_motion;
  /// The deformation's depth along each ray is modelled, not measured, with a single camera (see above).
  bool depth_estimated = true;
  std::vector<std::string> notes;

  /// Where a track's point is on `frame`, in the object's frame. Nothing when either is unknown.
  [[nodiscard]] std::optional<Vec3> object_position(int track, int frame) const;
  /// Where it is in the world.
  [[nodiscard]] std::optional<Vec3> world_position(int track, int frame) const;
};

/// Fits the deformation of an object whose rigid motion is solved. `world_from_object` is the object's motion by
/// frame; `rest` its points in its own frame (from the rigid solve: a point per track, at least the rigid ones). Tracks
/// in `tracks` without a rest point are triangulated from the motion. The camera (poses and intrinsics) comes from
/// `project` and is held. An error when fewer than four tracks or two frames can be used.
[[nodiscard]] Result<DeformSolution> solve_deformation(const Project& project, const std::vector<int>& tracks,
                                                       const std::map<int, Sophus::SE3d>& world_from_object,
                                                       const std::map<int, Vec3>& rest, const DeformOptions& options);

/// JSON form, for the project (`extra["deforming_objects"]`) and for scripts.
[[nodiscard]] nlohmann::json deform_solution_to_json(const DeformSolution& solution);
[[nodiscard]] Result<DeformSolution> deform_solution_from_json(const nlohmann::json& json);

}  // namespace librecam
