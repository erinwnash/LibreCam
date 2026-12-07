#pragma once

// Planar hard-surface tracking: a group of 2D tracks that lie on one flat surface (a screen, a sign, a wall, a
// tabletop, a car door) is solved as one plane, not as loose points. Each frame gets the homography that carries the
// surface from the reference frame into that frame, fitted robustly from every track of the group the frame sees.
//
//  - Tracks may come and go. A track not seen in the reference frame is placed on the plane from the frames it shares
//    with tracks already placed, so the plane is carried through a shot where no single track lasts, without the
//    drift of chaining frame to frame.
//  - A bundle adjustment then fits every frame's homography and every track's place on the plane together, with a
//    robust loss, and sets aside observations whose error stands out (slips, occlusions, reflections). Runs of them
//    become gate proposals, as for rigid objects.
//  - The result predicts where any point of the plane is in any placed frame (lost trackers are looked for there),
//    gives a corner pin for compositing (exported as a Nuke CornerPin2D), and says which frames could not be placed.
//
// Works in pixels of the plate as tracked (lens distortion bends straight lines, so on a strongly distorted plate the
// tracks should be undistorted first or the error threshold raised).

#include <Eigen/Core>
#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

struct PlanarOptions {
  int reference_frame = -1;           ///< The frame the plane is measured in; -1: the frame seeing most of the group.
  double ransac_threshold_px = 2.0;   ///< Reprojection error for a RANSAC inlier.
  int min_points_per_frame = 4;       ///< Fewer group tracks than this in a frame: the frame is not placed.
  bool refine = true;                 ///< Bundle-adjust homographies and plane positions together.
  double loss_scale_px = 1.0;         ///< Cauchy loss scale in the refinement.
  int iterations = 50;                ///< Solver iterations per refinement round.
  double outlier_sigmas = 4.0;        ///< Observations beyond this many robust sigmas are set aside.
  double outlier_floor_px = 1.5;      ///< ... but never closer than this.
  int rounds = 2;                     ///< Refinement rounds (outliers are set aside between rounds).
  int min_gate_frames = 3;            ///< A run of outliers this long becomes a gate proposal.
  double smoothness = 0.0;            ///< Weight pulling each homography towards its neighbours' mean (0: off).
};

struct PlanarFrame {
  int frame = 0;
  Eigen::Matrix3d plane_to_image = Eigen::Matrix3d::Identity();  ///< Reference-frame pixels to this frame's pixels.
  int inliers = 0;
  double rms_px = 0.0;
};

struct PlanarOutlier {
  int track = 0;
  int frame = 0;
  double error_px = 0.0;
};

struct PlanarGateProposal {
  int track = 0;
  int first = 0;
  int last = 0;
  double worst_px = 0.0;
};

struct PlanarReport {
  int reference_frame = 0;
  std::vector<PlanarFrame> frames;            ///< Placed frames, in frame order.
  std::map<int, Vec2> plane_points;           ///< Each track's place on the plane, in reference-frame pixels.
  std::vector<int> unplaced;                  ///< Frames the group's tracks reach that could not be placed.
  std::vector<PlanarOutlier> outliers;        ///< Observations set aside.
  std::vector<PlanarGateProposal> gate_proposals;
  std::map<int, double> track_rms_px;         ///< Per track, over the observations kept.
  double rms_px = 0.0;
  double outlier_threshold_px = 0.0;
  bool refined = false;

  /// The homography of `frame`, interpolated between placed neighbours (at most 3 frames out) when the frame itself
  /// was not placed. Nothing outside that.
  [[nodiscard]] std::optional<Eigen::Matrix3d> homography_at(int frame) const;
  /// Where a point of the plane (reference-frame pixels) is in `frame`.
  [[nodiscard]] std::optional<Vec2> map_point(const Vec2& plane_point, int frame) const;
  /// Where a track of the group is in `frame`, from its place on the plane.
  [[nodiscard]] std::optional<Vec2> predict_track(int track, int frame) const;
};

/// Solves the plane from the tracks `tracks` of `project` (Track ids). Errors when no frame sees enough of them.
[[nodiscard]] Result<PlanarReport> solve_planar_group(const Project& project, const std::vector<int>& tracks,
                                                      const PlanarOptions& options = {});

/// A corner pin: the four corners of a rectangle given in reference-frame pixels (top-left, top-right, bottom-right,
/// bottom-left), carried into every placed frame.
struct CornerPinKey {
  int frame = 0;
  std::array<Vec2, 4> corners;
};
[[nodiscard]] std::vector<CornerPinKey> planar_corner_pin(const PlanarReport& report,
                                                          const std::array<Vec2, 4>& reference_corners);
/// The bounding rectangle of the group's plane points, as corners for planar_corner_pin.
[[nodiscard]] std::array<Vec2, 4> planar_bounds(const PlanarReport& report);

/// A Nuke CornerPin2D node (text to paste into a script) pinning `reference_corners` to the plane in every placed
/// frame: "to1".."to4" animated, "from1".."from4" the reference corners, all in Nuke's convention (bottom-left corner
/// of the image at 0,0, y up) for a plate `image_height` pixels high. `frame_offset` is added to every frame number.
/// `name` is made safe for a node name.
[[nodiscard]] std::string nuke_corner_pin(const PlanarReport& report, const std::array<Vec2, 4>& reference_corners,
                                          int image_height, const std::string& name, int frame_offset = 0);

/// The homography between two point sets (at least 4, `from[i]` to `to[i]`) by normalised DLT: exact for 4 points,
/// least squares for more. Nothing when the points are degenerate (three in a line, coincident).
[[nodiscard]] std::optional<Eigen::Matrix3d> fit_homography(const std::vector<Vec2>& from, const std::vector<Vec2>& to);
/// h applied to p, dehomogenised; nothing when the point maps to infinity.
[[nodiscard]] std::optional<Vec2> apply_homography(const Eigen::Matrix3d& h, const Vec2& p);

}  // namespace librecam
