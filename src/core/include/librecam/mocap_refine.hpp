// Correcting an aligned mocap clip (mocap_align.hpp) against the plate, joint by joint. Alignment moves the whole
// body; a learned model's body is also wrong within itself: a hand misses, a limb sits at the wrong depth, a foot
// slides, a joint jumps for a frame or the left and right sides swap.
//
// First the clip is repaired where it contradicts itself: missing joints are bridged, one-frame jumps replaced, left
// and right swapped back (position clips). Then a robust fit moves it so that each bound tracker stays on its joint:
//   * BVH clips: a small turn on each joint (R = R_clip Exp(d)) and a root move, so rotations survive to export;
//   * position clips: a move of each joint, the bones kept at the clip's lengths.
// Everything is pulled towards the clip and towards smooth motion, and each tracker's place on its joint is solved,
// held small. A foot that is planted is held still on the floor.
//
// What one camera cannot see (a move straight along the line of sight) stays where the clip put it.

#pragma once

#include <map>
#include <string>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/loss.hpp"
#include "librecam/mocap.hpp"
#include "librecam/mocap_align.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// Spreads are for a body 1.7 m tall in a metric scene; they scale with the body's size in the scene.
struct MocapRefineOptions {
  double pixel_sigma = 2.0;       ///< How far a tracker's picture may sit from its joint.
  double angle_sigma = 15.0;      ///< Degrees a joint may turn from the clip (BVH).
  double position_sigma = 0.10;   ///< Metres a joint (position clip) or the root (BVH) may move from the clip.
  double depth_sigma = 0.03;      ///< Metres it may move along the line of sight, which the picture barely sees.
  double smooth_angle = 4.0;      ///< Degrees of change of turn per frame (BVH).
  double smooth_position = 0.02;  ///< Metres of change of speed per frame.
  double bone_sigma = 0.01;       ///< Metres a bone may stretch (position clips).
  double local_sigma = 0.03;      ///< Metres a tracker may sit from its joint's centre.
  bool repair = true;
  bool lock_feet = true;
  Vec3 up = Vec3(0, -1, 0);  ///< The scene's up direction, for the floor under the feet.
  double fps = 24.0;
  LossConfig loss{LossKind::kCauchy, 2.0};
  int iterations = 100;
};

struct FootContact {
  int joint = 0;
  int first = 0;  ///< Plate frames, inclusive.
  int last = 0;
};

struct MocapRefinement {
  MocapMotion motion;
  std::vector<FootContact> contacts;
  std::map<int, Vec3> locals;  ///< Track -> its place on its joint (joint axes for BVH, world axes otherwise).
  double rms_before_px = 0.0;  ///< The trackers against the aligned clip's joints, before.
  double rms_px = 0.0;
  std::map<int, double> track_rms_px;
  int bridged = 0;  ///< Joint frames filled where the clip had none.
  int spikes = 0;   ///< Joint frames replaced as one-frame jumps.
  int swaps = 0;    ///< Left/right pairs swapped back, by frame.
  std::vector<std::string> notes;
};

/// Frames on which a foot joint of `motion` is planted: nearly still and at the floor.
[[nodiscard]] std::vector<FootContact> find_foot_contacts(const MocapClip& clip, const MocapMotion& motion,
                                                          const Vec3& up, double fps);

/// Fits the aligned clip to the trackers bound to its joints (alignment.bindings), the camera held.
[[nodiscard]] Result<MocapRefinement> refine_mocap(const Project& project, const MocapClip& clip,
                                                   const MocapAlignment& alignment, const MocapRefineOptions& options);

}  // namespace librecam
