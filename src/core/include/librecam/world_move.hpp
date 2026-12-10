// When the solved world is moved (scaled to a survey, levelled, put on a set scan), what was fitted in it has to move
// with it: a mocap alignment and its refined motion, a rotomation rig and its fit, a deforming object. A move takes a
// world point x to scale * R * x + t.

#pragma once

#include <nlohmann/json.hpp>

#include "librecam/articulated.hpp"
#include "librecam/deform_object.hpp"
#include "librecam/metrics.hpp"
#include "librecam/mocap_align.hpp"

namespace librecam {

/// A world clip moves with the world; a camera clip rides the cameras, which have moved, and only takes the scale.
void move_mocap_alignment(MocapAlignment& alignment, const Similarity& move);
void move_mocap_motion(MocapMotion& motion, const Similarity& move);
/// The rig is as big as the world it stands in: its offsets and the trackers' places on it take the scale, its root
/// keys move with the world.
void move_roto_setup(RotoSetup& setup, const Similarity& move);
/// A fit as the project keeps it (roto_solution_to_json).
void move_roto_solution(nlohmann::json& solution, const Similarity& move);
void move_deform_solution(DeformSolution& solution, const Similarity& move);

}  // namespace librecam
