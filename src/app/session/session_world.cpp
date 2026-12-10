// Carrying what was fitted in the world through a move of the world (librecam/world_move.hpp). Everything handled here
// is in the project's extra fields, which the world's undo saves and restores as one. Kept apart from session.cpp,
// which is at the object-file limit of one compiler.

#include <string>

#include "librecam/world_move.hpp"
#include "session/session.hpp"

namespace librecam {

void Session::move_fits(const Similarity& move, bool refinement_current) {
  depth_scene_.reset();  // built in the world as it was: build it again
  if (const auto m = project_.extra.find("mocap"); m != project_.extra.end() && m->is_object()) {
    if (m->contains("alignment")) {
      if (auto a = mocap_alignment_from_json(m->at("alignment")); a.ok()) {
        move_mocap_alignment(a.value(), move);
        (*m)["alignment"] = mocap_alignment_to_json(a.value());
      }
    }
    if (refinement_current && m->contains("refined")) {
      nlohmann::json kept = m->at("refined");
      MocapMotion motion = mocap_motion_from_json(kept);
      move_mocap_motion(motion, move);
      const nlohmann::json again = mocap_motion_to_json(motion);
      kept["scale"] = again.at("scale");
      kept["frames"] = again.at("frames");
      kept["camera"] = camera_signature();  // the moved cameras
      (*m)["refined"] = std::move(kept);
    }
  }
  if (const auto r = project_.extra.find("rotomation"); r != project_.extra.end() && r->is_object()) {
    if (r->contains("setup")) {
      if (auto setup = roto_setup_from_json(r->at("setup")); setup.ok()) {
        move_roto_setup(setup.value(), move);
        (*r)["setup"] = roto_setup_to_json(setup.value());
      }
    }
    if (r->contains("solution")) {
      move_roto_solution((*r)["solution"], move);
    }
  }
  if (const auto all = project_.extra.find("deforming_objects"); all != project_.extra.end() && all->is_object()) {
    for (nlohmann::json& entry : *all) {
      if (auto s = deform_solution_from_json(entry); s.ok()) {
        move_deform_solution(s.value(), move);
        entry = deform_solution_to_json(s.value());
      }
    }
  }
}

}  // namespace librecam
