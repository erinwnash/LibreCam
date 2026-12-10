// Deforming objects and rotomation in the session (deform_object.hpp, articulated.hpp): solved on request and
// kept in the project's extra fields ("deforming_objects", "rotomation"). Kept apart from session.cpp, which is
// at the object-file limit of one compiler.

#include <algorithm>
#include <optional>
#include <string>

#include "session/session.hpp"

namespace librecam {

Result<DeformSolution> Session::solve_deforming_group(int group, const DeformOptions& options) {
  const std::vector<PointGroup> groups = point_groups();
  const auto g = std::ranges::find_if(groups, [&](const PointGroup& pg) { return pg.id == group; });
  if (g == groups.end()) {
    return Error{"no group " + std::to_string(group)};
  }
  const ObjectSolution* object = nullptr;
  for (const ObjectSolution& o : object_solutions()) {
    if (o.name == g->name) {
      object = &o;
    }
  }
  if (object == nullptr) {
    const std::string note = object_note();
    return Error{"group \"" + g->name + "\" has no solved motion yet" + (note.empty() ? "" : ": " + note)};
  }
  std::vector<int> tracks;
  for (const Tracker& t : project_.trackers) {
    if (t.point_group == group) {
      tracks.push_back(t.id);
    }
  }
  std::map<int, Sophus::SE3d> motion;
  for (const ObjectMotionFrame& m : object->motion) {
    motion[m.frame] = m.world_from_object;
  }
  std::map<int, Vec3> rest;
  for (const PointEntry& p : object->points) {
    rest[p.track_id] = p.position;
  }
  DeformOptions o = options;
  for (const auto& [track, p] : object_known_points()) {
    if (std::ranges::find(tracks, track) != tracks.end()) {
      o.rigid_tracks.insert(track);  // a known point is a measured, rigid point of the object
    }
  }
  auto solved = solve_deformation(pinhole_project(), tracks, motion, rest, o);
  if (!solved.ok()) {
    return solved.error();
  }
  nlohmann::json all = project_.extra.value("deforming_objects", nlohmann::json::object());
  if (!all.is_object()) {
    all = nlohmann::json::object();
  }
  all[std::to_string(group)] = deform_solution_to_json(solved.value());
  project_.extra["deforming_objects"] = std::move(all);
  edited_ = true;
  return solved;
}

std::optional<DeformSolution> Session::deforming_group(int group) const {
  const auto all = project_.extra.find("deforming_objects");
  if (all == project_.extra.end() || !all->is_object() || !all->contains(std::to_string(group))) {
    return std::nullopt;
  }
  auto s = deform_solution_from_json(all->at(std::to_string(group)));
  if (!s.ok()) {
    return std::nullopt;  // a damaged entry is left in the file as it is and not used
  }
  return std::move(s.value());
}

Status Session::clear_deforming_group(int group) {
  const auto all = project_.extra.find("deforming_objects");
  if (all == project_.extra.end() || !all->is_object() || all->erase(std::to_string(group)) == 0) {
    return Error{"group " + std::to_string(group) + " has no deformation"};
  }
  if (all->empty()) {
    project_.extra.erase("deforming_objects");
  }
  edited_ = true;
  return ok_status();
}

std::optional<RotoSetup> Session::rotomation_setup() const {
  const auto r = project_.extra.find("rotomation");
  if (r == project_.extra.end() || !r->is_object() || !r->contains("setup")) {
    return std::nullopt;
  }
  auto s = roto_setup_from_json(r->at("setup"));
  if (!s.ok()) {
    return std::nullopt;
  }
  return std::move(s.value());
}

Status Session::set_rotomation_setup(const std::optional<RotoSetup>& setup) {
  if (!setup) {
    project_.extra.erase("rotomation");
    edited_ = true;
    return ok_status();
  }
  if (const Status valid = validate_rig(setup->rig); !valid.ok()) {
    return valid;
  }
  // Round-trip through the stored form, so what is kept is exactly what will be read back.
  const nlohmann::json j = roto_setup_to_json(*setup);
  if (auto back = roto_setup_from_json(j); !back.ok()) {
    return back.error();
  }
  nlohmann::json r = project_.extra.value("rotomation", nlohmann::json::object());
  if (!r.is_object()) {
    r = nlohmann::json::object();
  }
  r["setup"] = j;
  r.erase("solution");  // a changed rig, binding or key makes the old fit stale
  project_.extra["rotomation"] = std::move(r);
  edited_ = true;
  return ok_status();
}

Status Session::set_rotomation_key(int frame, int joint, const std::optional<Vec3>& angles_deg) {
  auto setup = rotomation_setup();
  if (!setup) {
    return Error{"there is no rig"};
  }
  if (joint < 0 || joint >= static_cast<int>(setup->rig.joints.size())) {
    return Error{"the rig has no joint " + std::to_string(joint)};
  }
  if (angles_deg) {
    if (!angles_deg->allFinite()) {
      return Error{"a key is three finite angles"};
    }
    setup->keys.angles_deg[frame][joint] = *angles_deg;
  } else {
    const auto f = setup->keys.angles_deg.find(frame);
    if (f == setup->keys.angles_deg.end() || f->second.erase(joint) == 0) {
      return Error{"no key there"};
    }
    if (f->second.empty()) {
      setup->keys.angles_deg.erase(f);
    }
  }
  return set_rotomation_setup(setup);
}

Result<RotoSolution> Session::solve_rig(int first, int last, const RotoOptions& options) {
  const auto setup = rotomation_setup();
  if (!setup) {
    return Error{"there is no rig"};
  }
  if (project_.poses.empty()) {
    return Error{"solve the camera first"};
  }
  RotoOptions o = options;
  o.first_frame = first;
  o.last_frame = last;
  auto solved = solve_rotomation(pinhole_project(), *setup, o);
  if (!solved.ok()) {
    return solved.error();
  }
  project_.extra["rotomation"]["solution"] = roto_solution_to_json(solved.value());
  edited_ = true;
  return solved;
}

std::optional<nlohmann::json> Session::rotomation_solution() const {
  const auto r = project_.extra.find("rotomation");
  if (r == project_.extra.end() || !r->is_object() || !r->contains("solution")) {
    return std::nullopt;
  }
  return std::optional<nlohmann::json>(std::in_place, r->at("solution"));
}

}  // namespace librecam
