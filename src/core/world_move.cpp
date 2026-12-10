#include "librecam/world_move.hpp"

namespace librecam {

namespace {

Vec3 moved(const Similarity& m, const Vec3& x) {
  return m.scale * (m.rotation * x) + m.translation;
}

Vec3 turned_angles(const Similarity& m, const Vec3& angles_deg) {
  return joint_angles(m.rotation * joint_rotation(angles_deg));
}

Vec3 vec_of(const nlohmann::json& j) {
  return {j.at(0).get<double>(), j.at(1).get<double>(), j.at(2).get<double>()};
}

nlohmann::json json_of(const Vec3& v) {
  return {v.x(), v.y(), v.z()};
}

}  // namespace

void move_mocap_alignment(MocapAlignment& a, const Similarity& move) {
  a.scale *= move.scale;
  if (a.space == MocapSpace::kWorld) {
    a.rotation = move.rotation * a.rotation;
    a.translation = moved(move, a.translation);
    for (auto& [f, d] : a.drift) {
      d = move.scale * (move.rotation * d);
    }
    return;
  }
  // Camera coordinates grow with the world and do not turn with it.
  a.translation *= move.scale;
  for (auto& [f, d] : a.drift) {
    d *= move.scale;
  }
}

void move_mocap_motion(MocapMotion& motion, const Similarity& move) {
  motion.scale *= move.scale;
  for (auto& [f, pose] : motion.frames) {
    for (Vec3& x : pose.positions) {
      x = moved(move, x);
    }
    for (Eigen::Matrix3d& r : pose.rotations) {
      r = move.rotation * r;
    }
  }
}

void move_roto_setup(RotoSetup& setup, const Similarity& move) {
  for (RigJoint& j : setup.rig.joints) {
    j.offset *= move.scale;
  }
  for (RigBinding& b : setup.bindings) {
    b.local *= move.scale;
  }
  for (auto& [frame, t] : setup.keys.root_translation) {
    t = moved(move, t);
  }
  // The root's turn is in the world: its keys and rest turn with it.
  for (auto& [frame, by_joint] : setup.keys.angles_deg) {
    if (const auto root = by_joint.find(0); root != by_joint.end()) {
      root->second = turned_angles(move, root->second);
    }
  }
  if (!setup.rig.joints.empty()) {
    RigJoint& root = setup.rig.joints.front();
    const Vec3 rest = turned_angles(move, root.rest_deg);
    if ((rest.array() >= root.min_deg.array()).all() && (rest.array() <= root.max_deg.array()).all()) {
      root.rest_deg = rest;
    }
  }
}

void move_roto_solution(nlohmann::json& solution, const Similarity& move) {
  if (!solution.is_object()) {
    return;
  }
  if (const auto frames = solution.find("frames"); frames != solution.end() && frames->is_array()) {
    for (nlohmann::json& f : *frames) {
      if (f.contains("root")) {
        f["root"] = json_of(moved(move, vec_of(f.at("root"))));
      }
      if (f.contains("angles") && !f.at("angles").empty()) {
        f["angles"][0] = json_of(turned_angles(move, vec_of(f.at("angles").at(0))));
      }
    }
  }
  if (const auto tracks = solution.find("tracks"); tracks != solution.end() && tracks->is_array()) {
    for (nlohmann::json& t : *tracks) {
      if (t.contains("local")) {
        t["local"] = json_of(move.scale * vec_of(t.at("local")));
      }
    }
  }
}

void move_deform_solution(DeformSolution& s, const Similarity& move) {
  // The object's frame keeps its axes and takes the scale; its motion in the world takes the rest.
  for (auto& [track, rest] : s.rest) {
    rest *= move.scale;
  }
  for (auto& [track, modes] : s.mode_vectors) {
    for (Vec3& m : modes) {
      m *= move.scale;
    }
  }
  for (auto& [track, d] : s.track_motion) {
    d *= move.scale;
  }
  for (auto& [frame, pose] : s.world_from_object) {
    const Eigen::Matrix3d r = move.rotation * pose.rotationMatrix();
    pose = Sophus::SE3d(Sophus::SO3d::fitToSO3(r), moved(move, pose.translation()));
  }
}

}  // namespace librecam
