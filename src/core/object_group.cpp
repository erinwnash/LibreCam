#include "librecam/object_group.hpp"

#include <algorithm>
#include <map>
#include <set>

namespace librecam {

std::optional<Sophus::SE3d> ObjectSolution::relative_motion(int from, int to) const {
  const ObjectMotionFrame* a = nullptr;
  const ObjectMotionFrame* b = nullptr;
  for (const ObjectMotionFrame& m : motion) {
    if (m.frame == from) {
      a = &m;
    }
    if (m.frame == to) {
      b = &m;
    }
  }
  if (a == nullptr || b == nullptr) {
    return std::nullopt;
  }
  return b->world_from_object * a->world_from_object.inverse();
}

GroupValidation validate_groups(const std::vector<TrackGroup>& groups) {
  GroupValidation v;
  int cameras = 0;
  std::map<int, std::string> owner;
  for (const TrackGroup& g : groups) {
    if (g.kind == GroupKind::kCamera) {
      ++cameras;
      if (cameras > 1) {
        v.ok = false;
        v.message = "there can be only one camera group; \"" + g.name + "\" is a second";
        return v;
      }
    } else if (g.tracks.empty()) {
      v.ok = false;
      v.message = "object group \"" + g.name + "\" has no tracks";
      return v;
    }
    for (const int track : g.tracks) {
      const auto [it, inserted] = owner.emplace(track, g.name);
      if (!inserted) {
        v.ok = false;
        v.message = "track " + std::to_string(track) + " is in both \"" + it->second + "\" and \"" +
                    g.name + "\"";
        return v;
      }
    }
  }
  return v;
}

Result<std::vector<ObjectSolution>> solve_objects(const Project& project,
                                                  const std::vector<TrackGroup>& groups,
                                                  const ObjectOptions& options) {
  const GroupValidation valid = validate_groups(groups);
  if (!valid.ok) {
    return Error{"object groups: " + valid.message};
  }
  std::map<int, Sophus::SE3d> camera;
  for (const FramePose& p : project.poses) {
    camera[p.frame] = p.camera_from_world;
  }
  if (camera.empty()) {
    return Error{"object groups: the camera has no solved poses"};
  }
  std::map<int, const Track*> track_by_id;
  for (const Track& t : project.tracks) {
    track_by_id[t.id] = &t;
  }

  std::vector<ObjectSolution> solutions;
  for (const TrackGroup& group : groups) {
    if (group.kind != GroupKind::kObject) {
      continue;
    }
    // The object seen as a static scene by a virtual camera: reuse the incremental SfM.
    Project sub = project;
    sub.tracks.clear();
    sub.poses.clear();
    sub.points.clear();
    for (const int id : group.tracks) {
      const auto t = track_by_id.find(id);
      if (t != track_by_id.end()) {
        sub.tracks.push_back(*t->second);
      }
    }
    // The object's known points (a survey or a model of the part), by track.
    std::map<int, Vec3> known;
    for (const int id : group.tracks) {
      if (const auto it = options.rigid.known_points.find(id); it != options.rigid.known_points.end()) {
        known[id] = it->second;
      }
    }
    ObjectSolution solution;
    solution.name = group.name;
    RigidObjectState state;
    const auto structure = solve_from_tracks(sub, options.sfm);
    if (!structure.ok()) {
      // A hard surface seen with little parallax often cannot be solved from its tracks alone; its known points can
      // still place it on every frame that sees four or more of them.
      if (known.size() < 4) {
        return Error{"object group \"" + group.name + "\": " + structure.error().message};
      }
      auto seeded = seed_from_known_points(project, group.tracks, options.rigid);
      if (!seeded.ok()) {
        return Error{"object group \"" + group.name + "\": " + structure.error().message + "; " +
                     seeded.error().message};
      }
      state = std::move(seeded.value());
      solution.scale_known = true;
      solution.rigid.seeded_from_known = true;
      solution.rigid.used_known_geometry = true;
    } else {
      solution.rms_px = structure.value().rms_px;
      std::map<int, Vec3> point_of;
      for (const PointEntry& p : structure.value().project.points) {
        point_of[p.track_id] = p.position;
      }
      for (const ObjectScale& s : options.scales) {
        const auto a = point_of.find(s.track_a);
        const auto b = point_of.find(s.track_b);
        if (a != point_of.end() && b != point_of.end() && s.distance > 0.0) {
          const double measured = (a->second - b->second).norm();
          if (measured > 1e-9) {
            solution.scale = s.distance / measured;
            solution.scale_known = true;
            break;
          }
        }
      }
      for (const auto& [id, p] : point_of) {
        state.points[id] = solution.scale * p;
      }
      // camera_from_object (object frame = the virtual first camera), scaled.
      for (const FramePose& virtual_camera : structure.value().project.poses) {
        if (camera.contains(virtual_camera.frame)) {
          state.camera_from_object[virtual_camera.frame] = Sophus::SE3d(
              virtual_camera.camera_from_world.so3(), solution.scale * virtual_camera.camera_from_world.translation());
        }
      }
    }

    if (options.refine) {
      RigidObjectState refined = state;
      RigidObjectOptions rigid = options.rigid;
      rigid.known_points = known;
      auto report = refine_rigid_object(project, group.tracks, refined, rigid);
      if (report.ok()) {
        const bool seeded = solution.rigid.seeded_from_known;
        state = std::move(refined);
        solution.rigid = std::move(report.value());
        solution.rigid.seeded_from_known = seeded;
        solution.rigid.used_known_geometry = solution.rigid.used_known_geometry || seeded;
        solution.refined = true;
        solution.rms_px = solution.rigid.rms_px;
        if (solution.rigid.used_known_geometry && !seeded) {
          solution.scale *= solution.rigid.aligned_scale;
          solution.scale_known = true;
        }
      } else {
        solution.refine_note = report.error().message;
      }
    }

    for (const auto& [id, p] : state.points) {
      solution.points.push_back(PointEntry{.track_id = id, .position = p});
    }
    // Object to world: world_from_camera * camera_from_object.
    for (const auto& [frame, camera_from_object] : state.camera_from_object) {
      const auto real = camera.find(frame);
      if (real != camera.end()) {
        solution.motion.push_back(ObjectMotionFrame{frame, real->second.inverse() * camera_from_object});
      }
    }
    std::sort(
        solution.motion.begin(), solution.motion.end(),
        [](const ObjectMotionFrame& a, const ObjectMotionFrame& b) { return a.frame < b.frame; });
    solutions.push_back(std::move(solution));
  }
  return solutions;
}

std::map<int, Vec2> predict_object_tracks(const std::vector<ObjectSolution>& objects, const Project& project,
                                          int frame) {
  std::map<int, Sophus::SE3d> camera;
  for (const FramePose& p : project.poses) {
    camera[p.frame] = p.camera_from_world;
  }
  std::map<int, Vec2> out;
  for (const ObjectSolution& o : objects) {
    std::map<int, Sophus::SE3d> motion;
    for (const ObjectMotionFrame& m : o.motion) {
      motion[m.frame] = m.world_from_object;
    }
    for (const PointEntry& p : o.points) {
      if (const auto uv = predict_object_track(motion, p.position, project.camera, camera, frame)) {
        out[p.track_id] = *uv;
      }
    }
  }
  return out;
}

}  // namespace librecam
