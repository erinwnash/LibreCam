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
    const auto structure = solve_from_tracks(sub, options.sfm);
    if (!structure.ok()) {
      return Error{"object group \"" + group.name + "\": " + structure.error().message};
    }
    ObjectSolution solution;
    solution.name = group.name;
    solution.rms_px = structure.value().rms_px;
    solution.points = structure.value().project.points;

    std::map<int, Vec3> point_of;
    for (const PointEntry& p : solution.points) {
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
    for (PointEntry& p : solution.points) {
      p.position *= solution.scale;
    }
    // camera_from_object (object frame = the virtual first camera), scaled; object to world.
    for (const FramePose& virtual_camera : structure.value().project.poses) {
      const auto real = camera.find(virtual_camera.frame);
      if (real == camera.end()) {
        continue;
      }
      const Sophus::SE3d camera_from_object(
          virtual_camera.camera_from_world.so3(),
          solution.scale * virtual_camera.camera_from_world.translation());
      solution.motion.push_back(
          ObjectMotionFrame{virtual_camera.frame, real->second.inverse() * camera_from_object});
    }
    std::sort(
        solution.motion.begin(), solution.motion.end(),
        [](const ObjectMotionFrame& a, const ObjectMotionFrame& b) { return a.frame < b.frame; });
    solutions.push_back(std::move(solution));
  }
  return solutions;
}

}  // namespace librecam
