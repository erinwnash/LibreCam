// The set scan after the world is aligned to it: where its points are in the world, the QC distance check, and a
// re-solve that uses it (scan_solve.hpp). Kept apart from session.cpp, which is at the object-file limit of one
// compiler.

#include <algorithm>
#include <string>

#include "librecam/scan_solve.hpp"
#include "session/session.hpp"

namespace librecam {

std::optional<ScanCloud> Session::scan_in_world() const {
  const auto record = project_.extra.find("scan");
  if (record == project_.extra.end() || !record->is_object() || !record->value("aligned", false)) {
    return std::nullopt;
  }
  const ScanCloud* cloud = scan();
  if (cloud == nullptr) {
    return std::nullopt;
  }
  // The world took the scan's place about the scan's origin: its offsets are world coordinates, in metres.
  ScanCloud world = *cloud;
  world.origin = Vec3::Zero();
  return world;
}

Result<ScanCheck> Session::scan_check(double reach_m) const {
  const auto world = scan_in_world();
  if (!world) {
    return Error{"load a scan and align the world to it first"};
  }
  return check_against_scan(project_.points, *world, reach_m);
}

Result<ScanSolve> Session::solve_with_scan(const ScanSolveOptions& requested) {
  const auto world = scan_in_world();
  if (!world) {
    return Error{"load a scan and align the world to it first"};
  }
  ScanSolveOptions options = requested;
  options.solve_focal = options.solve_focal && project_.camera.source != ParamSource::kKnown;
  auto solved = librecam::solve_with_scan(pinhole_project(), *world, options);
  if (!solved.ok()) {
    return solved.error();
  }
  const ScanSolve& s = solved.value();
  push_world_undo();
  for (FramePose& p : project_.poses) {
    for (const FramePose& q : s.poses) {
      if (q.frame == p.frame) {
        p.camera_from_world = q.camera_from_world;
      }
    }
  }
  for (PointEntry& p : project_.points) {
    for (const PointEntry& q : s.points) {
      if (q.track_id == p.track_id) {
        p.position = q.position;
      }
    }
  }
  if (options.solve_focal && project_.camera.fx > 0.0) {
    const double k = s.focal_px / project_.camera.fx;
    project_.camera.fx *= k;
    project_.camera.fy *= k;
    project_.camera.source = ParamSource::kSolved;
  }
  project_.extra["scan_solve"] = {{"matches", s.matches}, {"median_m", s.after.median}, {"rms_px", s.rms_px}};
  edited_ = true;
  return solved;
}

std::vector<Vec3> Session::scan_points(std::size_t at_most) const {
  std::vector<Vec3> out;
  const auto world = scan_in_world();
  if (!world || at_most == 0) {
    return out;
  }
  const std::size_t step = std::max<std::size_t>(1, world->size() / at_most);
  for (std::size_t i = 0; i < world->size(); i += step) {
    out.push_back(world->point(i));
  }
  return out;
}

void Session::add_fits_to_scene(SceneData& out) const {
  // The mocap skeleton and the rig, posed per frame; deforming points; the scan or the depth pass's rough set.
  if (const MocapClip* clip = mocap_clip(); clip != nullptr && mocap_alignment()) {
    SceneData::Skeleton s;
    s.name = "mocap";
    for (std::size_t j = 0; j < clip->joints.size(); ++j) {
      if (clip->joints[j].parent >= 0) {
        s.bones.emplace_back(clip->joints[j].parent, static_cast<int>(j));
      }
    }
    for (auto& [frame, pose] : mocap_motion().frames) {
      s.frames[frame] = std::move(pose.positions);
    }
    out.skeletons.push_back(std::move(s));
  }
  if (const auto setup = rotomation_setup()) {
    SceneData::Skeleton s;
    s.name = "rig";
    for (std::size_t j = 0; j < setup->rig.joints.size(); ++j) {
      if (setup->rig.joints[j].parent >= 0) {
        s.bones.emplace_back(setup->rig.joints[j].parent, static_cast<int>(j));
      }
    }
    for (const FramePose& p : project_.poses) {
      if (const auto pose = rig_pose(p.frame)) {
        for (const Sophus::SE3d& joint : forward_kinematics(setup->rig, *pose)) {
          s.frames[p.frame].push_back(joint.translation());
        }
      }
    }
    if (!s.frames.empty()) {
      out.skeletons.push_back(std::move(s));
    }
  }
  for (const auto& group : point_groups()) {
    if (const auto deform = deforming_group(group.id)) {
      SceneData::Skeleton s;
      s.name = group.name;
      for (const auto& [frame, pose] : deform->world_from_object) {
        for (const auto& [track, rest] : deform->rest) {
          if (const auto x = deform->world_position(track, frame)) {
            s.frames[frame].push_back(*x);
          }
        }
      }
      out.skeletons.push_back(std::move(s));
    }
  }
  out.cloud = scan_points(120000);
  if (out.cloud.empty()) {
    if (const DepthScene* depth = depth_scene()) {
      const std::size_t step = std::max<std::size_t>(1, depth->cloud.points.size() / 120000);
      for (std::size_t i = 0; i < depth->cloud.points.size(); i += step) {
        out.cloud.push_back(depth->cloud.points[i].position);
      }
    }
  }
}

}  // namespace librecam
