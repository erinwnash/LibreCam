// The rotomation rig and deforming points through the session (rig_export.hpp): a mocap clip made into a rig, posing
// by dragging a joint, and the exports. Kept apart from session.cpp, which is at the object-file limit of one
// compiler.

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "librecam/output_guard.hpp"
#include "librecam/rig_export.hpp"
#include "session/session.hpp"

namespace librecam {

namespace {

std::string file_stem(const std::string& name) {
  std::string out;
  for (const char c : name) {
    const bool plain = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' ||
                       c == '_' || (c == '.' && !out.empty());
    out += plain ? c : '_';
  }
  return out.empty() ? std::string("shot") : out;
}

/// The keyed value on a frame: between keys, blended; beyond them, held.
std::optional<Vec3> keyed(const std::map<int, Vec3>& keys, int frame) {
  if (keys.empty()) {
    return std::nullopt;
  }
  const auto after = keys.lower_bound(frame);
  if (after == keys.end()) {
    return keys.rbegin()->second;
  }
  if (after->first == frame || after == keys.begin()) {
    return after->second;
  }
  const auto before = std::prev(after);
  const double t = static_cast<double>(frame - before->first) / (after->first - before->first);
  return Vec3((1.0 - t) * before->second + t * after->second);
}

}  // namespace

std::optional<RigPose> Session::rig_pose(int frame) const {
  const auto setup = rotomation_setup();
  if (!setup) {
    return std::nullopt;
  }
  if (const auto solution = rotomation_solution()) {
    const std::map<int, RigPose> poses = rig_poses(*solution);
    if (const auto at = poses.find(frame); at != poses.end()) {
      return at->second;
    }
  }
  // Not fitted here: where the keys put it, when they place the root at all.
  RigPose pose = rest_pose(setup->rig);
  const auto root = keyed(setup->keys.root_translation, frame);
  if (!root) {
    return std::nullopt;
  }
  pose.root_translation = *root;
  for (std::size_t j = 0; j < setup->rig.joints.size(); ++j) {
    std::map<int, Vec3> keys;
    for (const auto& [f, by_joint] : setup->keys.angles_deg) {
      if (const auto k = by_joint.find(static_cast<int>(j)); k != by_joint.end()) {
        keys[f] = k->second;
      }
    }
    if (const auto a = keyed(keys, frame)) {
      pose.angles_deg[j] = *a;
    }
  }
  return pose;
}

Status Session::rig_from_clip(int key_stride) {
  const MocapClip* clip = mocap_clip();
  if (clip == nullptr) {
    return Error{"load a mocap clip first"};
  }
  auto setup = rig_from_mocap(*clip, mocap_motion(), mocap_bindings(), key_stride);
  if (!setup.ok()) {
    return setup.error();
  }
  return set_rotomation_setup(std::move(setup.value()));
}

Status Session::drag_rig_joint(int frame, int joint, const Vec2& uv, bool undistorted) {
  auto setup = rotomation_setup();
  const auto pose = rig_pose(frame);
  if (!setup || !pose) {
    return Error{"there is no posed rig on this frame"};
  }
  const FramePose* camera = nullptr;
  for (const FramePose& p : project_.poses) {
    if (p.frame == frame) {
      camera = &p;
    }
  }
  if (camera == nullptr || joint < 0 || joint >= static_cast<int>(setup->rig.joints.size())) {
    return Error{"the camera is not solved on this frame"};
  }
  // The place under the mouse, as far away as the joint is now.
  const Vec2 ideal = undistorted ? uv : undistort_point(uv);
  const Intrinsics k = intrinsics_at(frame);
  const double depth = (camera->camera_from_world * forward_kinematics(setup->rig, *pose)[static_cast<std::size_t>(joint)]
                                                        .translation())
                           .z();
  if (!(depth > 0.0)) {
    return Error{"that joint is behind the camera"};
  }
  const Vec3 target = camera->camera_from_world.inverse() *
                      Vec3((ideal.x() - k.cx) / k.fx * depth, (ideal.y() - k.cy) / k.fy * depth, depth);
  const auto turned = pose_towards(setup->rig, *pose, joint, target);
  if (!turned.ok()) {
    return turned.error();
  }
  const auto [parent, angles] = turned.value();
  // The new key, and the shown fit carried along so the pose stays on screen until the rig is fitted again.
  std::optional<nlohmann::json> solution = rotomation_solution();
  setup->keys.angles_deg[frame][parent] = angles;
  if (parent == 0) {
    setup->keys.root_translation[frame] = pose->root_translation;
  }
  if (const Status set = set_rotomation_setup(std::move(*setup)); !set.ok()) {
    return set;
  }
  if (solution && solution->contains("frames")) {
    for (auto& f : (*solution)["frames"]) {
      if (f.value("frame", frame + 1) == frame && f.contains("angles") &&
          parent < static_cast<int>(f["angles"].size())) {
        f["angles"][static_cast<std::size_t>(parent)] = {angles.x(), angles.y(), angles.z()};
      }
    }
    project_.extra["rotomation"]["solution"] = std::move(*solution);
  }
  return ok_status();
}

Result<std::vector<std::string>> Session::export_rig(const std::filesystem::path& folder, const std::string& name,
                                                     bool z_up, double scale) const {
  const auto setup = rotomation_setup();
  const auto solution = rotomation_solution();
  std::map<int, RigPose> poses = solution ? rig_poses(*solution) : std::map<int, RigPose>{};
  if (poses.empty()) {
    for (const FramePose& p : project_.poses) {
      if (const auto pose = rig_pose(p.frame)) {
        poses[p.frame] = *pose;
      }
    }
  }
  if (!setup || poses.empty()) {
    return Error{"there is no posed rig: load one and fit it, or make one from a clip"};
  }
  const Eigen::Matrix3d axes = export_axes(z_up);
  const MocapClip clip = rig_clip(setup->rig);
  const MocapMotion motion = rig_motion(setup->rig, poses);
  const double rate = fps() > 0.0 ? fps() : 24.0;
  const auto bvh = motion_bvh(clip, motion, rate, axes, scale);
  if (!bvh.ok()) {
    return bvh.error();
  }
  const auto usd = motion_usda(clip, motion, rate, axes, scale, z_up ? "Z" : "Y",
                               meters_per_unit(project_units(project_)));
  if (!usd.ok()) {
    return usd.error();
  }
  const std::string stem = file_stem(name);
  const std::vector<ManagedFile> files = {ManagedFile{stem + "_rig.bvh", bvh.value(), false},
                                          ManagedFile{stem + "_rig.usda", usd.value(), false}};
  if (const Status written = write_managed_files(folder, files); !written.ok()) {
    return written.error();
  }
  return std::vector<std::string>{files[0].name, files[1].name};
}

Result<std::vector<std::string>> Session::export_deforming_points(int group, const std::filesystem::path& folder,
                                                                  const std::string& name, bool z_up,
                                                                  double scale) const {
  const auto deform = deforming_group(group);
  if (!deform) {
    return Error{"group " + std::to_string(group) + " has no deformation: solve it first"};
  }
  std::map<int, std::map<int, Vec3>> frames;
  for (const auto& [frame, pose] : deform->world_from_object) {
    for (const auto& [track, rest] : deform->rest) {
      if (const auto x = deform->world_position(track, frame)) {
        frames[frame][track] = *x;
      }
    }
  }
  const auto usd = points_usda(frames, fps() > 0.0 ? fps() : 24.0, export_axes(z_up), scale, z_up ? "Z" : "Y",
                               meters_per_unit(project_units(project_)));
  if (!usd.ok()) {
    return usd.error();
  }
  const std::string file = file_stem(name) + "_points.usda";
  if (const Status written = write_managed_files(folder, {ManagedFile{file, usd.value(), false}}); !written.ok()) {
    return written.error();
  }
  return std::vector<std::string>{file};
}

}  // namespace librecam
