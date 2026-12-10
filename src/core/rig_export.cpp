#include "librecam/rig_export.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>

namespace librecam {

namespace {

double nearest_turn(double angle, double near) {
  return angle + 360.0 * std::round((near - angle) / 360.0);
}

}  // namespace

MocapClip rig_clip(const Rig& rig) {
  MocapClip clip;
  clip.name = rig.name;
  clip.format = "bvh";
  for (const RigJoint& j : rig.joints) {
    MocapJoint out;
    out.name = j.name;
    out.parent = j.parent;
    out.offset = j.offset;
    if (j.parent < 0) {
      out.channels = {BvhChannel::kXposition, BvhChannel::kYposition, BvhChannel::kZposition};
    }
    // R = Rz * Ry * Rx: BVH applies the listed channels left to right.
    out.channels.insert(out.channels.end(),
                        {BvhChannel::kZrotation, BvhChannel::kYrotation, BvhChannel::kXrotation});
    out.first_channel = clip.channel_count;
    clip.channel_count += static_cast<int>(out.channels.size());
    clip.joints.push_back(std::move(out));
  }
  clip.motion.emplace_back(static_cast<std::size_t>(clip.channel_count), 0.0);
  return clip;
}

MocapMotion rig_motion(const Rig& rig, const std::map<int, RigPose>& poses) {
  MocapMotion motion;
  for (const auto& [frame, pose] : poses) {
    MocapPose out;
    for (const Sophus::SE3d& joint : forward_kinematics(rig, pose)) {
      out.positions.push_back(joint.translation());
      out.rotations.push_back(joint.rotationMatrix());
    }
    motion.frames.emplace(frame, std::move(out));
  }
  return motion;
}

std::map<int, RigPose> rig_poses(const nlohmann::json& solution) {
  std::map<int, RigPose> out;
  const auto vec = [](const nlohmann::json& v) {
    return Vec3(v.at(0).get<double>(), v.at(1).get<double>(), v.at(2).get<double>());
  };
  try {
    for (const auto& f : solution.at("frames")) {
      RigPose pose;
      pose.root_translation = vec(f.at("root"));
      for (const auto& a : f.at("angles")) {
        pose.angles_deg.push_back(vec(a));
      }
      out.emplace(f.at("frame").get<int>(), std::move(pose));
    }
  } catch (const nlohmann::json::exception&) {
    out.clear();
  }
  return out;
}

Vec3 joint_angles_near(const Eigen::Matrix3d& rotation, const Vec3& near) {
  const Vec3 a = joint_angles(rotation);
  const Vec3 b(a.x() + 180.0, 180.0 - a.y(), a.z() + 180.0);  // the same turn written the other way
  const auto wrapped = [&](const Vec3& v) {
    return Vec3(nearest_turn(v.x(), near.x()), nearest_turn(v.y(), near.y()), nearest_turn(v.z(), near.z()));
  };
  const Vec3 first = wrapped(a);
  const Vec3 second = wrapped(b);
  return (first - near).squaredNorm() <= (second - near).squaredNorm() ? first : second;
}

Result<RotoSetup> rig_from_mocap(const MocapClip& clip, const MocapMotion& motion,
                                 const std::vector<MocapBinding>& bindings, int key_stride) {
  if (!clip.has_motion()) {
    return Error{"only a BVH clip can become a rig: joint positions alone do not say how a bone is twisted"};
  }
  if (motion.frames.empty() || motion.frames.begin()->second.rotations.size() != clip.joints.size()) {
    return Error{"align the clip first"};
  }
  if (std::ranges::count_if(clip.joints, [](const MocapJoint& j) { return j.parent < 0; }) != 1) {
    return Error{"a rig has one root; this clip has more"};
  }
  const MocapPose& first = motion.frames.begin()->second;
  RotoSetup setup;
  setup.rig.name = clip.name;
  std::vector<Vec3> previous;
  for (std::size_t n = 0; n < clip.joints.size(); ++n) {
    RigJoint j;
    j.name = clip.joints[n].name;
    j.parent = clip.joints[n].parent;
    Eigen::Matrix3d local = first.rotations[n];
    if (j.parent >= 0) {
      const auto p = static_cast<std::size_t>(j.parent);
      j.offset = first.rotations[p].transpose() * (first.positions[n] - first.positions[p]);
      local = first.rotations[p].transpose() * first.rotations[n];
    }
    j.rest_deg = joint_angles(local);
    // Wide limits: the clip's turns are carried as they are, past 180 degrees where they run on.
    j.min_deg = Vec3::Constant(-3600.0);
    j.max_deg = Vec3::Constant(3600.0);
    if (clip.joints[n].end_site) {
      j.free = {false, false, false};
    }
    previous.push_back(j.rest_deg);
    setup.rig.joints.push_back(std::move(j));
  }
  const int stride = std::max(1, key_stride);
  const int start = motion.frames.begin()->first;
  const int end = motion.frames.rbegin()->first;
  for (const auto& [frame, pose] : motion.frames) {
    const bool key = (frame - start) % stride == 0 || frame == end;
    for (std::size_t n = 0; n < setup.rig.joints.size(); ++n) {
      const int p = setup.rig.joints[n].parent;
      const Eigen::Matrix3d local =
          p < 0 ? pose.rotations[n]
                : Eigen::Matrix3d(pose.rotations[static_cast<std::size_t>(p)].transpose() * pose.rotations[n]);
      // Every frame keeps the angles continuous; only key frames are kept.
      previous[n] = joint_angles_near(local, previous[n]);
      if (key && !clip.joints[n].end_site) {
        setup.keys.angles_deg[frame][static_cast<int>(n)] = previous[n];
      }
    }
    if (key && pose.positions[0].allFinite()) {
      setup.keys.root_translation[frame] = pose.positions[0];
    }
  }
  std::set<int> bound;
  for (const MocapBinding& b : bindings) {
    if (b.joint >= 0 && b.joint < static_cast<int>(setup.rig.joints.size()) && bound.insert(b.track).second) {
      setup.bindings.push_back(RigBinding{b.track, b.joint, Vec3::Zero(), true});
    }
  }
  if (const Status valid = validate_rig(setup.rig); !valid.ok()) {
    return valid.error();
  }
  return setup;
}

Result<std::pair<int, Vec3>> pose_towards(const Rig& rig, const RigPose& pose, int joint, const Vec3& target) {
  if (joint <= 0 || joint >= static_cast<int>(rig.joints.size())) {
    return Error{"drag a joint below the root: it turns the joint above"};
  }
  const int parent = rig.joints[static_cast<std::size_t>(joint)].parent;
  const std::vector<Sophus::SE3d> frames = forward_kinematics(rig, pose);
  const Sophus::SE3d& above = frames[static_cast<std::size_t>(parent)];
  const Vec3 was = frames[static_cast<std::size_t>(joint)].translation() - above.translation();
  const Vec3 wanted = target - above.translation();
  if (was.norm() < 1e-12 || wanted.norm() < 1e-12) {
    return Error{"that joint sits on the one above it: there is no bone to turn"};
  }
  const Eigen::Matrix3d turn = Eigen::Quaterniond::FromTwoVectors(was, wanted).toRotationMatrix();
  const int grand = rig.joints[static_cast<std::size_t>(parent)].parent;
  const Eigen::Matrix3d base = grand < 0 ? Eigen::Matrix3d(Eigen::Matrix3d::Identity())
                                         : frames[static_cast<std::size_t>(grand)].rotationMatrix();
  const RigJoint& j = rig.joints[static_cast<std::size_t>(parent)];
  const Vec3 now = static_cast<std::size_t>(parent) < pose.angles_deg.size()
                       ? pose.angles_deg[static_cast<std::size_t>(parent)]
                       : j.rest_deg;
  Vec3 angles = joint_angles_near(base.transpose() * turn * above.rotationMatrix(), now);
  for (int a = 0; a < 3; ++a) {
    angles[a] = j.free[static_cast<std::size_t>(a)] ? std::clamp(angles[a], j.min_deg[a], j.max_deg[a]) : j.rest_deg[a];
  }
  return std::pair<int, Vec3>(parent, angles);
}

Result<std::string> points_usda(const std::map<int, std::map<int, Vec3>>& frames, double fps,
                                const Eigen::Matrix3d& out_from_world, double out_scale, const std::string& up,
                                double meters_per_unit) {
  std::set<int> ids;
  for (const auto& [frame, points] : frames) {
    for (const auto& [id, x] : points) {
      ids.insert(id);
    }
  }
  if (ids.empty()) {
    return Error{"there are no points to write"};
  }
  if (!(fps > 0.0) || !(out_scale > 0.0) || !(meters_per_unit > 0.0) || (up != "Y" && up != "Z")) {
    return Error{"the frame rate, scale, units and up axis must be valid"};
  }
  // A point not yet seen starts where it is first seen.
  std::map<int, Vec3> last;
  for (const auto& [frame, points] : frames) {
    for (const auto& [id, x] : points) {
      last.try_emplace(id, x);
    }
  }
  std::ostringstream out;
  out.precision(9);
  out << "#usda 1.0\n(\n    defaultPrim = \"Points\"\n    upAxis = \"" << up << "\"\n    metersPerUnit = "
      << meters_per_unit << "\n    startTimeCode = " << frames.begin()->first
      << "\n    endTimeCode = " << frames.rbegin()->first << "\n    timeCodesPerSecond = " << fps
      << "\n    framesPerSecond = " << fps << "\n)\n\ndef Points \"Points\"\n{\n    int64[] ids = [";
  const char* comma = "";
  for (const int id : ids) {
    out << comma << id;
    comma = ", ";
  }
  out << "]\n    point3f[] points.timeSamples = {";
  for (const auto& [frame, points] : frames) {
    out << "\n        " << frame << ": [";
    comma = "";
    for (const int id : ids) {
      if (const auto at = points.find(id); at != points.end() && at->second.allFinite()) {
        last[id] = at->second;
      }
      const Vec3 p = out_scale * (out_from_world * last.at(id));
      out << comma << "(" << p.x() << ", " << p.y() << ", " << p.z() << ")";
      comma = ", ";
    }
    out << "],";
  }
  out << "\n    }\n}\n";
  return out.str();
}

}  // namespace librecam
