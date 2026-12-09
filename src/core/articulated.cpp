#include "librecam/articulated.hpp"

#include <ceres/ceres.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

namespace librecam {

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;

template <typename T>
Eigen::Matrix<T, 3, 3> rotation_xyz(const T& x, const T& y, const T& z) {
  using std::cos;
  using std::sin;
  Eigen::Matrix<T, 3, 3> rx;
  rx << T(1), T(0), T(0), T(0), cos(x), -sin(x), T(0), sin(x), cos(x);
  Eigen::Matrix<T, 3, 3> ry;
  ry << cos(y), T(0), sin(y), T(0), T(1), T(0), -sin(y), T(0), cos(y);
  Eigen::Matrix<T, 3, 3> rz;
  rz << cos(z), -sin(z), T(0), sin(z), cos(z), T(0), T(0), T(0), T(1);
  return rz * ry * rx;
}

/// One joint of a binding's chain, as the cost sees it.
struct ChainLink {
  Vec3 offset = Vec3::Zero();
  std::array<bool, 3> free = {true, true, true};
  Vec3 fixed_rad = Vec3::Zero();  ///< Angles of the locked axes.
  int block = -1;                 ///< Index of its angle block among the cost's parameters; -1 when all locked.
};

/// Where a bound point lands on the plate: root position, the chain's free angles, the point on its joint.
struct BindingReprojection {
  BindingReprojection(std::vector<ChainLink> chain, int local_block, const Sophus::SE3d& camera_from_world,
                      const CameraDef& k, const Vec2& uv)
      : chain_(std::move(chain)),
        local_block_(local_block),
        r_(camera_from_world.rotationMatrix()),
        t_(camera_from_world.translation()),
        fx_(k.fx),
        fy_(k.fy),
        cx_(k.cx),
        cy_(k.cy),
        uv_(uv) {}

  template <typename T>
  bool operator()(T const* const* p, T* residual) const {
    Eigen::Matrix<T, 3, 1> x(p[local_block_][0], p[local_block_][1], p[local_block_][2]);
    for (int i = static_cast<int>(chain_.size()) - 1; i >= 0; --i) {
      const ChainLink& link = chain_[static_cast<std::size_t>(i)];
      std::array<T, 3> a;
      int used = 0;
      for (int axis = 0; axis < 3; ++axis) {
        if (link.free[static_cast<std::size_t>(axis)]) {
          a[static_cast<std::size_t>(axis)] = p[link.block][used++];
        } else {
          a[static_cast<std::size_t>(axis)] = T(link.fixed_rad[axis]);
        }
      }
      const Eigen::Matrix<T, 3, 1> offset =
          i == 0 ? Eigen::Matrix<T, 3, 1>(p[0][0], p[0][1], p[0][2]) : link.offset.cast<T>().eval();
      x = rotation_xyz(a[0], a[1], a[2]) * x + offset;
    }
    const Eigen::Matrix<T, 3, 1> xc = r_.cast<T>() * x + t_.cast<T>();
    const T z = xc.z() > T(1e-6) ? xc.z() : T(1e-6);
    residual[0] = T(fx_) * xc.x() / z + T(cx_) - T(uv_.x());
    residual[1] = T(fy_) * xc.y() / z + T(cy_) - T(uv_.y());
    return true;
  }

 private:
  std::vector<ChainLink> chain_;
  int local_block_;
  Eigen::Matrix3d r_;
  Vec3 t_;
  double fx_, fy_, cx_, cy_;
  Vec2 uv_;
};

/// Second difference of a block over three consecutive frames.
struct SecondDifference {
  SecondDifference(int size, double weight) : size_(size), weight_(weight) {}
  template <typename T>
  bool operator()(T const* const* p, T* residual) const {
    for (int i = 0; i < size_; ++i) {
      residual[i] = T(weight_) * (p[0][i] - T(2) * p[1][i] + p[2][i]);
    }
    return true;
  }

 private:
  int size_;
  double weight_;
};

int free_count(const RigJoint& j) {
  return static_cast<int>(std::ranges::count(j.free, true));
}

/// Joints from the root down to `joint`.
std::vector<int> chain_of(const Rig& rig, int joint) {
  std::vector<int> chain;
  for (int j = joint; j >= 0; j = rig.joints[static_cast<std::size_t>(j)].parent) {
    chain.push_back(j);
  }
  std::ranges::reverse(chain);
  return chain;
}

/// Linear interpolation between keyed values by frame, held beyond the ends.
template <typename V>
std::optional<V> interpolate_keys(const std::map<int, V>& keys, int frame) {
  if (keys.empty()) {
    return std::nullopt;
  }
  const auto after = keys.lower_bound(frame);
  if (after != keys.end() && after->first == frame) {
    return after->second;
  }
  if (after == keys.begin()) {
    return after->second;
  }
  if (after == keys.end()) {
    return std::prev(after)->second;
  }
  const auto before = std::prev(after);
  const double t = static_cast<double>(frame - before->first) / (after->first - before->first);
  return V(before->second + t * (after->second - before->second));
}

Vec3 clamp_angles(const RigJoint& j, const Vec3& deg) {
  Vec3 out = deg;
  for (int a = 0; a < 3; ++a) {
    out[a] = j.free[static_cast<std::size_t>(a)] ? std::clamp(deg[a], j.min_deg[a], j.max_deg[a]) : j.rest_deg[a];
  }
  return out;
}

nlohmann::json vec_json(const Vec3& v) {
  return {v.x(), v.y(), v.z()};
}

Vec3 vec_from(const nlohmann::json& j) {
  if (!j.is_array() || j.size() != 3) {
    throw nlohmann::json::type_error::create(302, "a vector needs three numbers", &j);
  }
  return {j.at(0).get<double>(), j.at(1).get<double>(), j.at(2).get<double>()};
}

}  // namespace

Status validate_rig(const Rig& rig) {
  if (rig.joints.empty()) {
    return Error{"rig: it has no joints"};
  }
  int roots = 0;
  for (std::size_t i = 0; i < rig.joints.size(); ++i) {
    const RigJoint& j = rig.joints[i];
    if (j.parent == -1) {
      ++roots;
      if (i != 0) {
        return Error{"rig: the root must be the first joint"};
      }
    } else if (j.parent < 0 || j.parent >= static_cast<int>(i)) {
      return Error{"rig: joint \"" + j.name + "\" must come after its parent"};
    }
    if (!j.offset.allFinite() || !j.min_deg.allFinite() || !j.max_deg.allFinite() || !j.rest_deg.allFinite()) {
      return Error{"rig: joint \"" + j.name + "\" has a number that is not finite"};
    }
    for (int a = 0; a < 3; ++a) {
      if (j.free[static_cast<std::size_t>(a)] &&
          (j.min_deg[a] > j.max_deg[a] || j.rest_deg[a] < j.min_deg[a] || j.rest_deg[a] > j.max_deg[a])) {
        return Error{"rig: joint \"" + j.name + "\" has limits that do not hold its rest angles"};
      }
    }
  }
  if (roots != 1) {
    return Error{"rig: it must have exactly one root"};
  }
  return ok_status();
}

Eigen::Matrix3d joint_rotation(const Vec3& angles_deg) {
  return rotation_xyz(angles_deg.x() * kDeg, angles_deg.y() * kDeg, angles_deg.z() * kDeg);
}

Vec3 joint_angles(const Eigen::Matrix3d& r) {
  // R = Rz Ry Rx: r20 = -sin y, r21 = cos y sin x, r22 = cos y cos x, r10 = sin z cos y, r00 = cos z cos y.
  const double y = std::asin(std::clamp(-r(2, 0), -1.0, 1.0));
  double x = 0.0;
  double z = 0.0;
  if (std::abs(std::cos(y)) > 1e-9) {
    x = std::atan2(r(2, 1), r(2, 2));
    z = std::atan2(r(1, 0), r(0, 0));
  } else {
    x = std::atan2(-r(1, 2), r(1, 1));  // gimbal lock: all the turn about X
  }
  return Vec3(x, y, z) / kDeg;
}

RigPose rest_pose(const Rig& rig) {
  RigPose p;
  for (const RigJoint& j : rig.joints) {
    p.angles_deg.push_back(j.rest_deg);
  }
  return p;
}

std::vector<Sophus::SE3d> forward_kinematics(const Rig& rig, const RigPose& pose) {
  std::vector<Sophus::SE3d> out(rig.joints.size());
  for (std::size_t i = 0; i < rig.joints.size(); ++i) {
    const RigJoint& j = rig.joints[i];
    const Vec3 angles = i < pose.angles_deg.size() ? pose.angles_deg[i] : j.rest_deg;
    const Sophus::SO3d r(Sophus::SO3d::fitToSO3(joint_rotation(angles)));
    if (j.parent < 0) {
      out[i] = Sophus::SE3d(r, pose.root_translation);
    } else {
      out[i] = out[static_cast<std::size_t>(j.parent)] * Sophus::SE3d(r, j.offset);
    }
  }
  return out;
}

Result<RotoSolution> solve_rotomation(const Project& project, const RotoSetup& setup, const RotoOptions& options) {
  const Rig& rig = setup.rig;
  if (const Status valid = validate_rig(rig); !valid.ok()) {
    return valid.error();
  }
  const CameraDef& k = project.camera;
  if (!(k.fx > 0.0) || !(k.fy > 0.0)) {
    return Error{"rotomation: the camera has no focal length"};
  }
  const int joints = static_cast<int>(rig.joints.size());
  std::map<int, const RigBinding*> binding_of;
  for (const RigBinding& b : setup.bindings) {
    if (b.joint < 0 || b.joint >= joints) {
      return Error{"rotomation: track " + std::to_string(b.track) + " is bound to a joint the rig does not have"};
    }
    if (!b.local.allFinite()) {
      return Error{"rotomation: track " + std::to_string(b.track) + " has a point that is not finite"};
    }
    if (!binding_of.emplace(b.track, &b).second) {
      return Error{"rotomation: track " + std::to_string(b.track) + " is bound twice"};
    }
  }
  // Frames: where the camera is solved, in the range.
  std::map<int, Sophus::SE3d> camera;
  for (const FramePose& p : project.poses) {
    const bool in_range = options.last_frame < options.first_frame ||
                          (p.frame >= options.first_frame && p.frame <= options.last_frame);
    if (in_range) {
      camera[p.frame] = p.camera_from_world;
    }
  }
  if (camera.empty()) {
    return Error{"rotomation: the camera is not solved on any frame of the range"};
  }
  // What each frame sees of the bound tracks.
  std::map<int, std::vector<std::pair<const RigBinding*, Vec2>>> seen;
  for (const Track& t : project.tracks) {
    const auto b = binding_of.find(t.id);
    if (b == binding_of.end() || !(t.weight > 0.0)) {
      continue;
    }
    for (const Observation& o : t.observations) {
      if (camera.contains(o.frame) && o.uv.allFinite()) {
        seen[o.frame].emplace_back(b->second, o.uv);
      }
    }
  }
  if (seen.empty()) {
    return Error{"rotomation: none of the bound tracks is seen on a solved frame"};
  }
  std::vector<int> frames;
  for (const auto& [frame, pose] : camera) {
    frames.push_back(frame);
  }

  // Keys by joint, for interpolation.
  std::vector<std::map<int, Vec3>> angle_keys(static_cast<std::size_t>(joints));
  for (const auto& [frame, by_joint] : setup.keys.angles_deg) {
    for (const auto& [joint, angles] : by_joint) {
      if (joint < 0 || joint >= joints || !angles.allFinite()) {
        return Error{"rotomation: a key names a joint the rig does not have"};
      }
      angle_keys[static_cast<std::size_t>(joint)][frame] = angles;
    }
  }

  // First guess: the angles from the keys (or rest), the root from the keys or a PnP of the posed rig.
  std::map<int, RigPose> guess;
  std::map<int, Sophus::SE3d> root_from_pnp;
  for (const int frame : frames) {
    RigPose p = rest_pose(rig);
    for (int j = 0; j < joints; ++j) {
      if (const auto a = interpolate_keys(angle_keys[static_cast<std::size_t>(j)], frame)) {
        p.angles_deg[static_cast<std::size_t>(j)] = clamp_angles(rig.joints[static_cast<std::size_t>(j)], *a);
      }
    }
    guess[frame] = p;
    const auto s = seen.find(frame);
    if (s == seen.end() || s->second.size() < 4) {
      continue;
    }
    // Points in the root joint's frame with the rig posed as guessed.
    RigPose local_pose = p;
    local_pose.root_translation = Vec3::Zero();
    local_pose.angles_deg[0] = Vec3::Zero();
    const std::vector<Sophus::SE3d> fk = forward_kinematics(rig, local_pose);
    std::vector<cv::Point3d> object;
    std::vector<cv::Point2d> image;
    for (const auto& [b, uv] : s->second) {
      const Vec3 x = fk[static_cast<std::size_t>(b->joint)] * b->local;
      object.emplace_back(x.x(), x.y(), x.z());
      image.emplace_back(uv.x(), uv.y());
    }
    const cv::Mat kk = (cv::Mat_<double>(3, 3) << k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1);
    cv::Mat rvec;
    cv::Mat tvec;
    bool ok = false;
    try {
      ok = cv::solvePnP(object, image, kk, cv::noArray(), rvec, tvec, false, cv::SOLVEPNP_SQPNP);
    } catch (const cv::Exception&) {
      ok = false;
    }
    if (!ok) {
      continue;
    }
    cv::Mat rm;
    cv::Rodrigues(rvec, rm);
    Eigen::Matrix3d r;
    for (int a = 0; a < 3; ++a) {
      for (int b = 0; b < 3; ++b) {
        r(a, b) = rm.at<double>(a, b);
      }
    }
    const Sophus::SE3d camera_from_root(Sophus::SO3d::fitToSO3(r),
                                        Vec3(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2)));
    const Sophus::SE3d world_from_root = camera.at(frame).inverse() * camera_from_root;
    if ((camera_from_root.translation()).z() > 0.0) {
      root_from_pnp[frame] = world_from_root;
    }
  }
  // Root: keys first, then PnP, interpolated where neither.
  std::map<int, Vec3> root_t_known;
  std::map<int, Vec3> root_a_known;
  for (const auto& [frame, w] : root_from_pnp) {
    root_t_known[frame] = w.translation();
    root_a_known[frame] = joint_angles(w.rotationMatrix());
  }
  for (const auto& [frame, t] : setup.keys.root_translation) {
    if (!t.allFinite()) {
      return Error{"rotomation: a root key is not finite"};
    }
    root_t_known[frame] = t;
  }
  for (const auto& [frame, angles] : angle_keys[0]) {
    root_a_known[frame] = angles;
  }
  if (root_t_known.empty()) {
    return Error{
        "rotomation: the root cannot be placed: key its position, or bind four or more tracks seen on one frame"};
  }
  for (const int frame : frames) {
    RigPose& p = guess[frame];
    p.root_translation = *interpolate_keys(root_t_known, frame);
    if (const auto a = interpolate_keys(root_a_known, frame)) {
      p.angles_deg[0] = clamp_angles(rig.joints[0], *a);
    }
  }

  // Parameter blocks: the root's position and each joint's free angles (radians), per frame; points on joints.
  std::map<int, std::array<double, 3>> root_t;
  std::map<int, std::vector<std::vector<double>>> angle_blocks;
  for (const int frame : frames) {
    const RigPose& p = guess.at(frame);
    root_t[frame] = {p.root_translation.x(), p.root_translation.y(), p.root_translation.z()};
    auto& blocks = angle_blocks[frame];
    blocks.resize(static_cast<std::size_t>(joints));
    for (int j = 0; j < joints; ++j) {
      const RigJoint& joint = rig.joints[static_cast<std::size_t>(j)];
      for (int a = 0; a < 3; ++a) {
        if (joint.free[static_cast<std::size_t>(a)]) {
          blocks[static_cast<std::size_t>(j)].push_back(p.angles_deg[static_cast<std::size_t>(j)][a] * kDeg);
        }
      }
    }
  }
  std::map<int, std::array<double, 3>> locals;
  for (const RigBinding& b : setup.bindings) {
    locals[b.track] = {b.local.x(), b.local.y(), b.local.z()};
  }

  // Which joints each frame measures: a joint is measured when a point on it or below it is seen.
  RotoSolution out;
  std::map<int, std::vector<bool>> measured;
  for (const int frame : frames) {
    std::vector<bool> m(static_cast<std::size_t>(joints), false);
    if (const auto s = seen.find(frame); s != seen.end()) {
      for (const auto& [b, uv] : s->second) {
        for (const int j : chain_of(rig, b->joint)) {
          m[static_cast<std::size_t>(j)] = true;
        }
      }
    }
    measured[frame] = m;
  }

  ceres::Problem problem;
  constexpr int kStride = 4;
  for (const auto& [frame, list] : seen) {
    for (const auto& [b, uv] : list) {
      const std::vector<int> chain = chain_of(rig, b->joint);
      std::vector<ChainLink> links;
      std::vector<double*> blocks = {root_t[frame].data()};
      std::vector<int> sizes = {3};
      for (const int j : chain) {
        const RigJoint& joint = rig.joints[static_cast<std::size_t>(j)];
        ChainLink link;
        link.offset = joint.offset;
        link.free = joint.free;
        link.fixed_rad = joint.rest_deg * kDeg;
        if (free_count(joint) > 0) {
          link.block = static_cast<int>(blocks.size());
          blocks.push_back(angle_blocks[frame][static_cast<std::size_t>(j)].data());
          sizes.push_back(free_count(joint));
        }
        links.push_back(link);
      }
      const int local_block = static_cast<int>(blocks.size());
      blocks.push_back(locals[b->track].data());
      sizes.push_back(3);
      auto* cost = new ceres::DynamicAutoDiffCostFunction<BindingReprojection, kStride>(
          new BindingReprojection(std::move(links), local_block, camera.at(frame), k, uv));
      for (const int s : sizes) {
        cost->AddParameterBlock(s);
      }
      cost->SetNumResiduals(2);
      problem.AddResidualBlock(cost, make_loss(options.loss), blocks);
    }
  }
  // Smoothness over consecutive frames.
  if (options.smoothness > 0.0) {
    for (std::size_t i = 0; i + 2 < frames.size(); ++i) {
      const int f0 = frames[i];
      const int f1 = frames[i + 1];
      const int f2 = frames[i + 2];
      if (f1 != f0 + 1 || f2 != f1 + 1) {
        continue;
      }
      const auto add = [&](double* a, double* b, double* c, int size) {
        auto* cost = new ceres::DynamicAutoDiffCostFunction<SecondDifference, kStride>(
            new SecondDifference(size, options.smoothness));
        for (int n = 0; n < 3; ++n) {
          cost->AddParameterBlock(size);
        }
        cost->SetNumResiduals(size);
        problem.AddResidualBlock(cost, nullptr, {a, b, c});
      };
      add(root_t[f0].data(), root_t[f1].data(), root_t[f2].data(), 3);
      for (int j = 0; j < joints; ++j) {
        const int n = free_count(rig.joints[static_cast<std::size_t>(j)]);
        if (n > 0) {
          const auto ju = static_cast<std::size_t>(j);
          add(angle_blocks[f0][ju].data(), angle_blocks[f1][ju].data(), angle_blocks[f2][ju].data(), n);
        }
      }
    }
  }
  // Keys and unmeasured joints are held; free angles keep to their limits; points on joints are held unless asked.
  for (const int frame : frames) {
    if (!problem.HasParameterBlock(root_t[frame].data())) {
      continue;
    }
    if (setup.keys.root_translation.contains(frame) || !measured[frame][0]) {
      problem.SetParameterBlockConstant(root_t[frame].data());
    }
    const auto keyed = setup.keys.angles_deg.find(frame);
    for (int j = 0; j < joints; ++j) {
      const auto ju = static_cast<std::size_t>(j);
      double* block = angle_blocks[frame][ju].data();
      if (angle_blocks[frame][ju].empty() || !problem.HasParameterBlock(block)) {
        continue;
      }
      const bool is_key = keyed != setup.keys.angles_deg.end() && keyed->second.contains(j);
      if (is_key || !measured[frame][ju]) {
        problem.SetParameterBlockConstant(block);
        if (!measured[frame][ju]) {
          out.unmeasured[frame].push_back(j);
        }
        continue;
      }
      const RigJoint& joint = rig.joints[ju];
      int used = 0;
      for (int a = 0; a < 3; ++a) {
        if (joint.free[static_cast<std::size_t>(a)]) {
          problem.SetParameterLowerBound(block, used, joint.min_deg[a] * kDeg);
          problem.SetParameterUpperBound(block, used, joint.max_deg[a] * kDeg);
          ++used;
        }
      }
    }
  }
  for (const RigBinding& b : setup.bindings) {
    double* block = locals[b.track].data();
    if (problem.HasParameterBlock(block) && !b.solve_local) {
      problem.SetParameterBlockConstant(block);
    }
  }

  ceres::Solver::Options solver;
  solver.max_num_iterations = options.iterations;
  solver.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  solver.num_threads = 1;  // deterministic
  ceres::Solver::Summary summary;
  ceres::Solve(solver, &problem, &summary);
  if (summary.termination_type == ceres::FAILURE) {
    return Error{"rotomation: the fit failed: " + summary.message};
  }

  // Results.
  for (const int frame : frames) {
    RigPose p;
    const auto& rt = root_t[frame];
    p.root_translation = Vec3(rt[0], rt[1], rt[2]);
    for (int j = 0; j < joints; ++j) {
      const RigJoint& joint = rig.joints[static_cast<std::size_t>(j)];
      const auto& block = angle_blocks[frame][static_cast<std::size_t>(j)];
      Vec3 angles = joint.rest_deg;
      int used = 0;
      for (int a = 0; a < 3; ++a) {
        if (joint.free[static_cast<std::size_t>(a)]) {
          angles[a] = block[static_cast<std::size_t>(used++)] / kDeg;
        }
      }
      p.angles_deg.push_back(angles);
    }
    out.world_from_joint[frame] = forward_kinematics(rig, p);
    out.poses[frame] = std::move(p);
  }
  for (const auto& [track, l] : locals) {
    out.locals[track] = Vec3(l[0], l[1], l[2]);
  }
  double sum = 0.0;
  int n = 0;
  std::map<int, std::pair<double, int>> per_track;
  for (const auto& [frame, list] : seen) {
    double fsum = 0.0;
    int fn = 0;
    for (const auto& [b, uv] : list) {
      const Vec3 x = out.world_from_joint.at(frame)[static_cast<std::size_t>(b->joint)] * out.locals.at(b->track);
      const Vec3 c = camera.at(frame) * x;
      if (!(c.z() > 1e-9)) {
        continue;
      }
      const Vec2 proj(k.fx * c.x() / c.z() + k.cx, k.fy * c.y() / c.z() + k.cy);
      const double d2 = (proj - uv).squaredNorm();
      fsum += d2;
      ++fn;
      per_track[b->track].first += d2;
      ++per_track[b->track].second;
    }
    if (fn > 0) {
      out.frame_rms_px[frame] = std::sqrt(fsum / fn);
      sum += fsum;
      n += fn;
    }
  }
  out.rms_px = n > 0 ? std::sqrt(sum / n) : 0.0;
  for (const auto& [track, sn] : per_track) {
    out.track_rms_px[track] = std::sqrt(sn.first / sn.second);
  }
  if (!out.unmeasured.empty()) {
    out.notes.push_back(std::to_string(out.unmeasured.size()) +
                        " frames have joints none of whose points is seen; they are held where the keys put them");
  }
  return out;
}

nlohmann::json roto_setup_to_json(const RotoSetup& s) {
  nlohmann::json joints = nlohmann::json::array();
  for (const RigJoint& j : s.rig.joints) {
    joints.push_back({{"name", j.name},
                      {"parent", j.parent},
                      {"offset", vec_json(j.offset)},
                      {"free", {j.free[0], j.free[1], j.free[2]}},
                      {"min", vec_json(j.min_deg)},
                      {"max", vec_json(j.max_deg)},
                      {"rest", vec_json(j.rest_deg)}});
  }
  nlohmann::json bindings = nlohmann::json::array();
  for (const RigBinding& b : s.bindings) {
    bindings.push_back(
        {{"track", b.track}, {"joint", b.joint}, {"local", vec_json(b.local)}, {"solve_local", b.solve_local}});
  }
  nlohmann::json keys = nlohmann::json::array();
  for (const auto& [frame, by_joint] : s.keys.angles_deg) {
    for (const auto& [joint, angles] : by_joint) {
      keys.push_back({{"frame", frame}, {"joint", joint}, {"angles", vec_json(angles)}});
    }
  }
  for (const auto& [frame, t] : s.keys.root_translation) {
    keys.push_back({{"frame", frame}, {"root", vec_json(t)}});
  }
  return {{"name", s.rig.name}, {"joints", joints}, {"bindings", bindings}, {"keys", keys}};
}

Result<RotoSetup> roto_setup_from_json(const nlohmann::json& j) {
  try {
    RotoSetup s;
    s.rig.name = j.value("name", std::string());
    for (const auto& jj : j.at("joints")) {
      RigJoint joint;
      joint.name = jj.value("name", std::string());
      joint.parent = jj.value("parent", -1);
      joint.offset = jj.contains("offset") ? vec_from(jj.at("offset")) : Vec3::Zero();
      if (jj.contains("free")) {
        const auto& f = jj.at("free");
        if (!f.is_array() || f.size() != 3) {
          return Error{"rig: \"free\" needs three values"};
        }
        joint.free = {f.at(0).get<bool>(), f.at(1).get<bool>(), f.at(2).get<bool>()};
      }
      joint.min_deg = jj.contains("min") ? vec_from(jj.at("min")) : joint.min_deg;
      joint.max_deg = jj.contains("max") ? vec_from(jj.at("max")) : joint.max_deg;
      joint.rest_deg = jj.contains("rest") ? vec_from(jj.at("rest")) : joint.rest_deg;
      s.rig.joints.push_back(std::move(joint));
    }
    if (const Status valid = validate_rig(s.rig); !valid.ok()) {
      return valid.error();
    }
    for (const auto& b : j.value("bindings", nlohmann::json::array())) {
      RigBinding binding;
      binding.track = b.at("track").get<int>();
      binding.joint = b.at("joint").get<int>();
      binding.local = b.contains("local") ? vec_from(b.at("local")) : Vec3::Zero();
      binding.solve_local = b.value("solve_local", false);
      if (binding.joint < 0 || binding.joint >= static_cast<int>(s.rig.joints.size())) {
        return Error{"rig: a binding names a joint the rig does not have"};
      }
      s.bindings.push_back(binding);
    }
    for (const auto& kj : j.value("keys", nlohmann::json::array())) {
      const int frame = kj.at("frame").get<int>();
      if (kj.contains("root")) {
        s.keys.root_translation[frame] = vec_from(kj.at("root"));
      } else {
        const int joint = kj.at("joint").get<int>();
        if (joint < 0 || joint >= static_cast<int>(s.rig.joints.size())) {
          return Error{"rig: a key names a joint the rig does not have"};
        }
        s.keys.angles_deg[frame][joint] = vec_from(kj.at("angles"));
      }
    }
    return s;
  } catch (const nlohmann::json::exception& e) {
    return Error{std::string("rig: ") + e.what()};
  }
}

nlohmann::json roto_solution_to_json(const RotoSolution& s) {
  nlohmann::json frames = nlohmann::json::array();
  for (const auto& [frame, p] : s.poses) {
    nlohmann::json angles = nlohmann::json::array();
    for (const Vec3& a : p.angles_deg) {
      angles.push_back(vec_json(a));
    }
    nlohmann::json f = {{"frame", frame}, {"root", vec_json(p.root_translation)}, {"angles", angles}};
    if (const auto r = s.frame_rms_px.find(frame); r != s.frame_rms_px.end()) {
      f["rms_px"] = r->second;
    }
    if (const auto u = s.unmeasured.find(frame); u != s.unmeasured.end()) {
      f["unmeasured"] = u->second;
    }
    frames.push_back(std::move(f));
  }
  nlohmann::json tracks = nlohmann::json::array();
  for (const auto& [track, local] : s.locals) {
    nlohmann::json t = {{"track", track}, {"local", vec_json(local)}};
    if (const auto r = s.track_rms_px.find(track); r != s.track_rms_px.end()) {
      t["rms_px"] = r->second;
    }
    tracks.push_back(std::move(t));
  }
  return {{"rms_px", s.rms_px}, {"frames", frames}, {"tracks", tracks}, {"notes", s.notes}};
}

}  // namespace librecam
