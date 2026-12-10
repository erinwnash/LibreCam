#include "librecam/mocap_refine.hpp"

#include <ceres/ceres.h>
#include <ceres/rotation.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <string>

namespace librecam {

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;

std::string lower(std::string s) {
  std::ranges::transform(s, s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}

/// The body's size in the scene: the median over frames of the joints' box diagonal, as a share of a standing body's.
double body_unit(const MocapMotion& motion) {
  std::vector<double> sizes;
  for (const auto& [f, pose] : motion.frames) {
    Vec3 lo = Vec3::Constant(1e300);
    Vec3 hi = Vec3::Constant(-1e300);
    for (const Vec3& x : pose.positions) {
      if (x.allFinite()) {
        lo = lo.cwiseMin(x);
        hi = hi.cwiseMax(x);
      }
    }
    if (lo.x() <= hi.x()) {
      sizes.push_back((hi - lo).norm());
    }
  }
  if (sizes.empty()) {
    return 1.0;
  }
  std::ranges::nth_element(sizes, sizes.begin() + static_cast<std::ptrdiff_t>(sizes.size() / 2));
  const double diagonal = sizes[sizes.size() / 2];
  return diagonal > 0.0 ? diagonal / 1.85 : 1.0;  // a standing body's box diagonal is a little over its height
}

/// Pairs of joints named left and right of the same part.
std::vector<std::pair<int, int>> side_pairs(const MocapClip& clip) {
  std::map<std::string, std::pair<int, int>> by_part;
  for (std::size_t i = 0; i < clip.joints.size(); ++i) {
    const std::string n = lower(clip.joints[i].name);
    for (const auto& [word, left] : {std::pair<const char*, bool>{"left", true}, {"right", false}}) {
      const std::size_t at = n.find(word);
      if (at == std::string::npos) {
        continue;
      }
      std::string part = n;
      part.erase(at, std::string(word).size());
      auto& pair = by_part.try_emplace(part, -1, -1).first->second;
      (left ? pair.first : pair.second) = static_cast<int>(i);
      break;
    }
  }
  std::vector<std::pair<int, int>> out;
  for (const auto& [part, p] : by_part) {
    if (p.first >= 0 && p.second >= 0) {
      out.push_back(p);
    }
  }
  return out;
}

/// Position clips: a limb whose left and right joints are each nearer where the other was is swapped back.
void unswap(const MocapClip& clip, MocapMotion& motion, MocapRefinement& report) {
  for (const auto& [l, r] : side_pairs(clip)) {
    const auto li = static_cast<std::size_t>(l);
    const auto ri = static_cast<std::size_t>(r);
    std::optional<std::pair<Vec3, Vec3>> last;
    Vec3 vl = Vec3::Zero();
    Vec3 vr = Vec3::Zero();
    for (auto& [f, pose] : motion.frames) {
      Vec3& a = pose.positions[li];
      Vec3& b = pose.positions[ri];
      if (!a.allFinite() || !b.allFinite()) {
        continue;
      }
      if (last) {
        const Vec3 pl = last->first + vl;
        const Vec3 pr = last->second + vr;
        const double kept = (a - pl).norm() + (b - pr).norm();
        const double swapped = (b - pl).norm() + (a - pr).norm();
        if (swapped < 0.5 * kept) {
          std::swap(a, b);
          ++report.swaps;
        }
        vl = 0.5 * (a - last->first);
        vr = 0.5 * (b - last->second);
      }
      last = {a, b};
    }
  }
}

/// Position clips: swaps undone, one-frame jumps dropped, short gaps filled by blending.
void repair_positions(const MocapClip& clip, MocapMotion& motion, double unit, MocapRefinement& report) {
  std::vector<MocapPose*> poses;
  for (auto& [f, pose] : motion.frames) {
    poses.push_back(&pose);
  }
  const int n = static_cast<int>(poses.size());
  unswap(clip, motion, report);
  constexpr int kLongest = 24;
  for (std::size_t j = 0; j < clip.joints.size(); ++j) {
    const auto at = [&](int i) -> Vec3& { return poses[static_cast<std::size_t>(i)]->positions[j]; };
    // Jumps first, so a jump beside a gap does not seed it.
    std::vector<Vec3> original;
    for (int i = 0; i < n; ++i) {
      original.push_back(at(i));
    }
    for (int i = 0; i < n; ++i) {
      std::array<std::vector<double>, 3> window;
      for (int k = std::max(0, i - 3); k <= std::min(n - 1, i + 3); ++k) {
        const Vec3& x = original[static_cast<std::size_t>(k)];
        if (x.allFinite()) {
          for (int a = 0; a < 3; ++a) {
            window[static_cast<std::size_t>(a)].push_back(x[a]);
          }
        }
      }
      if (window[0].size() < 5 || !original[static_cast<std::size_t>(i)].allFinite()) {
        continue;
      }
      Vec3 median;
      for (int a = 0; a < 3; ++a) {
        auto& w = window[static_cast<std::size_t>(a)];
        std::ranges::sort(w);
        median[a] = w[w.size() / 2];
      }
      if ((original[static_cast<std::size_t>(i)] - median).norm() > 0.2 * unit) {
        at(i) = Vec3::Constant(std::numeric_limits<double>::quiet_NaN());
        ++report.spikes;
      }
    }
    int before = -1;
    for (int i = 0; i < n; ++i) {
      if (!at(i).allFinite()) {
        continue;
      }
      if (before >= 0 && i - before > 1 && i - before <= kLongest) {
        for (int k = before + 1; k < i; ++k) {
          const double w = static_cast<double>(k - before) / (i - before);
          at(k) = (1.0 - w) * at(before) + w * at(i);
          ++report.bridged;
        }
      }
      before = i;
    }
  }
}

/// BVH clips: a joint turned far from both neighbouring frames, which agree with each other, takes their middle turn.
void repair_turns(const MocapClip& clip, MocapMotion& motion, MocapRefinement& report) {
  std::vector<MocapPose*> poses;
  for (auto& [f, pose] : motion.frames) {
    poses.push_back(&pose);
  }
  const int n = static_cast<int>(poses.size());
  for (std::size_t j = 0; j < clip.joints.size(); ++j) {
    const int parent = clip.joints[j].parent;
    const auto local = [&](int i) {
      const MocapPose& p = *poses[static_cast<std::size_t>(i)];
      return Eigen::Quaterniond(parent < 0 ? p.rotations[j]
                                           : Eigen::Matrix3d(p.rotations[static_cast<std::size_t>(parent)].transpose() *
                                                             p.rotations[j]));
    };
    for (int i = 1; i + 1 < n; ++i) {
      const Eigen::Quaterniond a = local(i - 1);
      const Eigen::Quaterniond b = local(i);
      const Eigen::Quaterniond c = local(i + 1);
      if (a.angularDistance(b) < 45.0 * kDeg || b.angularDistance(c) < 45.0 * kDeg ||
          a.angularDistance(c) > 25.0 * kDeg) {
        continue;
      }
      MocapPose& p = *poses[static_cast<std::size_t>(i)];
      const Eigen::Matrix3d base = parent < 0 ? Eigen::Matrix3d(Eigen::Matrix3d::Identity())
                                              : p.rotations[static_cast<std::size_t>(parent)];
      // Everything below turns with it.
      const Eigen::Matrix3d delta = base * a.slerp(0.5, c).toRotationMatrix() * p.rotations[j].transpose();
      std::vector<bool> below(clip.joints.size(), false);
      below[j] = true;
      for (std::size_t k = j + 1; k < clip.joints.size(); ++k) {
        const int over = clip.joints[k].parent;
        below[k] = over >= 0 && below[static_cast<std::size_t>(over)];
        if (below[k]) {
          p.positions[k] = p.positions[j] + delta * (p.positions[k] - p.positions[j]);
          p.rotations[k] = delta * p.rotations[k];
        }
      }
      p.rotations[j] = delta * p.rotations[j];
      ++report.spikes;
    }
  }
}

template <typename T>
Eigen::Matrix<T, 3, 3> exp_rotation(const T* angle_axis) {
  Eigen::Matrix<T, 3, 3> r;
  ceres::AngleAxisToRotationMatrix(angle_axis, r.data());
  return r;
}

/// One joint below the root on the way to a point: where it sits in its parent, and its turn there.
struct Link {
  Eigen::Matrix3d turn = Eigen::Matrix3d::Identity();
  Vec3 offset = Vec3::Zero();
  int block = -1;  ///< Its correction among the cost's parameters; -1 when it has none.
};

/// A point of a skeleton: the root's place and turn, then the chain. Parameters: the root's move, the root's turn
/// correction, one correction per link that has one, and (when `local_block` is set) the point on the last joint.
struct Chain {
  Eigen::Matrix3d root_turn = Eigen::Matrix3d::Identity();
  Vec3 root_place = Vec3::Zero();
  std::vector<Link> links;
  int local_block = -1;

  template <typename T>
  Eigen::Matrix<T, 3, 1> point(T const* const* p) const {
    Eigen::Matrix<T, 3, 1> x = root_place.cast<T>() + Eigen::Matrix<T, 3, 1>(p[0][0], p[0][1], p[0][2]);
    Eigen::Matrix<T, 3, 3> g = root_turn.cast<T>() * exp_rotation(p[1]);
    for (const Link& link : links) {
      x += g * link.offset.cast<T>();
      g = g * link.turn.cast<T>();
      if (link.block >= 0) {
        g = g * exp_rotation(p[link.block]);
      }
    }
    if (local_block >= 0) {
      x += g * Eigen::Matrix<T, 3, 1>(p[local_block][0], p[local_block][1], p[local_block][2]);
    }
    return x;
  }
};

/// The solved camera on one frame, and where a tracker was seen.
struct Lens {
  Eigen::Matrix3d r;
  Vec3 t;
  double fx, fy, cx, cy;
  Vec2 uv;
  double sigma;

  template <typename T>
  void residual(const Eigen::Matrix<T, 3, 1>& x, T* out) const {
    const Eigen::Matrix<T, 3, 1> c = r.cast<T>() * x + t.cast<T>();
    const T z = c.z() > T(1e-6) ? c.z() : T(1e-6);
    out[0] = (T(fx) * c.x() / z + T(cx) - T(uv.x())) / T(sigma);
    out[1] = (T(fy) * c.y() / z + T(cy) - T(uv.y())) / T(sigma);
  }
};

struct ChainSeen {
  Chain chain;
  Lens lens;
  template <typename T>
  bool operator()(T const* const* p, T* residual) const {
    lens.residual(chain.point(p), residual);
    return true;
  }
};

/// A chain's point held at a free anchor (the parameter block `anchor_block`): a planted foot.
struct ChainPlanted {
  Chain chain;
  int anchor_block;
  double sigma;
  template <typename T>
  bool operator()(T const* const* p, T* residual) const {
    const Eigen::Matrix<T, 3, 1> x = chain.point(p);
    for (int i = 0; i < 3; ++i) {
      residual[i] = (x[i] - p[anchor_block][i]) / T(sigma);
    }
    return true;
  }
};

/// Position clips: a tracker on a joint moved by d, at its own small offset.
struct PointSeen {
  Vec3 base;
  Lens lens;
  template <typename T>
  bool operator()(const T* d, const T* local, T* residual) const {
    const Eigen::Matrix<T, 3, 1> x(T(base.x()) + d[0] + local[0], T(base.y()) + d[1] + local[1],
                                   T(base.z()) + d[2] + local[2]);
    lens.residual(x, residual);
    return true;
  }
};

struct PointPlanted {
  Vec3 base;
  double sigma;
  template <typename T>
  bool operator()(const T* d, const T* anchor, T* residual) const {
    for (int i = 0; i < 3; ++i) {
      residual[i] = (T(base[i]) + d[i] - anchor[i]) / T(sigma);
    }
    return true;
  }
};

struct Bone {
  Vec3 parent, child;
  double length, sigma;
  template <typename T>
  bool operator()(const T* dp, const T* dc, T* residual) const {
    T sum = T(1e-12);
    for (int i = 0; i < 3; ++i) {
      const T v = T(child[i] - parent[i]) + dc[i] - dp[i];
      sum += v * v;
    }
    using std::sqrt;
    residual[0] = (sqrt(sum) - T(length)) / T(sigma);
    return true;
  }
};

/// A correction held small, tighter along the line of sight (`view`, unit).
struct SmallSeen {
  Vec3 view;
  double across, along;
  template <typename T>
  bool operator()(const T* x, T* residual) const {
    const T d = T(view.x()) * x[0] + T(view.y()) * x[1] + T(view.z()) * x[2];
    for (int i = 0; i < 3; ++i) {
      residual[i] = (x[i] - d * T(view[i])) / T(across);
    }
    residual[3] = d / T(along);
    return true;
  }
};

struct Small {
  double sigma;
  template <typename T>
  bool operator()(const T* x, T* residual) const {
    for (int i = 0; i < 3; ++i) {
      residual[i] = x[i] / T(sigma);
    }
    return true;
  }
};

/// The change of speed of a moved point over three frames.
struct SmoothPoint {
  Vec3 a, b, c;
  double sigma;
  template <typename T>
  bool operator()(const T* da, const T* db, const T* dc, T* residual) const {
    for (int i = 0; i < 3; ++i) {
      residual[i] = (T(a[i] - 2.0 * b[i] + c[i]) + da[i] - T(2) * db[i] + dc[i]) / T(sigma);
    }
    return true;
  }
};

/// The change of a joint's turn speed over three frames.
struct SmoothTurn {
  Eigen::Matrix3d a, b, c;
  double sigma;
  template <typename T>
  bool operator()(const T* da, const T* db, const T* dc, T* residual) const {
    const Eigen::Matrix<T, 3, 3> ra = a.cast<T>() * exp_rotation(da);
    const Eigen::Matrix<T, 3, 3> rb = b.cast<T>() * exp_rotation(db);
    const Eigen::Matrix<T, 3, 3> rc = c.cast<T>() * exp_rotation(dc);
    const Eigen::Matrix<T, 3, 3> first = ra.transpose() * rb;
    const Eigen::Matrix<T, 3, 3> second = rb.transpose() * rc;
    std::array<T, 3> v1, v2;
    ceres::RotationMatrixToAngleAxis(first.data(), v1.data());
    ceres::RotationMatrixToAngleAxis(second.data(), v2.data());
    for (std::size_t i = 0; i < 3; ++i) {
      residual[i] = (v2[i] - v1[i]) / T(sigma);
    }
    return true;
  }
};

/// An anchor's height held at the floor.
struct OnFloor {
  Vec3 up;
  double floor, sigma;
  template <typename T>
  bool operator()(const T* a, T* residual) const {
    residual[0] = (T(up.x()) * a[0] + T(up.y()) * a[1] + T(up.z()) * a[2] - T(floor)) / T(sigma);
    return true;
  }
};

using Block = std::array<double, 3>;

/// A chain cost over any number of three-number blocks.
template <typename Cost>
void add_chain(ceres::Problem& problem, Cost cost, int residuals, const std::vector<double*>& blocks,
               ceres::LossFunction* loss) {
  auto* function = new ceres::DynamicAutoDiffCostFunction<Cost, 6>(new Cost(std::move(cost)));
  for (std::size_t i = 0; i < blocks.size(); ++i) {
    function->AddParameterBlock(3);
  }
  function->SetNumResiduals(residuals);
  problem.AddResidualBlock(function, loss, blocks);
}

}  // namespace

std::vector<FootContact> find_foot_contacts(const MocapClip& clip, const MocapMotion& motion, const Vec3& up,
                                            double fps) {
  std::vector<int> feet;
  for (std::size_t i = 0; i < clip.joints.size(); ++i) {
    const std::string n = lower(clip.joints[i].name);
    if (n.find("foot") != std::string::npos || n.find("ankle") != std::string::npos ||
        n.find("toe") != std::string::npos || n.find("heel") != std::string::npos) {
      feet.push_back(static_cast<int>(i));
    }
  }
  std::vector<FootContact> out;
  if (feet.empty() || motion.frames.size() < 5 || !(fps > 0.0) || up.norm() < 1e-9) {
    return out;
  }
  const Vec3 u = up.normalized();
  const double unit = body_unit(motion);
  std::vector<double> heights;
  for (const auto& [f, pose] : motion.frames) {
    for (const int j : feet) {
      const Vec3& x = pose.positions[static_cast<std::size_t>(j)];
      if (x.allFinite()) {
        heights.push_back(u.dot(x));
      }
    }
  }
  if (heights.empty()) {
    return out;
  }
  std::ranges::sort(heights);
  const double floor = heights[heights.size() / 20];
  for (const int j : feet) {
    // Positions smoothed over five frames, so capture noise does not read as movement.
    std::vector<int> frames;
    std::vector<Vec3> raw;
    std::vector<Vec3> smooth;
    for (const auto& [f, pose] : motion.frames) {
      frames.push_back(f);
      raw.push_back(pose.positions[static_cast<std::size_t>(j)]);
    }
    const int n = static_cast<int>(raw.size());
    for (int i = 0; i < n; ++i) {
      Vec3 sum = Vec3::Zero();
      int count = 0;
      for (int k = std::max(0, i - 2); k <= std::min(n - 1, i + 2); ++k) {
        if (raw[static_cast<std::size_t>(k)].allFinite()) {
          sum += raw[static_cast<std::size_t>(k)];
          ++count;
        }
      }
      smooth.push_back(count > 0 ? Vec3(sum / count) : Vec3::Constant(std::numeric_limits<double>::quiet_NaN()));
    }
    int start = -1;
    for (int i = 0; i <= n; ++i) {
      bool planted = false;
      if (i > 0 && i + 1 < n && smooth[static_cast<std::size_t>(i)].allFinite()) {
        const auto s = static_cast<std::size_t>(i);
        const double seconds = (frames[s + 1] - frames[s - 1]) / fps;
        const double speed = (smooth[s + 1] - smooth[s - 1]).norm() / seconds;
        planted = speed < 0.35 * unit && u.dot(smooth[s]) < floor + 0.12 * unit;
      }
      if (planted && start < 0) {
        start = i;
      } else if (!planted && start >= 0) {
        // The first and last frames of a slow run are the foot settling and leaving: they are not held.
        if (i - start >= 6) {
          out.push_back(
              FootContact{j, frames[static_cast<std::size_t>(start + 1)], frames[static_cast<std::size_t>(i - 2)]});
        }
        start = -1;
      }
    }
  }
  return out;
}

Result<MocapRefinement> refine_mocap(const Project& project, const MocapClip& clip, const MocapAlignment& alignment,
                                     const MocapRefineOptions& options) {
  const CameraDef& k = project.camera;
  if (!(k.fx > 0.0) || !(k.fy > 0.0)) {
    return Error{"mocap refine: the camera has no focal length"};
  }
  if (!(options.pixel_sigma > 0.0) || !(options.angle_sigma > 0.0) || !(options.position_sigma > 0.0) ||
      !(options.smooth_angle > 0.0) || !(options.smooth_position > 0.0) || !(options.bone_sigma > 0.0) ||
      !(options.local_sigma > 0.0) || options.iterations < 1) {
    return Error{"mocap refine: the spreads must be positive"};
  }
  std::map<int, Sophus::SE3d> cams;
  for (const FramePose& p : project.poses) {
    cams[p.frame] = p.camera_from_world;
  }
  if (cams.empty()) {
    return Error{"mocap refine: solve the camera first"};
  }
  std::map<int, int> joint_of;
  for (const MocapBinding& b : alignment.bindings) {
    if (b.joint >= 0 && b.joint < static_cast<int>(clip.joints.size())) {
      joint_of.emplace(b.track, b.joint);
    }
  }
  const MocapMotion aligned = aligned_motion(clip, alignment, cams, cams.begin()->first, cams.rbegin()->first);
  if (aligned.frames.size() < 2) {
    return Error{"mocap refine: the clip covers fewer than two solved frames"};
  }
  struct Seen {
    int frame, track, joint;
    Vec2 uv;
  };
  std::vector<Seen> seen;
  for (const Track& t : project.tracks) {
    const auto j = joint_of.find(t.id);
    if (j == joint_of.end() || !(t.weight > 0.0)) {
      continue;
    }
    for (const Observation& o : t.observations) {
      if (aligned.frames.contains(o.frame) && cams.contains(o.frame) && o.uv.allFinite()) {
        seen.push_back(Seen{o.frame, t.id, j->second, o.uv});
      }
    }
  }
  if (seen.empty()) {
    return Error{"mocap refine: no bound point is seen over the clip: bind points to joints first"};
  }

  MocapRefinement out;
  const double unit = body_unit(aligned);
  const bool turns = clip.has_motion();
  MocapMotion motion = aligned;
  if (options.repair) {
    if (turns) {
      repair_turns(clip, motion, out);
    } else {
      repair_positions(clip, motion, unit, out);
    }
  }
  if (options.lock_feet) {
    // Plants are looked for in the clip as the points have corrected it: the raw clip's noise, mostly in depth, reads
    // as movement.
    MocapRefineOptions first = options;
    first.lock_feet = false;
    auto unlocked = refine_mocap(project, clip, alignment, first);
    if (!unlocked.ok()) {
      return unlocked.error();
    }
    out.contacts = find_foot_contacts(clip, unlocked.value().motion, options.up, options.fps);
  }
  const Vec3 up = options.up.norm() > 1e-9 ? Vec3(options.up.normalized()) : Vec3(0, -1, 0);

  const auto lens_for = [&](const Seen& o) {
    const Sophus::SE3d& c = cams.at(o.frame);
    return Lens{c.rotationMatrix(), c.translation(), k.fx, k.fy, k.cx, k.cy, o.uv, options.pixel_sigma};
  };
  const auto pixel_error = [&](const Seen& o, const Vec3& x) -> std::optional<double> {
    const Vec3 c = cams.at(o.frame) * x;
    if (!(c.z() > 1e-9) || !c.allFinite()) {
      return std::nullopt;
    }
    return (Vec2(k.fx * c.x() / c.z() + k.cx, k.fy * c.y() / c.z() + k.cy) - o.uv).squaredNorm();
  };
  {
    double sum = 0.0;
    int n = 0;
    for (const Seen& o : seen) {
      if (const auto e = pixel_error(o, aligned.frames.at(o.frame).positions[static_cast<std::size_t>(o.joint)])) {
        sum += *e;
        ++n;
      }
    }
    out.rms_before_px = n > 0 ? std::sqrt(sum / n) : 0.0;
  }

  std::vector<int> frames;
  for (const auto& [f, pose] : motion.frames) {
    frames.push_back(f);
  }
  const std::size_t joints = clip.joints.size();
  std::map<int, Block> locals;
  for (const Seen& o : seen) {
    locals.try_emplace(o.track, Block{0, 0, 0});
  }
  // Each foot plant has an anchor; all anchors sit on one floor, the median of the plants' heights.
  std::vector<Block> anchors(out.contacts.size(), Block{0, 0, 0});
  std::vector<double> heights;
  for (std::size_t c = 0; c < out.contacts.size(); ++c) {
    Vec3 sum = Vec3::Zero();
    int n = 0;
    for (int f = out.contacts[c].first; f <= out.contacts[c].last; ++f) {
      if (const auto p = motion.frames.find(f); p != motion.frames.end()) {
        const Vec3& x = p->second.positions[static_cast<std::size_t>(out.contacts[c].joint)];
        if (x.allFinite()) {
          sum += x;
          ++n;
        }
      }
    }
    const Vec3 mean = n > 0 ? Vec3(sum / n) : Vec3(Vec3::Zero());
    anchors[c] = {mean.x(), mean.y(), mean.z()};
    heights.push_back(up.dot(mean));
  }
  double floor = 0.0;
  if (!heights.empty()) {
    std::ranges::sort(heights);
    floor = heights[heights.size() / 2];
  }

  ceres::Problem problem;
  const double contact_sigma = 0.008 * unit;
  std::map<int, std::vector<Block>> corrections;  // frame -> per joint turn (BVH) or move (positions)
  std::map<int, Block> root_move;                 // BVH
  for (const int f : frames) {
    corrections[f].assign(joints, Block{0, 0, 0});
    root_move[f] = {0, 0, 0};
  }
  const auto small = [&](double* x, double sigma, ceres::LossFunction* loss) {
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Small, 3, 3>(new Small{sigma}), loss, x);
  };
  const auto small_seen = [&](double* x, int frame, const Vec3& at) {
    const Vec3 view = (at - cams.at(frame).inverse().translation()).normalized();
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<SmallSeen, 4, 3>(new SmallSeen{
                                 view, options.position_sigma * unit, options.depth_sigma * unit}),
                             new ceres::CauchyLoss(2.0), x);
  };
  const auto smooth_point = [&](SmoothPoint cost, ceres::LossFunction* loss, double* a, double* b, double* c) {
    problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<SmoothPoint, 3, 3, 3, 3>(new SmoothPoint(std::move(cost))), loss, a, b, c);
  };

  if (turns) {
    // A joint is turned only when that can move something measured: a tracked or planted joint is on it or below it.
    std::vector<bool> used(joints, false);
    const auto mark = [&](int joint) {
      for (int j = joint; j >= 0; j = clip.joints[static_cast<std::size_t>(j)].parent) {
        used[static_cast<std::size_t>(j)] = !clip.joints[static_cast<std::size_t>(j)].end_site;
      }
    };
    for (const Seen& o : seen) {
      mark(o.joint);
    }
    for (const FootContact& c : out.contacts) {
      mark(c.joint);
    }
    const auto chain_for = [&](int frame, int joint, std::vector<double*>& blocks) {
      const MocapPose& pose = motion.frames.at(frame);
      std::vector<int> path;
      for (int j = joint; j >= 0; j = clip.joints[static_cast<std::size_t>(j)].parent) {
        path.push_back(j);
      }
      std::ranges::reverse(path);
      const auto root = static_cast<std::size_t>(path.front());
      Chain chain;
      chain.root_turn = pose.rotations[root];
      chain.root_place = pose.positions[root];
      blocks = {root_move[frame].data(), corrections[frame][root].data()};
      for (std::size_t i = 1; i < path.size(); ++i) {
        const auto n = static_cast<std::size_t>(path[i]);
        const auto p = static_cast<std::size_t>(path[i - 1]);
        Link link;
        link.offset = pose.rotations[p].transpose() * (pose.positions[n] - pose.positions[p]);
        link.turn = pose.rotations[p].transpose() * pose.rotations[n];
        if (used[n]) {
          link.block = static_cast<int>(blocks.size());
          blocks.push_back(corrections[frame][n].data());
        }
        chain.links.push_back(link);
      }
      return chain;
    };
    for (const Seen& o : seen) {
      std::vector<double*> blocks;
      Chain chain = chain_for(o.frame, o.joint, blocks);
      chain.local_block = static_cast<int>(blocks.size());
      blocks.push_back(locals[o.track].data());
      add_chain(problem, ChainSeen{std::move(chain), lens_for(o)}, 2, blocks, make_loss(options.loss));
    }
    for (std::size_t c = 0; c < out.contacts.size(); ++c) {
      for (int f = out.contacts[c].first; f <= out.contacts[c].last; ++f) {
        if (!motion.frames.contains(f)) {
          continue;
        }
        std::vector<double*> blocks;
        Chain chain = chain_for(f, out.contacts[c].joint, blocks);
        const int anchor = static_cast<int>(blocks.size());
        blocks.push_back(anchors[c].data());
        add_chain(problem, ChainPlanted{std::move(chain), anchor, contact_sigma}, 3, blocks, nullptr);
      }
    }
    for (std::size_t i = 0; i < frames.size(); ++i) {
      const int f = frames[i];
      small_seen(root_move[f].data(), f, motion.frames.at(f).positions[0]);
      const bool run = i + 2 < frames.size() && frames[i + 1] == f + 1 && frames[i + 2] == f + 2;
      for (std::size_t j = 0; j < joints; ++j) {
        if (!used[j]) {
          continue;
        }
        // A turn about the line of sight moves things in the picture, where it is measured; a turn about any other
        // axis moves them mostly in depth, where it is not, so those are held tighter.
        {
          const MocapPose& pose = motion.frames.at(f);
          const Vec3 view = (pose.positions[j] - cams.at(f).inverse().translation()).normalized();
          const Vec3 axis = (pose.rotations[j].transpose() * view).normalized();
          problem.AddResidualBlock(new ceres::AutoDiffCostFunction<SmallSeen, 4, 3>(new SmallSeen{
                                       axis, 0.3 * options.angle_sigma * kDeg, options.angle_sigma * kDeg}),
                                   nullptr, corrections[f][j].data());
        }
        if (run) {
          const int parent = clip.joints[j].parent;
          const auto local = [&](int frame) {
            const MocapPose& p = motion.frames.at(frame);
            return parent < 0 ? p.rotations[j]
                              : Eigen::Matrix3d(p.rotations[static_cast<std::size_t>(parent)].transpose() *
                                                p.rotations[j]);
          };
          problem.AddResidualBlock(
              new ceres::AutoDiffCostFunction<SmoothTurn, 3, 3, 3, 3>(
                  new SmoothTurn{local(f), local(f + 1), local(f + 2), options.smooth_angle * kDeg}),
              nullptr, corrections[f][j].data(), corrections[f + 1][j].data(), corrections[f + 2][j].data());
        }
      }
      if (run) {
        // The root's own path.
        smooth_point(SmoothPoint{motion.frames.at(f).positions[0], motion.frames.at(f + 1).positions[0],
                                 motion.frames.at(f + 2).positions[0], options.smooth_position * unit},
                     nullptr, root_move[f].data(), root_move[f + 1].data(), root_move[f + 2].data());
      }
    }
  } else {
    // Bone lengths: the clip's median, so a stretch on one frame is pulled back.
    std::vector<double> length(joints, 0.0);
    for (std::size_t j = 0; j < joints; ++j) {
      const int p = clip.joints[j].parent;
      if (p < 0) {
        continue;
      }
      std::vector<double> d;
      for (const auto& [f, pose] : motion.frames) {
        const double v = (pose.positions[j] - pose.positions[static_cast<std::size_t>(p)]).norm();
        if (std::isfinite(v)) {
          d.push_back(v);
        }
      }
      if (!d.empty()) {
        std::ranges::nth_element(d, d.begin() + static_cast<std::ptrdiff_t>(d.size() / 2));
        length[j] = d[d.size() / 2];
      }
    }
    for (const Seen& o : seen) {
      const Vec3& base = motion.frames.at(o.frame).positions[static_cast<std::size_t>(o.joint)];
      if (!base.allFinite()) {
        continue;
      }
      problem.AddResidualBlock(
          new ceres::AutoDiffCostFunction<PointSeen, 2, 3, 3>(new PointSeen{base, lens_for(o)}),
          make_loss(options.loss), corrections[o.frame][static_cast<std::size_t>(o.joint)].data(),
          locals[o.track].data());
    }
    for (std::size_t c = 0; c < out.contacts.size(); ++c) {
      const auto j = static_cast<std::size_t>(out.contacts[c].joint);
      for (int f = out.contacts[c].first; f <= out.contacts[c].last; ++f) {
        const auto pose = motion.frames.find(f);
        if (pose == motion.frames.end() || !pose->second.positions[j].allFinite()) {
          continue;
        }
        problem.AddResidualBlock(new ceres::AutoDiffCostFunction<PointPlanted, 3, 3, 3>(
                                     new PointPlanted{pose->second.positions[j], contact_sigma}),
                                 nullptr, corrections[f][j].data(), anchors[c].data());
      }
    }
    for (std::size_t i = 0; i < frames.size(); ++i) {
      const int f = frames[i];
      const MocapPose& pose = motion.frames.at(f);
      const bool run = i + 2 < frames.size() && frames[i + 1] == f + 1 && frames[i + 2] == f + 2;
      for (std::size_t j = 0; j < joints; ++j) {
        if (!pose.positions[j].allFinite()) {
          continue;
        }
        small_seen(corrections[f][j].data(), f, pose.positions[j]);
        const int p = clip.joints[j].parent;
        if (p >= 0 && length[j] > 0.0 && pose.positions[static_cast<std::size_t>(p)].allFinite()) {
          problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Bone, 1, 3, 3>(
                                       new Bone{pose.positions[static_cast<std::size_t>(p)], pose.positions[j],
                                                length[j], options.bone_sigma * unit}),
                                   nullptr, corrections[f][static_cast<std::size_t>(p)].data(),
                                   corrections[f][j].data());
        }
        if (run) {
          const Vec3& b = motion.frames.at(f + 1).positions[j];
          const Vec3& c = motion.frames.at(f + 2).positions[j];
          if (b.allFinite() && c.allFinite()) {
            smooth_point(SmoothPoint{pose.positions[j], b, c, options.smooth_position * unit},
                         new ceres::CauchyLoss(2.0), corrections[f][j].data(), corrections[f + 1][j].data(),
                         corrections[f + 2][j].data());
          }
        }
      }
    }
  }
  for (auto& [track, local] : locals) {
    if (problem.HasParameterBlock(local.data())) {
      small(local.data(), options.local_sigma * unit, nullptr);
    }
  }
  for (Block& anchor : anchors) {
    if (problem.HasParameterBlock(anchor.data())) {
      problem.AddResidualBlock(
          new ceres::AutoDiffCostFunction<OnFloor, 1, 3>(new OnFloor{up, floor, 0.02 * unit}), nullptr, anchor.data());
    }
  }

  ceres::Solver::Options solver;
  solver.max_num_iterations = options.iterations;
  solver.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  solver.num_threads = 1;  // deterministic
  ceres::Solver::Summary summary;
  ceres::Solve(solver, &problem, &summary);
  if (summary.termination_type == ceres::FAILURE) {
    return Error{"mocap refine: the fit failed: " + summary.message};
  }

  // The corrected motion.
  for (auto& [f, pose] : motion.frames) {
    const std::vector<Block>& c = corrections[f];
    if (!turns) {
      for (std::size_t j = 0; j < joints; ++j) {
        pose.positions[j] += Vec3(c[j][0], c[j][1], c[j][2]);
      }
      continue;
    }
    const MocapPose before = pose;
    for (std::size_t j = 0; j < joints; ++j) {
      const int p = clip.joints[j].parent;
      const Eigen::Matrix3d turn = exp_rotation(c[j].data());
      if (p < 0) {
        pose.positions[j] = before.positions[j] + Vec3(root_move[f][0], root_move[f][1], root_move[f][2]);
        pose.rotations[j] = before.rotations[j] * turn;
        continue;
      }
      const auto pu = static_cast<std::size_t>(p);
      pose.positions[j] =
          pose.positions[pu] +
          pose.rotations[pu] * (before.rotations[pu].transpose() * (before.positions[j] - before.positions[pu]));
      pose.rotations[j] = pose.rotations[pu] * (before.rotations[pu].transpose() * before.rotations[j]) * turn;
    }
  }
  for (const auto& [track, l] : locals) {
    out.locals[track] = Vec3(l[0], l[1], l[2]);
  }
  double sum = 0.0;
  int n = 0;
  std::map<int, std::pair<double, int>> per_track;
  for (const Seen& o : seen) {
    const MocapPose& pose = motion.frames.at(o.frame);
    const auto j = static_cast<std::size_t>(o.joint);
    const Vec3 local = out.locals.at(o.track);
    const Vec3 x = pose.positions[j] + (turns ? Vec3(pose.rotations[j] * local) : local);
    if (const auto e = pixel_error(o, x)) {
      sum += *e;
      ++n;
      per_track[o.track].first += *e;
      ++per_track[o.track].second;
    }
  }
  out.rms_px = n > 0 ? std::sqrt(sum / n) : 0.0;
  for (const auto& [track, e] : per_track) {
    out.track_rms_px[track] = std::sqrt(e.first / e.second);
  }
  out.motion = std::move(motion);
  if (out.bridged + out.spikes + out.swaps > 0) {
    out.notes.push_back("repaired the clip: " + std::to_string(out.bridged) + " missing joint frames filled, " +
                        std::to_string(out.spikes) + " jumps replaced, " + std::to_string(out.swaps) +
                        " left/right swaps undone");
  }
  if (!out.contacts.empty()) {
    out.notes.push_back(std::to_string(out.contacts.size()) + " foot plants held on the floor");
  }
  out.notes.push_back("movement straight towards or away from the camera is not measured: it stays near the clip");
  return out;
}

}  // namespace librecam
