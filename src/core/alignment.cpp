#include "librecam/alignment.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <map>
#include <random>

namespace librecam {

namespace {

using nlohmann::json;

json similarity_to_json(const Similarity& s) {
  const Eigen::Quaterniond q(s.rotation);
  return {{"scale", s.scale},
          {"rotation_xyzw", {q.x(), q.y(), q.z(), q.w()}},
          {"translation", {s.translation.x(), s.translation.y(), s.translation.z()}}};
}

std::optional<Similarity> similarity_from_json(const json& j) {
  if (!j.contains("scale") || !j.contains("rotation_xyzw") || !j.contains("translation") ||
      j.at("rotation_xyzw").size() != 4 || j.at("translation").size() != 3) {
    return std::nullopt;
  }
  Similarity s;
  s.scale = j.at("scale").get<double>();
  const auto& r = j.at("rotation_xyzw");
  s.rotation = Eigen::Quaterniond(r[3].get<double>(), r[0].get<double>(), r[1].get<double>(),
                                  r[2].get<double>())
                   .normalized()
                   .toRotationMatrix();
  const auto& t = j.at("translation");
  s.translation = Vec3(t[0].get<double>(), t[1].get<double>(), t[2].get<double>());
  return s;
}

Similarity compose(const Similarity& later, const Similarity& first) {
  Similarity out;
  out.scale = later.scale * first.scale;
  out.rotation = later.rotation * first.rotation;
  out.translation = later.scale * (later.rotation * first.translation) + later.translation;
  return out;
}

}  // namespace

Result<Similarity> compute_alignment(const Project& project, const AlignmentSpec& spec) {
  std::map<int, Vec3> point;
  for (const PointEntry& p : project.points) {
    point[p.track_id] = p.position;
  }
  const auto find = [&](int id, Vec3& out) {
    const auto it = point.find(id);
    if (it == point.end()) {
      return false;
    }
    out = it->second;
    return true;
  };
  if (spec.ground_tracks.size() < 3) {
    return Error{"alignment: the ground plane needs at least three points"};
  }
  std::vector<Vec3> ground;
  for (const int id : spec.ground_tracks) {
    Vec3 x;
    if (!find(id, x)) {
      return Error{"alignment: ground track " + std::to_string(id) + " has no solved point"};
    }
    ground.push_back(x);
  }
  Vec3 centroid = Vec3::Zero();
  for (const Vec3& x : ground) {
    centroid += x;
  }
  centroid /= static_cast<double>(ground.size());
  Eigen::MatrixXd centred(static_cast<Eigen::Index>(ground.size()), 3);
  for (std::size_t i = 0; i < ground.size(); ++i) {
    centred.row(static_cast<Eigen::Index>(i)) = (ground[i] - centroid).transpose();
  }
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(centred, Eigen::ComputeThinV);
  if (svd.singularValues()(1) < 1e-9 * std::max(1.0, svd.singularValues()(0))) {
    return Error{"alignment: the ground points are collinear and do not define a plane"};
  }
  Vec3 up = svd.matrixV().col(2).normalized();
  // Up points to the side the cameras are on.
  Vec3 cameras = Vec3::Zero();
  for (const FramePose& p : project.poses) {
    cameras += p.camera_from_world.inverse().translation();
  }
  if (!project.poses.empty()) {
    cameras /= static_cast<double>(project.poses.size());
    if (up.dot(cameras - centroid) < 0.0) {
      up = -up;
    }
  }

  // Rotation taking `up` to +Z (Z up: X and Y lie in the ground, left/right and front/back); then spin about Z
  // so the requested direction becomes +X.
  Eigen::Matrix3d rotation = Eigen::Quaterniond::FromTwoVectors(up, Vec3::UnitZ()).toRotationMatrix();
  if (spec.x_axis_tracks) {
    Vec3 a;
    Vec3 b;
    if (!find(spec.x_axis_tracks->first, a) || !find(spec.x_axis_tracks->second, b)) {
      return Error{"alignment: an x-axis track has no solved point"};
    }
    Vec3 along = rotation * (b - a);
    along.z() = 0.0;
    if (along.norm() < 1e-9) {
      return Error{"alignment: the x-axis points are above one another, not along the ground"};
    }
    // Rotation about +Z by -atan2(y, x) maps `along` onto +X.
    const double angle = std::atan2(along.y(), along.x());
    rotation = Eigen::AngleAxisd(-angle, Vec3::UnitZ()).toRotationMatrix() * rotation;
  }
  Similarity s;
  s.rotation = rotation;
  if (spec.scale) {
    Vec3 a;
    Vec3 b;
    if (!find(spec.scale->track_a, a) || !find(spec.scale->track_b, b) ||
        (a - b).norm() < 1e-12 || !(spec.scale->distance > 0.0)) {
      return Error{"alignment: the scale reference needs two distinct solved points and a positive distance"};
    }
    s.scale = spec.scale->distance / (a - b).norm();
  }
  Vec3 origin = centroid;
  if (spec.origin_track && !find(*spec.origin_track, origin)) {
    return Error{"alignment: the origin track has no solved point"};
  }
  // The origin sits on the ground plane: drop it onto the plane through the centroid.
  origin -= up * up.dot(origin - centroid);
  s.translation = -s.scale * (s.rotation * origin);
  return s;
}

Result<GroundGuess> find_ground(const Project& project, unsigned seed, bool cameras_one_side) {
  std::vector<Vec3> points;
  std::vector<int> ids;
  for (const PointEntry& p : project.points) {
    if (p.position.allFinite()) {
      points.push_back(p.position);
      ids.push_back(p.track_id);
    }
  }
  const std::size_t n = points.size();
  constexpr std::size_t kLeast = 6;
  if (n < kLeast) {
    return Error{"find ground: " + std::to_string(n) + " solved point(s); a ground needs at least " +
                 std::to_string(kLeast)};
  }
  std::vector<Vec3> cameras;
  for (const FramePose& p : project.poses) {
    cameras.push_back(p.camera_from_world.inverse().translation());
  }
  // How close to the plane counts as on it: a small part of how far the points spread (the median distance from
  // their median), so the test does not depend on the solve's arbitrary scale.
  Vec3 middle;
  for (int axis = 0; axis < 3; ++axis) {
    std::vector<double> v;
    for (const Vec3& x : points) {
      v.push_back(x[axis]);
    }
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(n / 2), v.end());
    middle[axis] = v[n / 2];
  }
  std::vector<double> spread;
  for (const Vec3& x : points) {
    spread.push_back((x - middle).norm());
  }
  std::nth_element(spread.begin(), spread.begin() + static_cast<std::ptrdiff_t>(n / 2), spread.end());
  const double tolerance = std::max(0.02 * spread[n / 2], 1e-9);
  const std::size_t least = std::max(kLeast, (n + 5) / 6);

  // Inliers of a plane (unit normal u through a), or nothing if the cameras are not all on one side of it.
  const auto on_plane = [&](const Vec3& u, const Vec3& a, std::vector<int>& out) {
    out.clear();
    // Every camera clear of the plane and all on the same side. A camera that passes through the floor
    // (`cameras_one_side` off) is still above it most of the time: then up to a fifth of the cameras may be on the
    // plane or the other side, which still turns away a wall the camera walks along on both sides.
    std::size_t above = 0;
    std::size_t below = 0;
    for (const Vec3& c : cameras) {
      const double h = u.dot(c - a);
      above += h > tolerance ? 1 : 0;
      below += h < -tolerance ? 1 : 0;
    }
    const std::size_t most = std::max(above, below);
    const std::size_t rest = cameras.size() - most;
    if (cameras_one_side ? rest != 0 : 5 * rest > cameras.size()) {
      return;
    }
    for (std::size_t i = 0; i < n; ++i) {
      if (std::abs(u.dot(points[i] - a)) <= tolerance) {
        out.push_back(static_cast<int>(i));
      }
    }
  };
  // Least-squares plane through some of the points: centroid and unit normal.
  const auto refit = [&](const std::vector<int>& which, Vec3& centroid, Vec3& normal) {
    centroid = Vec3::Zero();
    for (const int i : which) {
      centroid += points[static_cast<std::size_t>(i)];
    }
    centroid /= static_cast<double>(which.size());
    Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
    for (const int i : which) {
      const Vec3 d = points[static_cast<std::size_t>(i)] - centroid;
      scatter += d * d.transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(scatter);
    normal = eig.eigenvectors().col(0).normalized();  // the smallest spread is across the plane
    return eig.eigenvalues()(1) > 1e-12 * std::max(1.0, eig.eigenvalues()(2));  // not all in a line
  };

  std::mt19937 rng(seed);  // NOLINT: seeded by the caller, so a run is repeatable
  std::uniform_int_distribution<std::size_t> pick(0, n - 1);
  std::vector<int> best;
  std::vector<int> inliers;
  const int trials = static_cast<int>(std::min<std::size_t>(4000, 40 * n));
  for (int trial = 0; trial < trials; ++trial) {
    const Vec3& a = points[pick(rng)];
    const Vec3& b = points[pick(rng)];
    const Vec3& c = points[pick(rng)];
    const Vec3 normal = (b - a).cross(c - a);
    if (normal.norm() < 1e-12 * std::max(1.0, (b - a).squaredNorm())) {
      continue;
    }
    on_plane(normal.normalized(), a, inliers);
    if (inliers.size() > best.size()) {
      best = inliers;
    }
  }
  if (best.size() < least) {
    return Error{std::string("find ground: no flat set of points") +
                 (cameras_one_side ? " with the cameras on one side of it" : "") + " (the largest has " +
                 std::to_string(best.size()) + " of " + std::to_string(n) + " points; " + std::to_string(least) +
                 " needed). Select points on the ground and use them instead"};
  }
  GroundGuess guess;
  // Refit to the winners, then take the points within reach of the refitted plane (once is enough).
  if (!refit(best, guess.centroid, guess.normal)) {
    return Error{"find ground: the flattest set of points lies along a line, not on a plane"};
  }
  on_plane(guess.normal, guess.centroid, inliers);
  if (inliers.size() >= least && refit(inliers, guess.centroid, guess.normal)) {
    best = inliers;
  }
  double sum = 0.0;
  for (const int i : best) {
    const double h = guess.normal.dot(points[static_cast<std::size_t>(i)] - guess.centroid);
    sum += h * h;
  }
  guess.rms = std::sqrt(sum / static_cast<double>(best.size()));
  guess.tolerance = tolerance;
  Vec3 eye = Vec3::Zero();
  for (const Vec3& c : cameras) {
    eye += c;
  }
  if (!cameras.empty() && guess.normal.dot(eye / static_cast<double>(cameras.size()) - guess.centroid) < 0.0) {
    guess.normal = -guess.normal;
  }
  for (const int i : best) {
    guess.tracks.push_back(ids[static_cast<std::size_t>(i)]);
  }
  std::sort(guess.tracks.begin(), guess.tracks.end());
  return guess;
}

void apply_alignment(Project& project, const Similarity& alignment) {
  for (FramePose& p : project.poses) {
    const Sophus::SO3d rotation = rotation_from_matrix(p.camera_from_world.so3().matrix() * alignment.rotation.transpose());
    p.camera_from_world =
        Sophus::SE3d(rotation, alignment.scale * p.camera_from_world.translation() -
                                   rotation.matrix() * alignment.translation);
  }
  for (PointEntry& p : project.points) {
    p.position = alignment.scale * (alignment.rotation * p.position) + alignment.translation;
  }
  json history = project.extra.value("alignment_history", json::array());
  history.push_back(similarity_to_json(alignment));
  project.extra["alignment_history"] = history;
  // The running total, so one read gives the whole transform from the solve's own world.
  Similarity total = alignment;
  if (history.size() > 1) {
    total = Similarity{};
    for (const json& j : history) {
      if (const auto s = similarity_from_json(j)) {
        total = compose(*s, total);
      }
    }
  }
  project.extra["alignment"] = similarity_to_json(total);
}

std::vector<Similarity> alignment_history(const Project& project) {
  std::vector<Similarity> out;
  for (const json& j : project.extra.value("alignment_history", json::array())) {
    if (const auto s = similarity_from_json(j)) {
      out.push_back(*s);
    }
  }
  return out;
}

void set_dummies(Project& project, const std::vector<Dummy>& dummies) {
  json list = json::array();
  for (const Dummy& d : dummies) {
    const Eigen::Quaterniond q(d.world_from_dummy.so3().unit_quaternion());
    list.push_back({{"name", d.name},
                    {"kind", d.kind},
                    {"rotation_xyzw", {q.x(), q.y(), q.z(), q.w()}},
                    {"translation", {d.world_from_dummy.translation().x(), d.world_from_dummy.translation().y(),
                                     d.world_from_dummy.translation().z()}},
                    {"size", {d.size.x(), d.size.y(), d.size.z()}}});
    if (!d.asset.empty()) {
      list.back()["asset"] = d.asset;
    }
  }
  project.extra["dummies"] = list;
}

std::vector<Dummy> dummies_of(const Project& project) {
  std::vector<Dummy> out;
  for (const json& j : project.extra.value("dummies", json::array())) {
    if (!j.contains("name") || !j.contains("rotation_xyzw") || !j.contains("translation")) {
      continue;
    }
    Dummy d;
    d.name = j.at("name").get<std::string>();
    d.kind = j.value("kind", "locator");
    const auto& r = j.at("rotation_xyzw");
    const auto& t = j.at("translation");
    d.world_from_dummy =
        Sophus::SE3d(Sophus::SO3d(Eigen::Quaterniond(r[3].get<double>(), r[0].get<double>(),
                                                     r[1].get<double>(), r[2].get<double>())
                                      .normalized()),
                     Vec3(t[0].get<double>(), t[1].get<double>(), t[2].get<double>()));
    if (j.contains("size") && j.at("size").size() == 3) {
      d.size = Vec3(j.at("size")[0].get<double>(), j.at("size")[1].get<double>(),
                    j.at("size")[2].get<double>());
    }
    d.asset = j.value("asset", "");
    out.push_back(d);
  }
  return out;
}

}  // namespace librecam
