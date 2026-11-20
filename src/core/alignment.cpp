#include "librecam/alignment.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <map>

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

void apply_alignment(Project& project, const Similarity& alignment) {
  for (FramePose& p : project.poses) {
    const Sophus::SO3d rotation(Eigen::Matrix3d(p.camera_from_world.so3().matrix() * alignment.rotation.transpose()));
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
