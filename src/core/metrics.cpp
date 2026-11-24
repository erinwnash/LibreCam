#include "librecam/metrics.hpp"

#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

namespace librecam {

using nlohmann::json;

namespace {

Error fail(const std::string& message) {
  return Error{message};
}

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

double rotation_angle_deg(const Eigen::Matrix3d& r) {
  return rotation_from_matrix(r).log().norm() * kRadToDeg;
}

Vec3 camera_center(const Sophus::SE3d& camera_from_world) {
  return camera_from_world.inverse().translation();
}

}  // namespace

Result<Truth> parse_truth(std::string_view json_text) {
  const json j = json::parse(json_text.begin(), json_text.end(), nullptr, false);
  if (j.is_discarded() || !j.is_object() || !j.contains("camera") || !j.contains("poses") ||
      !j.contains("points")) {
    return fail("truth file must be a JSON object with camera, poses and points");
  }
  Truth t;
  try {
    const json& c = j["camera"];
    t.intrinsics = Intrinsics{c.at("fx").get<double>(), c.at("fy").get<double>(),
                              c.at("cx").get<double>(), c.at("cy").get<double>()};
    for (const json& jp : j["poses"]) {
      const auto q = jp.at("q").get<std::vector<double>>();
      const auto tr = jp.at("t").get<std::vector<double>>();
      if (q.size() != 4 || tr.size() != 3) {
        return fail("truth pose needs q=[w,x,y,z] and t=[x,y,z]");
      }
      t.poses[jp.at("frame").get<int>()] = Sophus::SE3d(
          Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized(), Vec3(tr[0], tr[1], tr[2]));
    }
    for (const json& jq : j["points"]) {
      const auto xyz = jq.at("xyz").get<std::vector<double>>();
      if (xyz.size() != 3) {
        return fail("truth point xyz must have 3 numbers");
      }
      t.points[jq.at("track").get<int>()] = Vec3(xyz[0], xyz[1], xyz[2]);
    }
    if (j.contains("lens") && j["lens"].is_object()) {
      const json& jl = j["lens"];
      LensTruth lens;
      lens.id = jl.at("id").get<std::string>();
      lens.model_version = jl.value("model_version", 1);
      lens.parameters = jl.at("parameters").get<std::vector<double>>();
      lens.fixed = jl.value("fixed", std::vector<std::string>{});
      t.lens = std::move(lens);
    }
  } catch (const json::exception& e) {
    return fail(std::string("truth file is malformed: ") + e.what());
  }
  return t;
}

Result<Truth> load_truth(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return fail("cannot open truth file: " + path.string());
  }
  std::ostringstream buf;
  buf << in.rdbuf();
  return parse_truth(buf.str());
}

Result<Similarity> align_similarity(const std::vector<Vec3>& src, const std::vector<Vec3>& dst) {
  const std::size_t n = src.size();
  if (n != dst.size()) {
    return fail("alignment needs equally many source and destination points");
  }
  if (n < 3) {
    return fail("alignment needs at least 3 point pairs");
  }
  Vec3 mu_src = Vec3::Zero();
  Vec3 mu_dst = Vec3::Zero();
  for (std::size_t i = 0; i < n; ++i) {
    mu_src += src[i];
    mu_dst += dst[i];
  }
  mu_src /= static_cast<double>(n);
  mu_dst /= static_cast<double>(n);

  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  double var_src = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    const Vec3 a = src[i] - mu_src;
    const Vec3 b = dst[i] - mu_dst;
    cov += b * a.transpose();
    var_src += a.squaredNorm();
  }
  cov /= static_cast<double>(n);
  var_src /= static_cast<double>(n);
  if (var_src < 1e-18) {
    return fail("alignment source points are all identical");
  }

  Eigen::JacobiSVD<Eigen::Matrix3d> svd(cov, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d s = Eigen::Matrix3d::Identity();
  if (svd.matrixU().determinant() * svd.matrixV().determinant() < 0.0) {
    s(2, 2) = -1.0;
  }
  Similarity out;
  out.rotation = svd.matrixU() * s * svd.matrixV().transpose();
  out.scale = (svd.singularValues().asDiagonal().toDenseMatrix() * s).trace() / var_src;
  out.translation = mu_dst - out.scale * (out.rotation * mu_src);
  return out;
}

Result<double> reprojection_rms(const Project& estimate) {
  const Intrinsics k{estimate.camera.fx, estimate.camera.fy, estimate.camera.cx,
                     estimate.camera.cy};
  std::map<int, Sophus::SE3d> poses;
  for (const FramePose& fp : estimate.poses) {
    poses[fp.frame] = fp.camera_from_world;
  }
  std::map<int, Vec3> points;
  for (const PointEntry& p : estimate.points) {
    points[p.track_id] = p.position;
  }
  double sum = 0.0;
  long count = 0;
  for (const Track& tr : estimate.tracks) {
    const auto pt = points.find(tr.id);
    if (pt == points.end()) {
      continue;
    }
    for (const Observation& o : tr.observations) {
      const auto pose = poses.find(o.frame);
      if (pose == poses.end()) {
        continue;
      }
      const auto uv = project(Pose{pose->second}, k, pt->second);
      if (!uv) {
        continue;
      }
      sum += (*uv - o.uv).squaredNorm();
      ++count;
    }
  }
  if (count == 0) {
    return fail("no observations could be reprojected (missing poses or points)");
  }
  return std::sqrt(sum / static_cast<double>(count));
}

Result<Metrics> evaluate(const Project& estimate, const Truth& truth) {
  std::map<int, Sophus::SE3d> est_poses;
  for (const FramePose& fp : estimate.poses) {
    est_poses[fp.frame] = fp.camera_from_world;
  }
  std::map<int, Vec3> est_points;
  for (const PointEntry& p : estimate.points) {
    est_points[p.track_id] = p.position;
  }
  for (const auto& entry : truth.poses) {
    if (est_poses.find(entry.first) == est_poses.end()) {
      return fail("estimate has no pose for frame " + std::to_string(entry.first));
    }
  }
  if (est_poses.size() != truth.poses.size()) {
    return fail("estimate and truth cover different sets of frames");
  }

  std::vector<Vec3> src;
  std::vector<Vec3> dst;
  std::vector<int> common_points;
  for (const auto& [id, x] : truth.points) {
    const auto it = est_points.find(id);
    if (it != est_points.end()) {
      src.push_back(it->second);
      dst.push_back(x);
      common_points.push_back(id);
    }
  }
  for (const auto& [frame, pose] : truth.poses) {
    src.push_back(camera_center(est_poses.at(frame)));
    dst.push_back(camera_center(pose));
  }
  const auto sim = align_similarity(src, dst);
  if (!sim.ok()) {
    return fail("cannot align estimate to truth: " + sim.error().message);
  }
  const Similarity& a = sim.value();

  Metrics m;
  const auto rms = reprojection_rms(estimate);
  if (!rms.ok()) {
    return Error{rms.error().message};
  }
  m.reprojection_rms_px = rms.value();
  m.frames = static_cast<int>(truth.poses.size());
  m.points = static_cast<int>(common_points.size());
  for (const Track& tr : estimate.tracks) {
    if (est_points.count(tr.id) != 0) {
      m.observations += static_cast<int>(tr.observations.size());
    }
  }

  double t_sum = 0.0;
  double r_sum = 0.0;
  std::vector<Vec3> aligned_centers;
  std::vector<Vec3> true_centers;
  std::vector<Eigen::Matrix3d> aligned_rot;
  std::vector<Eigen::Matrix3d> true_rot;
  for (const auto& [frame, pose] : truth.poses) {
    const Sophus::SE3d& e = est_poses.at(frame);
    const Vec3 c = a.scale * (a.rotation * camera_center(e)) + a.translation;
    aligned_centers.push_back(c);
    true_centers.push_back(camera_center(pose));
    t_sum += (c - true_centers.back()).squaredNorm();
    const Eigen::Matrix3d r_aligned = e.rotationMatrix() * a.rotation.transpose();
    r_sum += rotation_angle_deg(r_aligned * pose.rotationMatrix().transpose());
    aligned_rot.push_back(r_aligned);
    true_rot.push_back(pose.rotationMatrix());
  }
  const double nf = static_cast<double>(truth.poses.size());
  m.abs_translation_rmse = std::sqrt(t_sum / nf);
  m.abs_rotation_mean_deg = r_sum / nf;

  if (truth.poses.size() >= 2) {
    double rel_t = 0.0;
    double rel_r = 0.0;
    const std::size_t pairs = truth.poses.size() - 1;
    for (std::size_t i = 0; i < pairs; ++i) {
      const Vec3 de = aligned_centers[i + 1] - aligned_centers[i];
      const Vec3 dt = true_centers[i + 1] - true_centers[i];
      rel_t += (de - dt).squaredNorm();
      const Eigen::Matrix3d re = aligned_rot[i + 1] * aligned_rot[i].transpose();
      const Eigen::Matrix3d rt = true_rot[i + 1] * true_rot[i].transpose();
      rel_r += rotation_angle_deg(re * rt.transpose());
    }
    m.rel_translation_rmse = std::sqrt(rel_t / static_cast<double>(pairs));
    m.rel_rotation_mean_deg = rel_r / static_cast<double>(pairs);
  }

  double p_sum = 0.0;
  std::vector<double> point_errors;
  point_errors.reserve(common_points.size());
  for (const int id : common_points) {
    const Vec3 x = a.scale * (a.rotation * est_points.at(id)) + a.translation;
    const double e2 = (x - truth.points.at(id)).squaredNorm();
    p_sum += e2;
    point_errors.push_back(std::sqrt(e2));
  }
  if (!common_points.empty()) {
    m.point_rmse = std::sqrt(p_sum / static_cast<double>(common_points.size()));
    const std::size_t mid = point_errors.size() / 2;
    std::nth_element(point_errors.begin(), point_errors.begin() + static_cast<std::ptrdiff_t>(mid),
                     point_errors.end());
    m.point_median_error = point_errors[mid];
  }
  return m;
}

}  // namespace librecam
