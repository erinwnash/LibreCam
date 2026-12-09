#include "librecam/deform_object.hpp"

#include <ceres/ceres.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <Eigen/SVD>

namespace librecam {

namespace {

struct Seen {
  int track = 0;
  Vec2 uv = Vec2::Zero();
};

/// The pinhole picture of an object-frame point, the camera-from-object pose held.
struct DeformReprojection {
  DeformReprojection(const Sophus::SE3d& camera_from_object, const CameraDef& k, const Vec2& uv, int modes)
      : r_(camera_from_object.rotationMatrix()),
        t_(camera_from_object.translation()),
        fx_(k.fx),
        fy_(k.fy),
        cx_(k.cx),
        cy_(k.cy),
        uv_(uv),
        modes_(modes) {}

  template <typename T>
  bool operator()(T const* const* p, T* residual) const {
    Eigen::Matrix<T, 3, 1> x(p[0][0], p[0][1], p[0][2]);
    for (int k = 0; k < modes_; ++k) {
      const T c = p[2][k];
      x += c * Eigen::Matrix<T, 3, 1>(p[1][3 * k], p[1][3 * k + 1], p[1][3 * k + 2]);
    }
    const Eigen::Matrix<T, 3, 1> xc = r_.cast<T>() * x + t_.cast<T>();
    // Behind the camera the residual would flip sign; keep it large and smooth instead.
    const T z = xc.z() > T(1e-6) ? xc.z() : T(1e-6);
    residual[0] = T(fx_) * xc.x() / z + T(cx_) - T(uv_.x());
    residual[1] = T(fy_) * xc.y() / z + T(cy_) - T(uv_.y());
    return true;
  }

 private:
  Eigen::Matrix3d r_;
  Vec3 t_;
  double fx_, fy_, cx_, cy_;
  Vec2 uv_;
  int modes_;
};

/// Second difference of the coefficients over three consecutive frames.
struct CoefficientSmoothness {
  CoefficientSmoothness(int modes, double weight) : modes_(modes), weight_(weight) {}
  template <typename T>
  bool operator()(T const* const* p, T* residual) const {
    for (int k = 0; k < modes_; ++k) {
      residual[k] = T(weight_) * (p[0][k] - T(2) * p[1][k] + p[2][k]);
    }
    return true;
  }

 private:
  int modes_;
  double weight_;
};

/// Pulls a block towards zero.
struct Shrink {
  Shrink(int size, double weight) : size_(size), weight_(weight) {}
  template <typename T>
  bool operator()(T const* const* p, T* residual) const {
    for (int i = 0; i < size_; ++i) {
      residual[i] = T(weight_) * p[0][i];
    }
    return true;
  }

 private:
  int size_;
  double weight_;
};

std::optional<Vec2> project_pinhole(const CameraDef& k, const Sophus::SE3d& camera_from_object, const Vec3& x) {
  const Vec3 c = camera_from_object * x;
  if (!(c.z() > 1e-9)) {
    return std::nullopt;
  }
  return Vec2(k.fx * c.x() / c.z() + k.cx, k.fy * c.y() / c.z() + k.cy);
}

/// Linear triangulation in the object's frame. Nothing at infinity or behind a camera.
std::optional<Vec3> triangulate_dlt(const std::vector<std::pair<Sophus::SE3d, Vec2>>& views, const CameraDef& k) {
  if (views.size() < 2) {
    return std::nullopt;
  }
  Eigen::MatrixXd a(2 * views.size(), 4);
  for (std::size_t i = 0; i < views.size(); ++i) {
    const Eigen::Matrix<double, 3, 4> rt = views[i].first.matrix3x4();
    const double x = (views[i].second.x() - k.cx) / k.fx;
    const double y = (views[i].second.y() - k.cy) / k.fy;
    a.row(static_cast<Eigen::Index>(2 * i)) = x * rt.row(2) - rt.row(0);
    a.row(static_cast<Eigen::Index>(2 * i + 1)) = y * rt.row(2) - rt.row(1);
  }
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(a, Eigen::ComputeFullV);
  const Eigen::Vector4d h = svd.matrixV().col(3);
  if (std::abs(h[3]) < 1e-12) {
    return std::nullopt;
  }
  const Vec3 p = h.head<3>() / h[3];
  for (const auto& [pose, uv] : views) {
    if (!((pose * p).z() > 0.0)) {
      return std::nullopt;
    }
  }
  return p;
}

}  // namespace

std::optional<Vec3> DeformSolution::object_position(int track, int frame) const {
  const auto r = rest.find(track);
  const auto c = coefficients.find(frame);
  if (r == rest.end() || c == coefficients.end()) {
    return std::nullopt;
  }
  Vec3 x = r->second;
  if (const auto m = mode_vectors.find(track); m != mode_vectors.end()) {
    for (std::size_t k = 0; k < m->second.size() && k < c->second.size(); ++k) {
      x += c->second[k] * m->second[k];
    }
  }
  return x;
}

std::optional<Vec3> DeformSolution::world_position(int track, int frame) const {
  const auto x = object_position(track, frame);
  const auto w = world_from_object.find(frame);
  if (!x || w == world_from_object.end()) {
    return std::nullopt;
  }
  return w->second * *x;
}

Result<DeformSolution> solve_deformation(const Project& project, const std::vector<int>& tracks,
                                         const std::map<int, Sophus::SE3d>& world_from_object,
                                         const std::map<int, Vec3>& rest_in, const DeformOptions& options) {
  const CameraDef& k = project.camera;
  if (!(k.fx > 0.0) || !(k.fy > 0.0)) {
    return Error{"deforming object: the camera has no focal length"};
  }
  if (options.modes < 0 || options.modes > 12) {
    return Error{"deforming object: the number of modes must be 0 to 12"};
  }
  if (!(options.coefficient_smoothness >= 0.0) || !(options.coefficient_prior >= 0.0) ||
      !(options.mode_prior >= 0.0)) {
    return Error{"deforming object: the weights must not be negative"};
  }
  // camera_from_object per frame where both the camera and the object are placed.
  std::map<int, Sophus::SE3d> camera_from_object;
  for (const FramePose& p : project.poses) {
    if (const auto w = world_from_object.find(p.frame); w != world_from_object.end()) {
      camera_from_object[p.frame] = p.camera_from_world * w->second;
    }
  }
  const std::set<int> wanted(tracks.begin(), tracks.end());
  std::map<int, std::vector<Seen>> seen;                            // by frame
  std::map<int, std::vector<std::pair<Sophus::SE3d, Vec2>>> views;  // by track
  for (const Track& t : project.tracks) {
    if (!wanted.contains(t.id) || !(t.weight > 0.0)) {
      continue;
    }
    for (const Observation& o : t.observations) {
      const auto pose = camera_from_object.find(o.frame);
      if (pose == camera_from_object.end() || !o.uv.allFinite()) {
        continue;
      }
      seen[o.frame].push_back(Seen{t.id, o.uv});
      views[t.id].emplace_back(pose->second, o.uv);
    }
  }

  DeformSolution out;
  out.world_from_object = world_from_object;
  // Rest positions: as given, or triangulated from the rigid motion.
  for (const auto& [track, v] : views) {
    if (const auto r = rest_in.find(track); r != rest_in.end()) {
      out.rest[track] = r->second;
    } else if (const auto p = triangulate_dlt(v, k)) {
      out.rest[track] = *p;
    } else {
      out.notes.push_back("track " + std::to_string(track) + " could not be placed and is left out");
    }
  }
  if (out.rest.size() < 4) {
    return Error{"deforming object: fewer than four of its tracks can be placed"};
  }
  if (seen.size() < 2) {
    return Error{"deforming object: it is placed on fewer than two frames that see its tracks"};
  }

  // The frames solved and the deforming tracks, in order.
  std::vector<int> frames;
  for (const auto& [frame, list] : seen) {
    frames.push_back(frame);
  }
  std::vector<int> deforming;
  for (const auto& [track, r] : out.rest) {
    if (!options.rigid_tracks.contains(track)) {
      deforming.push_back(track);
    }
  }
  int modes = std::min<int>(options.modes, static_cast<int>(std::min(frames.size(), 3 * deforming.size())));
  if (deforming.empty()) {
    modes = 0;
  }

  // Start: each point's offset off its rest position to its ray, frame by frame; the principal components of those
  // offsets are the first modes.
  std::map<int, std::size_t> column;
  for (std::size_t i = 0; i < deforming.size(); ++i) {
    column[deforming[i]] = i;
  }
  const auto block_modes = static_cast<std::size_t>(std::max(modes, 1));
  std::map<int, std::vector<double>> coeffs;
  std::map<int, std::vector<double>> mode_blocks;
  for (const int track : deforming) {
    mode_blocks[track] = std::vector<double>(3 * block_modes, 0.0);
  }
  for (const int frame : frames) {
    coeffs[frame] = std::vector<double>(block_modes, 0.0);
  }
  if (modes > 0) {
    const auto rows = static_cast<Eigen::Index>(frames.size());
    const auto cols = static_cast<Eigen::Index>(3 * deforming.size());
    Eigen::MatrixXd m = Eigen::MatrixXd::Zero(rows, cols);
    Eigen::MatrixXd observed = Eigen::MatrixXd::Zero(rows, cols);
    for (Eigen::Index f = 0; f < rows; ++f) {
      const int frame = frames[static_cast<std::size_t>(f)];
      const Sophus::SE3d object_from_camera = camera_from_object.at(frame).inverse();
      const Vec3 origin = object_from_camera.translation();
      for (const Seen& s : seen.at(frame)) {
        const auto c = column.find(s.track);
        if (c == column.end()) {
          continue;
        }
        const Vec3 d =
            (object_from_camera.so3() * Vec3((s.uv.x() - k.cx) / k.fx, (s.uv.y() - k.cy) / k.fy, 1.0)).normalized();
        const Vec3& r = out.rest.at(s.track);
        const Vec3 e = origin + d * (r - origin).dot(d) - r;
        for (int a = 0; a < 3; ++a) {
          const auto col = static_cast<Eigen::Index>(3 * c->second) + a;
          m(f, col) = e[a];
          observed(f, col) = 1.0;
        }
      }
    }
    // The mean offset belongs to the rest shape; take it out of the observed entries.
    for (Eigen::Index col = 0; col < cols; ++col) {
      const double n = observed.col(col).sum();
      if (n > 0.0) {
        const double mean = m.col(col).sum() / n;
        m.col(col) -= mean * observed.col(col);
        out.rest[deforming[static_cast<std::size_t>(col / 3)]][static_cast<int>(col % 3)] += mean;
      }
    }
    const Eigen::BDCSVD<Eigen::MatrixXd> svd(m, Eigen::ComputeThinU | Eigen::ComputeThinV);
    const double root_f = std::sqrt(static_cast<double>(rows));
    const int available = static_cast<int>(svd.singularValues().size());
    for (int kk = 0; kk < std::min(modes, available); ++kk) {
      const double s = svd.singularValues()[kk];
      for (std::size_t i = 0; i < deforming.size(); ++i) {
        for (int a = 0; a < 3; ++a) {
          mode_blocks[deforming[i]][static_cast<std::size_t>(3 * kk + a)] =
              svd.matrixV()(static_cast<Eigen::Index>(3 * i) + a, kk) * s / root_f;
        }
      }
      for (Eigen::Index f = 0; f < rows; ++f) {
        coeffs[frames[static_cast<std::size_t>(f)]][static_cast<std::size_t>(kk)] = svd.matrixU()(f, kk) * root_f;
      }
    }
  }

  // The fit.
  std::map<int, std::array<double, 3>> rest_blocks;
  for (const auto& [track, r] : out.rest) {
    rest_blocks[track] = {r.x(), r.y(), r.z()};
  }
  ceres::Problem problem;
  constexpr int kStride = 4;
  for (const int frame : frames) {
    for (const Seen& s : seen.at(frame)) {
      const auto r = rest_blocks.find(s.track);
      if (r == rest_blocks.end()) {
        continue;
      }
      const bool deforms = modes > 0 && column.contains(s.track);
      auto* cost = new ceres::DynamicAutoDiffCostFunction<DeformReprojection, kStride>(
          new DeformReprojection(camera_from_object.at(frame), k, s.uv, deforms ? modes : 0));
      cost->AddParameterBlock(3);
      std::vector<double*> blocks = {r->second.data()};
      if (deforms) {
        cost->AddParameterBlock(3 * modes);
        cost->AddParameterBlock(modes);
        blocks.push_back(mode_blocks[s.track].data());
        blocks.push_back(coeffs[frame].data());
      }
      cost->SetNumResiduals(2);
      problem.AddResidualBlock(cost, make_loss(options.loss), blocks);
    }
  }
  if (modes > 0) {
    if (options.coefficient_smoothness > 0.0) {
      for (std::size_t i = 0; i + 2 < frames.size(); ++i) {
        if (frames[i + 1] != frames[i] + 1 || frames[i + 2] != frames[i] + 2) {
          continue;
        }
        auto* cost = new ceres::DynamicAutoDiffCostFunction<CoefficientSmoothness, kStride>(
            new CoefficientSmoothness(modes, options.coefficient_smoothness));
        for (int b = 0; b < 3; ++b) {
          cost->AddParameterBlock(modes);
        }
        cost->SetNumResiduals(modes);
        problem.AddResidualBlock(
            cost, nullptr, {coeffs[frames[i]].data(), coeffs[frames[i + 1]].data(), coeffs[frames[i + 2]].data()});
      }
    }
    if (options.coefficient_prior > 0.0) {
      for (const int frame : frames) {
        auto* cost =
            new ceres::DynamicAutoDiffCostFunction<Shrink, kStride>(new Shrink(modes, options.coefficient_prior));
        cost->AddParameterBlock(modes);
        cost->SetNumResiduals(modes);
        problem.AddResidualBlock(cost, nullptr, {coeffs[frame].data()});
      }
    }
    if (options.mode_prior > 0.0) {
      for (const int track : deforming) {
        if (!problem.HasParameterBlock(mode_blocks[track].data())) {
          continue;
        }
        auto* cost =
            new ceres::DynamicAutoDiffCostFunction<Shrink, kStride>(new Shrink(3 * modes, options.mode_prior));
        cost->AddParameterBlock(3 * modes);
        cost->SetNumResiduals(3 * modes);
        problem.AddResidualBlock(cost, nullptr, {mode_blocks[track].data()});
      }
    }
  }
  if (!options.refine_rest) {
    for (auto& [track, r] : rest_blocks) {
      if (problem.HasParameterBlock(r.data())) {
        problem.SetParameterBlockConstant(r.data());
      }
    }
  }
  ceres::Solver::Options solver;
  solver.max_num_iterations = options.iterations;
  solver.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  solver.num_threads = 1;  // deterministic
  ceres::Solver::Summary summary;
  ceres::Solve(solver, &problem, &summary);
  if (summary.termination_type == ceres::FAILURE) {
    return Error{"deforming object: the fit failed: " + summary.message};
  }

  // Results.
  out.modes = modes;
  for (const auto& [track, r] : rest_blocks) {
    out.rest[track] = Vec3(r[0], r[1], r[2]);
    std::vector<Vec3> mv(static_cast<std::size_t>(modes), Vec3::Zero());
    if (const auto m = mode_blocks.find(track); m != mode_blocks.end()) {
      for (int kk = 0; kk < modes; ++kk) {
        const auto b = static_cast<std::size_t>(3 * kk);
        mv[static_cast<std::size_t>(kk)] = Vec3(m->second[b], m->second[b + 1], m->second[b + 2]);
      }
    }
    out.mode_vectors[track] = std::move(mv);
  }
  for (const int frame : frames) {
    std::vector<double> c = coeffs[frame];
    c.resize(static_cast<std::size_t>(modes));
    out.coefficients[frame] = std::move(c);
  }
  double sum = 0.0;
  int n = 0;
  std::map<int, std::pair<double, int>> per_track;
  std::map<int, std::pair<double, int>> moved;
  for (const int frame : frames) {
    double fsum = 0.0;
    int fn = 0;
    for (const Seen& s : seen.at(frame)) {
      const auto x = out.object_position(s.track, frame);
      if (!x) {
        continue;
      }
      const auto uv = project_pinhole(k, camera_from_object.at(frame), *x);
      if (!uv) {
        continue;
      }
      const double d2 = (*uv - s.uv).squaredNorm();
      fsum += d2;
      ++fn;
      per_track[s.track].first += d2;
      ++per_track[s.track].second;
      moved[s.track].first += (*x - out.rest.at(s.track)).squaredNorm();
      ++moved[s.track].second;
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
  for (const auto& [track, sn] : moved) {
    out.track_motion[track] = std::sqrt(sn.first / sn.second);
  }
  out.depth_estimated = modes > 0;
  return out;
}

nlohmann::json deform_solution_to_json(const DeformSolution& s) {
  nlohmann::json j;
  j["modes"] = s.modes;
  j["rms_px"] = s.rms_px;
  j["depth_estimated"] = s.depth_estimated;
  nlohmann::json points = nlohmann::json::array();
  for (const auto& [track, r] : s.rest) {
    nlohmann::json mv = nlohmann::json::array();
    if (const auto m = s.mode_vectors.find(track); m != s.mode_vectors.end()) {
      for (const Vec3& v : m->second) {
        mv.push_back({v.x(), v.y(), v.z()});
      }
    }
    points.push_back({{"track", track}, {"rest", {r.x(), r.y(), r.z()}}, {"modes", mv}});
  }
  j["points"] = points;
  nlohmann::json frames = nlohmann::json::array();
  for (const auto& [frame, c] : s.coefficients) {
    nlohmann::json f = {{"frame", frame}, {"coefficients", c}};
    if (const auto w = s.world_from_object.find(frame); w != s.world_from_object.end()) {
      const Eigen::Quaterniond q = w->second.unit_quaternion();
      const Vec3 t = w->second.translation();
      f["world_from_object"] = {{"q", {q.w(), q.x(), q.y(), q.z()}}, {"t", {t.x(), t.y(), t.z()}}};
    }
    frames.push_back(std::move(f));
  }
  j["frames"] = frames;
  j["notes"] = s.notes;
  return j;
}

Result<DeformSolution> deform_solution_from_json(const nlohmann::json& j) {
  try {
    DeformSolution s;
    s.modes = j.at("modes").get<int>();
    if (s.modes < 0 || s.modes > 12) {
      return Error{"deforming object: the number of modes must be 0 to 12"};
    }
    s.rms_px = j.value("rms_px", 0.0);
    s.depth_estimated = j.value("depth_estimated", s.modes > 0);
    for (const auto& p : j.at("points")) {
      const int track = p.at("track").get<int>();
      const auto& r = p.at("rest");
      s.rest[track] = Vec3(r.at(0).get<double>(), r.at(1).get<double>(), r.at(2).get<double>());
      std::vector<Vec3> mv;
      for (const auto& v : p.at("modes")) {
        mv.emplace_back(v.at(0).get<double>(), v.at(1).get<double>(), v.at(2).get<double>());
      }
      if (static_cast<int>(mv.size()) != s.modes) {
        return Error{"deforming object: a point has the wrong number of modes"};
      }
      s.mode_vectors[track] = std::move(mv);
    }
    for (const auto& f : j.at("frames")) {
      const int frame = f.at("frame").get<int>();
      auto c = f.at("coefficients").get<std::vector<double>>();
      if (static_cast<int>(c.size()) != s.modes) {
        return Error{"deforming object: a frame has the wrong number of coefficients"};
      }
      s.coefficients[frame] = std::move(c);
      if (f.contains("world_from_object")) {
        const auto& w = f.at("world_from_object");
        const auto& q = w.at("q");
        const auto& t = w.at("t");
        Eigen::Quaterniond qq(q.at(0).get<double>(), q.at(1).get<double>(), q.at(2).get<double>(),
                              q.at(3).get<double>());
        if (!(qq.norm() > 1e-9)) {
          return Error{"deforming object: a frame's rotation is not valid"};
        }
        qq.normalize();
        s.world_from_object[frame] =
            Sophus::SE3d(qq, Vec3(t.at(0).get<double>(), t.at(1).get<double>(), t.at(2).get<double>()));
      }
    }
    if (j.contains("notes")) {
      s.notes = j.at("notes").get<std::vector<std::string>>();
    }
    return s;
  } catch (const nlohmann::json::exception& e) {
    return Error{std::string("deforming object: ") + e.what()};
  }
}

}  // namespace librecam
