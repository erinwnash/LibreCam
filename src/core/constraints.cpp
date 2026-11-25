#include "librecam/constraints.hpp"

#include <ceres/sphere_manifold.h>

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>

namespace librecam {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Camera centre -R^T t from the raw [x y z w] quaternion and translation blocks.
template <typename T>
Eigen::Matrix<T, 3, 1> camera_centre(const T* q, const T* t) {
  const Eigen::Quaternion<T> rotation(q[3], q[0], q[1], q[2]);
  const Eigen::Matrix<T, 3, 1> translation(t[0], t[1], t[2]);
  return -(rotation.conjugate() * translation);
}

// Rotation difference as a small-angle vector (radians), sign-fixed so identical rotations give 0.
template <typename T>
Eigen::Matrix<T, 3, 1> rotation_difference(const Eigen::Quaternion<T>& a,
                                           const Eigen::Quaternion<T>& b) {
  Eigen::Quaternion<T> d = a * b.conjugate();
  if (d.w() < T(0.0)) {
    d.coeffs() = -d.coeffs();
  }
  return T(2.0) * d.vec();
}

struct SurveyCost {
  SurveyCost(const Vec3& p, double sigma) : p_(p), w_(1.0 / sigma) {}
  template <typename T>
  bool operator()(const T* x, T* r) const {
    for (int i = 0; i < 3; ++i) {
      r[i] = T(w_) * (x[i] - T(p_(i)));
    }
    return true;
  }
  Vec3 p_;
  double w_;
};

struct DistanceCost {
  DistanceCost(double d, double sigma) : d_(d), w_(1.0 / sigma) {}
  template <typename T>
  bool operator()(const T* a, const T* b, T* r) const {
    const T dx = a[0] - b[0];
    const T dy = a[1] - b[1];
    const T dz = a[2] - b[2];
    r[0] = T(w_) * (ceres::sqrt(dx * dx + dy * dy + dz * dz + T(1e-18)) - T(d_));
    return true;
  }
  double d_;
  double w_;
};

struct PlaneCost {
  PlaneCost(const Vec3& n, double offset, double sigma)
      : n_(n.normalized()), offset_(offset), w_(1.0 / sigma) {}
  template <typename T>
  bool operator()(const T* x, T* r) const {
    r[0] = T(w_) * (T(n_.x()) * x[0] + T(n_.y()) * x[1] + T(n_.z()) * x[2] - T(offset_));
    return true;
  }
  Vec3 n_;
  double offset_;
  double w_;
};

struct AxisCost {
  AxisCost(const Vec3& direction, double sigma_rad)
      : d_(direction.normalized()), w_(1.0 / sigma_rad) {}
  template <typename T>
  bool operator()(const T* a, const T* b, T* r) const {
    const Eigen::Matrix<T, 3, 1> v(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    const T norm = ceres::sqrt(v.squaredNorm() + T(1e-18));
    const Eigen::Matrix<T, 3, 1> u = v / norm;
    // Sine of the angle to the axis, signless so that either orientation of the line is fine.
    const Eigen::Matrix<T, 3, 1> cross = u.cross(d_.template cast<T>());
    for (int i = 0; i < 3; ++i) {
      r[i] = T(w_) * cross(i);
    }
    return true;
  }
  Vec3 d_;
  double w_;
};

struct CameraPositionCost {
  CameraPositionCost(const Vec3& p, double sigma) : p_(p), w_(1.0 / sigma) {}
  template <typename T>
  bool operator()(const T* q, const T* t, T* r) const {
    const Eigen::Matrix<T, 3, 1> c = camera_centre(q, t);
    for (int i = 0; i < 3; ++i) {
      r[i] = T(w_) * (c(i) - T(p_(i)));
    }
    return true;
  }
  Vec3 p_;
  double w_;
};

struct CameraOrientationCost {
  CameraOrientationCost(const Sophus::SO3d& target, double sigma_rad)
      : target_(target.unit_quaternion()), w_(1.0 / sigma_rad) {}
  template <typename T>
  bool operator()(const T* q, T* r) const {
    const Eigen::Quaternion<T> estimate(q[3], q[0], q[1], q[2]);
    const Eigen::Quaternion<T> target = target_.template cast<T>();
    const Eigen::Matrix<T, 3, 1> d = rotation_difference(estimate, target);
    for (int i = 0; i < 3; ++i) {
      r[i] = T(w_) * d(i);
    }
    return true;
  }
  Eigen::Quaterniond target_;
  double w_;
};

struct LockRotationCost {
  explicit LockRotationCost(double sigma_rad) : w_(1.0 / sigma_rad) {}
  template <typename T>
  bool operator()(const T* qa, const T* qb, T* r) const {
    const Eigen::Quaternion<T> a(qa[3], qa[0], qa[1], qa[2]);
    const Eigen::Quaternion<T> b(qb[3], qb[0], qb[1], qb[2]);
    const Eigen::Matrix<T, 3, 1> d = rotation_difference(a, b);
    for (int i = 0; i < 3; ++i) {
      r[i] = T(w_) * d(i);
    }
    return true;
  }
  double w_;
};

struct LockPositionCost {
  explicit LockPositionCost(double sigma) : w_(1.0 / sigma) {}
  template <typename T>
  bool operator()(const T* qa, const T* ta, const T* qb, const T* tb, T* r) const {
    const Eigen::Matrix<T, 3, 1> d = camera_centre(qa, ta) - camera_centre(qb, tb);
    for (int i = 0; i < 3; ++i) {
      r[i] = T(w_) * d(i);
    }
    return true;
  }
  double w_;
};

// Signed distance of a point from the plane n . x = d (n a unit normal), weighted.
struct CoplanarCost {
  explicit CoplanarCost(double weight) : w_(weight) {}
  template <typename T>
  bool operator()(const T* n, const T* d, const T* x, T* r) const {
    r[0] = T(w_) * (n[0] * x[0] + n[1] * x[1] + n[2] * x[2] - d[0]);
    return true;
  }
  double w_;
};

// ---- Terms --------------------------------------------------------------------------------

class SurveyTerm final : public SolveTerm {
 public:
  explicit SurveyTerm(SurveyPoint s) : s_(s) {}
  std::string name() const override {
    return "survey point " + std::to_string(s_.track_id);
  }
  std::vector<ceres::ResidualBlockId> add_to(TermContext& c) const override {
    const int j = c.point_of(s_.track_id);
    if (j < 0) {
      return {};
    }
    return {c.problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<SurveyCost, 3, 3>(new SurveyCost(s_.position, s_.sigma)),
        nullptr, c.points[static_cast<std::size_t>(j)].data())};
  }

 private:
  SurveyPoint s_;
};

class DistanceTerm final : public SolveTerm {
 public:
  explicit DistanceTerm(KnownDistance d) : d_(d) {}
  std::string name() const override {
    return "distance " + std::to_string(d_.track_a) + "-" + std::to_string(d_.track_b);
  }
  std::vector<ceres::ResidualBlockId> add_to(TermContext& c) const override {
    const int a = c.point_of(d_.track_a);
    const int b = c.point_of(d_.track_b);
    if (a < 0 || b < 0 || a == b) {
      return {};
    }
    return {c.problem.AddResidualBlock(new ceres::AutoDiffCostFunction<DistanceCost, 1, 3, 3>(
                                           new DistanceCost(d_.distance, d_.sigma)),
                                       nullptr, c.points[static_cast<std::size_t>(a)].data(),
                                       c.points[static_cast<std::size_t>(b)].data())};
  }

 private:
  KnownDistance d_;
};

class PlaneTerm final : public SolveTerm {
 public:
  PlaneTerm(PlaneConstraint p, int index) : p_(std::move(p)), index_(index) {}
  std::string name() const override {
    return "plane " + std::to_string(index_);
  }
  std::vector<ceres::ResidualBlockId> add_to(TermContext& c) const override {
    std::vector<ceres::ResidualBlockId> ids;
    for (const int track : p_.tracks) {
      const int j = c.point_of(track);
      if (j >= 0) {
        ids.push_back(c.problem.AddResidualBlock(new ceres::AutoDiffCostFunction<PlaneCost, 1, 3>(
                                                     new PlaneCost(p_.normal, p_.offset, p_.sigma)),
                                                 nullptr,
                                                 c.points[static_cast<std::size_t>(j)].data()));
      }
    }
    return ids;
  }

 private:
  PlaneConstraint p_;
  int index_;
};

// Points on one unknown plane: the plane (a unit normal on the sphere and an offset) is a variable of the solve,
// started from the best fit through the points as they are, and each point is pulled towards it.
class CoplanarTerm final : public SolveTerm {
 public:
  CoplanarTerm(CoplanarConstraint c, int index) : c_(std::move(c)), index_(index) {}
  std::string name() const override {
    return "coplanar " + std::to_string(index_);
  }
  std::vector<ceres::ResidualBlockId> add_to(TermContext& c) const override {
    std::vector<int> points;
    for (const int track : c_.tracks) {
      const int j = c.point_of(track);
      if (j >= 0 && std::find(points.begin(), points.end(), j) == points.end()) {
        points.push_back(j);
      }
    }
    if (points.size() < 4 || !(c_.sigma_relative > 0.0)) {
      return {};  // three points always lie on a plane: nothing to pull towards
    }
    Vec3 centre = Vec3::Zero();
    for (const int j : points) {
      centre += c.points[static_cast<std::size_t>(j)];
    }
    centre /= static_cast<double>(points.size());
    Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
    for (const int j : points) {
      const Vec3 d = c.points[static_cast<std::size_t>(j)] - centre;
      scatter += d * d.transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(scatter);
    if (eig.info() != Eigen::Success) {
      return {};
    }
    // Eigenvalues ascending: the smallest is across the plane, the other two its spread.
    const double spread = std::sqrt((eig.eigenvalues()(1) + eig.eigenvalues()(2)) / static_cast<double>(points.size()));
    if (!(spread > 0.0) || !std::isfinite(spread)) {
      return {};  // the points sit on one spot or a line: no plane through them is better than another
    }
    const Vec3 normal = eig.eigenvectors().col(0).normalized();
    plane_ = {normal.x(), normal.y(), normal.z()};
    offset_ = normal.dot(centre);
    c.problem.AddParameterBlock(plane_.data(), 3, new ceres::SphereManifold<3>());
    c.problem.AddParameterBlock(&offset_, 1);
    const double weight = 1.0 / (c_.sigma_relative * spread);
    std::vector<ceres::ResidualBlockId> ids;
    for (const int j : points) {
      ids.push_back(c.problem.AddResidualBlock(
          new ceres::AutoDiffCostFunction<CoplanarCost, 1, 3, 1, 3>(new CoplanarCost(weight)), nullptr,
          plane_.data(), &offset_, c.points[static_cast<std::size_t>(j)].data()));
    }
    return ids;
  }

 private:
  CoplanarConstraint c_;
  int index_;
  // The plane is the solve's own variable: it lives here, as long as the term (the problem keeps the term).
  mutable std::array<double, 3> plane_{0.0, 0.0, 1.0};
  mutable double offset_ = 0.0;
};

class AxisTerm final : public SolveTerm {
 public:
  explicit AxisTerm(AxisConstraint a) : a_(a) {}
  std::string name() const override {
    return "axis " + std::to_string(a_.track_a) + "-" + std::to_string(a_.track_b);
  }
  std::vector<ceres::ResidualBlockId> add_to(TermContext& c) const override {
    const int a = c.point_of(a_.track_a);
    const int b = c.point_of(a_.track_b);
    if (a < 0 || b < 0 || a == b) {
      return {};
    }
    return {
        c.problem.AddResidualBlock(new ceres::AutoDiffCostFunction<AxisCost, 3, 3, 3>(
                                       new AxisCost(a_.direction, a_.sigma_degrees * kPi / 180.0)),
                                   nullptr, c.points[static_cast<std::size_t>(a)].data(),
                                   c.points[static_cast<std::size_t>(b)].data())};
  }

 private:
  AxisConstraint a_;
};

class CameraPositionTerm final : public SolveTerm {
 public:
  explicit CameraPositionTerm(CameraPositionConstraint p) : p_(p) {}
  std::string name() const override {
    return "camera position " + std::to_string(p_.frame);
  }
  std::vector<ceres::ResidualBlockId> add_to(TermContext& c) const override {
    const int i = c.camera_of(p_.frame);
    if (i < 0) {
      return {};
    }
    CameraParams& cam = c.cameras[static_cast<std::size_t>(i)];
    return {c.problem.AddResidualBlock(new ceres::AutoDiffCostFunction<CameraPositionCost, 3, 4, 3>(
                                           new CameraPositionCost(p_.position, p_.sigma)),
                                       nullptr, cam.q, cam.t)};
  }

 private:
  CameraPositionConstraint p_;
};

class CameraOrientationTerm final : public SolveTerm {
 public:
  explicit CameraOrientationTerm(CameraOrientationConstraint o) : o_(o) {}
  std::string name() const override {
    return "camera orientation " + std::to_string(o_.frame);
  }
  std::vector<ceres::ResidualBlockId> add_to(TermContext& c) const override {
    const int i = c.camera_of(o_.frame);
    if (i < 0) {
      return {};
    }
    return {c.problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<CameraOrientationCost, 3, 4>(
            new CameraOrientationCost(o_.camera_from_world, o_.sigma_degrees * kPi / 180.0)),
        nullptr, c.cameras[static_cast<std::size_t>(i)].q)};
  }

 private:
  CameraOrientationConstraint o_;
};

class LockOffTerm final : public SolveTerm {
 public:
  LockOffTerm(LockOffConstraint l, int index) : l_(std::move(l)), index_(index) {}
  std::string name() const override {
    return "lock-off " + std::to_string(index_);
  }
  std::vector<ceres::ResidualBlockId> add_to(TermContext& c) const override {
    std::vector<int> cams;
    for (const int frame : l_.frames) {
      const int i = c.camera_of(frame);
      if (i >= 0) {
        cams.push_back(i);
      }
    }
    std::vector<ceres::ResidualBlockId> ids;
    for (std::size_t k = 1; k < cams.size(); ++k) {
      CameraParams& a = c.cameras[static_cast<std::size_t>(cams[k - 1])];
      CameraParams& b = c.cameras[static_cast<std::size_t>(cams[k])];
      ids.push_back(
          c.problem.AddResidualBlock(new ceres::AutoDiffCostFunction<LockRotationCost, 3, 4, 4>(
                                         new LockRotationCost(l_.sigma_degrees * kPi / 180.0)),
                                     nullptr, a.q, b.q));
      if (!l_.rotation_only) {
        ids.push_back(c.problem.AddResidualBlock(
            new ceres::AutoDiffCostFunction<LockPositionCost, 3, 4, 3, 4, 3>(
                new LockPositionCost(l_.sigma_position)),
            nullptr, a.q, a.t, b.q, b.t));
      }
    }
    return ids;
  }

 private:
  LockOffConstraint l_;
  int index_;
};

}  // namespace

bool ConstraintSet::empty() const {
  return survey_points.empty() && distances.empty() && planes.empty() && axes.empty() &&
         camera_positions.empty() && camera_orientations.empty() && lock_offs.empty() && coplanar.empty();
}

bool ConstraintSet::only_coplanar() const {
  return !coplanar.empty() && survey_points.empty() && distances.empty() && planes.empty() && axes.empty() &&
         camera_positions.empty() && camera_orientations.empty() && lock_offs.empty();
}

bool ConstraintSet::pins_world() const {
  // Three survey points pin position, scale and orientation unless they are collinear.
  if (survey_points.size() >= 3) {
    const Vec3 a = survey_points[1].position - survey_points[0].position;
    for (std::size_t i = 2; i < survey_points.size(); ++i) {
      const Vec3 b = survey_points[i].position - survey_points[0].position;
      if (a.cross(b).norm() > 1e-6 * std::max(1.0, a.norm() * b.norm())) {
        return true;
      }
    }
  }
  // One camera fully known plus a known distance, or two known camera positions with an
  // orientation, also pin it.
  const bool one_camera = !camera_positions.empty() && !camera_orientations.empty();
  return (one_camera && (!distances.empty() || camera_positions.size() >= 2)) ||
         (camera_positions.size() >= 3);
}

void add_constraints(SolveProblem& problem, const ConstraintSet& c) {
  const auto push = [&](std::shared_ptr<const SolveTerm> term) {
    problem.terms.push_back(std::move(term));
  };
  for (const SurveyPoint& s : c.survey_points) {
    push(std::make_shared<SurveyTerm>(s));
  }
  for (const KnownDistance& d : c.distances) {
    push(std::make_shared<DistanceTerm>(d));
  }
  int index = 0;
  for (const PlaneConstraint& p : c.planes) {
    push(std::make_shared<PlaneTerm>(p, index++));
  }
  for (const AxisConstraint& a : c.axes) {
    push(std::make_shared<AxisTerm>(a));
  }
  for (const CameraPositionConstraint& p : c.camera_positions) {
    push(std::make_shared<CameraPositionTerm>(p));
  }
  for (const CameraOrientationConstraint& o : c.camera_orientations) {
    push(std::make_shared<CameraOrientationTerm>(o));
  }
  index = 0;
  for (const LockOffConstraint& l : c.lock_offs) {
    push(std::make_shared<LockOffTerm>(l, index++));
  }
  index = 0;
  for (const CoplanarConstraint& g : c.coplanar) {
    push(std::make_shared<CoplanarTerm>(g, index++));
  }
}

}  // namespace librecam
