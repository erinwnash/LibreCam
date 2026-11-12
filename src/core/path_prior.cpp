#include "librecam/path_prior.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <mutex>

namespace librecam {

namespace {

constexpr double kPi = 3.14159265358979323846;

template <typename T>
Eigen::Matrix<T, 3, 1> centre_of(const T* q, const T* t) {
  const Eigen::Quaternion<T> rotation(q[3], q[0], q[1], q[2]);
  const Eigen::Matrix<T, 3, 1> translation(t[0], t[1], t[2]);
  return -(rotation.conjugate() * translation);
}

struct AccelerationCost {
  AccelerationCost(const Vec3& weights) : w_(weights) {}
  template <typename T>
  bool operator()(const T* qa, const T* ta, const T* qb, const T* tb, const T* qc, const T* tc,
                  T* r) const {
    const Eigen::Matrix<T, 3, 1> d =
        centre_of(qa, ta) - T(2.0) * centre_of(qb, tb) + centre_of(qc, tc);
    for (int i = 0; i < 3; ++i) {
      r[i] = T(w_(i)) * d(i);
    }
    return true;
  }
  Vec3 w_;
};

struct AngularAccelerationCost {
  AngularAccelerationCost(const Vec3& weights) : w_(weights) {}
  template <typename T>
  bool operator()(const T* qa, const T* qb, const T* qc, T* r) const {
    const Eigen::Quaternion<T> a(qa[3], qa[0], qa[1], qa[2]);
    const Eigen::Quaternion<T> b(qb[3], qb[0], qb[1], qb[2]);
    const Eigen::Quaternion<T> c(qc[3], qc[0], qc[1], qc[2]);
    // Increments in the camera frame, then the change between them.
    const Eigen::Quaternion<T> d1 = a.conjugate() * b;
    const Eigen::Quaternion<T> d2 = b.conjugate() * c;
    Eigen::Quaternion<T> change = d1.conjugate() * d2;
    if (change.w() < T(0.0)) {
      change.coeffs() = -change.coeffs();
    }
    const Eigen::Matrix<T, 3, 1> v = T(2.0) * change.vec();
    for (int i = 0; i < 3; ++i) {
      r[i] = T(w_(i)) * v(i);
    }
    return true;
  }
  Vec3 w_;
};

class SmoothnessTerm final : public SolveTerm {
 public:
  explicit SmoothnessTerm(SmoothnessPrior p) : p_(p) {}
  std::string name() const override {
    return "path smoothness";
  }
  std::vector<ceres::ResidualBlockId> add_to(TermContext& c) const override {
    std::vector<std::size_t> order(c.frames.size());
    for (std::size_t i = 0; i < order.size(); ++i) {
      order[i] = i;
    }
    std::sort(order.begin(), order.end(),
              [&](std::size_t a, std::size_t b) { return c.frames[a] < c.frames[b]; });
    Vec3 wp = Vec3::Zero();
    Vec3 wr = Vec3::Zero();
    for (int i = 0; i < 3; ++i) {
      wp(i) = p_.position_sigma(i) > 0.0 ? 1.0 / p_.position_sigma(i) : 0.0;
      wr(i) =
          p_.rotation_sigma_degrees(i) > 0.0 ? 180.0 / (kPi * p_.rotation_sigma_degrees(i)) : 0.0;
    }
    std::vector<ceres::ResidualBlockId> ids;
    for (std::size_t k = 1; k + 1 < order.size(); ++k) {
      CameraParams& a = c.cameras[order[k - 1]];
      CameraParams& b = c.cameras[order[k]];
      CameraParams& d = c.cameras[order[k + 1]];
      if (wp.maxCoeff() > 0.0) {
        ids.push_back(c.problem.AddResidualBlock(
            new ceres::AutoDiffCostFunction<AccelerationCost, 3, 4, 3, 4, 3, 4, 3>(
                new AccelerationCost(wp)),
            nullptr, a.q, a.t, b.q, b.t, d.q, d.t));
      }
      if (wr.maxCoeff() > 0.0) {
        ids.push_back(c.problem.AddResidualBlock(
            new ceres::AutoDiffCostFunction<AngularAccelerationCost, 3, 4, 4, 4>(
                new AngularAccelerationCost(wr)),
            nullptr, a.q, b.q, d.q));
      }
    }
    return ids;
  }

 private:
  SmoothnessPrior p_;
};

// Uniform cubic B-spline basis for the segment parameter u in [0, 1).
void basis(double u, double* b) {
  const double u2 = u * u;
  const double u3 = u2 * u;
  b[0] = (1.0 - 3.0 * u + 3.0 * u2 - u3) / 6.0;
  b[1] = (4.0 - 6.0 * u2 + 3.0 * u3) / 6.0;
  b[2] = (1.0 + 3.0 * u + 3.0 * u2 - 3.0 * u3) / 6.0;
  b[3] = u3 / 6.0;
}

struct SplineCost {
  SplineCost(double u, double weight) : w_(weight) {
    basis(u, b_);
  }
  template <typename T>
  bool operator()(const T* q, const T* t, const T* c0, const T* c1, const T* c2, const T* c3,
                  T* r) const {
    const Eigen::Matrix<T, 3, 1> centre = centre_of(q, t);
    for (int i = 0; i < 3; ++i) {
      const T spline = T(b_[0]) * c0[i] + T(b_[1]) * c1[i] + T(b_[2]) * c2[i] + T(b_[3]) * c3[i];
      r[i] = T(w_) * (centre(i) - spline);
    }
    return true;
  }
  double b_[4];
  double w_;
};

class SplineTermImpl final : public SplinePathTerm {
 public:
  explicit SplineTermImpl(SplinePathPrior p) : p_(p) {}
  std::string name() const override {
    return "spline path";
  }

  std::vector<ceres::ResidualBlockId> add_to(TermContext& c) const override {
    const std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::size_t> order(c.frames.size());
    for (std::size_t i = 0; i < order.size(); ++i) {
      order[i] = i;
    }
    std::sort(order.begin(), order.end(),
              [&](std::size_t a, std::size_t b) { return c.frames[a] < c.frames[b]; });
    if (order.size() < 4 || p_.knot_spacing < 2) {
      return {};
    }
    const int first = c.frames[order.front()];
    const int span = c.frames[order.back()] - first;
    const int segments = std::max(1, (span + p_.knot_spacing - 1) / p_.knot_spacing);
    const int controls = segments + 3;
    control_.assign(static_cast<std::size_t>(controls), Vec3::Zero());

    // Least-squares start: fit the current centres.
    Eigen::MatrixXd a = Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(order.size()), controls);
    Eigen::MatrixXd y(static_cast<Eigen::Index>(order.size()), 3);
    struct Place {
      int segment;
      double u;
    };
    std::vector<Place> places;
    for (std::size_t k = 0; k < order.size(); ++k) {
      const double t = static_cast<double>(c.frames[order[k]] - first) / p_.knot_spacing;
      const int segment = std::min(static_cast<int>(std::floor(t)), segments - 1);
      places.push_back({segment, t - segment});
      double b[4];
      basis(t - segment, b);
      for (int j = 0; j < 4; ++j) {
        a(static_cast<Eigen::Index>(k), segment + j) = b[j];
      }
      const CameraParams& cam = c.cameras[order[k]];
      y.row(static_cast<Eigen::Index>(k)) = centre_of(cam.q, cam.t).transpose();
    }
    const Eigen::MatrixXd fit =
        (a.transpose() * a + 1e-9 * Eigen::MatrixXd::Identity(controls, controls))
            .ldlt()
            .solve(a.transpose() * y);
    for (int j = 0; j < controls; ++j) {
      control_[static_cast<std::size_t>(j)] = fit.row(j).transpose();
    }

    std::vector<ceres::ResidualBlockId> ids;
    for (std::size_t k = 0; k < order.size(); ++k) {
      CameraParams& cam = c.cameras[order[k]];
      const Place& place = places[k];
      Vec3* base = &control_[static_cast<std::size_t>(place.segment)];
      ids.push_back(c.problem.AddResidualBlock(
          new ceres::AutoDiffCostFunction<SplineCost, 3, 4, 3, 3, 3, 3, 3>(
              new SplineCost(place.u, 1.0 / p_.sigma)),
          nullptr, cam.q, cam.t, base[0].data(), base[1].data(), base[2].data(), base[3].data()));
    }
    return ids;
  }

  std::vector<Vec3> control_points() const override {
    const std::lock_guard<std::mutex> lock(mutex_);
    return control_;
  }

 private:
  SplinePathPrior p_;
  mutable std::mutex mutex_;
  mutable std::vector<Vec3> control_;
};

}  // namespace

bool SmoothnessPrior::any() const {
  return position_sigma.maxCoeff() > 0.0 || rotation_sigma_degrees.maxCoeff() > 0.0;
}

void add_smoothness_prior(SolveProblem& problem, const SmoothnessPrior& prior) {
  if (prior.any()) {
    problem.terms.push_back(std::make_shared<SmoothnessTerm>(prior));
  }
}

std::shared_ptr<const SplinePathTerm> add_spline_path_prior(SolveProblem& problem,
                                                            const SplinePathPrior& prior) {
  auto term = std::make_shared<SplineTermImpl>(prior);
  problem.terms.push_back(term);
  return term;
}

PathDeviation path_deviation(const std::vector<Sophus::SE3d>& a,
                             const std::vector<Sophus::SE3d>& b) {
  PathDeviation d;
  const std::size_t n = std::min(a.size(), b.size());
  if (n == 0) {
    return d;
  }
  Vec3 sum = Vec3::Zero();
  double rotation_sum = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    const Vec3 delta = a[i].inverse().translation() - b[i].inverse().translation();
    sum += delta.cwiseAbs2();
    d.position_max = std::max(d.position_max, delta.norm());
    const double angle = (a[i].so3().inverse() * b[i].so3()).log().norm() * 180.0 / kPi;
    rotation_sum += angle * angle;
    d.rotation_max_degrees = std::max(d.rotation_max_degrees, angle);
  }
  d.position_rms = (sum / static_cast<double>(n)).cwiseSqrt();
  d.rotation_rms_degrees = std::sqrt(rotation_sum / static_cast<double>(n));
  return d;
}

}  // namespace librecam
