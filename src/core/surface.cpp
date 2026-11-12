#include "librecam/surface.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <memory>
#include <random>

namespace librecam {

namespace {

template <typename T>
T value_of(const T& v) {
  return v;
}
template <typename T, int N>
double value_of(const ceres::Jet<T, N>& v) {
  return static_cast<double>(v.a);
}

// Residual of a point against its surface, in sigmas.
struct SurfaceDistanceCost {
  SurfaceDistanceCost(const Surface& s) : s_(s), w_(1.0 / s.sigma) {}
  template <typename T>
  bool operator()(const T* p, T* r) const {
    const Eigen::Matrix<T, 3, 1> x(p[0], p[1], p[2]);
    switch (s_.kind) {
      case SurfaceKind::kPlane:
        r[0] = T(w_) * (s_.normal.template cast<T>().dot(x) - T(s_.offset));
        break;
      case SurfaceKind::kSphere:
        r[0] = T(w_) * (ceres::sqrt((x - s_.centre.template cast<T>()).squaredNorm() + T(1e-18)) -
                        T(s_.radius));
        break;
      case SurfaceKind::kCylinder: {
        const Eigen::Matrix<T, 3, 1> d = x - s_.centre.template cast<T>();
        const Eigen::Matrix<T, 3, 1> along =
            s_.axis.template cast<T>() * d.dot(s_.axis.template cast<T>());
        r[0] = T(w_) * (ceres::sqrt((d - along).squaredNorm() + T(1e-18)) - T(s_.radius));
        break;
      }
      case SurfaceKind::kMesh: {
        // The nearest triangle is chosen on the current value; its plane gives the signed distance.
        Vec3 here(value_of(x(0)), value_of(x(1)), value_of(x(2)));
        const double d = s_.distance(here);
        std::size_t best = 0;
        double best_abs = 1e300;
        for (std::size_t t = 0; t < s_.triangles.size(); ++t) {
          const auto& tri = s_.triangles[t];
          const Vec3 n = (s_.vertices[static_cast<std::size_t>(tri[1])] -
                          s_.vertices[static_cast<std::size_t>(tri[0])])
                             .cross(s_.vertices[static_cast<std::size_t>(tri[2])] -
                                    s_.vertices[static_cast<std::size_t>(tri[0])])
                             .normalized();
          const double dist = std::abs(n.dot(here - s_.vertices[static_cast<std::size_t>(tri[0])]));
          if (dist < best_abs) {
            best_abs = dist;
            best = t;
          }
        }
        (void)d;
        const auto& tri = s_.triangles[best];
        const Vec3 v0 = s_.vertices[static_cast<std::size_t>(tri[0])];
        const Vec3 n = (s_.vertices[static_cast<std::size_t>(tri[1])] - v0)
                           .cross(s_.vertices[static_cast<std::size_t>(tri[2])] - v0)
                           .normalized();
        r[0] = T(w_) * (n.template cast<T>().dot(x - v0.template cast<T>()));
        break;
      }
    }
    return true;
  }
  Surface s_;
  double w_;
};

// The homography a plane induces between two views, against the observed one.
struct PatchCost {
  PatchCost(const Surface& plane, const std::array<double, 9>& observed, double sigma)
      : n_(plane.normal.normalized()), d_(plane.offset), observed_(observed), w_(1.0 / sigma) {}
  template <typename T>
  bool operator()(const T* qa, const T* ta, const T* qb, const T* tb, const T* ka, const T* kb,
                  T* r) const {
    const Eigen::Quaternion<T> a(qa[3], qa[0], qa[1], qa[2]);
    const Eigen::Quaternion<T> b(qb[3], qb[0], qb[1], qb[2]);
    const Eigen::Matrix<T, 3, 1> t_a(ta[0], ta[1], ta[2]);
    const Eigen::Matrix<T, 3, 1> t_b(tb[0], tb[1], tb[2]);
    const Eigen::Matrix<T, 3, 3> ra = a.toRotationMatrix();
    const Eigen::Matrix<T, 3, 3> rb = b.toRotationMatrix();
    const Eigen::Matrix<T, 3, 3> r_ab = rb * ra.transpose();
    const Eigen::Matrix<T, 3, 1> t_ab = t_b - r_ab * t_a;
    // Plane in camera a: n_a . X = d_a.
    const Eigen::Matrix<T, 3, 1> n_a = ra * n_.template cast<T>();
    const T d_a = T(d_) + n_a.dot(t_a);
    Eigen::Matrix<T, 3, 3> h = r_ab + t_ab * n_a.transpose() / d_a;
    Eigen::Matrix<T, 3, 3> k_a = Eigen::Matrix<T, 3, 3>::Identity();
    k_a(0, 0) = ka[0];
    k_a(1, 1) = ka[1];
    k_a(0, 2) = ka[2];
    k_a(1, 2) = ka[3];
    Eigen::Matrix<T, 3, 3> k_b = Eigen::Matrix<T, 3, 3>::Identity();
    k_b(0, 0) = kb[0];
    k_b(1, 1) = kb[1];
    k_b(0, 2) = kb[2];
    k_b(1, 2) = kb[3];
    Eigen::Matrix<T, 3, 3> pixel = k_b * h * k_a.inverse();
    pixel /= pixel(2, 2);
    for (int i = 0; i < 8; ++i) {
      const int row = i / 3;
      const int col = i % 3;
      // Normalised elements: translation terms are in pixels, scaled to be comparable.
      const double scale = col == 2 ? 1.0 / 1000.0 : 1.0;
      r[i] = T(w_) * (pixel(row, col) - T(observed_[static_cast<std::size_t>(i)])) * T(scale);
    }
    return true;
  }
  Vec3 n_;
  double d_;
  std::array<double, 9> observed_;
  double w_;
};

// The same, for two cameras that share one intrinsics block (Ceres forbids repeating a block).
struct PatchCostShared {
  PatchCostShared(const Surface& plane, const std::array<double, 9>& observed, double sigma)
      : inner_(plane, observed, sigma) {}
  template <typename T>
  bool operator()(const T* qa, const T* ta, const T* qb, const T* tb, const T* k, T* r) const {
    return inner_(qa, ta, qb, tb, k, k, r);
  }
  PatchCost inner_;
};

class SurfaceTerm final : public SolveTerm {
 public:
  explicit SurfaceTerm(Surface s) : s_(std::move(s)) {}
  std::string name() const override {
    return "surface '" + s_.name + "' (" + to_string(s_.kind) + ", " + to_string(s_.origin) +
           (s_.estimated ? ", estimated)" : ")");
  }
  std::vector<ceres::ResidualBlockId> add_to(TermContext& c) const override {
    std::vector<ceres::ResidualBlockId> ids;
    for (const int track : s_.tracks) {
      const int j = c.point_of(track);
      if (j >= 0) {
        ids.push_back(c.problem.AddResidualBlock(
            new ceres::AutoDiffCostFunction<SurfaceDistanceCost, 1, 3>(new SurfaceDistanceCost(s_)),
            // Robust: a surface the tracks disagree with is down-weighted, not obeyed.
            new ceres::CauchyLoss(3.0), c.points[static_cast<std::size_t>(j)].data()));
      }
    }
    return ids;
  }

 private:
  Surface s_;
};

class PatchTerm final : public SolveTerm {
 public:
  PatchTerm(Surface plane, PlanarPatch patch) : plane_(std::move(plane)), patch_(patch) {}
  std::string name() const override {
    return "planar patch on '" + plane_.name + "' frames " + std::to_string(patch_.frame_a) + "-" +
           std::to_string(patch_.frame_b) + (plane_.estimated ? " (estimated)" : "");
  }
  std::vector<ceres::ResidualBlockId> add_to(TermContext& c) const override {
    const int a = c.camera_of(patch_.frame_a);
    const int b = c.camera_of(patch_.frame_b);
    if (a < 0 || b < 0 || a == b) {
      return {};
    }
    CameraParams& ca = c.cameras[static_cast<std::size_t>(a)];
    CameraParams& cb = c.cameras[static_cast<std::size_t>(b)];
    if (c.intrinsics_of(a) == c.intrinsics_of(b)) {
      return {c.problem.AddResidualBlock(
          new ceres::AutoDiffCostFunction<PatchCostShared, 8, 4, 3, 4, 3, 4>(
              new PatchCostShared(plane_, patch_.homography, patch_.sigma)),
          new ceres::CauchyLoss(3.0), ca.q, ca.t, cb.q, cb.t, c.intrinsics_of(a))};
    }
    return {
        c.problem.AddResidualBlock(new ceres::AutoDiffCostFunction<PatchCost, 8, 4, 3, 4, 3, 4, 4>(
                                       new PatchCost(plane_, patch_.homography, patch_.sigma)),
                                   new ceres::CauchyLoss(3.0), ca.q, ca.t, cb.q, cb.t,
                                   c.intrinsics_of(a), c.intrinsics_of(b))};
  }

 private:
  Surface plane_;
  PlanarPatch patch_;
};

}  // namespace

const char* to_string(SurfaceKind kind) {
  switch (kind) {
    case SurfaceKind::kPlane:
      return "plane";
    case SurfaceKind::kSphere:
      return "sphere";
    case SurfaceKind::kCylinder:
      return "cylinder";
    case SurfaceKind::kMesh:
      return "mesh";
  }
  return "plane";
}

const char* to_string(SurfaceOrigin origin) {
  switch (origin) {
    case SurfaceOrigin::kPickedPoints:
      return "picked points";
    case SurfaceOrigin::kTyped:
      return "typed";
    case SurfaceOrigin::kTrackedRegion:
      return "tracked region";
    case SurfaceOrigin::kAuto:
      return "auto";
  }
  return "typed";
}

double Surface::distance(const Vec3& x) const {
  switch (kind) {
    case SurfaceKind::kPlane:
      return normal.dot(x) - offset;
    case SurfaceKind::kSphere:
      return (x - centre).norm() - radius;
    case SurfaceKind::kCylinder: {
      const Vec3 d = x - centre;
      return (d - axis * d.dot(axis)).norm() - radius;
    }
    case SurfaceKind::kMesh: {
      double best = 1e300;
      double signed_best = 0.0;
      for (const auto& tri : triangles) {
        const Vec3 v0 = vertices[static_cast<std::size_t>(tri[0])];
        const Vec3 n = (vertices[static_cast<std::size_t>(tri[1])] - v0)
                           .cross(vertices[static_cast<std::size_t>(tri[2])] - v0)
                           .normalized();
        const double d = n.dot(x - v0);
        if (std::abs(d) < best) {
          best = std::abs(d);
          signed_best = d;
        }
      }
      return signed_best;
    }
  }
  return 0.0;
}

Result<Surface> plane_from_points(const std::string& name, const std::vector<Vec3>& points,
                                  double sigma) {
  if (points.size() < 3) {
    return Error{"surface: a plane needs at least three points"};
  }
  Vec3 centroid = Vec3::Zero();
  for (const Vec3& p : points) {
    centroid += p;
  }
  centroid /= static_cast<double>(points.size());
  Eigen::MatrixXd m(static_cast<Eigen::Index>(points.size()), 3);
  for (std::size_t i = 0; i < points.size(); ++i) {
    m.row(static_cast<Eigen::Index>(i)) = (points[i] - centroid).transpose();
  }
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(m, Eigen::ComputeThinV);
  if (svd.singularValues()(1) < 1e-9 * std::max(1.0, svd.singularValues()(0))) {
    return Error{"surface: the points are collinear and do not define a plane"};
  }
  Surface s;
  s.name = name;
  s.kind = SurfaceKind::kPlane;
  s.origin = SurfaceOrigin::kPickedPoints;
  s.normal = svd.matrixV().col(2).normalized();
  s.offset = s.normal.dot(centroid);
  s.sigma = sigma;
  s.provenance = "least-squares plane through " + std::to_string(points.size()) + " picked points";
  return s;
}

void add_surfaces(SolveProblem& problem, const std::vector<Surface>& surfaces,
                  const std::vector<PlanarPatch>& patches) {
  for (const Surface& s : surfaces) {
    if (s.sigma > 0.0) {
      problem.terms.push_back(std::make_shared<SurfaceTerm>(s));
    }
  }
  for (const PlanarPatch& p : patches) {
    if (p.surface >= 0 && static_cast<std::size_t>(p.surface) < surfaces.size() &&
        surfaces[static_cast<std::size_t>(p.surface)].kind == SurfaceKind::kPlane &&
        p.sigma > 0.0) {
      problem.terms.push_back(
          std::make_shared<PatchTerm>(surfaces[static_cast<std::size_t>(p.surface)], p));
    }
  }
}

std::vector<SurfaceSuggestion> suggest_surfaces(const SolveProblem& solved, double min_fraction,
                                                int min_inliers, double tolerance_fraction,
                                                unsigned seed) {
  std::vector<SurfaceSuggestion> out;
  const std::size_t n = solved.points.size();
  if (n < 6) {
    return out;
  }
  Vec3 low = solved.points.front();
  Vec3 high = low;
  for (const Vec3& p : solved.points) {
    low = low.cwiseMin(p);
    high = high.cwiseMax(p);
  }
  const double extent = (high - low).norm();
  const double tolerance = tolerance_fraction * extent;
  std::mt19937 rng(seed);  // NOLINT: the seed is a parameter, so runs are repeatable by choice.

  const auto offer = [&](Surface s, const std::vector<int>& inliers, const std::string& how) {
    s.origin = SurfaceOrigin::kAuto;
    s.estimated = true;
    s.provenance = how;
    s.sigma = std::max(tolerance, 1e-6);
    for (const int i : inliers) {
      s.tracks.push_back(solved.track_ids[static_cast<std::size_t>(i)]);
    }
    SurfaceSuggestion suggestion;
    suggestion.surface = std::move(s);
    suggestion.inliers = static_cast<int>(inliers.size());
    suggestion.inlier_fraction = static_cast<double>(inliers.size()) / static_cast<double>(n);
    out.push_back(std::move(suggestion));
  };

  // Plane: RANSAC over point triples, then a least-squares refit of the winners.
  std::vector<int> best_plane;
  for (int trial = 0; trial < 400; ++trial) {
    const std::size_t a = rng() % n;
    const std::size_t b = rng() % n;
    const std::size_t c = rng() % n;
    const Vec3 normal =
        (solved.points[b] - solved.points[a]).cross(solved.points[c] - solved.points[a]);
    if (normal.norm() < 1e-9) {
      continue;
    }
    const Vec3 u = normal.normalized();
    const double d = u.dot(solved.points[a]);
    std::vector<int> inliers;
    for (std::size_t i = 0; i < n; ++i) {
      if (std::abs(u.dot(solved.points[i]) - d) <= tolerance) {
        inliers.push_back(static_cast<int>(i));
      }
    }
    if (inliers.size() > best_plane.size()) {
      best_plane = std::move(inliers);
    }
  }
  if (static_cast<int>(best_plane.size()) >= min_inliers &&
      static_cast<double>(best_plane.size()) >= min_fraction * static_cast<double>(n)) {
    std::vector<Vec3> pts;
    for (const int i : best_plane) {
      pts.push_back(solved.points[static_cast<std::size_t>(i)]);
    }
    if (auto plane = plane_from_points("auto plane", pts, tolerance); plane.ok()) {
      offer(plane.value(), best_plane,
            "robust plane fit to the solved points (RANSAC, then least squares)");
    }
  }

  // Sphere: RANSAC over point quadruples via the linear sphere equation.
  std::vector<int> best_sphere;
  Surface sphere;
  for (int trial = 0; trial < 400; ++trial) {
    std::array<std::size_t, 4> pick = {rng() % n, rng() % n, rng() % n, rng() % n};
    Eigen::Matrix4d a;
    Eigen::Vector4d b;
    for (int k = 0; k < 4; ++k) {
      const Vec3& p = solved.points[pick[static_cast<std::size_t>(k)]];
      a.row(k) << 2 * p.x(), 2 * p.y(), 2 * p.z(), 1.0;
      b(k) = p.squaredNorm();
    }
    if (std::abs(a.determinant()) < 1e-9) {
      continue;
    }
    const Eigen::Vector4d x = a.colPivHouseholderQr().solve(b);
    const Vec3 centre = x.head<3>();
    const double r2 = x(3) + centre.squaredNorm();
    if (!(r2 > 1e-12)) {
      continue;
    }
    const double radius = std::sqrt(r2);
    if (radius > 5.0 * extent) {
      continue;  // A huge sphere is a plane in disguise.
    }
    std::vector<int> inliers;
    for (std::size_t i = 0; i < n; ++i) {
      if (std::abs((solved.points[i] - centre).norm() - radius) <= tolerance) {
        inliers.push_back(static_cast<int>(i));
      }
    }
    if (inliers.size() > best_sphere.size()) {
      best_sphere = std::move(inliers);
      sphere.kind = SurfaceKind::kSphere;
      sphere.name = "auto sphere";
      sphere.centre = centre;
      sphere.radius = radius;
    }
  }
  if (static_cast<int>(best_sphere.size()) >= min_inliers &&
      static_cast<double>(best_sphere.size()) >= min_fraction * static_cast<double>(n)) {
    offer(sphere, best_sphere, "robust sphere fit to the solved points (RANSAC)");
  }
  return out;
}

std::vector<IdentifiabilityWarning> surface_conflicts(const SolveProblem& solved,
                                                      const std::vector<Surface>& surfaces,
                                                      double max_rms_sigmas) {
  std::vector<IdentifiabilityWarning> out;
  for (const Surface& s : surfaces) {
    double sum = 0.0;
    int used = 0;
    for (const int track : s.tracks) {
      const auto it = std::find(solved.track_ids.begin(), solved.track_ids.end(), track);
      if (it != solved.track_ids.end()) {
        const double d =
            s.distance(solved.points[static_cast<std::size_t>(it - solved.track_ids.begin())]) /
            s.sigma;
        sum += d * d;
        ++used;
      }
    }
    if (used > 0 && std::sqrt(sum / used) > max_rms_sigmas) {
      IdentifiabilityWarning w;
      w.severity = Severity::kWarning;
      w.code = "surface_mismatch";
      w.message = "The points assigned to surface '" + s.name + "' sit " +
                  std::to_string(std::sqrt(sum / used)) +
                  " sigmas off it in the point-only solution; the surface and the tracks disagree.";
      w.capture_improvement =
          "Check which tracks are assigned to the surface and whether its numbers describe them; "
          "do not apply a surface that fails this check.";
      out.push_back(w);
    }
  }
  return out;
}

std::vector<IdentifiabilityWarning> surface_warnings(const SolveSummary& summary,
                                                     const std::vector<Surface>& surfaces,
                                                     double max_rms_sigmas) {
  std::vector<IdentifiabilityWarning> out;
  for (const Surface& s : surfaces) {
    for (const TermSummary& t : summary.terms) {
      if (t.residual_blocks > 0 && t.name.find("surface '" + s.name + "'") == 0 &&
          t.rms > max_rms_sigmas) {
        IdentifiabilityWarning w;
        w.severity = Severity::kWarning;
        w.code = "surface_mismatch";
        w.message = "The points assigned to surface '" + s.name + "' sit " + std::to_string(t.rms) +
                    " sigmas off it on average; the surface and the tracks disagree.";
        w.capture_improvement =
            "Check which tracks are assigned to the surface and whether the surface describes "
            "them; remove the surface or fix its numbers. The solve keeps trusting the tracks.";
        out.push_back(w);
      }
    }
  }
  return out;
}

}  // namespace librecam
