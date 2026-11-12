#include "librecam/gravity.hpp"

#include <cmath>
#include <memory>

#include "librecam/solve_terms.hpp"

namespace librecam {

namespace {

struct GravityCost {
  GravityCost(const Vec3& measured, const Vec3& down, double weight)
      : measured_(measured.normalized()), down_(down.normalized()), w_(weight) {}
  template <typename T>
  bool operator()(const T* q, T* r) const {
    const Eigen::Quaternion<T> rotation(q[3], q[0], q[1], q[2]);
    const Eigen::Matrix<T, 3, 1> predicted = rotation * down_.template cast<T>();
    for (int i = 0; i < 3; ++i) {
      r[i] = T(w_) * (predicted(i) - T(measured_(i)));
    }
    return true;
  }
  Vec3 measured_;
  Vec3 down_;
  double w_;
};

class GravityTerm final : public SolveTerm {
 public:
  GravityTerm(int frame, Vec3 measured, double sigma, GravityOptions options)
      : frame_(frame), measured_(measured), sigma_(sigma), options_(options) {}
  std::string name() const override { return "gravity " + std::to_string(frame_); }
  std::vector<ceres::ResidualBlockId> add_to(TermContext& c) const override {
    const int i = c.camera_of(frame_);
    if (i < 0) {
      return {};
    }
    return {c.problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<GravityCost, 3, 4>(
            new GravityCost(measured_, options_.world_down, options_.weight / sigma_)),
        nullptr, c.cameras[static_cast<std::size_t>(i)].q)};
  }

 private:
  int frame_;
  Vec3 measured_;
  double sigma_;
  GravityOptions options_;
};

}  // namespace

int add_gravity_prior(SolveProblem& problem, const PriorMap& gravity_priors,
                      const GravityOptions& options) {
  int added = 0;
  if (!(options.weight > 0.0)) {
    return 0;
  }
  const std::string prefix = "gravity_";
  for (const auto& [name, prior] : gravity_priors) {
    if (name.compare(0, prefix.size(), prefix) != 0 || prior.value.size() != 3 ||
        prior.covariance.rows() != 3) {
      continue;
    }
    int frame = 0;
    try {
      frame = std::stoi(name.substr(prefix.size()));
    } catch (const std::exception&) {
      continue;
    }
    if (std::find(problem.frames.begin(), problem.frames.end(), frame) == problem.frames.end()) {
      continue;
    }
    const double sigma = std::sqrt(std::max(prior.covariance(0, 0), 1e-12));
    problem.terms.push_back(std::make_shared<GravityTerm>(
        frame, Vec3(prior.value(0), prior.value(1), prior.value(2)), sigma, options));
    ++added;
  }
  return added;
}

}  // namespace librecam
