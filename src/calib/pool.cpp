#include "calib/pool.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <cmath>
#include <cstddef>
#include <string>

namespace librecam {

namespace {

using Matrix = Eigen::MatrixXd;
using Vector = Eigen::VectorXd;

struct Shot {
  Vector value;
  Matrix covariance;
  Matrix information;
};

Matrix symmetric_inverse(const Matrix& m) {
  const Eigen::Index n = m.rows();
  const Matrix inverse = Eigen::LLT<Matrix>(m).solve(Matrix::Identity(n, n));
  return 0.5 * (inverse + inverse.transpose());
}

Result<Shot> to_shot(const LensProfile& profile, std::size_t count) {
  if (profile.parameters.size() != count || profile.covariance.size() != count) {
    return Error{"needs a covariance with one row per parameter"};
  }
  const auto n = static_cast<Eigen::Index>(count);
  Shot shot;
  shot.value = Eigen::Map<const Vector>(profile.parameters.data(), n);
  shot.covariance.resize(n, n);
  for (Eigen::Index r = 0; r < n; ++r) {
    const std::vector<double>& row = profile.covariance[static_cast<std::size_t>(r)];
    if (row.size() != count) {
      return Error{"covariance is not square"};
    }
    for (Eigen::Index c = 0; c < n; ++c) {
      shot.covariance(r, c) = row[static_cast<std::size_t>(c)];
    }
  }
  if (!shot.value.allFinite() || !shot.covariance.allFinite()) {
    return Error{"parameters and covariance must be finite"};
  }
  shot.covariance = 0.5 * (shot.covariance + shot.covariance.transpose()).eval();
  if (Eigen::LLT<Matrix>(shot.covariance).info() != Eigen::Success) {
    return Error{"covariance must be positive definite"};
  }
  shot.information = symmetric_inverse(shot.covariance);
  return shot;
}

// Information-form fusion of the shots in use, optionally leaving one out.
// Returns false when no shot contributes.
bool fuse(const std::vector<Shot>& shots, const std::vector<PooledShot>& state, std::size_t skip,
          Vector& value, Matrix& covariance) {
  const Eigen::Index n = shots.front().value.size();
  Matrix information = Matrix::Zero(n, n);
  Vector weighted = Vector::Zero(n);
  bool any = false;
  for (std::size_t i = 0; i < shots.size(); ++i) {
    if (i == skip || !state[i].used) {
      continue;
    }
    information += shots[i].information;
    weighted += shots[i].information * shots[i].value;
    any = true;
  }
  if (!any) {
    return false;
  }
  covariance = symmetric_inverse(information);
  value = covariance * weighted;
  return true;
}

}  // namespace

Result<PoolResult> pool_profiles(const std::vector<LensProfile>& profiles,
                                 const PoolOptions& options) {
  if (profiles.empty()) {
    return Error{"pooling needs at least one profile"};
  }
  const LensProfile& first = profiles.front();
  const std::size_t count = first.parameters.size();
  if (count == 0) {
    return Error{"pooling needs profiles with parameters"};
  }
  std::vector<Shot> shots;
  for (std::size_t i = 0; i < profiles.size(); ++i) {
    const LensProfile& profile = profiles[i];
    if (profile.model_id != first.model_id || profile.model_version != first.model_version) {
      return Error{"profile " + std::to_string(i) + " uses a different lens model (" +
                   profile.model_id + " instead of " + first.model_id + ")"};
    }
    Result<Shot> shot = to_shot(profile, count);
    if (!shot.ok()) {
      return Error{"profile " + std::to_string(i) + " " + shot.error().message};
    }
    shots.push_back(std::move(shot.value()));
  }

  PoolResult out;
  out.shots.assign(shots.size(), PooledShot{});
  out.used = static_cast<int>(shots.size());
  Vector value;
  Matrix covariance;
  const double dof = static_cast<double>(count);
  while (true) {
    // Distance of each shot in use from the pool of the others.
    std::size_t worst = shots.size();
    for (std::size_t i = 0; i < shots.size(); ++i) {
      if (!out.shots[i].used) {
        continue;
      }
      out.shots[i].distance = 0.0;
      if (fuse(shots, out.shots, i, value, covariance)) {
        const Vector d = shots[i].value - value;
        const Matrix spread = shots[i].covariance + covariance;
        out.shots[i].distance = std::sqrt(d.dot(Eigen::LLT<Matrix>(spread).solve(d)) / dof);
      }
      if (worst == shots.size() || out.shots[i].distance > out.shots[worst].distance) {
        worst = i;
      }
    }
    if (out.used < options.min_shots_for_rejection || options.outlier_threshold <= 0.0 ||
        out.shots[worst].distance <= options.outlier_threshold) {
      break;
    }
    out.shots[worst].used = false;
    --out.used;
  }

  fuse(shots, out.shots, shots.size(), value, covariance);
  std::size_t strongest = shots.size();
  for (std::size_t i = 0; i < shots.size(); ++i) {
    if (out.shots[i].used &&
        (strongest == shots.size() ||
         shots[i].information.trace() > shots[strongest].information.trace())) {
      strongest = i;
    }
  }

  LensProfile& pooled = out.profile;
  pooled.model_id = first.model_id;
  pooled.model_version = first.model_version;
  pooled.provenance = profiles[strongest].provenance;
  pooled.parameters.assign(value.data(), value.data() + value.size());
  pooled.covariance.assign(count, std::vector<double>(count, 0.0));
  for (std::size_t r = 0; r < count; ++r) {
    for (std::size_t c = 0; c < count; ++c) {
      pooled.covariance[r][c] =
          covariance(static_cast<Eigen::Index>(r), static_cast<Eigen::Index>(c));
    }
  }
  pooled.priors["lens"] = Prior{value, covariance, pooled.provenance, 1.0};
  return out;
}

}  // namespace librecam
