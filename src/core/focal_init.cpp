#include "librecam/focal_init.hpp"

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/SVD>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <random>
#include <utility>

#include "focal_init_internal.hpp"

namespace librecam {

namespace {

using Mat3 = Eigen::Matrix3d;

struct Match {
  Vec2 a = Vec2::Zero();  // First view, pixels about the image centre.
  Vec2 b = Vec2::Zero();  // Second view.
};

struct FrameObservation {
  int track = 0;
  Vec2 uv = Vec2::Zero();
};

constexpr int kSampleSize = 8;
constexpr int kFocalSamples = 240;
constexpr double kMinFocalDiagonals = 0.2;  // Search range, in image diagonals.
constexpr double kMaxFocalDiagonals = 12.0;

// Similarity moving the centroid to the origin and the mean distance to sqrt(2).
Mat3 conditioner(const std::vector<Match>& matches, const std::vector<int>& use, bool second) {
  Vec2 mean = Vec2::Zero();
  for (const int i : use) {
    const Match& m = matches[static_cast<std::size_t>(i)];
    mean += second ? m.b : m.a;
  }
  mean /= static_cast<double>(use.size());
  double distance = 0.0;
  for (const int i : use) {
    const Match& m = matches[static_cast<std::size_t>(i)];
    distance += ((second ? m.b : m.a) - mean).norm();
  }
  distance /= static_cast<double>(use.size());
  const double scale = distance > 0.0 ? std::sqrt(2.0) / distance : 1.0;
  Mat3 t = Mat3::Identity();
  t(0, 0) = scale;
  t(1, 1) = scale;
  t(0, 2) = -scale * mean.x();
  t(1, 2) = -scale * mean.y();
  return t;
}

// Normalised eight-point fundamental matrix (b^T F a = 0) from the matches listed in `use`.
Mat3 eight_point(const std::vector<Match>& matches, const std::vector<int>& use) {
  const Mat3 ta = conditioner(matches, use, false);
  const Mat3 tb = conditioner(matches, use, true);
  Eigen::Matrix<double, 9, 9> normal = Eigen::Matrix<double, 9, 9>::Zero();
  for (const int i : use) {
    const Match& m = matches[static_cast<std::size_t>(i)];
    const Vec3 a = ta * Vec3(m.a.x(), m.a.y(), 1.0);
    const Vec3 b = tb * Vec3(m.b.x(), m.b.y(), 1.0);
    Eigen::Matrix<double, 9, 1> row;
    row << b.x() * a.x(), b.x() * a.y(), b.x(), b.y() * a.x(), b.y() * a.y(), b.y(), a.x(), a.y(),
        1.0;
    normal += row * row.transpose();
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 9, 9>> eigen(normal);
  const Eigen::Matrix<double, 9, 1> f = eigen.eigenvectors().col(0);
  Mat3 fundamental;
  fundamental << f(0), f(1), f(2), f(3), f(4), f(5), f(6), f(7), f(8);
  const Eigen::JacobiSVD<Mat3> svd(fundamental, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Vec3 singular = svd.singularValues();
  singular(2) = 0.0;  // Rank 2.
  fundamental = svd.matrixU() * singular.asDiagonal() * svd.matrixV().transpose();
  return tb.transpose() * fundamental * ta;
}

// Squared Sampson distance of a match to the epipolar geometry, pixels^2.
double sampson(const Mat3& f, const Match& m) {
  const Vec3 a(m.a.x(), m.a.y(), 1.0);
  const Vec3 b(m.b.x(), m.b.y(), 1.0);
  const Vec3 fa = f * a;
  const Vec3 ftb = f.transpose() * b;
  const double denominator =
      (fa.x() * fa.x()) + (fa.y() * fa.y()) + (ftb.x() * ftb.x()) + (ftb.y() * ftb.y());
  const double numerator = b.dot(fa);
  return denominator > 0.0 ? (numerator * numerator) / denominator
                           : std::numeric_limits<double>::max();
}

double median_sampson(const Mat3& f, const std::vector<Match>& matches,
                      std::vector<double>& scratch) {
  scratch.clear();
  for (const Match& m : matches) {
    scratch.push_back(sampson(f, m));
  }
  const auto middle = scratch.begin() + static_cast<std::ptrdiff_t>(scratch.size() / 2);
  std::nth_element(scratch.begin(), middle, scratch.end());
  return *middle;
}

// Least-median-of-squares fundamental matrix, refitted on its inliers. False when degenerate.
bool robust_fundamental(const std::vector<Match>& matches, int iterations, std::mt19937_64& rng,
                        Mat3& best) {
  const int n = static_cast<int>(matches.size());
  std::vector<int> order(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) {
    order[static_cast<std::size_t>(i)] = i;
  }
  std::vector<double> scratch;
  std::vector<int> sample(kSampleSize);
  double best_median = std::numeric_limits<double>::max();
  for (int it = 0; it < iterations; ++it) {
    for (int k = 0; k < kSampleSize; ++k) {
      // Partial Fisher-Yates; modulo keeps the draw identical on every platform.
      const auto pick = k + static_cast<int>(rng() % static_cast<std::uint64_t>(n - k));
      std::swap(order[static_cast<std::size_t>(k)], order[static_cast<std::size_t>(pick)]);
      sample[static_cast<std::size_t>(k)] = order[static_cast<std::size_t>(k)];
    }
    const Mat3 candidate = eight_point(matches, sample);
    if (!candidate.allFinite()) {
      continue;
    }
    const double median = median_sampson(candidate, matches, scratch);
    if (median < best_median) {
      best_median = median;
      best = candidate;
    }
  }
  if (best_median == std::numeric_limits<double>::max()) {
    return false;
  }
  // Robust scale from the median (Rousseeuw), then two refits on the matches within 2.5 sigma.
  for (int round = 0; round < 2; ++round) {
    const double median = median_sampson(best, matches, scratch);
    const double sigma =
        1.4826 * (1.0 + (5.0 / std::max(n - kSampleSize, 1))) * std::sqrt(std::max(median, 1e-12));
    const double limit = 2.5 * 2.5 * sigma * sigma;
    std::vector<int> inliers;
    for (int i = 0; i < n; ++i) {
      if (sampson(best, matches[static_cast<std::size_t>(i)]) <= limit) {
        inliers.push_back(i);
      }
    }
    if (std::cmp_less(inliers.size(), kSampleSize)) {
      return false;
    }
    const Mat3 refit = eight_point(matches, inliers);
    if (!refit.allFinite()) {
      return false;
    }
    best = refit;
  }
  return true;
}

// Mendonca-Cipolla cost of one pair at focal f: (s1 - s2) / s2 of E = K F K, K = diag(f, f, 1).
double pair_cost(const Mat3& fundamental, double focal) {
  const Vec3 k(focal, focal, 1.0);
  const Mat3 essential = k.asDiagonal() * fundamental * k.asDiagonal();
  const Vec3 s = Eigen::JacobiSVD<Mat3>(essential).singularValues();
  return s(1) > 0.0 ? (s(0) - s(1)) / s(1) : std::numeric_limits<double>::max();
}

double focal_at(double lo, double hi, int index) {
  return lo * std::pow(hi / lo, static_cast<double>(index) / (kFocalSamples - 1));
}

// Minimiser of `cost` over a log grid on [lo, hi], refined by golden section. `interior` is false
// when the minimum sits on the edge of the range.
template <typename Cost>
double minimise_focal(const Cost& cost, double lo, double hi, bool& interior) {
  int best = 0;
  double best_cost = std::numeric_limits<double>::max();
  for (int i = 0; i < kFocalSamples; ++i) {
    const double c = cost(focal_at(lo, hi, i));
    if (c < best_cost) {
      best_cost = c;
      best = i;
    }
  }
  interior = best > 0 && best < kFocalSamples - 1;
  if (!interior) {
    return focal_at(lo, hi, best);
  }
  double a = std::log(focal_at(lo, hi, best - 1));
  double b = std::log(focal_at(lo, hi, best + 1));
  const double ratio = 0.5 * (std::sqrt(5.0) - 1.0);
  double x1 = b - (ratio * (b - a));
  double x2 = a + (ratio * (b - a));
  double c1 = cost(std::exp(x1));
  double c2 = cost(std::exp(x2));
  for (int i = 0; i < 40; ++i) {
    if (c1 < c2) {
      b = x2;
      x2 = x1;
      c2 = c1;
      x1 = b - (ratio * (b - a));
      c1 = cost(std::exp(x1));
    } else {
      a = x1;
      x1 = x2;
      c1 = c2;
      x2 = a + (ratio * (b - a));
      c2 = cost(std::exp(x2));
    }
  }
  return std::exp(0.5 * (a + b));
}

std::vector<Match> shared_matches(const std::vector<FrameObservation>& a,
                                  const std::vector<FrameObservation>& b) {
  std::vector<Match> out;
  std::size_t i = 0;
  std::size_t j = 0;
  while (i < a.size() && j < b.size()) {
    if (a[i].track < b[j].track) {
      ++i;
    } else if (b[j].track < a[i].track) {
      ++j;
    } else {
      out.push_back(Match{.a = a[i].uv, .b = b[j].uv});
      ++i;
      ++j;
    }
  }
  return out;
}

double median_of(std::vector<double> values) {
  const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

}  // namespace

namespace detail {

PairGeometry pair_fundamentals(const std::vector<Track>& tracks, int image_width, int image_height,
                               const FocalInitOptions& options) {
  const Vec2 centre(0.5 * image_width, 0.5 * image_height);
  const int min_shared = std::max(options.min_shared_tracks, kSampleSize + 1);

  // Observations per frame, ordered by track id (frames ordered by the map).
  std::map<int, std::vector<FrameObservation>> by_frame;
  for (const Track& track : tracks) {
    for (const Observation& o : track.observations) {
      by_frame[o.frame].push_back(FrameObservation{.track = track.id, .uv = o.uv - centre});
    }
  }
  std::vector<const std::vector<FrameObservation>*> frames;
  for (auto& [frame, observations] : by_frame) {
    std::sort(
        observations.begin(), observations.end(),
        [](const FrameObservation& x, const FrameObservation& y) { return x.track < y.track; });
    frames.push_back(&observations);
  }

  PairGeometry geometry;
  const int frame_count = static_cast<int>(frames.size());
  geometry.frame_count = frame_count;
  if (frame_count < 2) {
    return geometry;
  }

  // Pairs: from each anchor frame, the farthest later frame that still shares enough tracks, and
  // the frame half way to it. Wide baselines carry the signal; the half step adds redundancy.
  std::vector<std::pair<int, int>> pairs;
  const int anchors = std::clamp(options.max_anchor_frames, 1, frame_count - 1);
  for (int k = 0; k < anchors; ++k) {
    const int a = (k * (frame_count - 1)) / anchors;
    int far = -1;
    for (int b = frame_count - 1; b > a; --b) {
      const auto shared =
          shared_matches(*frames[static_cast<std::size_t>(a)], *frames[static_cast<std::size_t>(b)])
              .size();
      if (std::cmp_greater_equal(shared, min_shared)) {
        far = b;
        break;
      }
    }
    if (far < 0) {
      continue;
    }
    pairs.emplace_back(a, far);
    const int half = a + ((far - a) / 2);
    if (half > a && half < far) {
      pairs.emplace_back(a, half);
    }
  }

  std::mt19937_64 rng(options.seed);
  for (const auto& [a, b] : pairs) {
    const std::vector<Match> matches =
        shared_matches(*frames[static_cast<std::size_t>(a)], *frames[static_cast<std::size_t>(b)]);
    ++geometry.pairs_tried;
    Mat3 fundamental = Mat3::Zero();
    if (robust_fundamental(matches, options.lmeds_iterations, rng, fundamental)) {
      geometry.fundamentals.push_back(fundamental);
    }
  }
  return geometry;
}

}  // namespace detail

Result<FocalEstimate> estimate_focal_from_tracks(const std::vector<Track>& tracks, int image_width,
                                                 int image_height,
                                                 const FocalInitOptions& options) {
  if (image_width <= 0 || image_height <= 0) {
    return Error{"focal initialisation needs the image size"};
  }
  const detail::PairGeometry geometry =
      detail::pair_fundamentals(tracks, image_width, image_height, options);
  FocalEstimate estimate;
  if (geometry.frame_count < 2) {
    estimate.note = "fewer than two frames carry tracks";
    return estimate;
  }
  estimate.pairs_tried = geometry.pairs_tried;

  const double diagonal = std::hypot(static_cast<double>(image_width), image_height);
  const double lo = kMinFocalDiagonals * diagonal;
  const double hi = kMaxFocalDiagonals * diagonal;
  std::vector<Mat3> informative;
  std::vector<double> log_focals;
  for (const Mat3& fundamental : geometry.fundamentals) {
    bool interior = false;
    const double focal =
        minimise_focal([&](double f) { return pair_cost(fundamental, f); }, lo, hi, interior);
    if (interior) {
      informative.push_back(fundamental);
      log_focals.push_back(std::log(focal));
    }
  }
  estimate.pairs_used = static_cast<int>(informative.size());
  if (informative.empty()) {
    estimate.note = estimate.pairs_tried == 0
                        ? "no frame pair shares enough tracks"
                        : "the camera motion does not constrain the focal length";
    return estimate;
  }

  bool interior = false;
  estimate.focal_px = minimise_focal(
      [&](double f) {
        double sum = 0.0;
        for (const Mat3& fundamental : informative) {
          sum += std::min(pair_cost(fundamental, f), 1.0);  // Capped: one bad pair cannot rule.
        }
        return sum;
      },
      lo, hi, interior);

  const double centre_log = median_of(log_focals);
  std::vector<double> deviations;
  for (const double v : log_focals) {
    deviations.push_back(std::abs(v - centre_log));
  }
  estimate.pair_spread = 1.4826 * median_of(deviations);

  const bool enough_pairs = estimate.pairs_used >= options.min_pairs;
  const bool agree = estimate.pair_spread <= options.max_pair_spread;
  estimate.low_confidence = !(interior && enough_pairs && agree);
  const double spread_term =
      options.max_pair_spread > 0.0
          ? std::clamp(1.0 - (0.5 * estimate.pair_spread / options.max_pair_spread), 0.0, 1.0)
          : 0.0;
  const double pair_term =
      std::min(1.0, static_cast<double>(estimate.pairs_used) / std::max(2 * options.min_pairs, 1));
  estimate.confidence = interior ? spread_term * pair_term : 0.0;
  if (!interior) {
    estimate.note = "the focal cost has no minimum inside the search range";
  } else if (!enough_pairs) {
    estimate.note = "too few frame pairs constrain the focal length";
  } else if (!agree) {
    estimate.note = "frame pairs disagree on the focal length (weak or degenerate motion)";
  }
  return estimate;
}

Result<FocalEstimate> estimate_focal_from_project(const Project& project, const FocalInitOptions& options) {
  const double aspect = camera_pixel_aspect(project.camera);
  if (std::abs(aspect - 1.0) < 1e-9) {
    return estimate_focal_from_tracks(project.tracks, project.camera.image_width, project.camera.image_height,
                                      options);
  }
  // Anamorphic: stretch the plate horizontally so the pixels are square, estimate there, and hand back the vertical
  // focal length (the spherical-equivalent one).
  std::vector<Track> square = project.tracks;
  for (Track& t : square) {
    for (Observation& o : t.observations) {
      o.uv.x() = project.camera.cx + aspect * (o.uv.x() - project.camera.cx);
    }
  }
  const int width = static_cast<int>(std::lround(static_cast<double>(project.camera.image_width) * aspect));
  return estimate_focal_from_tracks(square, width, project.camera.image_height, options);
}

}  // namespace librecam
