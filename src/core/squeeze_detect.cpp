#include "librecam/squeeze_detect.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

#include "focal_init_internal.hpp"

namespace librecam {

namespace {

using Mat3 = Eigen::Matrix3d;

constexpr int kSqueezeSamples = 96;
constexpr int kFocalSamples = 120;
constexpr double kMinFocalDiagonals = 0.2;  // Vertical focal search range, in image diagonals.
constexpr double kMaxFocalDiagonals = 12.0;

double log_step(double lo, double hi, int index, int count) {
  return lo * std::pow(hi / lo, static_cast<double>(index) / (count - 1));
}

// Mendonca-Cipolla cost (s1 - s2) / s2 of E = K F K with K = diag(fx, fy, 1), capped at 1 so one
// bad pair cannot rule. The two non-zero singular values come from the trace and the second
// invariant of E E^T, which avoids an SVD in the inner loop.
double pair_cost(const Mat3& fundamental, double fx, double fy) {
  const Vec3 k(fx, fy, 1.0);
  const Mat3 essential = k.asDiagonal() * fundamental * k.asDiagonal();
  const Mat3 gram = essential * essential.transpose();
  const double trace = gram.trace();
  const double second = 0.5 * ((trace * trace) - (gram * gram).trace());
  const double root = std::sqrt(std::max((trace * trace) - (4.0 * second), 0.0));
  const double small = 0.5 * (trace - root);
  if (!(small > 0.0)) {
    return 1.0;
  }
  const double ratio = std::sqrt((0.5 * (trace + root)) / small);
  return std::min(ratio - 1.0, 1.0);
}

struct Minimum {
  int squeeze_index = 0;
  int focal_index = 0;
  double cost = std::numeric_limits<double>::max();
};

// Per-pair cost over the (squeeze, focal) grid, and minima of sums over subsets of the pairs.
class CostTable {
 public:
  CostTable(const std::vector<Mat3>& fundamentals, double min_squeeze, double max_squeeze,
            double min_focal, double max_focal)
      : pairs_(fundamentals.size()),
        min_squeeze_(min_squeeze),
        max_squeeze_(max_squeeze),
        min_focal_(min_focal),
        max_focal_(max_focal),
        cost_(pairs_ * kSqueezeSamples * kFocalSamples) {
    for (std::size_t p = 0; p < pairs_; ++p) {
      for (int i = 0; i < kSqueezeSamples; ++i) {
        for (int j = 0; j < kFocalSamples; ++j) {
          const double f = focal(j);
          cost_[index(p, i, j)] = pair_cost(fundamentals[p], f / squeeze(i), f);
        }
      }
    }
  }

  [[nodiscard]] double squeeze(int i) const {
    return log_step(min_squeeze_, max_squeeze_, i, kSqueezeSamples);
  }
  [[nodiscard]] double focal(int j) const {
    return log_step(min_focal_, max_focal_, j, kFocalSamples);
  }

  // Minimum over the grid of the cost summed over pairs p with p % modulus == remainder.
  [[nodiscard]] Minimum minimum(std::size_t modulus, std::size_t remainder) const {
    Minimum best;
    for (int i = 0; i < kSqueezeSamples; ++i) {
      for (int j = 0; j < kFocalSamples; ++j) {
        double sum = 0.0;
        for (std::size_t p = remainder; p < pairs_; p += modulus) {
          sum += cost_[index(p, i, j)];
        }
        if (sum < best.cost) {
          best = Minimum{.squeeze_index = i, .focal_index = j, .cost = sum};
        }
      }
    }
    return best;
  }

 private:
  [[nodiscard]] std::size_t index(std::size_t p, int i, int j) const {
    return (((p * kSqueezeSamples) + static_cast<std::size_t>(i)) * kFocalSamples) +
           static_cast<std::size_t>(j);
  }

  std::size_t pairs_;
  double min_squeeze_;
  double max_squeeze_;
  double min_focal_;
  double max_focal_;
  std::vector<double> cost_;
};

// Golden-section minimiser of `cost` over log x in [lo, hi].
template <typename Cost>
double golden(const Cost& cost, double lo, double hi, int steps) {
  double a = std::log(lo);
  double b = std::log(hi);
  const double ratio = 0.5 * (std::sqrt(5.0) - 1.0);
  double x1 = b - (ratio * (b - a));
  double x2 = a + (ratio * (b - a));
  double c1 = cost(std::exp(x1));
  double c2 = cost(std::exp(x2));
  for (int i = 0; i < steps; ++i) {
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

void apply_user(const SqueezeOptions& options, SqueezeEstimate& out) {
  if (!options.user_squeeze) {
    return;
  }
  const double user = *options.user_squeeze;
  out.disagrees_with_user =
      !out.low_confidence && std::abs(std::log(out.detected / user)) > options.snap_tolerance;
  if (out.disagrees_with_user) {
    out.note = "the scene suggests a different squeeze than the one given; the given value is used";
  }
  out.squeeze = user;
  out.snapped = false;
  out.source = SqueezeSource::kUser;
  out.estimated = false;
}

}  // namespace

Result<SqueezeEstimate> detect_squeeze(const std::vector<Track>& tracks, int image_width,
                                       int image_height, const SqueezeOptions& options) {
  if (image_width <= 0 || image_height <= 0) {
    return Error{"squeeze detection needs the image size"};
  }
  if (options.user_squeeze &&
      !(std::isfinite(*options.user_squeeze) && *options.user_squeeze > 0.0)) {
    return Error{"the given squeeze must be a positive number"};
  }
  if (!(options.min_squeeze > 0.0) || !(options.max_squeeze > options.min_squeeze)) {
    return Error{"squeeze search range is empty"};
  }

  SqueezeEstimate out;
  const detail::PairGeometry geometry =
      detail::pair_fundamentals(tracks, image_width, image_height, options.pairs);
  const std::vector<Mat3>& fundamentals = geometry.fundamentals;
  out.pairs_used = static_cast<int>(fundamentals.size());
  if (fundamentals.empty()) {
    out.note = "no frame pair constrains the squeeze";
    apply_user(options, out);
    return out;
  }

  const double diagonal = std::hypot(static_cast<double>(image_width), image_height);
  const CostTable table(fundamentals, options.min_squeeze, options.max_squeeze,
                        kMinFocalDiagonals * diagonal, kMaxFocalDiagonals * diagonal);
  const Minimum all = table.minimum(1, 0);
  const bool interior = all.squeeze_index > 0 && all.squeeze_index < kSqueezeSamples - 1 &&
                        all.focal_index > 0 && all.focal_index < kFocalSamples - 1;
  out.detected = table.squeeze(all.squeeze_index);
  out.focal_px = table.focal(all.focal_index);
  if (interior) {
    // Refine between the neighbouring grid nodes: squeeze outside, focal inside.
    const auto total = [&](double squeeze, double focal) {
      double sum = 0.0;
      for (const Mat3& fundamental : fundamentals) {
        sum += pair_cost(fundamental, focal / squeeze, focal);
      }
      return sum;
    };
    const double focal_lo = table.focal(all.focal_index - 1);
    const double focal_hi = table.focal(all.focal_index + 1);
    const auto best_focal = [&](double squeeze) {
      return golden([&](double f) { return total(squeeze, f); }, focal_lo, focal_hi, 24);
    };
    out.detected =
        golden([&](double s) { return total(s, best_focal(s)); },
               table.squeeze(all.squeeze_index - 1), table.squeeze(all.squeeze_index + 1), 24);
    out.focal_px = best_focal(out.detected);
  }

  // Two disjoint halves of the pairs must tell the same story.
  double split = std::numeric_limits<double>::infinity();
  if (fundamentals.size() >= 2) {
    const Minimum even = table.minimum(2, 0);
    const Minimum odd = table.minimum(2, 1);
    split =
        std::abs(std::log(table.squeeze(even.squeeze_index) / table.squeeze(odd.squeeze_index)));
  }
  const bool enough_pairs = out.pairs_used >= options.min_pairs;
  const bool agree = split <= options.max_split;
  out.low_confidence = !(interior && enough_pairs && agree);
  const double split_term =
      options.max_split > 0.0 ? std::clamp(1.0 - (0.5 * split / options.max_split), 0.0, 1.0) : 0.0;
  const double pair_term =
      std::min(1.0, static_cast<double>(out.pairs_used) / std::max(2 * options.min_pairs, 1));
  out.confidence = interior ? split_term * pair_term : 0.0;
  if (!interior) {
    out.note = "the squeeze cost has no minimum inside the search range";
  } else if (!enough_pairs) {
    out.note = "too few frame pairs constrain the squeeze";
  } else if (!agree) {
    out.note = "frame pairs disagree on the squeeze (weak or degenerate motion)";
  }

  if (out.low_confidence) {
    out.squeeze = 1.0;  // Default; flagged estimated.
    out.source = SqueezeSource::kDefault;
  } else {
    out.squeeze = out.detected;
    out.source = SqueezeSource::kDetected;
    for (const double standard : options.standard_ratios) {
      if (standard > 0.0 && std::abs(std::log(out.detected / standard)) <= options.snap_tolerance) {
        out.squeeze = standard;
        out.snapped = true;
        break;
      }
    }
  }
  apply_user(options, out);
  return out;
}

}  // namespace librecam
