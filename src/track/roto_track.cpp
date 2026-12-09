#include "librecam/track/roto_track.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <limits>
#include <random>
#include <vector>

#include "librecam/planar_group.hpp"
#include "librecam/track/autotrack.hpp"

namespace librecam::track {

namespace {

struct Pair {
  Vec2 from;
  Vec2 to;
};

std::optional<Eigen::Matrix3d> fit_translation(const std::vector<Pair>& pairs) {
  if (pairs.empty()) {
    return std::nullopt;
  }
  Vec2 mean = Vec2::Zero();
  for (const Pair& p : pairs) {
    mean += p.to - p.from;
  }
  mean /= static_cast<double>(pairs.size());
  Eigen::Matrix3d h = Eigen::Matrix3d::Identity();
  h(0, 2) = mean.x();
  h(1, 2) = mean.y();
  return h;
}

std::optional<Eigen::Matrix3d> fit_affine(const std::vector<Pair>& pairs) {
  if (pairs.size() < 3) {
    return std::nullopt;
  }
  // Centred for conditioning: x' = A (x - c) + t.
  Vec2 c = Vec2::Zero();
  for (const Pair& p : pairs) {
    c += p.from;
  }
  c /= static_cast<double>(pairs.size());
  Eigen::MatrixXd a(static_cast<Eigen::Index>(pairs.size()), 3);
  Eigen::MatrixXd b(static_cast<Eigen::Index>(pairs.size()), 2);
  for (std::size_t i = 0; i < pairs.size(); ++i) {
    const Vec2 d = pairs[i].from - c;
    a.row(static_cast<Eigen::Index>(i)) << d.x(), d.y(), 1.0;
    b.row(static_cast<Eigen::Index>(i)) << pairs[i].to.x(), pairs[i].to.y();
  }
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(a, Eigen::ComputeThinU | Eigen::ComputeThinV);
  if (svd.singularValues()(2) < 1e-9 * std::max(1.0, svd.singularValues()(0))) {
    return std::nullopt;  // the points are in a line
  }
  const Eigen::MatrixXd x = svd.solve(b);  // 3 x 2
  Eigen::Matrix3d h = Eigen::Matrix3d::Identity();
  h(0, 0) = x(0, 0);
  h(0, 1) = x(1, 0);
  h(1, 0) = x(0, 1);
  h(1, 1) = x(1, 1);
  const Vec2 t(x(2, 0), x(2, 1));
  const Vec2 shift = t - h.topLeftCorner<2, 2>() * c;
  h(0, 2) = shift.x();
  h(1, 2) = shift.y();
  return h;
}

std::optional<Eigen::Matrix3d> fit_perspective(const std::vector<Pair>& pairs) {
  std::vector<Vec2> from;
  std::vector<Vec2> to;
  for (const Pair& p : pairs) {
    from.push_back(p.from);
    to.push_back(p.to);
  }
  return fit_homography(from, to);
}

std::optional<Eigen::Matrix3d> fit(RotoMotion motion, const std::vector<Pair>& pairs) {
  switch (motion) {
    case RotoMotion::kTranslation:
      return fit_translation(pairs);
    case RotoMotion::kAffine:
      return fit_affine(pairs);
    case RotoMotion::kPerspective:
      return fit_perspective(pairs);
  }
  return std::nullopt;
}

std::size_t sample_size(RotoMotion motion) {
  switch (motion) {
    case RotoMotion::kTranslation:
      return 1;
    case RotoMotion::kAffine:
      return 3;
    case RotoMotion::kPerspective:
      return 4;
  }
  return 4;
}

double error_of(const Eigen::Matrix3d& h, const Pair& p) {
  const auto q = apply_homography(h, p.from);
  return q ? (*q - p.to).norm() : std::numeric_limits<double>::infinity();
}

std::vector<std::size_t> inliers_of(const Eigen::Matrix3d& h, const std::vector<Pair>& pairs, double tolerance) {
  std::vector<std::size_t> out;
  for (std::size_t i = 0; i < pairs.size(); ++i) {
    if (error_of(h, pairs[i]) <= tolerance) {
      out.push_back(i);
    }
  }
  return out;
}

/// The motion most corners agree on, refitted to all that agree; nothing when too few agree.
std::optional<std::pair<Eigen::Matrix3d, std::vector<std::size_t>>> robust_fit(RotoMotion motion,
                                                                                const std::vector<Pair>& pairs,
                                                                                const RotoTrackOptions& options,
                                                                                std::mt19937& rng) {
  const std::size_t k = sample_size(motion);
  if (pairs.size() < k) {
    return std::nullopt;
  }
  std::uniform_int_distribution<std::size_t> pick(0, pairs.size() - 1);
  std::vector<std::size_t> best;
  for (int it = 0; it < options.ransac_iterations; ++it) {
    std::vector<Pair> sample;
    std::vector<std::size_t> used;
    for (int guard = 0; sample.size() < k && guard < 50; ++guard) {
      const std::size_t i = pick(rng);
      if (std::find(used.begin(), used.end(), i) == used.end()) {
        used.push_back(i);
        sample.push_back(pairs[i]);
      }
    }
    const auto h = fit(motion, sample);
    if (!h) {
      continue;
    }
    std::vector<std::size_t> in = inliers_of(*h, pairs, options.inlier_px);
    if (in.size() > best.size()) {
      best = std::move(in);
      if (best.size() == pairs.size()) {
        break;
      }
    }
  }
  if (best.size() < k) {
    return std::nullopt;
  }
  // Refit to the inliers twice: the second pass picks up corners the sample's motion just missed.
  std::optional<Eigen::Matrix3d> h;
  for (int pass = 0; pass < 2; ++pass) {
    std::vector<Pair> agreeing;
    for (const std::size_t i : best) {
      agreeing.push_back(pairs[i]);
    }
    h = fit(motion, agreeing);
    if (!h) {
      return std::nullopt;
    }
    std::vector<std::size_t> again = inliers_of(*h, pairs, options.inlier_px);
    if (again.size() < k) {
      return std::nullopt;
    }
    best = std::move(again);
  }
  return std::make_pair(*h, best);
}

RotoVertex moved(const Eigen::Matrix3d& h, const RotoVertex& v) {
  const Vec2 p = apply_homography(h, v.point).value_or(v.point);
  const Vec2 in = apply_homography(h, v.point + v.in).value_or(v.point + v.in) - p;
  const Vec2 out = apply_homography(h, v.point + v.out).value_or(v.point + v.out) - p;
  return RotoVertex{p, in, out};
}

/// Corners of `image` well inside `outline` (a pattern's width from the edge, so the background beside the object
/// does not pull them) and at least `spacing` from every corner in `existing`, strongest first.
std::vector<Vec2> corners_inside(const GrayImage& image, const std::vector<Vec2>& outline,
                                 const std::vector<Vec2>& existing, const RotoTrackOptions& options,
                                 std::size_t wanted) {
  AutotrackSettings settings;
  settings.min_distance_px = std::max(6.0, options.pattern_half + 1.0);
  settings.sensitivity = 0.6;
  const double margin = options.pattern_half + 2.0;
  const double spacing = settings.min_distance_px;
  std::vector<Vec2> out;
  for (const Feature& f : detect_features(image, settings, options.seed)) {
    if (out.size() >= wanted) {
      break;
    }
    const Vec2& p = f.position;
    if (p.x() < margin || p.y() < margin || p.x() > image.width - 1 - margin || p.y() > image.height - 1 - margin) {
      continue;
    }
    if (!outline_contains(outline, p) || distance_to_outline(outline, p) < margin) {
      continue;
    }
    const auto near = [&](const Vec2& q) { return (q - p).norm() < spacing; };
    if (std::any_of(existing.begin(), existing.end(), near) || std::any_of(out.begin(), out.end(), near)) {
      continue;
    }
    out.push_back(p);
  }
  return out;
}

}  // namespace

Result<RotoTrackRun> track_roto_shape(RotoShape& shape, int from, int to, const FrameFetch& frames,
                                      const RotoTrackOptions& options, const std::atomic<bool>* cancel,
                                      const std::function<void(int frame)>& progress) {
  if (shape.points.size() < 3) {
    return Error{"the mask needs at least three points to be tracked"};
  }
  const GrayImage* image = frames ? frames(from) : nullptr;
  if (image == nullptr) {
    return Error{"frame " + std::to_string(from) + " could not be read"};
  }
  std::vector<RotoVertex> vertices = shape_at(shape, from);
  const std::size_t wanted = static_cast<std::size_t>(std::max(options.min_inliers, options.max_features));
  std::vector<Vec2> features = corners_inside(*image, roto_outline(vertices), {}, options, wanted);
  if (static_cast<int>(features.size()) < options.min_inliers) {
    return Error{"there is too little texture inside the mask on frame " + std::to_string(from) +
                 " to track it (" + std::to_string(features.size()) + " corners found)"};
  }
  key_shape(shape, from, vertices);

  RotoTrackRun run;
  run.last_frame = from;
  const int step = to >= from ? 1 : -1;
  std::mt19937 rng(options.seed);
  Eigen::Matrix3d last_motion = Eigen::Matrix3d::Identity();
  ZnccOptions zncc;
  zncc.pattern_half_width = zncc.pattern_half_height = options.pattern_half;
  zncc.search_half_width = zncc.search_half_height = options.search_half;
  zncc.min_score = options.min_score;

  for (int frame = from + step; step > 0 ? frame <= to : frame >= to; frame += step) {
    if (cancel != nullptr && cancel->load()) {
      run.stop_reason = "stopped";
      break;
    }
    const GrayImage* next = frames(frame);
    if (next == nullptr) {
      run.stop_reason = "frame " + std::to_string(frame) + " could not be read";
      break;
    }
    // Follow every corner, predicting it moves as the shape did on the last step.
    std::vector<Pair> pairs;
    for (const Vec2& p : features) {
      const Vec2 predicted = apply_homography(last_motion, p).value_or(p);
      const ZnccMatch m = match_zncc(*image, p, *next, predicted, zncc);
      if (m.found && m.score >= options.min_score) {
        pairs.push_back(Pair{p, m.position});
      }
    }
    RotoMotion motion = options.motion;
    if (motion == RotoMotion::kPerspective && pairs.size() < 8) {
      motion = RotoMotion::kAffine;  // a perspective fit to a handful of corners is too loose
    }
    const auto fitted = robust_fit(motion, pairs, options, rng);
    if (!fitted || static_cast<int>(fitted->second.size()) < options.min_inliers) {
      run.stop_reason = "the object was lost on frame " + std::to_string(frame) + " (" +
                        std::to_string(fitted ? fitted->second.size() : 0) + " corners agreed)";
      break;
    }
    const Eigen::Matrix3d& h = fitted->first;
    for (RotoVertex& v : vertices) {
      v = moved(h, v);
    }
    key_shape(shape, frame, vertices);
    run.last_frame = frame;
    ++run.frames_tracked;
    if (progress) {
      progress(frame);
    }
    last_motion = h;
    // Keep the corners that agreed, and find more inside the moved shape when they thin out.
    std::vector<Vec2> kept;
    for (const std::size_t i : fitted->second) {
      kept.push_back(pairs[i].to);
    }
    if (kept.size() < wanted / 2) {
      const std::vector<Vec2> more =
          corners_inside(*next, roto_outline(vertices), kept, options, wanted - kept.size());
      kept.insert(kept.end(), more.begin(), more.end());
    }
    features = std::move(kept);
    image = next;
  }
  return run;
}

}  // namespace librecam::track
