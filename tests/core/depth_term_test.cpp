// A depth pass as a weak solve term, measured on the synthetic harness: does it help a shot whose tracks alone cannot
// separate depth from focal length, and what does a noisy, drifting or wrongly labelled pass do?

#include "librecam/depth_term.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <map>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "librecam/pipeline.hpp"
#include "librecam/problem.hpp"
#include "librecam/solver.hpp"
#include "support/synth_scene.hpp"

using namespace librecam;
using namespace librecam::synth;

namespace {

// A low-parallax shot: a short dolly, so depth and focal length trade off in the tracks.
Scene low_parallax(unsigned seed, double baseline = 0.4, double track_noise_px = 0.6) {
  SceneSpec spec;
  spec.frames = 12;
  spec.points = 60;
  spec.noise_px = track_noise_px;
  spec.baseline = baseline;
  spec.depth_min = 5.0;
  spec.depth_max = 12.0;
  spec.seed = seed;
  return make_scene(spec);
}

// A start near the truth with the focal length wrong by `focal_error` (fractional); cx and cy held, fx and fy free.
SolveProblem start_from(const Scene& scene, double focal_error, unsigned seed) {
  Project p = scene.project;
  p.camera.fx = p.camera.fy = scene.spec.focal_px * (1.0 + focal_error);
  std::mt19937 rng = scene_rng(seed);
  std::normal_distribution<double> n(0.0, 0.02);
  const double move = 0.05 * scene.spec.baseline;  // camera starts are off by a twentieth of the travel
  for (const auto& [frame, pose] : scene.truth.poses) {
    p.poses.push_back(FramePose{frame, Sophus::SE3d(pose.so3() * Sophus::SO3d::exp(Vec3(n(rng), n(rng), n(rng)) * 0.2),
                                                    pose.translation() + Vec3(n(rng), n(rng), n(rng)) * (move / 0.02))});
  }
  for (const auto& [id, x] : scene.truth.points) {
    p.points.push_back(PointEntry{id, x + Vec3(n(rng), n(rng), n(rng))});
  }
  auto problem = build_problem(p);
  REQUIRE(problem.ok());
  problem.value().intrinsics.fix(2);
  problem.value().intrinsics.fix(3);
  return problem.value();
}

struct Errors {
  double focal = 0.0;   ///< Relative error of fx.
  double points = 0.0;  ///< RMS distance of the solved points from the truth, as a fraction of the median depth.
  double shape = 0.0;   ///< The same after the best rotation, shift and scale onto the truth: the solve's shape only.
};

Errors errors_of(const Scene& scene, const SolveProblem& solved) {
  Errors e;
  e.focal = std::abs(solved.intrinsics.values[0] / scene.spec.focal_px - 1.0);
  const std::size_t n = solved.track_ids.size();
  double sum = 0.0;
  Eigen::Matrix3Xd from(3, static_cast<Eigen::Index>(n));
  Eigen::Matrix3Xd to(3, static_cast<Eigen::Index>(n));
  for (std::size_t j = 0; j < n; ++j) {
    const Vec3& truth = scene.truth.points.at(solved.track_ids[j]);
    sum += (solved.points[j] - truth).squaredNorm();
    from.col(static_cast<Eigen::Index>(j)) = solved.points[j];
    to.col(static_cast<Eigen::Index>(j)) = truth;
  }
  e.points = std::sqrt(sum / static_cast<double>(n)) / 8.5;
  const Eigen::Matrix4d similarity = Eigen::umeyama(from, to, true);
  double aligned = 0.0;
  for (std::size_t j = 0; j < n; ++j) {
    const Vec3 mapped = (similarity * solved.points[j].homogeneous()).head<3>();
    aligned += (mapped - scene.truth.points.at(solved.track_ids[j])).squaredNorm();
  }
  e.shape = std::sqrt(aligned / static_cast<double>(n)) / 8.5;
  return e;
}

enum class Pass { kNone, kExact, kDrifting, kInverseAsZ };

// What a pass would hold at every tracked point, from the truth: scale 0.37 (any unit), log-normal noise.
std::vector<DepthObservation> depth_from_truth(const Scene& scene, double noise, Pass kind, unsigned seed) {
  std::mt19937 rng = scene_rng(seed + 1000);
  std::normal_distribution<double> n(0.0, 1.0);
  std::vector<DepthObservation> out;
  for (const Track& t : scene.project.tracks) {
    const Vec3& x = scene.truth.points.at(t.id);
    for (const Observation& o : t.observations) {
      const double z = (scene.truth.poses.at(o.frame) * x).z();
      double scale = 0.37;
      if (kind == Pass::kDrifting) {
        scale *= 1.0 + 0.35 * std::sin(0.9 * o.frame);  // a pass whose scale wanders from frame to frame
      }
      double value = scale * z * std::exp(noise * n(rng));
      if (kind == Pass::kInverseAsZ) {
        value = 1.0 / (scale * z) * std::exp(noise * n(rng));
      }
      out.push_back({o.frame, t.id, value});
    }
  }
  return out;
}

struct Averages {
  double focal = 0.0;
  double points = 0.0;
  double shape = 0.0;
};

Averages mean_errors(Pass kind, double noise, double sigma_log, int seeds, double baseline = 0.4,
                     double track_noise_px = 0.6) {
  Averages a;
  SolverOptions options;
  options.loss = LossConfig{LossKind::kCauchy, 3.0};
  options.max_iterations = 60;
  for (int s = 1; s <= seeds; ++s) {
    const Scene scene = low_parallax(static_cast<unsigned>(s), baseline, track_noise_px);
    SolveProblem start = start_from(scene, 0.08, static_cast<unsigned>(s));
    if (kind != Pass::kNone) {
      DepthTermOptions o;
      o.sigma_log = sigma_log;
      REQUIRE(add_depth_cue(start, depth_from_truth(scene, noise, kind, static_cast<unsigned>(s)), o) != nullptr);
    }
    const auto solved = solve(start, options);
    REQUIRE(solved.ok());
    const Errors e = errors_of(scene, solved.value().problem);
    a.focal += e.focal / seeds;
    a.points += e.points / seeds;
    a.shape += e.shape / seeds;
  }
  return a;
}

void print_row(const char* label, const Averages& a) {
  std::printf("  %-22s focal err %.4f  shape err %.4f  (points vs truth %.4f)\n", label, a.focal, a.shape, a.points);
}

}  // namespace

TEST_CASE("depth_term: measurement on a low-parallax shot", "[.][experiment][depth_term]") {
  const int seeds = 8;
  struct Regime {
    const char* name;
    double baseline;
    double track_noise;
  };
  for (const Regime r : {Regime{"baseline 0.4, noise 0.6 px", 0.4, 0.6}, Regime{"baseline 0.1, noise 1.0 px", 0.1, 1.0},
                         Regime{"baseline 0.05, noise 1.5 px", 0.05, 1.5}}) {
    std::printf("%s\n", r.name);
    print_row("tracks only", mean_errors(Pass::kNone, 0.0, 0.1, seeds, r.baseline, r.track_noise));
    for (const double noise : {0.02, 0.05, 0.10, 0.20}) {
      char label[40];
      std::snprintf(label, sizeof(label), "exact depth, noise %.2f", noise);
      print_row(label, mean_errors(Pass::kExact, noise, 0.10, seeds, r.baseline, r.track_noise));
    }
    print_row("scale drifts +-35%", mean_errors(Pass::kDrifting, 0.05, 0.10, seeds, r.baseline, r.track_noise));
    print_row("inverse labelled Z", mean_errors(Pass::kInverseAsZ, 0.05, 0.10, seeds, r.baseline, r.track_noise));
  }
}

TEST_CASE("depth_term: paired measurement with the lens known", "[.][experiment][depth_term]") {
  struct Regime {
    const char* name;
    double baseline;
    double track_noise;
  };
  SolverOptions options;
  options.loss = LossConfig{LossKind::kCauchy, 3.0};
  options.max_iterations = 60;
  for (const Regime r : {Regime{"baseline 0.4, noise 0.6 px", 0.4, 0.6}, Regime{"baseline 0.1, noise 1.0 px", 0.1, 1.0},
                         Regime{"baseline 0.05, noise 2.0 px", 0.05, 2.0}}) {
    for (const double depth_noise : {0.03, 0.10}) {
      int wins = 0;
      const int seeds = 16;
      double ratio_sum = 0.0;
      for (int s = 1; s <= seeds; ++s) {
        const Scene scene = low_parallax(static_cast<unsigned>(s), r.baseline, r.track_noise);
        SolveProblem start = start_from(scene, 0.0, static_cast<unsigned>(s));
        start.intrinsics.fix(0);
        start.intrinsics.fix(1);
        const auto plain = solve(start, options);
        SolveProblem aided = start;
        DepthTermOptions o;
        REQUIRE(add_depth_cue(aided, depth_from_truth(scene, depth_noise, Pass::kExact, static_cast<unsigned>(s)), o) !=
                nullptr);
        const auto with = solve(aided, options);
        REQUIRE(plain.ok());
        REQUIRE(with.ok());
        const double a = errors_of(scene, plain.value().problem).shape;
        const double b = errors_of(scene, with.value().problem).shape;
        wins += b < a ? 1 : 0;
        ratio_sum += b / a;
      }
      std::printf("  %-28s depth noise %.2f: depth cue better in %d of %d, mean shape error ratio %.3f\n", r.name,
                  depth_noise, wins, seeds, ratio_sum / seeds);
    }
  }
}

namespace {

// Shape error of the tracks-only solve and of the solve with a depth cue, over `seeds` shots with the lens known.
struct Paired {
  int wins = 0;
  double ratio = 0.0;  ///< Mean of (with the cue) / (tracks only), over the seeds.
};

Paired paired(double baseline, double track_noise, double depth_noise, Pass kind, int seeds) {
  SolverOptions options;
  options.loss = LossConfig{LossKind::kCauchy, 3.0};
  options.max_iterations = 60;
  Paired out;
  for (int s = 1; s <= seeds; ++s) {
    const Scene scene = low_parallax(static_cast<unsigned>(s), baseline, track_noise);
    SolveProblem start = start_from(scene, 0.0, static_cast<unsigned>(s));
    start.intrinsics.fix(0);
    start.intrinsics.fix(1);
    const auto plain = solve(start, options);
    SolveProblem aided = start;
    REQUIRE(add_depth_cue(aided, depth_from_truth(scene, depth_noise, kind, static_cast<unsigned>(s))) != nullptr);
    const auto with = solve(aided, options);
    REQUIRE(plain.ok());
    REQUIRE(with.ok());
    const double a = errors_of(scene, plain.value().problem).shape;
    const double b = errors_of(scene, with.value().problem).shape;
    out.wins += b < a ? 1 : 0;
    out.ratio += (b / a) / seeds;
  }
  return out;
}

DepthAlignment good_alignment() {
  DepthAlignment a;
  a.meaning = DepthMeaning::kZ;
  a.frames_ok = 6;
  for (int i = 0; i < 6; ++i) {
    DepthFrameReport r;
    r.frame = i;
    r.fit.ok = true;
    r.fit.relative_residual = 0.03;
    a.frames.push_back(r);
  }
  return a;
}

}  // namespace

TEST_CASE("depth_term: it helps where the tracks are weak and the lens is known", "[depth_term]") {
  // Measured over 16 seeds: better in 16 of 16, mean shape error 0.58 of the tracks-only error. Asserted loosely.
  const Paired p = paired(0.05, 2.0, 0.10, Pass::kExact, 8);
  INFO("better in " << p.wins << " of 8, mean ratio " << p.ratio);
  CHECK(p.wins >= 7);
  CHECK(p.ratio < 0.8);
}

TEST_CASE("depth_term: it does no harm where the tracks are already good", "[depth_term]") {
  // Measured over 16 seeds: mean ratio 1.002 with a 10 % pass.
  const Paired p = paired(0.4, 0.6, 0.10, Pass::kExact, 8);
  INFO("mean ratio " << p.ratio);
  CHECK(p.ratio < 1.05);
}

TEST_CASE("depth_term: a pass with the wrong meaning does real damage, which is why the guard exists",
          "[depth_term]") {
  const Paired p = paired(0.1, 1.0, 0.05, Pass::kInverseAsZ, 4);
  INFO("mean ratio " << p.ratio);
  CHECK(p.ratio > 2.0);  // worse than not using the pass, by a lot
}

TEST_CASE("depth_term: the guard refuses a pass that should not be trusted", "[depth_term]") {
  CHECK(depth_term_allowed(good_alignment()).allowed);

  // Any meaning is allowed now: inverse and relative passes are made depth-like frame by frame first.
  DepthAlignment relative = good_alignment();
  relative.meaning = DepthMeaning::kRelative;
  CHECK(depth_term_allowed(relative).allowed);

  DepthAlignment mislabelled = good_alignment();
  mislabelled.likely_meaning = DepthMeaning::kInverse;
  CHECK_FALSE(depth_term_allowed(mislabelled).allowed);

  // A wandering scale is followed frame by frame (the smoothed lines), so it is no reason to refuse.
  DepthAlignment wandering = good_alignment();
  wandering.scale_wanders = true;
  CHECK(depth_term_allowed(wandering).allowed);

  DepthAlignment poor = good_alignment();
  for (auto& f : poor.frames) {
    f.fit.relative_residual = 0.4;
  }
  CHECK_FALSE(depth_term_allowed(poor).allowed);

  DepthAlignment few = good_alignment();
  few.frames_ok = 2;
  CHECK_FALSE(depth_term_allowed(few).allowed);
}

TEST_CASE("depth_term: it adds nothing without enough data or weight, and is named an estimate", "[depth_term]") {
  const Scene scene = low_parallax(1);
  SolveProblem problem = start_from(scene, 0.0, 1);
  CHECK(add_depth_cue(problem, {}) == nullptr);
  auto data = depth_from_truth(scene, 0.05, Pass::kExact, 1);
  DepthTermOptions off;
  off.weight = 0.0;
  CHECK(add_depth_cue(problem, data, off) == nullptr);
  DepthTermOptions inverse;
  inverse.meaning = DepthMeaning::kInverse;
  CHECK(add_depth_cue(problem, data, inverse) == nullptr);
  CHECK(problem.terms.empty());

  const auto term = add_depth_cue(problem, data);
  REQUIRE(term != nullptr);
  CHECK(term->name().find("estimated") != std::string::npos);
  SolverOptions options;
  options.max_iterations = 30;
  const auto solved = solve(problem, options);
  REQUIRE(solved.ok());
  REQUIRE(solved.value().summary.terms.size() == 1);
  CHECK(solved.value().summary.terms[0].name.find("depth cue") != std::string::npos);
  CHECK(std::isfinite(term->scale_log()));
}

TEST_CASE("depth_term: the pipeline uses it only in the final fit, and names it", "[depth_term]") {
  const Scene scene = low_parallax(3, 0.4, 0.6);
  Project tracks = scene.project;
  tracks.camera.source = ParamSource::kKnown;
  PipelineOptions plain_options;
  const auto plain = solve_pipeline(tracks, plain_options);
  REQUIRE(plain.ok());

  PipelineOptions aided_options;
  aided_options.extra_terms.push_back(std::make_shared<DepthTerm>(
      depth_from_truth(scene, 0.05, Pass::kExact, 3), DepthTermOptions{}));
  const auto aided = solve_pipeline(tracks, aided_options);
  REQUIRE(aided.ok());
  bool named = false;
  bool cue_listed = false;
  for (const std::string& note : aided.value().health.notes) {
    named = named || note.find("extra cue term") != std::string::npos;
    cue_listed = cue_listed || note.find("depth cue") != std::string::npos;
  }
  CHECK(named);
  CHECK(cue_listed);
  for (const std::string& note : plain.value().health.notes) {
    CHECK(note.find("extra cue term") == std::string::npos);  // off means off
  }
  // On a shot whose tracks are good the cue does not make the reprojection error worse.
  CHECK(aided.value().health.rms_px < plain.value().health.rms_px * 1.2 + 0.05);
}

namespace {

// What a depth model gives at every tracked point: relative inverse depth, value = a_f / z + b_f, with a scale and a
// shift that flicker from frame to frame, and log-normal noise.
std::vector<DepthObservation> model_pass(const Scene& scene, double noise, unsigned seed) {
  std::mt19937 rng = scene_rng(seed + 2000);
  std::normal_distribution<double> n(0.0, 1.0);
  std::vector<DepthObservation> out;
  for (const Track& t : scene.project.tracks) {
    const Vec3& x = scene.truth.points.at(t.id);
    for (const Observation& o : t.observations) {
      const double z = (scene.truth.poses.at(o.frame) * x).z();
      const double a = 3.0 * (1.0 + 0.15 * std::sin(2.3 * o.frame));  // flicker
      const double b = 0.05 * std::cos(1.7 * o.frame);
      out.push_back({o.frame, t.id, (a / z + b) * std::exp(noise * n(rng))});
    }
  }
  return out;
}

// The alignment of such a pass to a solve, frame by frame, as the session makes it.
DepthAlignment align_to(const SolveProblem& solved, const std::vector<DepthObservation>& pass, DepthMeaning meaning) {
  std::map<int, int> camera_of;
  for (std::size_t i = 0; i < solved.frames.size(); ++i) {
    camera_of[solved.frames[i]] = static_cast<int>(i);
  }
  std::map<int, int> point_of;
  for (std::size_t j = 0; j < solved.track_ids.size(); ++j) {
    point_of[solved.track_ids[j]] = static_cast<int>(j);
  }
  std::map<int, std::vector<DepthSample>> by_frame;
  for (const auto& o : pass) {
    const Vec3 cam = solved.cameras[static_cast<std::size_t>(camera_of.at(o.frame))] *
                     solved.points[static_cast<std::size_t>(point_of.at(o.track))];
    DepthSample s;
    s.z = cam.z();
    s.ray = cam.norm();
    s.value = o.value;
    s.track_id = o.track;
    by_frame[o.frame].push_back(s);
  }
  std::vector<DepthFrameReport> frames;
  for (const auto& [frame, samples] : by_frame) {
    DepthFrameReport r;
    r.frame = frame;
    r.fit = fit_depth_frame(meaning, samples);
    frames.push_back(r);
  }
  return summarise_depth_fits(meaning, std::move(frames));
}

}  // namespace

TEST_CASE("depth_term: a frame's averaged fit turns an inverse pass into depth ratios", "[depth_term]") {
  DepthAlignment a;
  a.meaning = DepthMeaning::kInverse;
  for (int f = 1; f <= 9; ++f) {
    DepthFrameReport r;
    r.frame = f;
    r.fit.ok = true;
    r.fit.scale = f == 5 ? 9.0 : 2.0;  // one flickering frame among steady ones
    r.fit.shift = 0.1;
    a.frames.push_back(r);
  }
  const auto lines = smoothed_depth_lines(a, 5);
  REQUIRE(lines.count(5) == 1);
  CHECK(lines.at(5).scale < 3.0);  // the flicker is averaged away
  // value = scale / z + shift: back to z through the line.
  const auto z = depth_like_value(DepthMeaning::kInverse, DepthFrameLine{2.0, 0.1}, 2.0 / 4.0 + 0.1);
  REQUIRE(z.has_value());
  CHECK(std::abs(*z - 4.0) < 1e-9);
  CHECK_FALSE(depth_like_value(DepthMeaning::kInverse, DepthFrameLine{2.0, 0.1}, 0.05).has_value());  // behind
  const auto rel = depth_like_value(DepthMeaning::kRelative, DepthFrameLine{0.5, 1.0}, 3.0);
  REQUIRE(rel.has_value());
  CHECK(std::abs(*rel - 4.0) < 1e-9);
}

TEST_CASE("depth_term: a depth model's flickering inverse pass helps where the tracks are weak", "[depth_term]") {
  SolverOptions options;
  options.loss = LossConfig{LossKind::kCauchy, 3.0};
  options.max_iterations = 60;
  int wins = 0;
  double ratio = 0.0;
  constexpr int kSeeds = 8;
  for (int s = 1; s <= kSeeds; ++s) {
    const Scene scene = low_parallax(static_cast<unsigned>(s), 0.05, 2.0);
    SolveProblem start = start_from(scene, 0.0, static_cast<unsigned>(s));
    start.intrinsics.fix(0);
    start.intrinsics.fix(1);
    const auto plain = solve(start, options);
    REQUIRE(plain.ok());
    // Aligned to the tracks-only solve, as the session aligns the pass to the solve before.
    const auto pass = model_pass(scene, 0.05, static_cast<unsigned>(s));
    const DepthAlignment a = align_to(plain.value().problem, pass, DepthMeaning::kInverse);
    REQUIRE(depth_term_allowed(a).allowed);
    SolveProblem aided = plain.value().problem;
    REQUIRE(add_depth_cue(aided, depth_like_observations(pass, a)) != nullptr);
    const auto with = solve(aided, options);
    REQUIRE(with.ok());
    const double e0 = errors_of(scene, plain.value().problem).shape;
    const double e1 = errors_of(scene, with.value().problem).shape;
    wins += e1 < e0 ? 1 : 0;
    ratio += (e1 / e0) / kSeeds;
  }
  std::printf("  depth model pass: better in %d of %d, mean shape error ratio %.3f\n", wins, kSeeds, ratio);
  INFO("better in " << wins << " of " << kSeeds << ", mean ratio " << ratio);
  CHECK(ratio < 1.0);
}
