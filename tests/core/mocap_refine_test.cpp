// Refinement of an aligned mocap clip against the tracks, on a synthetic actor with known truth: a position clip
// (as a learned single-view or world model gives) walking with planted feet, then spoiled the ways such clips are
// spoiled, and a BVH clip with wrong joint turns. The gate: refinement is closer to the truth than alignment alone,
// and on a clean clip it is no worse than a few millimetres.

#include "librecam/mocap_refine.hpp"

#include <algorithm>
#include <array>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <iostream>
#include <nlohmann/json.hpp>
#include <random>
#include <sstream>

#include "support/synth_scene.hpp"

using namespace librecam;         // NOLINT(google-build-using-namespace)
using namespace librecam::synth;  // NOLINT(google-build-using-namespace)

namespace {

constexpr int kFrames = 72;
constexpr double kPi = 3.14159265358979323846;

const std::vector<std::pair<std::string, int>> kBody = {
    {"pelvis", -1},    {"spine", 0},      {"head", 1},          {"left_shoulder", 1}, {"left_elbow", 3},
    {"left_wrist", 4}, {"right_shoulder", 1}, {"right_elbow", 6}, {"right_wrist", 7},  {"left_hip", 0},
    {"left_knee", 9},  {"left_ankle", 10}, {"right_hip", 0},    {"right_knee", 12},   {"right_ankle", 13}};

/// A foot that stands for 18 frames, then swings forward over 6; the other foot is half a period behind.
double foot_x(int frame, int shift, double step) {
  const int period = 24;
  const int t = frame + shift;
  const int cycle = t / period;
  const int in = t % period;
  const double swing = in < 18 ? 0.0 : 0.5 - 0.5 * std::cos(kPi * (in - 17) / 7.0);
  return step * (cycle + swing);
}

/// The actor in the scene's world (metres; up is -Y), walking along X about 3.5 m in front of the camera.
std::vector<std::vector<Vec3>> truth_world() {
  std::vector<std::vector<Vec3>> out;
  for (int f = 0; f < kFrames; ++f) {
    const double step = 0.45;
    const double lx = -0.7 + foot_x(f, 0, step);
    const double rx = -0.7 + foot_x(f, 12, step) - step / 2;
    const Vec3 la(lx, 0.8, 3.4);
    const Vec3 ra(rx, 0.8, 3.65);
    const Vec3 pelvis(-0.8 + 0.45 * f / 24.0, -0.08 - 0.02 * std::sin(0.5 * f), 3.52);
    const Vec3 spine = pelvis + Vec3(0.0, -0.3, 0.02);
    const Vec3 head = spine + Vec3(0.03 * std::sin(0.1 * f), -0.42, 0.0);
    const double swing = 0.5 * std::sin(2 * kPi * f / 24.0);
    const auto arm = [&](double side, double phase) {
      const Vec3 shoulder = spine + Vec3(0.0, -0.2, side * 0.2);
      const Vec3 elbow = shoulder + 0.3 * Vec3(std::sin(phase), std::cos(phase), side * 0.15).normalized();
      const Vec3 wrist = elbow + 0.27 * Vec3(std::sin(phase + 0.4), std::cos(phase + 0.4), 0.0);
      return std::array<Vec3, 3>{shoulder, elbow, wrist};
    };
    const auto left = arm(-1.0, swing);
    const auto right = arm(1.0, -swing);
    const auto leg = [&](double side, const Vec3& ankle) {
      const Vec3 hip = pelvis + Vec3(0.0, 0.05, side * 0.11);
      // Two bones of fixed length: the knee bends forward as far as the hip and ankle ask.
      const Vec3 axis = ankle - hip;
      const double half = 0.5 * axis.norm();
      Vec3 forward = Vec3(1, 0, 0) - axis.normalized() * axis.normalized().x();
      const Vec3 knee = hip + 0.5 * axis + std::sqrt(std::max(0.0, 0.47 * 0.47 - half * half)) * forward.normalized();
      return std::array<Vec3, 3>{hip, knee, ankle};
    };
    const auto ll = leg(-1.0, la);
    const auto rl = leg(1.0, ra);
    out.push_back({pelvis, spine, head, left[0], left[1], left[2], right[0], right[1], right[2], ll[0], ll[1], ll[2],
                   rl[0], rl[1], rl[2]});
  }
  return out;
}

struct Shot {
  Scene scene;
  std::map<int, Sophus::SE3d> cams;
  std::vector<std::vector<Vec3>> truth;
  std::vector<MocapBinding> bindings;
};

/// Trackers on pelvis, spine, head, elbows, wrists, knees and ankles, with pixel noise.
Shot make_shot(unsigned seed) {
  SceneSpec spec;
  spec.path = PathKind::kDolly;
  spec.frames = kFrames;
  spec.points = 30;
  spec.noise_px = 0.3;
  spec.baseline = 2.0;
  spec.seed = seed;
  Shot s;
  s.scene = make_scene(spec);
  for (const auto& [frame, pose] : s.scene.truth.poses) {
    s.scene.project.poses.push_back(FramePose{frame, pose});
    s.cams[frame] = pose;
  }
  s.truth = truth_world();
  std::mt19937 rng = scene_rng(seed + 5);
  std::normal_distribution<double> noise(0.0, 0.5);
  int id = 8000;
  for (const int joint : {0, 1, 2, 4, 5, 7, 8, 10, 11, 13, 14}) {
    Track t;
    t.id = id;
    for (const auto& [frame, pose] : s.cams) {
      if (const auto uv = project(Pose{pose}, s.scene.k,
                                  s.truth[static_cast<std::size_t>(frame)][static_cast<std::size_t>(joint)])) {
        t.observations.push_back(Observation{frame, *uv + Vec2(noise(rng), noise(rng))});
      }
    }
    s.bindings.push_back(MocapBinding{id, joint});
    s.scene.project.tracks.push_back(std::move(t));
    ++id;
  }
  return s;
}

struct Spoil {
  double noise = 0.0;   ///< Metres of jitter per joint.
  double depth = 0.0;   ///< Metres of smooth drift of each wrist and ankle along the line of sight.
  double slide = 0.0;   ///< Metres of smooth wander of the ankles along the floor.
  bool holes = false;   ///< The left wrist is missing for eight frames.
  bool swap = false;    ///< The ankles swap sides for six frames.
  bool spikes = false;  ///< The head jumps on two frames.
};

MocapClip clip_of(const Shot& s, const Spoil& spoil, unsigned seed) {
  std::mt19937 rng = scene_rng(seed);
  std::normal_distribution<double> noise(0.0, 1.0);
  nlohmann::json j = {{"format", "librecam-mocap"}, {"version", 1}, {"fps", 24}, {"units", "m"}, {"space", "world"}};
  for (const auto& [name, parent] : kBody) {
    j["joints"].push_back({{"name", name}, {"parent", parent}});
  }
  for (int f = 0; f < kFrames; ++f) {
    nlohmann::json row = nlohmann::json::array();
    for (int n = 0; n < static_cast<int>(kBody.size()); ++n) {
      int source = n;
      if (spoil.swap && f >= 30 && f < 36 && (n == 11 || n == 14)) {
        source = n == 11 ? 14 : 11;
      }
      Vec3 p = s.truth[static_cast<std::size_t>(f)][static_cast<std::size_t>(source)];
      const double nx = noise(rng);
      const double ny = noise(rng);
      const double nz = noise(rng);
      p += spoil.noise * Vec3(nx, ny, nz);
      if (n == 5 || n == 8 || n == 11 || n == 14) {
        const Vec3 view = (p - s.cams.at(f).inverse().translation()).normalized();
        p += spoil.depth * std::sin(0.09 * f + n) * view;
      }
      if (n == 11 || n == 14) {
        p.x() += spoil.slide * std::sin(0.35 * f + n);
      }
      if (spoil.spikes && n == 2 && (f == 20 || f == 50)) {
        p += Vec3(0.6, -0.4, 0.5);
      }
      if (spoil.holes && n == 5 && f >= 40 && f < 48) {
        row.push_back(nullptr);
      } else {
        row.push_back({p.x(), p.y(), p.z()});
      }
    }
    j["frames"].push_back(row);
  }
  auto clip = parse_mocap_json(j.dump());
  REQUIRE(clip.ok());
  return clip.value();
}

/// A clip already in the world: the identity alignment.
MocapAlignment identity(const Shot& s) {
  MocapAlignment a;
  a.bindings = s.bindings;
  return a;
}

double mean_error(const Shot& s, const MocapMotion& m, const std::vector<int>& joints = {}) {
  double sum = 0.0;
  int n = 0;
  for (const auto& [f, pose] : m.frames) {
    for (int j = 0; j < static_cast<int>(kBody.size()); ++j) {
      if (!joints.empty() && std::ranges::find(joints, j) == joints.end()) {
        continue;
      }
      const Vec3& x = pose.positions[static_cast<std::size_t>(j)];
      if (x.allFinite()) {
        sum += (x - s.truth[static_cast<std::size_t>(f)][static_cast<std::size_t>(j)]).norm();
        ++n;
      }
    }
  }
  return n > 0 ? sum / n : 1e9;
}

/// How far a planted foot moves from frame to frame, on average, over the truly planted frames.
double foot_slide(const Shot& s, const MocapMotion& m) {
  double sum = 0.0;
  int n = 0;
  for (const int j : {11, 14}) {
    const auto ju = static_cast<std::size_t>(j);
    for (int f = 1; f < kFrames; ++f) {
      if ((s.truth[static_cast<std::size_t>(f)][ju] - s.truth[static_cast<std::size_t>(f - 1)][ju]).norm() > 1e-9) {
        continue;
      }
      const double d = (m.frames.at(f).positions[ju] - m.frames.at(f - 1).positions[ju]).norm();
      if (std::isfinite(d)) {
        sum += d;
        ++n;
      }
    }
  }
  return n > 0 ? sum / n : 0.0;
}

MocapRefineOptions options() {
  MocapRefineOptions o;
  o.up = Vec3(0, -1, 0);
  o.fps = 24.0;
  return o;
}

}  // namespace

TEST_CASE("mocap refine: planted feet are found", "[mocap][refine]") {
  const Shot s = make_shot(3);
  const MocapClip clip = clip_of(s, {}, 1);
  const MocapMotion m = aligned_motion(clip, identity(s), s.cams, 0, kFrames - 1);
  const auto contacts = find_foot_contacts(clip, m, Vec3(0, -1, 0), 24.0);
  CHECK(contacts.size() >= 4);
  for (const FootContact& c : contacts) {
    CHECK((c.joint == 11 || c.joint == 14));
    // Inside a plant the truth does not move.
    for (int f = c.first + 2; f <= c.last - 1; ++f) {
      CHECK((s.truth[static_cast<std::size_t>(f)][static_cast<std::size_t>(c.joint)] -
             s.truth[static_cast<std::size_t>(f - 1)][static_cast<std::size_t>(c.joint)])
                .norm() < 0.05);
    }
  }
}

TEST_CASE("mocap refine: a clean clip is left within millimetres", "[mocap][refine]") {
  const Shot s = make_shot(3);
  const MocapClip clip = clip_of(s, {}, 1);
  const auto r = refine_mocap(s.scene.project, clip, identity(s), options());
  REQUIRE(r.ok());
  std::cout << "clean: error " << mean_error(s, r.value().motion) << " m, rms " << r.value().rms_before_px << " -> "
            << r.value().rms_px << " px\n";
  CHECK(mean_error(s, r.value().motion) < 0.01);
  CHECK(r.value().swaps == 0);
  CHECK(r.value().spikes == 0);
}

TEST_CASE("mocap refine: noise, depth drift, foot slide, holes, swaps and jumps are corrected", "[mocap][refine]") {
  struct Case {
    const char* name;
    Spoil spoil;
    std::vector<int> joints;
    double factor;  // the refined error against the aligned one
  };
  const std::vector<Case> cases = {
      {"noise", {.noise = 0.03}, {}, 0.7},
      {"depth", {.depth = 0.15}, {5, 8, 11, 14}, 0.95},
      {"slide", {.slide = 0.06}, {11, 14}, 0.5},
      {"holes", {.holes = true}, {5}, 1.0},
      {"swap", {.swap = true}, {11, 14}, 0.3},
      {"spikes", {.spikes = true}, {2}, 0.3},
      {"everything", {.noise = 0.02, .depth = 0.1, .slide = 0.04, .holes = true, .swap = true, .spikes = true}, {}, 0.7},
  };
  const Shot s = make_shot(4);
  for (const Case& c : cases) {
    INFO(c.name);
    const MocapClip clip = clip_of(s, c.spoil, 9);
    const MocapMotion before = aligned_motion(clip, identity(s), s.cams, 0, kFrames - 1);
    const auto r = refine_mocap(s.scene.project, clip, identity(s), options());
    REQUIRE(r.ok());
    const double a = mean_error(s, before, c.joints);
    const double b = mean_error(s, r.value().motion, c.joints);
    std::cout << c.name << ": error " << a << " -> " << b << " m, rms " << r.value().rms_before_px << " -> "
              << r.value().rms_px << " px, slide " << foot_slide(s, before) << " -> " << foot_slide(s, r.value().motion)
              << "\n";
    CHECK(b <= c.factor * a + 0.005);
  }
}

TEST_CASE("mocap refine: a BVH clip's joint turns are corrected and survive export", "[mocap][refine]") {
  // An arm of three joints; the truth swings the elbow, the clip has it wrong.
  const auto bvh = [](double wrong) {
    std::ostringstream b;
    b << "HIERARCHY\nROOT hips\n{\n OFFSET 0 0 0\n CHANNELS 6 Xposition Yposition Zposition Zrotation Xrotation "
         "Yrotation\n JOINT shoulder\n {\n  OFFSET 0 50 0\n  CHANNELS 3 Zrotation Xrotation Yrotation\n"
         "  JOINT elbow\n  {\n   OFFSET 30 0 0\n   CHANNELS 3 Zrotation Xrotation Yrotation\n"
         "   End Site\n   {\n    OFFSET 28 0 0\n   }\n  }\n }\n}\nMOTION\nFrames: "
      << kFrames << "\nFrame Time: 0.0416667\n";
    for (int i = 0; i < kFrames; ++i) {
      b << 0.3 * i << " 90 0 0 0 0  " << 20 * std::sin(0.1 * i) << " 0 0  "
        << 40 + 25 * std::sin(0.15 * i) + wrong * std::sin(0.07 * i + 1.0) << " 0 0\n";
    }
    auto clip = parse_bvh(b.str());
    REQUIRE(clip.ok());
    return clip.value();
  };
  const MocapClip truth_clip = bvh(0.0);
  const MocapClip spoiled = bvh(20.0);
  Shot s = make_shot(6);
  std::erase_if(s.scene.project.tracks, [](const Track& t) { return t.id >= 8000; });
  MocapAlignment a;
  a.scale = 0.01;
  a.rotation = Eigen::AngleAxisd(kPi, Vec3::UnitX()).toRotationMatrix();
  a.translation = Vec3(-0.3, 0.8, 3.5);
  const MocapMotion truth = aligned_motion(truth_clip, a, s.cams, 0, kFrames - 1);
  int id = 9000;
  for (int joint = 0; joint < static_cast<int>(truth_clip.joints.size()); ++joint) {
    Track t;
    t.id = id;
    for (const auto& [frame, pose] : s.cams) {
      if (const auto uv =
              project(Pose{pose}, s.scene.k, truth.frames.at(frame).positions[static_cast<std::size_t>(joint)])) {
        t.observations.push_back(Observation{frame, *uv});
      }
    }
    a.bindings.push_back(MocapBinding{id, joint});
    s.scene.project.tracks.push_back(std::move(t));
    ++id;
  }
  const MocapMotion before = aligned_motion(spoiled, a, s.cams, 0, kFrames - 1);
  MocapRefineOptions o = options();
  o.lock_feet = false;
  const auto r = refine_mocap(s.scene.project, spoiled, a, o);
  REQUIRE(r.ok());
  const auto error = [&](const MocapMotion& m) {
    double sum = 0.0;
    int n = 0;
    for (const auto& [f, pose] : m.frames) {
      for (std::size_t j = 0; j < pose.positions.size(); ++j) {
        sum += (pose.positions[j] - truth.frames.at(f).positions[j]).norm();
        ++n;
      }
    }
    return sum / n;
  };
  std::cout << "bvh: error " << error(before) << " -> " << error(r.value().motion) << " m, rms "
            << r.value().rms_before_px << " -> " << r.value().rms_px << " px\n";
  CHECK(error(r.value().motion) < 0.35 * error(before));
  // Written out and read back, the refined motion is the same.
  const auto text = motion_bvh(spoiled, r.value().motion, 24.0, Eigen::Matrix3d::Identity(), 1.0);
  REQUIRE(text.ok());
  const auto again = parse_bvh(text.value());
  REQUIRE(again.ok());
  for (const int f : {0, 31, 71}) {
    for (std::size_t j = 0; j < spoiled.joints.size(); ++j) {
      CHECK((again.value().positions[static_cast<std::size_t>(f)][j] - r.value().motion.frames.at(f).positions[j])
                .norm() < 1e-4);
    }
  }
}

TEST_CASE("mocap refine: nothing bound is an error, not a guess", "[mocap][refine]") {
  const Shot s = make_shot(3);
  const MocapClip clip = clip_of(s, {}, 1);
  CHECK_FALSE(refine_mocap(s.scene.project, clip, MocapAlignment{}, options()).ok());
}
