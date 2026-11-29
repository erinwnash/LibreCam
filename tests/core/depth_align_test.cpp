// Making a depth pass agree with the solve: a robust scale per frame, the scale over the shot, and what a wrongly
// labelled pass looks like. The synthetic scene gives the exact depth, so the fit is measured against the truth.

#include "librecam/depth_align.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

#include "librecam/image_source.hpp"
#include "librecam/output_guard.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

using namespace librecam;
namespace fs = std::filesystem;

namespace {

struct ScratchDir {
  fs::path path;
  explicit ScratchDir(const std::string& name) : path(fs::temp_directory_path() / ("librecam_depth_align_" + name)) {
    fs::remove_all(path);
    fs::create_directories(path);
  }
  ScratchDir(const ScratchDir&) = delete;
  ScratchDir& operator=(const ScratchDir&) = delete;
  ~ScratchDir() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
};

constexpr int kW = 64;
constexpr int kH = 48;
constexpr double kF = 60.0;

// A slanted wall seen from an identity camera: Z grows with the column.
double wall_z(int x) {
  return 4.0 + 0.05 * x;
}

// Samples on the wall at a grid of pixels, with the pass value given by `make`.
std::vector<DepthSample> wall_samples(double (*make)(double z, double ray)) {
  std::vector<DepthSample> out;
  for (int y = 4; y < kH; y += 4) {
    for (int x = 3; x < kW; x += 4) {
      const double z = wall_z(x);
      const double px = (x + 0.5 - kW / 2.0) * z / kF;
      const double py = (y + 0.5 - kH / 2.0) * z / kF;
      DepthSample s;
      s.x = x + 0.5;
      s.y = y + 0.5;
      s.z = z;
      s.ray = std::sqrt(px * px + py * py + z * z);
      s.value = make(z, s.ray);
      out.push_back(s);
    }
  }
  return out;
}

void write_depth(const fs::path& file, const std::vector<float>& values) {
  ImageFrame f;
  f.width = kW;
  f.height = kH;
  f.rgba.assign(static_cast<std::size_t>(kW) * static_cast<std::size_t>(kH) * 4U, 1.0F);
  for (std::size_t i = 0; i < values.size(); ++i) {
    f.rgba[i * 4] = values[i];
    f.rgba[i * 4 + 1] = values[i];
    f.rgba[i * 4 + 2] = values[i];
  }
  REQUIRE(write_image(file, f).ok());
}

// A pass where pixel (x, y) carries the wall's depth; one file per frame with its own scale.
// `patch_of(frame)`, when given, multiplies the one pixel (23, 16) that a track of wall_project sits on.
void write_wall_pass(const fs::path& dir, int frames, double (*scale_of)(int frame), bool as_inverse,
                     double (*patch_of)(int frame) = nullptr) {
  for (int f = 1; f <= frames; ++f) {
    std::vector<float> v(static_cast<std::size_t>(kW) * static_cast<std::size_t>(kH));
    for (int y = 0; y < kH; ++y) {
      for (int x = 0; x < kW; ++x) {
        const double z = wall_z(x);
        const double patch = (patch_of != nullptr && x == 23 && y == 16) ? patch_of(f) : 1.0;
        v[static_cast<std::size_t>(y) * kW + static_cast<std::size_t>(x)] =
            static_cast<float>(patch * (as_inverse ? 1.0 / (scale_of(f) * z) : scale_of(f) * z));
      }
    }
    char name[32];
    std::snprintf(name, sizeof(name), "d.%04d.exr", f);
    write_depth(dir / name, v);
  }
}

// The same wall as a solved project: an identity camera and a point per grid cell, tracked at its pixel in every frame.
Project wall_project(int frames) {
  Project p;
  int id = 1;
  for (int y = 4; y < kH; y += 6) {
    for (int x = 3; x < kW; x += 5) {
      const double z = wall_z(x);
      Track t;
      t.id = id;
      for (int f = 1; f <= frames; ++f) {
        t.observations.push_back({f, Vec2(x + 0.5, y + 0.5), 0.0});
      }
      p.tracks.push_back(t);
      p.points.push_back({id, Vec3((x + 0.5 - kW / 2.0) * z / kF, (y + 0.5 - kH / 2.0) * z / kF, z)});
      ++id;
    }
  }
  for (int f = 1; f <= frames; ++f) {
    p.poses.push_back({f, Sophus::SE3d()});
  }
  return p;
}

double half(double z, double) {
  return 0.5 * z;
}
double half_ray(double, double ray) {
  return 0.5 * ray;
}
double inverse_of(double z, double) {
  return 3.0 / z + 0.2;
}
double steady(int) {
  return 0.5;
}
double jumpy(int frame) {
  return frame == 3 ? 1.1 : 0.5;
}

}  // namespace

TEST_CASE("depth_align: Z depth in other units gives the scale, ignoring outliers", "[core][depth]") {
  auto samples = wall_samples(half);
  REQUIRE(samples.size() > 40);
  // A fifth of the samples are wrong: a moving person, a glass pane, an edge bleed.
  for (std::size_t i = 0; i < samples.size(); i += 5) {
    samples[i].value *= (i % 2 == 0 ? 3.0 : 0.2);
  }
  const DepthFit fit = fit_depth_frame(DepthMeaning::kZ, samples);
  REQUIRE(fit.ok);
  CHECK_THAT(fit.scale, Catch::Matchers::WithinRel(0.5, 0.01));
  CHECK(fit.shift == 0.0);
  CHECK(fit.relative_residual < 0.02);
  CHECK(fit.inliers >= static_cast<int>(samples.size()) * 7 / 10);
  CHECK(fit.inliers < fit.samples);
}

TEST_CASE("depth_align: ray distance is fitted against the ray, not Z", "[core][depth]") {
  const auto samples = wall_samples(half_ray);
  const DepthFit as_ray = fit_depth_frame(DepthMeaning::kRayDistance, samples);
  const DepthFit as_z = fit_depth_frame(DepthMeaning::kZ, samples);
  REQUIRE(as_ray.ok);
  CHECK_THAT(as_ray.scale, Catch::Matchers::WithinRel(0.5, 0.001));
  CHECK(as_ray.relative_residual < 1e-6);
  // Fitted as Z it is worse, because the wall is off the axis.
  REQUIRE(as_z.ok);
  CHECK(as_z.relative_residual > as_ray.relative_residual);
}

TEST_CASE("depth_align: inverse depth fits a scale and a shift", "[core][depth]") {
  const auto samples = wall_samples(inverse_of);
  const DepthFit fit = fit_depth_frame(DepthMeaning::kInverse, samples);
  REQUIRE(fit.ok);
  CHECK_THAT(fit.scale, Catch::Matchers::WithinRel(3.0, 0.01));
  CHECK_THAT(fit.shift, Catch::Matchers::WithinAbs(0.2, 0.01));
  CHECK(fit.relative_residual < 0.01);
}

TEST_CASE("depth_align: too few samples is refused with a reason", "[core][depth]") {
  auto samples = wall_samples(half);
  samples.resize(4);
  const DepthFit fit = fit_depth_frame(DepthMeaning::kZ, samples);
  CHECK_FALSE(fit.ok);
  CHECK_FALSE(fit.note.empty());
}

TEST_CASE("depth_align: a pass running the wrong way is not accepted as Z", "[core][depth]") {
  // Larger value = nearer, labelled as Z: the scale would be negative.
  const auto samples = wall_samples(inverse_of);
  const DepthFit fit = fit_depth_frame(DepthMeaning::kZ, samples);
  CHECK((!fit.ok || fit.relative_residual > 0.1));
}

TEST_CASE("depth_align: a steady pass has no wander, one jumping frame is flagged", "[core][depth]") {
  ScratchDir dir("wander");
  write_wall_pass(dir.path, 6, steady, false);
  DepthPassSpec spec;
  spec.path = (dir.path / "d.####.exr").string();
  auto pass = DepthPass::open(spec);
  REQUIRE(pass.ok());
  const Project project = wall_project(6);
  const DepthAlignment a = align_depth_pass(project, *pass.value(), kW, kH);
  CHECK(a.provenance == "estimated");
  CHECK(a.frames_ok == 6);
  CHECK_FALSE(a.scale_wanders);
  CHECK_THAT(a.median_scale, Catch::Matchers::WithinRel(0.5, 0.01));
  CHECK_FALSE(a.likely_meaning.has_value());
  for (const auto& f : a.frames) {
    CHECK_FALSE(f.scale_jump);
  }

  ScratchDir dir2("jump");
  write_wall_pass(dir2.path, 6, jumpy, false);
  DepthPassSpec spec2;
  spec2.path = (dir2.path / "d.####.exr").string();
  auto pass2 = DepthPass::open(spec2);
  REQUIRE(pass2.ok());
  const DepthAlignment b = align_depth_pass(project, *pass2.value(), kW, kH);
  REQUIRE(b.frames.size() == 6);
  CHECK(b.frames[2].scale_jump);
  CHECK_FALSE(b.frames[0].scale_jump);
  CHECK_FALSE(b.findings.empty());
}

TEST_CASE("depth_align: an inverse pass labelled as Z is recognised", "[core][depth]") {
  ScratchDir dir("mislabel");
  write_wall_pass(dir.path, 4, steady, true);
  DepthPassSpec spec;
  spec.path = (dir.path / "d.####.exr").string();
  spec.meaning = DepthMeaning::kZ;  // wrong: the file holds inverse depth
  auto pass = DepthPass::open(spec);
  REQUIRE(pass.ok());
  const DepthAlignment a = align_depth_pass(wall_project(4), *pass.value(), kW, kH);
  REQUIRE(a.likely_meaning.has_value());
  CHECK(*a.likely_meaning == DepthMeaning::kInverse);
  CHECK_FALSE(a.findings.empty());
}

TEST_CASE("depth_align: a pass set to Automatic is recognised as what it holds", "[core][depth]") {
  for (const bool inverse : {false, true}) {
    ScratchDir dir(inverse ? "detect_inverse" : "detect_z");
    write_wall_pass(dir.path, 4, steady, inverse);
    DepthPassSpec spec;
    spec.path = (dir.path / "d.####.exr").string();
    spec.detect = true;
    auto pass = DepthPass::open(spec);
    REQUIRE(pass.ok());
    const DepthAlignment a = align_depth_pass(wall_project(4), *pass.value(), kW, kH);
    INFO((inverse ? "inverse pass" : "Z pass"));
    CHECK(a.meaning == (inverse ? DepthMeaning::kInverse : DepthMeaning::kZ));
    CHECK(a.frames_ok == 4);
    CHECK_FALSE(a.likely_meaning.has_value());
    REQUIRE_FALSE(a.findings.empty());
    CHECK(a.findings.front().find("Detected") != std::string::npos);
  }
}

TEST_CASE("depth_align: the simplest meaning that fits is picked", "[core][depth]") {
  const auto with = [](DepthMeaning m, double residual) {
    DepthAlignment a;
    a.meaning = m;
    a.frames_ok = 4;
    for (int f = 1; f <= 4; ++f) {
      DepthFrameReport r;
      r.frame = f;
      r.fit.ok = true;
      r.fit.relative_residual = residual;
      a.frames.push_back(r);
    }
    return a;
  };
  // Relative fits a little better (it has a shift to spend): Z, the simpler one, is kept.
  CHECK(pick_depth_meaning({with(DepthMeaning::kZ, 0.04), with(DepthMeaning::kRelative, 0.035)}) == DepthMeaning::kZ);
  // Inverse fits clearly better: it is what the pass holds.
  CHECK(pick_depth_meaning({with(DepthMeaning::kZ, 0.20), with(DepthMeaning::kInverse, 0.03)}) ==
        DepthMeaning::kInverse);
  // Nothing fits enough frames: no answer.
  DepthAlignment poor = with(DepthMeaning::kZ, 0.02);
  poor.frames_ok = 1;
  CHECK_FALSE(pick_depth_meaning({poor}).has_value());
}

TEST_CASE("depth_align: frames the pass lacks, or with no solved points, are left out", "[core][depth]") {
  ScratchDir dir("gaps");
  write_wall_pass(dir.path, 3, steady, false);
  DepthPassSpec spec;
  spec.path = (dir.path / "d.####.exr").string();
  auto pass = DepthPass::open(spec);
  REQUIRE(pass.ok());
  const DepthAlignment a = align_depth_pass(wall_project(5), *pass.value(), kW, kH);  // plate runs past the pass
  CHECK(a.frames.size() == 3);
  const DepthAlignment none = align_depth_pass(Project{}, *pass.value(), kW, kH);
  CHECK(none.frames.empty());
  CHECK(none.frames_ok == 0);
}

namespace {
double doubled(int) {
  return 2.0;
}
double growing(int frame) {
  return 1.0 + 0.1 * frame;
}
// The id of the track at pixel (23, 16) in wall_project: columns step 5 from 3, rows step 6 from 4.
int patched_track() {
  int id = 1;
  for (int y = 4; y < kH; y += 6) {
    for (int x = 3; x < kW; x += 5) {
      if (x == 23 && y == 16) {
        return id;
      }
      ++id;
    }
  }
  return -1;
}
}  // namespace

TEST_CASE("depth_cues: a clean pass flags no track", "[core][depth]") {
  ScratchDir dir("cues_clean");
  write_wall_pass(dir.path, 12, steady, false);
  DepthPassSpec spec;
  spec.path = (dir.path / "d.####.exr").string();
  auto pass = DepthPass::open(spec);
  REQUIRE(pass.ok());
  const Project project = wall_project(12);
  const DepthAlignment a = align_depth_pass(project, *pass.value(), kW, kH);
  const DepthTrackCues cues = depth_track_cues(project, *pass.value(), kW, kH, a);
  CHECK(cues.provenance == "estimated");
  CHECK(cues.tracks.size() > 20);
  CHECK(cues.disagreeing == 0);
  CHECK(cues.moving_like == 0);
}

TEST_CASE("depth_cues: a track the pass puts at twice the depth disagrees, and does not look moving", "[core][depth]") {
  ScratchDir dir("cues_offset");
  write_wall_pass(dir.path, 12, steady, false, doubled);
  DepthPassSpec spec;
  spec.path = (dir.path / "d.####.exr").string();
  auto pass = DepthPass::open(spec);
  REQUIRE(pass.ok());
  const Project project = wall_project(12);
  const DepthAlignment a = align_depth_pass(project, *pass.value(), kW, kH);
  const DepthTrackCues cues = depth_track_cues(project, *pass.value(), kW, kH, a);
  CHECK(cues.disagreeing == 1);
  CHECK(cues.moving_like == 0);
  bool seen = false;
  for (const auto& t : cues.tracks) {
    if (t.track_id == patched_track()) {
      seen = true;
      CHECK(t.disagrees);
      CHECK_FALSE(t.moving_like);
      CHECK_FALSE(t.note.empty());
    } else {
      CHECK_FALSE(t.disagrees);
    }
  }
  CHECK(seen);
}

TEST_CASE("depth_cues: a track whose depth drifts against the static scene looks moving", "[core][depth]") {
  ScratchDir dir("cues_moving");
  write_wall_pass(dir.path, 12, steady, false, growing);
  DepthPassSpec spec;
  spec.path = (dir.path / "d.####.exr").string();
  auto pass = DepthPass::open(spec);
  REQUIRE(pass.ok());
  const Project project = wall_project(12);
  const DepthAlignment a = align_depth_pass(project, *pass.value(), kW, kH);
  const DepthTrackCues cues = depth_track_cues(project, *pass.value(), kW, kH, a);
  CHECK(cues.moving_like == 1);
  for (const auto& t : cues.tracks) {
    CHECK(t.moving_like == (t.track_id == patched_track()));
  }
}

TEST_CASE("depth_cues: a track seen in too few frames gets no verdict", "[core][depth]") {
  ScratchDir dir("cues_short");
  write_wall_pass(dir.path, 4, steady, false, doubled);
  DepthPassSpec spec;
  spec.path = (dir.path / "d.####.exr").string();
  auto pass = DepthPass::open(spec);
  REQUIRE(pass.ok());
  const Project project = wall_project(4);
  const DepthAlignment a = align_depth_pass(project, *pass.value(), kW, kH);
  const DepthTrackCues cues = depth_track_cues(project, *pass.value(), kW, kH, a);
  CHECK(cues.tracks.empty());
}
