#include "librecam/photometric.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <optional>
#include <random>
#include <vector>

#include "librecam/lens_model.hpp"

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;

namespace {

constexpr int kW = 192;
constexpr int kH = 144;
constexpr double kPlaneZ = 4.0;

Intrinsics lens_k() {
  return Intrinsics{.fx = 180.0, .fy = 180.0, .cx = kW / 2.0, .cy = kH / 2.0};
}

/// A textured wall at z = 4: smooth, but with detail at several scales.
double texture(double x, double y) {
  return 0.5 + 0.22 * std::sin(23.0 * x + 1.0) * std::cos(17.0 * y) +
         0.15 * std::sin(41.0 * x + 29.0 * y) + 0.10 * std::cos(61.0 * y - 13.0 * x) +
         0.06 * std::sin(97.0 * x * y);
}

Sophus::SE3d pose_of(double yaw, double pitch, const Vec3& position) {
  const Eigen::Quaterniond q =
      Eigen::AngleAxisd(yaw, Vec3::UnitY()) * Eigen::AngleAxisd(pitch, Vec3::UnitX());
  return Sophus::SE3d(q, position).inverse();
}

std::vector<Sophus::SE3d> truth_poses() {
  return {pose_of(0.0, 0.0, Vec3(0, 0, 0)), pose_of(0.02, -0.01, Vec3(0.10, 0.02, 0.05)),
          pose_of(-0.015, 0.012, Vec3(-0.08, 0.04, -0.04)),
          pose_of(0.03, 0.02, Vec3(0.15, -0.05, 0.08))};
}

struct Look {
  std::shared_ptr<const LensModel> lens;
  std::vector<double> lens_params;
  std::vector<double> gain = {1.0, 1.0, 1.0, 1.0};
  std::vector<double> bias = {0.0, 0.0, 0.0, 0.0};
  double blob_fraction = 0.0;  ///< Share of the image covered by saturated specular blobs.
};

/// Renders the wall as the camera at `camera_from_world` sees it.
ProxyImage render(const Sophus::SE3d& camera_from_world, double gain, double bias, const Look& look,
                  unsigned blob_seed) {
  ProxyImage img;
  img.width = kW;
  img.height = kH;
  img.pixels.resize(static_cast<std::size_t>(kW) * kH);
  const Sophus::SE3d world_from_camera = camera_from_world.inverse();
  const Vec3 centre = world_from_camera.translation();
  const Intrinsics k = lens_k();
  for (int y = 0; y < kH; ++y) {
    for (int x = 0; x < kW; ++x) {
      Vec2 n((x - k.cx) / k.fx, (y - k.cy) / k.fy);
      if (look.lens) {
        Vec2 u;
        if (look.lens->undistort(look.lens_params.data(), n, u)) {
          n = u;
        }
      }
      const Vec3 dir = world_from_camera.so3() * Vec3(n.x(), n.y(), 1.0);
      const double s = (kPlaneZ - centre.z()) / dir.z();
      const Vec3 hit = centre + s * dir;
      img.pixels[static_cast<std::size_t>(y) * kW + x] =
          static_cast<float>(gain * texture(hit.x(), hit.y()) + bias);
    }
  }
  if (look.blob_fraction > 0.0) {
    std::mt19937 rng(
        blob_seed);  // NOLINT(bugprone-random-generator-seed): deterministic on purpose
    const int blobs = static_cast<int>(look.blob_fraction * kW * kH / 16.0);
    for (int b = 0; b < blobs; ++b) {
      const int bx = static_cast<int>(rng() % (kW - 4));
      const int by = static_cast<int>(rng() % (kH - 4));
      for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < 4; ++i) {
          img.pixels[static_cast<std::size_t>(by + j) * kW + bx + i] = 1.0F;
        }
      }
    }
  }
  return img;
}

/// Points on the wall that project well inside the reference image.
std::vector<Vec3> wall_points(const Look& look) {
  std::vector<Vec3> pts;
  const Sophus::SE3d ref = truth_poses()[0];
  for (int y = 24; y < kH - 24; y += 12) {
    for (int x = 24; x < kW - 24; x += 12) {
      Vec2 n((x - lens_k().cx) / lens_k().fx, (y - lens_k().cy) / lens_k().fy);
      if (look.lens) {
        Vec2 u;
        if (look.lens->undistort(look.lens_params.data(), n, u)) {
          n = u;
        }
      }
      const Vec3 dir = ref.inverse().so3() * Vec3(n.x(), n.y(), 1.0);
      const double s = (kPlaneZ - ref.inverse().translation().z()) / dir.z();
      pts.emplace_back(ref.inverse().translation() + s * dir);
    }
  }
  return pts;
}

std::vector<PhotometricFrame> make_frames(const Look& look,
                                          const std::vector<Sophus::SE3d>& poses_given) {
  std::vector<PhotometricFrame> frames;
  const auto truth = truth_poses();
  frames.reserve(truth.size());
  for (std::size_t i = 0; i < truth.size(); ++i) {
    frames.push_back(PhotometricFrame{
        .image = render(truth[i], look.gain[i], look.bias[i], look, 100 + static_cast<unsigned>(i)),
        .camera_from_world = poses_given[i]});
  }
  return frames;
}

/// The starting poses: what a feature solve might give, off by a couple of pixels.
std::vector<Sophus::SE3d> perturbed() {
  std::vector<Sophus::SE3d> out = truth_poses();
  const std::vector<std::array<double, 6>> deltas = {{0, 0, 0, 0, 0, 0},
                                                     {0.004, -0.003, 0.002, 0.006, -0.004, 0.003},
                                                     {-0.003, 0.004, -0.002, -0.005, 0.006, -0.002},
                                                     {0.005, 0.002, 0.003, 0.004, 0.005, -0.004}};
  for (std::size_t i = 1; i < out.size(); ++i) {
    Eigen::Matrix<double, 6, 1> d;
    d << deltas[i][3], deltas[i][4], deltas[i][5], deltas[i][0], deltas[i][1], deltas[i][2];
    out[i] = Sophus::SE3d::exp(2.0 * d) * out[i];
  }
  return out;
}

/// Mean pixel distance between where `poses` and the truth put the wall points.
double reprojection_error(const std::vector<Sophus::SE3d>& poses, const std::vector<Vec3>& pts) {
  const auto truth = truth_poses();
  double sum = 0.0;
  int n = 0;
  for (std::size_t f = 1; f < poses.size(); ++f) {
    for (const Vec3& x : pts) {
      const Vec3 a = poses[f] * x;
      const Vec3 b = truth[f] * x;
      const Vec2 pa(lens_k().fx * a.x() / a.z(), lens_k().fy * a.y() / a.z());
      const Vec2 pb(lens_k().fx * b.x() / b.z(), lens_k().fy * b.y() / b.z());
      sum += (pa - pb).norm();
      ++n;
    }
  }
  return sum / n;
}

std::shared_ptr<const LensModel> barrel() {
  auto made = make_lens_model("brown_conrady", 1);
  REQUIRE(made.ok());
  return {std::move(made.value())};
}

PhotometricOptions options_for(const Look& look) {
  PhotometricOptions o;
  o.patch_radius = 1;
  o.max_iterations = 25;
  o.lens = look.lens;
  o.lens_params = look.lens_params;
  return o;
}

}  // namespace

TEST_CASE("photometric: a feature-quality start is pulled onto the truth", "[photometric]") {
  const Look look;
  const auto pts = wall_points(look);
  const auto start = perturbed();
  const double before = reprojection_error(start, pts);
  REQUIRE(before > 1.5);  // the start is visibly off
  const auto out = refine_photometric(make_frames(look, start), pts, lens_k(), options_for(look));
  REQUIRE(out.ok());
  CHECK(out.value().points_used == static_cast<int>(pts.size()));
  CHECK(out.value().final_rms < 0.5 * out.value().initial_rms);
  const double after = reprojection_error(out.value().poses, pts);
  CHECK(after < 0.25 * before);
  CHECK(after < 0.3);
  CHECK(out.value().poses[0].matrix() == start[0].matrix());  // the reference does not move
}

TEST_CASE("photometric: exposure change is absorbed by gain and bias", "[photometric]") {
  Look look;
  look.gain = {1.0, 1.25, 0.8, 1.1};
  look.bias = {0.0, 0.06, -0.05, 0.03};
  const auto pts = wall_points(look);
  const auto start = perturbed();
  const double before = reprojection_error(start, pts);

  PhotometricOptions with = options_for(look);
  const auto good = refine_photometric(make_frames(look, start), pts, lens_k(), with);
  REQUIRE(good.ok());
  const double with_exposure = reprojection_error(good.value().poses, pts);
  CHECK(with_exposure < 0.3);
  CHECK(good.value().gain[1] == Approx(1.25).margin(0.05));
  CHECK(good.value().gain[2] == Approx(0.8).margin(0.05));
  CHECK(good.value().bias[1] == Approx(0.06).margin(0.02));
  CHECK(good.value().gain[0] == 1.0);  // the reference is the gauge

  PhotometricOptions without = options_for(look);
  without.exposure = false;
  const auto bad = refine_photometric(make_frames(look, start), pts, lens_k(), without);
  REQUIRE(bad.ok());
  const double no_exposure = reprojection_error(bad.value().poses, pts);
  CHECK(no_exposure > 2.0 * with_exposure);  // without compensation the pose absorbs the brightness
  CHECK(no_exposure < before * 2.0);         // and at least it does not blow up
}

TEST_CASE("photometric: specular blobs are outliers, not evidence", "[photometric]") {
  Look look;
  look.blob_fraction = 0.04;
  const auto pts = wall_points(look);
  const auto start = perturbed();

  PhotometricOptions robust = options_for(look);
  const auto good = refine_photometric(make_frames(look, start), pts, lens_k(), robust);
  REQUIRE(good.ok());
  const double with_loss = reprojection_error(good.value().poses, pts);
  CHECK(with_loss < 0.4);

  PhotometricOptions plain = options_for(look);
  plain.huber_delta = 1e6;  // squared error: every highlight pulls
  const auto bad = refine_photometric(make_frames(look, start), pts, lens_k(), plain);
  REQUIRE(bad.ok());
  CHECK(reprojection_error(bad.value().poses, pts) > with_loss);
}

TEST_CASE("photometric: the lens model is part of the projection", "[photometric]") {
  Look look;
  look.lens = barrel();
  look.lens_params = {-0.12, 0.02, 0.0, 0.0};
  const auto pts = wall_points(look);
  const auto start = perturbed();

  const auto good = refine_photometric(make_frames(look, start), pts, lens_k(), options_for(look));
  REQUIRE(good.ok());
  const double with_lens = reprojection_error(good.value().poses, pts);
  CHECK(with_lens < 0.4);

  PhotometricOptions pinhole;  // ignores the distortion the images really have
  const auto bad = refine_photometric(make_frames(look, start), pts, lens_k(), pinhole);
  REQUIRE(bad.ok());
  CHECK(reprojection_error(bad.value().poses, pts) > 1.5 * with_lens);
}

TEST_CASE("photometric: bad input is an error", "[photometric]") {
  const Look look;
  const auto pts = wall_points(look);
  const auto frames = make_frames(look, truth_poses());
  const PhotometricOptions o = options_for(look);
  CHECK_FALSE(refine_photometric({frames[0]}, pts, lens_k(), o).ok());
  CHECK_FALSE(refine_photometric(frames, {}, lens_k(), o).ok());
  PhotometricOptions bad = o;
  bad.reference = 9;
  CHECK_FALSE(refine_photometric(frames, pts, lens_k(), bad).ok());
  bad = o;
  bad.patch_radius = -1;
  CHECK_FALSE(refine_photometric(frames, pts, lens_k(), bad).ok());
  bad = o;
  bad.huber_delta = 0.0;
  CHECK_FALSE(refine_photometric(frames, pts, lens_k(), bad).ok());
  bad = o;
  bad.lens = barrel();
  bad.lens_params = {0.1};
  CHECK_FALSE(refine_photometric(frames, pts, lens_k(), bad).ok());
  CHECK_FALSE(
      refine_photometric(frames, pts, Intrinsics{.fx = 0, .fy = 1, .cx = 0, .cy = 0}, o).ok());
  auto torn = frames;
  torn[1].image.pixels.pop_back();
  CHECK_FALSE(refine_photometric(torn, pts, lens_k(), o).ok());
  // Points nowhere near the reference image.
  CHECK_FALSE(refine_photometric(frames, {Vec3(100.0, 100.0, 4.0)}, lens_k(), o).ok());
}

TEST_CASE("photometric: the same input gives the same answer", "[photometric]") {
  const Look look;
  const auto pts = wall_points(look);
  const auto a =
      refine_photometric(make_frames(look, perturbed()), pts, lens_k(), options_for(look));
  const auto b =
      refine_photometric(make_frames(look, perturbed()), pts, lens_k(), options_for(look));
  REQUIRE(a.ok());
  REQUIRE(b.ok());
  CHECK(a.value().final_rms == b.value().final_rms);
}
