#include "calib/grid_calib.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <vector>

#include "calib/pool.hpp"
#include "librecam/lens_model.hpp"

using librecam::GridCalibration;
using librecam::GridDetection;
using librecam::GridImage;
using librecam::GridKind;
using librecam::GridPattern;
using librecam::GridSpec;
using librecam::Intrinsics;
using librecam::LensModel;
using librecam::Vec2;
using librecam::Vec3;

namespace {

constexpr int kWidth = 960;
constexpr int kHeight = 720;

std::mt19937 make_rng(unsigned seed) {
  return std::mt19937(seed);
}

struct Camera {
  std::shared_ptr<const LensModel> model;
  std::vector<double> lens;
  Intrinsics k;
};

Camera make_camera(double focal_px = 900.0) {
  Camera camera;
  auto made = librecam::make_lens_model("brown_conrady", 1);
  REQUIRE(made.ok());
  camera.model = std::move(made.value());
  camera.lens = camera.model->default_parameters();
  const auto metas = camera.model->parameters();
  for (std::size_t i = 0; i < metas.size(); ++i) {
    if (metas[i].name == "k1") {
      camera.lens[i] = -0.12;
    } else if (metas[i].name == "k2") {
      camera.lens[i] = 0.03;
    } else if (metas[i].name == "p1") {
      camera.lens[i] = 0.001;
    } else if (metas[i].name == "p2") {
      camera.lens[i] = -0.0005;
    }
  }
  camera.k = Intrinsics{.fx = focal_px, .fy = focal_px * 1.002, .cx = 478.0, .cy = 362.5};
  return camera;
}

Vec2 centre_of(const GridSpec& spec) {
  const int last = librecam::grid_point_count(spec) - 1;
  return 0.5 * (librecam::grid_point(spec, 0) + librecam::grid_point(spec, last));
}

// Target pose: its centre on the optical axis (plus `offset`) at `distance`, tilted.
Sophus::SE3d pose_of(const GridSpec& spec, double distance, double tilt_x_deg, double tilt_y_deg,
                     double roll_deg, const Vec2& offset = Vec2::Zero()) {
  const double rad = std::numbers::pi / 180.0;
  const Eigen::Quaterniond q = Eigen::AngleAxisd(roll_deg * rad, Vec3::UnitZ()) *
                               Eigen::AngleAxisd(tilt_y_deg * rad, Vec3::UnitY()) *
                               Eigen::AngleAxisd(tilt_x_deg * rad, Vec3::UnitX());
  const Vec2 c = centre_of(spec);
  const Vec3 t = Vec3(offset.x(), offset.y(), distance) - q * Vec3(c.x(), c.y(), 0.0);
  return {q, t};
}

bool project(const Camera& camera, const Sophus::SE3d& pose, const Vec2& target, Vec2& pixel) {
  const Vec3 p = pose * Vec3(target.x(), target.y(), 0.0);
  Vec2 distorted = Vec2::Zero();
  if (p.z() <= 0.0 || !camera.model->distort(camera.lens.data(), Vec2(p.x() / p.z(), p.y() / p.z()),
                                             distorted, nullptr, nullptr)) {
    return false;
  }
  pixel = librecam::normalized_to_pixel(camera.k, distorted);
  return true;
}

// Exact projections of every target point, plus Gaussian noise.
GridDetection synthetic_view(const Camera& camera, const GridSpec& spec, const Sophus::SE3d& pose,
                             double noise_px, unsigned seed) {
  std::mt19937 rng = make_rng(seed);
  std::normal_distribution<double> noise(0.0, 1.0);
  GridDetection view;
  for (int id = 0; id < librecam::grid_point_count(spec); ++id) {
    Vec2 pixel = Vec2::Zero();
    if (project(camera, pose, librecam::grid_point(spec, id), pixel) && pixel.x() > 2.0 &&
        pixel.y() > 2.0 && pixel.x() < kWidth - 3.0 && pixel.y() < kHeight - 3.0) {
      view.ids.push_back(id);
      view.corners.emplace_back(pixel.x() + noise_px * noise(rng),
                                pixel.y() + noise_px * noise(rng));
    }
  }
  view.found = view.ids.size() >= 4;
  return view;
}

std::vector<Sophus::SE3d> standard_poses(const GridSpec& spec, double distance) {
  return {pose_of(spec, distance, 0.0, 0.0, 2.0),
          pose_of(spec, distance * 1.05, 24.0, 0.0, -3.0, Vec2(0.3, -0.2)),
          pose_of(spec, distance * 1.05, -22.0, 5.0, 4.0, Vec2(-0.4, 0.3)),
          pose_of(spec, distance * 1.1, 4.0, 26.0, 0.0, Vec2(0.5, 0.2)),
          pose_of(spec, distance * 1.1, -6.0, -25.0, -5.0, Vec2(-0.3, -0.4)),
          pose_of(spec, distance * 0.95, 15.0, -14.0, 8.0, Vec2(0.0, 0.3))};
}

double sample_pattern(const GridPattern& pattern, double x, double y) {
  const GridImage& image = pattern.image;
  if (x < 0.0 || y < 0.0 || x > image.width - 1.0 || y > image.height - 1.0) {
    return 190.0;  // Light surround.
  }
  const int x0 = std::min(static_cast<int>(x), image.width - 2);
  const int y0 = std::min(static_cast<int>(y), image.height - 2);
  const double ax = x - x0;
  const double ay = y - y0;
  const auto at = [&](int px, int py) {
    return static_cast<double>(
        image.pixels[static_cast<std::size_t>(py) * static_cast<std::size_t>(image.width) +
                     static_cast<std::size_t>(px)]);
  };
  return (1.0 - ay) * ((1.0 - ax) * at(x0, y0) + ax * at(x0 + 1, y0)) +
         ay * ((1.0 - ax) * at(x0, y0 + 1) + ax * at(x0 + 1, y0 + 1));
}

// Render the target through the camera. The undistortion is evaluated on a coarse lattice and
// interpolated (it is smooth); each pixel averages 3 x 3 samples.
GridImage render_view(const Camera& camera, const GridPattern& pattern, const Sophus::SE3d& pose) {
  constexpr int kCell = 8;
  const int nodes_x = kWidth / kCell + 2;
  const int nodes_y = kHeight / kCell + 2;
  std::vector<double> ux(static_cast<std::size_t>(nodes_x) * nodes_y);
  std::vector<double> uy(ux.size());
  for (int j = 0; j < nodes_y; ++j) {
    for (int i = 0; i < nodes_x; ++i) {
      Vec2 undistorted = Vec2::Zero();
      const Vec2 distorted =
          librecam::pixel_to_normalized(camera.k, Vec2(i * kCell - 0.5, j * kCell - 0.5));
      REQUIRE(camera.model->undistort(camera.lens.data(), distorted, undistorted));
      const auto index = static_cast<std::size_t>(j) * nodes_x + static_cast<std::size_t>(i);
      ux[index] = undistorted.x();
      uy[index] = undistorted.y();
    }
  }
  const Eigen::Matrix3d rt = pose.rotationMatrix().transpose();
  const Vec3 origin = rt * pose.translation();  // R^T t
  GridImage image;
  image.width = kWidth;
  image.height = kHeight;
  image.pixels.resize(static_cast<std::size_t>(kWidth) * kHeight);
  constexpr int kSub = 3;
  for (int y = 0; y < kHeight; ++y) {
    for (int x = 0; x < kWidth; ++x) {
      double sum = 0.0;
      for (int sy = 0; sy < kSub; ++sy) {
        for (int sx = 0; sx < kSub; ++sx) {
          // Lattice coordinate of the sub-sample (node 0 sits at pixel -0.5).
          const double gx = (x + (sx + 0.5) / kSub) / kCell;
          const double gy = (y + (sy + 0.5) / kSub) / kCell;
          const int i = static_cast<int>(gx);
          const int j = static_cast<int>(gy);
          const double ax = gx - i;
          const double ay = gy - j;
          const auto n = static_cast<std::size_t>(j) * nodes_x + static_cast<std::size_t>(i);
          const auto lerp = [&](const std::vector<double>& v) {
            return (1.0 - ay) * ((1.0 - ax) * v[n] + ax * v[n + 1]) +
                   ay * ((1.0 - ax) * v[n + nodes_x] + ax * v[n + nodes_x + 1]);
          };
          const double rx = lerp(ux);
          const double ry = lerp(uy);
          // Ray (rx, ry, 1) meets the target plane z = 0 in target coordinates.
          const double dz = rt(2, 0) * rx + rt(2, 1) * ry + rt(2, 2);
          const double scale = origin.z() / dz;
          const double tx = scale * (rt(0, 0) * rx + rt(0, 1) * ry + rt(0, 2)) - origin.x();
          const double ty = scale * (rt(1, 0) * rx + rt(1, 1) * ry + rt(1, 2)) - origin.y();
          sum += scale > 0.0
                     ? sample_pattern(pattern, pattern.origin.x() + tx * pattern.pixels_per_unit,
                                      pattern.origin.y() + ty * pattern.pixels_per_unit)
                     : 190.0;
        }
      }
      image.pixels[static_cast<std::size_t>(y) * kWidth + static_cast<std::size_t>(x)] =
          static_cast<std::uint8_t>(std::lround(sum / (kSub * kSub)));
    }
  }
  return image;
}

// Mean distance of detected points from their true projections. A checkerboard may come back
// turned half a turn, so both readings are tried.
double detection_error(const Camera& camera, const GridSpec& spec, const Sophus::SE3d& pose,
                       const GridDetection& detection) {
  const int count = librecam::grid_point_count(spec);
  double direct = 0.0;
  double turned = 0.0;
  for (std::size_t i = 0; i < detection.ids.size(); ++i) {
    Vec2 a = Vec2::Zero();
    Vec2 b = Vec2::Zero();
    REQUIRE(project(camera, pose, librecam::grid_point(spec, detection.ids[i]), a));
    REQUIRE(project(camera, pose, librecam::grid_point(spec, count - 1 - detection.ids[i]), b));
    direct += (detection.corners[i] - a).norm();
    turned += (detection.corners[i] - b).norm();
  }
  const double best = spec.kind == GridKind::kCharuco ? direct : std::min(direct, turned);
  return best / static_cast<double>(detection.ids.size());
}

// Largest difference between where two cameras put the same ray, over the part of the image the
// target points covered (a calibration says nothing certain about where it never looked).
double field_difference(const Camera& truth, const GridCalibration& fit,
                        const std::vector<GridDetection>& views) {
  Vec2 lo(kWidth, kHeight);
  Vec2 hi(0.0, 0.0);
  for (const GridDetection& view : views) {
    for (const Vec2& corner : view.corners) {
      lo = lo.cwiseMin(corner);
      hi = hi.cwiseMax(corner);
    }
  }
  double worst = 0.0;
  for (int j = 0; j <= 12; ++j) {
    for (int i = 0; i <= 16; ++i) {
      const Vec2 pixel(lo.x() + (hi.x() - lo.x()) * i / 16.0,
                       lo.y() + (hi.y() - lo.y()) * j / 12.0);
      Vec2 ray = Vec2::Zero();
      Vec2 distorted = Vec2::Zero();
      REQUIRE(truth.model->undistort(truth.lens.data(),
                                     librecam::pixel_to_normalized(truth.k, pixel), ray));
      REQUIRE(
          truth.model->distort(fit.profile.parameters.data(), ray, distorted, nullptr, nullptr));
      worst = std::max(worst,
                       (librecam::normalized_to_pixel(fit.intrinsics, distorted) - pixel).norm());
    }
  }
  return worst;
}

GridSpec checkerboard() {
  return GridSpec{.kind = GridKind::kCheckerboard, .columns = 9, .rows = 6, .spacing = 1.0};
}

}  // namespace

TEST_CASE("grid_calib: target points and patterns are laid out as documented",
          "[calib][grid_calib]") {
  const GridSpec checker = checkerboard();
  CHECK(librecam::grid_point_count(checker) == 54);
  CHECK(librecam::grid_point(checker, 10) == Vec2(1.0, 1.0));
  const GridSpec charuco{.kind = GridKind::kCharuco, .columns = 7, .rows = 5, .spacing = 2.0};
  CHECK(librecam::grid_point_count(charuco) == 24);
  CHECK(librecam::grid_point(charuco, 7) == Vec2(4.0, 4.0));
  const auto pattern = librecam::render_grid_pattern(checker, 20);
  REQUIRE(pattern.ok());
  CHECK(pattern.value().image.width == 12 * 20);
  CHECK(pattern.value().image.height == 9 * 20);
  CHECK(pattern.value().pixels_per_unit == 20.0);
  CHECK_FALSE(librecam::render_grid_pattern(GridSpec{.columns = 1, .rows = 6}, 20).ok());
  CHECK_FALSE(librecam::detect_grid(GridImage{}, checker).found);
}

TEST_CASE("grid_calib: each target kind is detected on a rendered view", "[calib][grid_calib]") {
  const Camera camera = make_camera();
  struct Case {
    GridSpec spec;
    double tolerance_px;
  };
  const std::vector<Case> cases = {
      {checkerboard(), 0.15},
      {GridSpec{.kind = GridKind::kCharuco, .columns = 8, .rows = 6, .spacing = 1.0}, 0.3},
      {GridSpec{.kind = GridKind::kDots, .columns = 8, .rows = 6, .spacing = 1.0}, 0.3}};
  for (const Case& c : cases) {
    const auto pattern = librecam::render_grid_pattern(c.spec, 48);
    REQUIRE(pattern.ok());
    const Sophus::SE3d pose = pose_of(c.spec, 15.0, 14.0, -12.0, 5.0, Vec2(0.3, 0.2));
    const GridImage view = render_view(camera, pattern.value(), pose);
    const GridDetection detection = librecam::detect_grid(view, c.spec);
    CAPTURE(static_cast<int>(c.spec.kind));
    REQUIRE(detection.found);
    CHECK(detection.ids.size() == static_cast<std::size_t>(librecam::grid_point_count(c.spec)));
    const double error = detection_error(camera, c.spec, pose, detection);
    CAPTURE(error);
    CHECK(error < c.tolerance_px);
  }
}

TEST_CASE("grid_calib: a ChArUco target partly out of frame is still detected",
          "[calib][grid_calib]") {
  const Camera camera = make_camera();
  const GridSpec spec{.kind = GridKind::kCharuco, .columns = 8, .rows = 6, .spacing = 1.0};
  const auto pattern = librecam::render_grid_pattern(spec, 48);
  REQUIRE(pattern.ok());
  const Sophus::SE3d pose = pose_of(spec, 11.0, 5.0, 8.0, 0.0, Vec2(3.2, 0.5));
  const GridDetection detection =
      librecam::detect_grid(render_view(camera, pattern.value(), pose), spec);
  REQUIRE(detection.found);
  CHECK(detection.ids.size() < static_cast<std::size_t>(librecam::grid_point_count(spec)));
  CHECK(detection.ids.size() >= 8);
  CHECK(detection_error(camera, spec, pose, detection) < 0.3);
}

TEST_CASE("grid_calib: calibrates from rendered checkerboard views", "[calib][grid_calib]") {
  const Camera camera = make_camera();
  const GridSpec spec = checkerboard();
  const auto pattern = librecam::render_grid_pattern(spec, 48);
  REQUIRE(pattern.ok());
  std::vector<GridDetection> views;
  for (const Sophus::SE3d& pose : standard_poses(spec, 15.0)) {
    views.push_back(librecam::detect_grid(render_view(camera, pattern.value(), pose), spec));
    REQUIRE(views.back().found);
  }
  const auto fit = librecam::calibrate_grid(views, spec, kWidth, kHeight);
  REQUIRE(fit.ok());
  const GridCalibration& c = fit.value();
  CHECK(c.views_used == 6);
  CHECK_FALSE(c.single_view);
  const double focal_error = std::abs(c.intrinsics.fx - camera.k.fx) / camera.k.fx;
  const double field = field_difference(camera, c, views);
  CAPTURE(c.rms_px, focal_error, field, c.intrinsics.cx, c.intrinsics.cy);
  CHECK(c.rms_px < 0.15);
  CHECK(focal_error < 0.005);
  CHECK(std::abs(c.intrinsics.cx - camera.k.cx) < 3.0);
  CHECK(std::abs(c.intrinsics.cy - camera.k.cy) < 3.0);
  CHECK(field < 0.25);
  CHECK(c.profile.model_id == "brown_conrady");
  CHECK(c.profile.provenance == librecam::Provenance::kMeasured);
  // The profile is a valid 03N file.
  const auto reread = librecam::parse_lens_profile(librecam::serialize_lens_profile(c.profile));
  REQUIRE(reread.ok());
  CHECK(reread.value().parameters == c.profile.parameters);
}

TEST_CASE("grid_calib: covariance matches the scatter of the fit", "[calib][grid_calib]") {
  const Camera camera = make_camera();
  const GridSpec spec = checkerboard();
  const double noise = 0.1;
  std::vector<GridDetection> views;
  unsigned seed = 40;
  for (const Sophus::SE3d& pose : standard_poses(spec, 15.0)) {
    views.push_back(synthetic_view(camera, spec, pose, noise, ++seed));
  }
  const auto fit = librecam::calibrate_grid(views, spec, kWidth, kHeight);
  REQUIRE(fit.ok());
  const GridCalibration& c = fit.value();
  CHECK(c.noise_sigma_px > 0.7 * noise);
  CHECK(c.noise_sigma_px < 1.3 * noise);
  const std::size_t n = c.profile.parameters.size();
  REQUIRE(c.profile.covariance.size() == n);
  for (std::size_t i = 0; i < n; ++i) {
    const double sigma = std::sqrt(c.profile.covariance[i][i]);
    CAPTURE(i, sigma, c.profile.parameters[i], camera.lens[i]);
    CHECK(sigma > 0.0);
    CHECK(std::abs(c.profile.parameters[i] - camera.lens[i]) < 5.0 * sigma);
  }
  const double fx_sigma = std::sqrt(c.intrinsics_covariance(0, 0));
  CHECK(fx_sigma > 0.0);
  CHECK(fx_sigma < 2.0);
  CHECK(std::abs(c.intrinsics.fx - camera.k.fx) < 5.0 * fx_sigma);
  const double field = field_difference(camera, c, views);
  CAPTURE(field, c.noise_sigma_px);
  // Worst case over the whole box the corners span, from six views at 0.1 px of noise: how far it
  // lands depends on the noise draw (0.1 to 2.5 px over ten draws, with the fit itself equally good
  // each time), so this only guards against a gross error. The parameters being within 5 sigma of
  // the truth, above, is the check that the covariance is honest; the tight bound on a field of
  // rendered, detected views is in the calibration test above.
  CHECK(field < 4.0);
}

TEST_CASE("grid_calib: single frame mode recovers focal length and distortion",
          "[calib][grid_calib]") {
  Camera camera = make_camera();
  camera.k.fy = camera.k.fx;  // What single frame mode assumes.
  camera.k.cx = 0.5 * (kWidth - 1.0);
  camera.k.cy = 0.5 * (kHeight - 1.0);
  const GridSpec spec{.kind = GridKind::kCheckerboard, .columns = 13, .rows = 9, .spacing = 1.0};
  const GridDetection view =
      synthetic_view(camera, spec, pose_of(spec, 15.5, 28.0, -18.0, 3.0), 0.05, 7);
  const auto fit = librecam::calibrate_grid({view}, spec, kWidth, kHeight);
  REQUIRE(fit.ok());
  const GridCalibration& c = fit.value();
  CHECK(c.single_view);
  CHECK(c.views_used == 1);
  const double focal_error = std::abs(c.intrinsics.fx - camera.k.fx) / camera.k.fx;
  CAPTURE(focal_error);
  CHECK(focal_error < 0.02);
  CHECK(std::abs(c.intrinsics.fx - c.intrinsics.fy) < 0.01);
  CHECK(c.intrinsics.cx == camera.k.cx);
  CHECK(c.intrinsics_covariance(2, 2) == 0.0);
  CHECK(field_difference(camera, c, {view}) < 1.0);
}

TEST_CASE("grid_calib: a zoom sweep gives one profile per sample", "[calib][grid_calib]") {
  const GridSpec spec = checkerboard();
  std::vector<librecam::GridSweepSample> samples;
  unsigned seed = 300;
  for (const double focal_px : {700.0, 900.0, 1300.0}) {
    const Camera camera = make_camera(focal_px);
    librecam::GridSweepSample sample;
    sample.value = focal_px / 30.0;  // A zoom ring mark.
    for (const Sophus::SE3d& pose : standard_poses(spec, 15.0 * focal_px / 900.0)) {
      sample.views.push_back(synthetic_view(camera, spec, pose, 0.05, ++seed));
    }
    samples.push_back(std::move(sample));
  }
  const auto sweep = librecam::calibrate_grid_sweep(samples, spec, kWidth, kHeight);
  REQUIRE(sweep.ok());
  REQUIRE(sweep.value().size() == 3);
  for (std::size_t i = 0; i < 3; ++i) {
    const double focal_px = samples[i].value * 30.0;
    CHECK(sweep.value()[i].value == samples[i].value);
    CHECK(std::abs(sweep.value()[i].calibration.intrinsics.fx - focal_px) / focal_px < 0.003);
  }
  samples[1].views.clear();
  const auto broken = librecam::calibrate_grid_sweep(samples, spec, kWidth, kHeight);
  REQUIRE_FALSE(broken.ok());
}

TEST_CASE("grid_calib: profiles from several shoots pool into a tighter one",
          "[calib][grid_calib]") {
  const Camera camera = make_camera();
  const GridSpec spec = checkerboard();
  std::vector<librecam::LensProfile> profiles;
  unsigned seed = 500;
  for (int shoot = 0; shoot < 4; ++shoot) {
    std::vector<GridDetection> views;
    for (const Sophus::SE3d& pose : standard_poses(spec, 14.0 + shoot)) {
      views.push_back(synthetic_view(camera, spec, pose, 0.1, ++seed));
    }
    const auto fit = librecam::calibrate_grid(views, spec, kWidth, kHeight);
    REQUIRE(fit.ok());
    profiles.push_back(fit.value().profile);
  }
  const auto pooled = librecam::pool_profiles(profiles);
  REQUIRE(pooled.ok());
  CHECK(pooled.value().used == 4);
  const std::size_t n = camera.lens.size();
  for (std::size_t i = 0; i < n; ++i) {
    const double pooled_var = pooled.value().profile.covariance[i][i];
    for (const librecam::LensProfile& p : profiles) {
      CHECK(pooled_var < p.covariance[i][i]);
    }
    CHECK(std::abs(pooled.value().profile.parameters[i] - camera.lens[i]) <
          5.0 * std::sqrt(pooled_var));
  }
}

TEST_CASE("grid_calib: unusable input is refused with a reason", "[calib][grid_calib]") {
  const GridSpec spec = checkerboard();
  CHECK_FALSE(librecam::calibrate_grid({}, spec, kWidth, kHeight).ok());
  CHECK_FALSE(librecam::calibrate_grid({GridDetection{}}, spec, kWidth, kHeight).ok());
  const Camera camera = make_camera();
  const GridDetection view =
      synthetic_view(camera, spec, pose_of(spec, 15.0, 20.0, 10.0, 0.0), 0.0, 1);
  librecam::GridCalibOptions options;
  options.model_id = "no_such_model";
  CHECK_FALSE(librecam::calibrate_grid({view}, spec, kWidth, kHeight, options).ok());
  GridDetection bad = view;
  bad.ids.front() = 999;
  CHECK_FALSE(librecam::calibrate_grid({bad}, spec, kWidth, kHeight).ok());
  CHECK_FALSE(librecam::calibrate_grid({view}, spec, 0, kHeight).ok());
}
