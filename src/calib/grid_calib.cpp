#include "calib/grid_calib.hpp"

#include <ceres/ceres.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <memory>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>
#include <utility>

#include "librecam/gauge.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/lens_residual.hpp"

namespace librecam {

namespace {

Error fail(const std::string& message) {
  return Error{"grid calibration: " + message};
}

bool valid(const GridSpec& spec) {
  const int least = spec.kind == GridKind::kCharuco ? 3 : 2;
  return spec.columns >= least && spec.rows >= least && std::isfinite(spec.spacing) &&
         spec.spacing > 0.0 &&
         (spec.kind != GridKind::kCharuco || (spec.marker_ratio > 0.1 && spec.marker_ratio < 1.0));
}

cv::aruco::CharucoBoard charuco_board(const GridSpec& spec) {
  return {cv::Size(spec.columns, spec.rows), static_cast<float>(spec.spacing),
          static_cast<float>(spec.spacing * spec.marker_ratio),
          cv::aruco::getPredefinedDictionary(cv::aruco::DICT_5X5_250)};
}

GridImage blank(int width, int height) {
  GridImage image;
  image.width = width;
  image.height = height;
  image.pixels.assign(static_cast<std::size_t>(width) * static_cast<std::size_t>(height), 255);
  return image;
}

std::uint8_t& pixel(GridImage& image, int x, int y) {
  return image.pixels[static_cast<std::size_t>(y) * static_cast<std::size_t>(image.width) +
                      static_cast<std::size_t>(x)];
}

// One target pose in the layout the reprojection cost takes.
struct ViewState {
  std::size_t source = 0;  // Index into the caller's views.
  CameraParams pose;
};

}  // namespace

int grid_point_count(const GridSpec& spec) {
  if (!valid(spec)) {
    return 0;
  }
  return spec.kind == GridKind::kCharuco ? (spec.columns - 1) * (spec.rows - 1)
                                         : spec.columns * spec.rows;
}

// Square pixels: fx - fy = 0, held to a thousandth of a pixel.
struct SquarePixels {
  template <typename T>
  bool operator()(const T* k, T* residual) const {
    residual[0] = (k[0] - k[1]) * T(1e3);
    return true;
  }
};

Vec2 grid_point(const GridSpec& spec, int id) {
  if (spec.kind == GridKind::kCharuco) {
    const std::div_t cell = std::div(id, spec.columns - 1);
    return {spec.spacing * (cell.rem + 1), spec.spacing * (cell.quot + 1)};
  }
  const std::div_t cell = std::div(id, spec.columns);
  return {spec.spacing * cell.rem, spec.spacing * cell.quot};
}

Result<GridPattern> render_grid_pattern(const GridSpec& spec, int pixels_per_spacing) {
  if (!valid(spec)) {
    return fail("the target needs at least 2 x 2 points (3 x 3 squares for ChArUco)");
  }
  if (pixels_per_spacing < 8 || pixels_per_spacing > 512) {
    return fail("pixels_per_spacing must be between 8 and 512");
  }
  const int unit = pixels_per_spacing;
  GridPattern pattern;
  pattern.pixels_per_unit = unit / spec.spacing;
  // One spacing of white around every target. An edge at k * unit pattern pixels from the left
  // lies at pixel coordinate k * unit - 0.5.
  switch (spec.kind) {
    case GridKind::kCheckerboard: {
      const int squares_x = spec.columns + 1;
      const int squares_y = spec.rows + 1;
      pattern.image = blank((squares_x + 2) * unit, (squares_y + 2) * unit);
      for (int y = 0; y < squares_y * unit; ++y) {
        for (int x = 0; x < squares_x * unit; ++x) {
          if ((x / unit + y / unit) % 2 == 0) {
            pixel(pattern.image, x + unit, y + unit) = 0;
          }
        }
      }
      pattern.origin = Vec2(2.0 * unit - 0.5, 2.0 * unit - 0.5);
      break;
    }
    case GridKind::kDots: {
      pattern.image = blank((spec.columns + 1) * unit, (spec.rows + 1) * unit);
      const double radius = 0.25 * unit;
      for (int y = 0; y < pattern.image.height; ++y) {
        for (int x = 0; x < pattern.image.width; ++x) {
          // Nearest dot centre, in edge-based pattern coordinates.
          const double px = x + 0.5;
          const double py = y + 0.5;
          const double cx = std::clamp(std::round(px / unit), 1.0, double(spec.columns)) * unit;
          const double cy = std::clamp(std::round(py / unit), 1.0, double(spec.rows)) * unit;
          const double cover = std::clamp(radius - std::hypot(px - cx, py - cy) + 0.5, 0.0, 1.0);
          pixel(pattern.image, x, y) =
              static_cast<std::uint8_t>(std::lround(255.0 * (1.0 - cover)));
        }
      }
      pattern.origin = Vec2(unit - 0.5, unit - 0.5);
      break;
    }
    case GridKind::kCharuco: {
      cv::Mat board;
      try {
        charuco_board(spec).generateImage(cv::Size(spec.columns * unit, spec.rows * unit), board, 0,
                                          1);
      } catch (const cv::Exception& e) {
        return fail(std::string("cannot draw the ChArUco target: ") + e.what());
      }
      pattern.image = blank((spec.columns + 2) * unit, (spec.rows + 2) * unit);
      for (int y = 0; y < board.rows; ++y) {
        for (int x = 0; x < board.cols; ++x) {
          pixel(pattern.image, x + unit, y + unit) = board.at<std::uint8_t>(y, x);
        }
      }
      pattern.origin = Vec2(unit - 0.5, unit - 0.5);
      break;
    }
  }
  return pattern;
}

GridDetection detect_grid(const GridImage& image, const GridSpec& spec) {
  GridDetection detection;
  if (!valid(spec) || image.width <= 0 || image.height <= 0 ||
      image.pixels.size() !=
          static_cast<std::size_t>(image.width) * static_cast<std::size_t>(image.height)) {
    return detection;
  }
  // OpenCV only reads through this header; the cast drops const for its constructor.
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-const-cast)
  const cv::Mat view(image.height, image.width, CV_8UC1,
                     const_cast<std::uint8_t*>(image.pixels.data()));
  try {
    std::vector<cv::Point2f> corners;
    std::vector<int> ids;
    switch (spec.kind) {
      case GridKind::kCheckerboard:
        if (!cv::findChessboardCornersSB(view, cv::Size(spec.columns, spec.rows), corners,
                                         cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_ACCURACY)) {
          return detection;
        }
        break;
      case GridKind::kDots:
        if (!cv::findCirclesGrid(view, cv::Size(spec.columns, spec.rows), corners,
                                 cv::CALIB_CB_SYMMETRIC_GRID)) {
          return detection;
        }
        break;
      case GridKind::kCharuco: {
        const cv::aruco::CharucoDetector detector(charuco_board(spec));
        detector.detectBoard(view, corners, ids);
        if (corners.size() < 4 || corners.size() != ids.size()) {
          return detection;
        }
        break;
      }
    }
    if (spec.kind != GridKind::kCharuco) {
      if (std::cmp_not_equal(corners.size(), grid_point_count(spec))) {
        return detection;
      }
      ids.resize(corners.size());
      for (std::size_t i = 0; i < ids.size(); ++i) {
        ids[i] = static_cast<int>(i);
      }
    }
    detection.ids = std::move(ids);
    for (const cv::Point2f& c : corners) {
      detection.corners.emplace_back(c.x, c.y);
    }
    detection.found = true;
  } catch (const cv::Exception&) {
    return GridDetection{};
  }
  return detection;
}

Result<GridCalibration> calibrate_grid(const std::vector<GridDetection>& views,
                                       const GridSpec& spec, int image_width, int image_height,
                                       const GridCalibOptions& options) {
  if (!valid(spec)) {
    return fail("the target needs at least 2 x 2 points (3 x 3 squares for ChArUco)");
  }
  if (image_width <= 0 || image_height <= 0) {
    return fail("the image size must be positive");
  }
  Result<std::unique_ptr<LensModel>> made = make_lens_model(options.model_id);
  if (!made.ok()) {
    return fail(made.error().message);
  }
  const std::shared_ptr<const LensModel> model = std::move(made.value());
  const int lens_count = model->parameter_count();
  if (lens_count > LensReprojectionCost::kMaxLensParameters) {
    return fail("lens model has too many parameters");
  }

  const int point_count = grid_point_count(spec);
  const int least = std::max(options.min_points_per_view, 4);
  std::vector<ViewState> states;
  std::vector<std::vector<cv::Point3f>> object_points;
  std::vector<std::vector<cv::Point2f>> image_points;
  for (std::size_t v = 0; v < views.size(); ++v) {
    const GridDetection& view = views[v];
    if (!view.found || view.ids.size() != view.corners.size() ||
        std::cmp_less(view.ids.size(), least)) {
      continue;
    }
    std::vector<cv::Point3f> object;
    std::vector<cv::Point2f> seen;
    for (std::size_t i = 0; i < view.ids.size(); ++i) {
      if (view.ids[i] < 0 || view.ids[i] >= point_count || !view.corners[i].allFinite()) {
        return fail("view " + std::to_string(v) + " has a point id outside the target");
      }
      const Vec2 p = grid_point(spec, view.ids[i]);
      object.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()), 0.0F);
      seen.emplace_back(static_cast<float>(view.corners[i].x()),
                        static_cast<float>(view.corners[i].y()));
    }
    states.push_back(ViewState{.source = v, .pose = {}});
    object_points.push_back(std::move(object));
    image_points.push_back(std::move(seen));
  }
  if (states.empty()) {
    return fail("no view shows at least " + std::to_string(least) + " target points");
  }
  const bool single = states.size() == 1;

  // Start from a distortion-free fit.
  std::array<double, 4> intrinsics = {0.0, 0.0, 0.0, 0.0};
  try {
    const double guess = std::max(image_width, image_height);
    cv::Mat camera = (cv::Mat_<double>(3, 3) << guess, 0.0, 0.5 * (image_width - 1.0), 0.0, guess,
                      0.5 * (image_height - 1.0), 0.0, 0.0, 1.0);
    cv::Mat distortion = cv::Mat::zeros(5, 1, CV_64F);
    std::vector<cv::Mat> rotations;
    std::vector<cv::Mat> translations;
    int flags =
        cv::CALIB_FIX_K1 + cv::CALIB_FIX_K2 + cv::CALIB_FIX_K3 + cv::CALIB_ZERO_TANGENT_DIST;
    if (single) {
      flags += cv::CALIB_USE_INTRINSIC_GUESS + cv::CALIB_FIX_PRINCIPAL_POINT +
               cv::CALIB_FIX_ASPECT_RATIO;
    }
    cv::calibrateCamera(object_points, image_points, cv::Size(image_width, image_height), camera,
                        distortion, rotations, translations, flags);
    intrinsics = {camera.at<double>(0, 0), camera.at<double>(1, 1), camera.at<double>(0, 2),
                  camera.at<double>(1, 2)};
    for (std::size_t v = 0; v < states.size(); ++v) {
      cv::Mat rotation;
      cv::Rodrigues(rotations[v], rotation);
      Eigen::Matrix3d r;
      for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
          r(i, j) = rotation.at<double>(i, j);
        }
      }
      const Vec3 t(translations[v].at<double>(0), translations[v].at<double>(1),
                   translations[v].at<double>(2));
      states[v].pose = to_params(Sophus::SE3d(Eigen::Quaterniond(r).normalized(), t));
    }
  } catch (const cv::Exception& e) {
    return fail(std::string("no starting fit: ") + e.what());
  }
  if (!std::isfinite(intrinsics[0]) || !std::isfinite(intrinsics[1]) || intrinsics[0] <= 0.0 ||
      intrinsics[1] <= 0.0) {
    return fail("no starting fit: the views do not determine a focal length");
  }

  std::vector<double> lens = model->default_parameters();
  std::vector<std::array<double, 3>> points(static_cast<std::size_t>(point_count));
  for (int id = 0; id < point_count; ++id) {
    const Vec2 p = grid_point(spec, id);
    points[static_cast<std::size_t>(id)] = {p.x(), p.y(), 0.0};
  }

  ceres::Problem problem;
  int observation_count = 0;
  for (std::size_t v = 0; v < states.size(); ++v) {
    const GridDetection& view = views[states[v].source];
    problem.AddParameterBlock(states[v].pose.q, 4, new ceres::EigenQuaternionManifold);
    for (std::size_t i = 0; i < view.ids.size(); ++i) {
      double* point = points[static_cast<std::size_t>(view.ids[i])].data();
      if (lens_count > 0) {
        problem.AddResidualBlock(LensReprojectionCost::create(model, view.corners[i]), nullptr,
                                 states[v].pose.q, states[v].pose.t, point, intrinsics.data(),
                                 lens.data());
      } else {
        // The cost has no lens block to offer a zero-parameter model.
        return fail("lens model \"" + options.model_id + "\" has no parameters to calibrate");
      }
      problem.SetParameterBlockConstant(point);
      ++observation_count;
    }
  }
  if (single) {
    problem.SetManifold(intrinsics.data(), new ceres::SubsetManifold(4, {2, 3}));
    // Square pixels: fx - fy = 0, held to a thousandth of a pixel.
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<SquarePixels, 1, 4>(new SquarePixels),
                             nullptr, intrinsics.data());
  }
  const int unknowns = (single ? 1 : 4) + lens_count + 6 * static_cast<int>(states.size());
  const int freedom = 2 * observation_count - unknowns;
  if (freedom <= 0) {
    return fail("too few target points for the unknowns");
  }

  ceres::Solver::Options solver_options;
  solver_options.linear_solver_type = ceres::DENSE_QR;
  solver_options.max_num_iterations = options.max_iterations;
  solver_options.num_threads = 1;
  solver_options.function_tolerance = 1e-12;
  solver_options.parameter_tolerance = 1e-12;
  solver_options.logging_type = ceres::SILENT;
  ceres::Solver::Summary summary;
  ceres::Solve(solver_options, &problem, &summary);
  if (!summary.IsSolutionUsable()) {
    return fail("the fit failed: " + summary.message);
  }

  GridCalibration out;
  out.single_view = single;
  out.views_used = static_cast<int>(states.size());
  out.observation_count = observation_count;
  out.intrinsics = Intrinsics{
      .fx = intrinsics[0], .fy = intrinsics[1], .cx = intrinsics[2], .cy = intrinsics[3]};

  // Residuals per view.
  double total = 0.0;
  for (const ViewState& state : states) {
    const GridDetection& view = views[state.source];
    const Sophus::SE3d pose = to_pose(state.pose);
    double sum = 0.0;
    for (std::size_t i = 0; i < view.ids.size(); ++i) {
      const Vec2 p = grid_point(spec, view.ids[i]);
      const Vec3 camera = pose * Vec3(p.x(), p.y(), 0.0);
      Vec2 distorted = Vec2::Zero();
      if (camera.z() <= 0.0 ||
          !model->distort(lens.data(), Vec2(camera.x() / camera.z(), camera.y() / camera.z()),
                          distorted, nullptr, nullptr)) {
        return fail("the fit left a target point outside the lens model's valid field");
      }
      sum += (normalized_to_pixel(out.intrinsics, distorted) - view.corners[i]).squaredNorm();
    }
    out.view_rms_px.push_back(std::sqrt(sum / static_cast<double>(view.ids.size())));
    total += sum;
  }
  out.rms_px = std::sqrt(total / observation_count);
  out.noise_sigma_px = std::sqrt(total / freedom);

  ceres::Covariance::Options covariance_options;
  covariance_options.algorithm_type = ceres::DENSE_SVD;
  covariance_options.null_space_rank = -1;
  ceres::Covariance covariance(covariance_options);
  const std::vector<std::pair<const double*, const double*>> blocks = {
      {intrinsics.data(), intrinsics.data()}, {lens.data(), lens.data()}};
  if (!covariance.Compute(blocks, &problem)) {
    return fail("the covariance could not be computed");
  }
  const double variance = out.noise_sigma_px * out.noise_sigma_px;
  std::array<double, 16> k_cov = {};
  covariance.GetCovarianceBlock(intrinsics.data(), intrinsics.data(), k_cov.data());
  out.intrinsics_covariance =
      variance * Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(k_cov.data());
  const auto n = static_cast<std::size_t>(lens_count);
  std::vector<double> lens_cov(n * n, 0.0);
  covariance.GetCovarianceBlock(lens.data(), lens.data(), lens_cov.data());

  out.profile = make_lens_profile(model, Provenance::kMeasured);
  out.profile.parameters = lens;
  out.profile.covariance.assign(n, std::vector<double>(n, 0.0));
  for (std::size_t r = 0; r < n; ++r) {
    for (std::size_t c = 0; c < n; ++c) {
      // Symmetrised: the SVD leaves rounding-level asymmetry.
      out.profile.covariance[r][c] = 0.5 * variance * (lens_cov[r * n + c] + lens_cov[c * n + r]);
    }
  }
  out.profile.extra["calibration"] = {{"image_width", image_width},
                                      {"image_height", image_height},
                                      {"fx", out.intrinsics.fx},
                                      {"fy", out.intrinsics.fy},
                                      {"cx", out.intrinsics.cx},
                                      {"cy", out.intrinsics.cy},
                                      {"rms_px", out.rms_px},
                                      {"views", out.views_used},
                                      {"observations", out.observation_count},
                                      {"single_view", single}};
  return out;
}

Result<std::vector<GridSweepCalibration>> calibrate_grid_sweep(
    const std::vector<GridSweepSample>& samples, const GridSpec& spec, int image_width,
    int image_height, const GridCalibOptions& options) {
  if (samples.empty()) {
    return fail("a sweep needs at least one sample");
  }
  std::vector<GridSweepCalibration> out;
  for (const GridSweepSample& sample : samples) {
    Result<GridCalibration> fit =
        calibrate_grid(sample.views, spec, image_width, image_height, options);
    if (!fit.ok()) {
      return Error{"sweep sample " + std::to_string(sample.value) + ": " + fit.error().message};
    }
    out.push_back(
        GridSweepCalibration{.value = sample.value, .calibration = std::move(fit.value())});
  }
  return out;
}

}  // namespace librecam
