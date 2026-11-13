#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>

#include "lens/lens_panel.hpp"
#include "librecam/lens_model.hpp"

namespace librecam {

namespace {

constexpr std::size_t kMinFitPoints = 3;

Vec2 rotate(const Vec2& v, double radians) {
  const double c = std::cos(radians);
  const double s = std::sin(radians);
  return {c * v.x() - s * v.y(), s * v.x() + c * v.y()};
}

}  // namespace

void GridTool::translate(double dx, double dy) {
  placement_.tx += dx;
  placement_.ty += dy;
}

void GridTool::rotate_about(const Vec2& pivot, double radians) {
  const Vec2 moved = rotate(Vec2(placement_.tx, placement_.ty) - pivot, radians) + pivot;
  placement_.tx = moved.x();
  placement_.ty = moved.y();
  placement_.rotation_rad += radians;
}

void GridTool::scale_about(const Vec2& pivot, double factor) {
  const Vec2 moved = (Vec2(placement_.tx, placement_.ty) - pivot) * factor + pivot;
  placement_.tx = moved.x();
  placement_.ty = moved.y();
  placement_.scale *= factor;
}

Vec2 GridTool::undistorted_point(int id) const {
  return placement_.scale * rotate(grid_point(spec_, id), placement_.rotation_rad) +
         Vec2(placement_.tx, placement_.ty);
}

GridResidual GridTool::residual(const GridDetection& observed, const LensModel& model,
                                const std::vector<double>& params,
                                const Intrinsics& intrinsics) const {
  GridResidual out;
  double sum_sq = 0.0;
  const int total = grid_point_count(spec_);
  for (std::size_t i = 0; i < observed.ids.size() && i < observed.corners.size(); ++i) {
    const int id = observed.ids[i];
    Vec2 d;
    if (id < 0 || id >= total ||
        !model.distort(params.data(), pixel_to_normalized(intrinsics, undistorted_point(id)), d)) {
      out.per_point_px.push_back(std::numeric_limits<double>::quiet_NaN());
      continue;
    }
    const double dist = (normalized_to_pixel(intrinsics, d) - observed.corners[i]).norm();
    out.per_point_px.push_back(dist);
    out.max_px = std::max(out.max_px, dist);
    sum_sq += dist * dist;
    ++out.count;
  }
  out.rms_px = out.count > 0 ? std::sqrt(sum_sq / out.count) : 0.0;
  return out;
}

Result<GridPlacement> GridTool::fit_placement(const GridDetection& observed, const LensModel& model,
                                              const std::vector<double>& params,
                                              const Intrinsics& intrinsics) const {
  const int total = grid_point_count(spec_);
  std::vector<Vec2> src;
  std::vector<Vec2> dst;
  for (std::size_t i = 0; i < observed.ids.size() && i < observed.corners.size(); ++i) {
    Vec2 u;
    if (observed.ids[i] < 0 || observed.ids[i] >= total ||
        !model.undistort(params.data(), pixel_to_normalized(intrinsics, observed.corners[i]), u)) {
      continue;
    }
    src.push_back(grid_point(spec_, observed.ids[i]));
    dst.push_back(normalized_to_pixel(intrinsics, u));
  }
  if (src.size() < kMinFitPoints) {
    return Error{"At least 3 grid points are needed to place the grid."};
  }
  Eigen::Matrix<double, 2, Eigen::Dynamic> from(2, src.size());
  Eigen::Matrix<double, 2, Eigen::Dynamic> to(2, src.size());
  for (std::size_t i = 0; i < src.size(); ++i) {
    from.col(static_cast<Eigen::Index>(i)) = src[i];
    to.col(static_cast<Eigen::Index>(i)) = dst[i];
  }
  const Eigen::Matrix3d m = Eigen::umeyama(from, to, true);
  const double scale = std::sqrt(std::abs(m.topLeftCorner<2, 2>().determinant()));
  if (!(scale > 0.0) || !std::isfinite(scale)) {
    return Error{"The grid points do not determine a placement."};
  }
  return GridPlacement{
      .tx = m(0, 2), .ty = m(1, 2), .rotation_rad = std::atan2(m(1, 0), m(0, 0)), .scale = scale};
}

}  // namespace librecam
