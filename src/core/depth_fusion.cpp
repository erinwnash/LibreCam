#include "librecam/depth_fusion.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <sstream>
#include <unordered_map>

#include <Eigen/Eigenvalues>

namespace librecam {

namespace {

constexpr std::int64_t kVoxelRange = 1 << 20;  // voxel indices past this are ignored (a point absurdly far away)

struct Accumulator {
  Vec3 sum = Vec3::Zero();
  int count = 0;
  int frames = 0;
  int last_frame = -1;
};

std::uint64_t pack(std::int64_t x, std::int64_t y, std::int64_t z) {
  return (static_cast<std::uint64_t>(x + kVoxelRange) << 42) | (static_cast<std::uint64_t>(y + kVoxelRange) << 21) |
         static_cast<std::uint64_t>(z + kVoxelRange);
}

bool in_range(std::int64_t v) {
  return v > -kVoxelRange && v < kVoxelRange - 1;
}

double median_of(std::vector<double> v) {
  if (v.empty()) {
    return 0.0;
  }
  const std::size_t mid = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(mid), v.end());
  return v[mid];
}

Vec3 camera_up_in_world(const Project& project) {
  Vec3 sum = Vec3::Zero();
  for (const auto& p : project.poses) {
    sum += p.camera_from_world.so3().inverse() * Vec3(0.0, -1.0, 0.0);  // image y points down
  }
  if (sum.norm() < 1e-9) {
    return Vec3::UnitY();
  }
  return sum.normalized();
}

/// The depth along the optical axis in solve units of a pass value seen along (nx, ny, 1), by the frame's fit; NaN
/// when it has none.
double axis_depth(double v, double nx, double ny, DepthMeaning meaning, double a, double b) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  double z = nan;
  switch (meaning) {
    case DepthMeaning::kZ:
      z = v / a;
      break;
    case DepthMeaning::kRayDistance:
      z = (v / a) / std::sqrt(1.0 + nx * nx + ny * ny);
      break;
    case DepthMeaning::kInverse: {
      const double m = (v - b) / a;
      z = m > 0.0 ? 1.0 / m : nan;
      break;
    }
    case DepthMeaning::kRelative:
      z = (v - b) / a;
      break;
  }
  return (z > 0.0 && std::isfinite(z)) ? z : nan;
}

}  // namespace

Result<FusedCloud> fuse_depth_pass(const Project& project, const DepthPass& pass, const DepthAlignment& alignment,
                                   int plate_width, int plate_height, const FusionOptions& options) {
  const CameraDef& cam = project.camera;
  if (!(cam.fx > 0.0) || !(cam.fy > 0.0) || plate_width <= 0 || plate_height <= 0) {
    return Error{"the camera has no focal length yet: solve first"};
  }
  const int stride = std::max(1, options.pixel_stride);
  std::unordered_map<int, Sophus::SE3d> pose;
  for (const auto& p : project.poses) {
    pose[p.frame] = p.camera_from_world;
  }

  FusedCloud out;
  out.voxel = options.voxel;
  if (!(out.voxel > 0.0)) {
    // The typical depth of the solved points as seen from the first camera that can be used.
    std::vector<double> depths;
    for (const auto& f : alignment.frames) {
      const auto ps = pose.find(f.frame);
      if (!f.fit.ok || ps == pose.end()) {
        continue;
      }
      for (const auto& pt : project.points) {
        const double z = (ps->second * pt.position).z();
        if (z > 0.0 && std::isfinite(z)) {
          depths.push_back(z);
        }
      }
      break;
    }
    if (depths.empty()) {
      return Error{"there are no solved points in front of the camera to size the voxels from"};
    }
    out.voxel = std::max(1e-9, options.voxel_fraction * median_of(depths));
  }
  const double inv_voxel = 1.0 / out.voxel;

  std::unordered_map<std::uint64_t, Accumulator> grid;
  for (const auto& report : alignment.frames) {
    const auto ps = pose.find(report.frame);
    if (!report.fit.ok || ps == pose.end() || !pass.has_frame(report.frame)) {
      ++out.frames_skipped;
      continue;
    }
    auto frame = pass.frame(report.frame);
    if (!frame.ok()) {
      ++out.frames_skipped;
      continue;
    }
    const DepthMap& map = *frame.value();
    const double a = report.fit.scale;
    const double b = report.fit.shift;
    const Sophus::SE3d world_from_camera = ps->second.inverse();

    // A pixel of the pass in the plate's internal pixels (the centre of the top-left pixel is 0).
    const auto plate_pixel = [&](int i, int j, double& ux, double& uy) {
      ux = (i + 0.5) * plate_width / map.width - 0.5;
      uy = (j + 0.5) * plate_height / map.height - 0.5;
      if (options.undistort) {
        double dx = 0.0;
        double dy = 0.0;
        if (!options.undistort(ux, uy, dx, dy)) {
          return false;
        }
        ux = dx;
        uy = dy;
      }
      return true;
    };
    // The depth along the optical axis in solve units, or NaN.
    const auto z_at = [&](int i, int j, double* nx_out, double* ny_out) {
      const double nan = std::numeric_limits<double>::quiet_NaN();
      if (i < 0 || j < 0 || i >= map.width || j >= map.height) {
        return nan;
      }
      const std::size_t idx = static_cast<std::size_t>(j) * static_cast<std::size_t>(map.width) + static_cast<std::size_t>(i);
      if (map.valid[idx] == 0) {
        return nan;
      }
      double ux = 0.0;
      double uy = 0.0;
      if (!plate_pixel(i, j, ux, uy)) {
        return nan;
      }
      const double nx = (ux - cam.cx) / cam.fx;
      const double ny = (uy - cam.cy) / cam.fy;
      if (nx_out != nullptr) {
        *nx_out = nx;
        *ny_out = ny;
      }
      return axis_depth(static_cast<double>(map.value[idx]), nx, ny, alignment.meaning, a, b);
    };

    for (int j = 0; j < map.height; j += stride) {
      for (int i = 0; i < map.width; i += stride) {
        double nx = 0.0;
        double ny = 0.0;
        const double z = z_at(i, j, &nx, &ny);
        if (!std::isfinite(z)) {
          continue;
        }
        bool edge = false;
        const int di[4] = {stride, -stride, 0, 0};
        const int dj[4] = {0, 0, stride, -stride};
        for (int k = 0; k < 4 && !edge; ++k) {
          const double zn = z_at(i + di[k], j + dj[k], nullptr, nullptr);
          edge = std::isfinite(zn) && std::abs(zn - z) > options.edge_jump * z;
        }
        if (edge) {
          ++out.edge_pixels_skipped;
          continue;
        }
        ++out.samples;
        const Vec3 world = world_from_camera * Vec3(nx * z, ny * z, z);
        const std::int64_t ix = static_cast<std::int64_t>(std::floor(world.x() * inv_voxel));
        const std::int64_t iy = static_cast<std::int64_t>(std::floor(world.y() * inv_voxel));
        const std::int64_t iz = static_cast<std::int64_t>(std::floor(world.z() * inv_voxel));
        if (!in_range(ix) || !in_range(iy) || !in_range(iz)) {
          continue;
        }
        Accumulator& acc = grid[pack(ix, iy, iz)];
        acc.sum += world;
        ++acc.count;
        if (acc.last_frame != report.frame) {
          acc.last_frame = report.frame;
          ++acc.frames;
        }
      }
    }
    ++out.frames_used;
    if (grid.size() > options.max_voxels) {
      return Error{"the depth would make more than " + std::to_string(options.max_voxels) +
                   " voxels: raise the pixel stride or the voxel size"};
    }
  }

  out.voxels_total = grid.size();
  // Ordered output so the same input always gives the same file.
  std::map<std::uint64_t, const Accumulator*> ordered;
  for (const auto& kv : grid) {
    ordered[kv.first] = &kv.second;
  }
  for (const auto& kv : ordered) {
    const Accumulator& acc = *kv.second;
    if (acc.frames < options.min_frames) {
      ++out.voxels_dropped;
      continue;
    }
    out.points.push_back({acc.sum / static_cast<double>(acc.count), acc.frames});
  }
  return out;
}

GroundEstimate estimate_ground(const FusedCloud& cloud, const Project& project) {
  GroundEstimate g;
  const std::size_t total = cloud.points.size();
  if (total < 50) {
    g.note = "too few points to look for a ground";
    return g;
  }
  const std::size_t step = std::max<std::size_t>(1, total / 20000);
  std::vector<Vec3> pts;
  for (std::size_t i = 0; i < total; i += step) {
    pts.push_back(cloud.points[i].position);
  }
  Vec3 lo = pts.front();
  Vec3 hi = pts.front();
  for (const auto& p : pts) {
    lo = lo.cwiseMin(p);
    hi = hi.cwiseMax(p);
  }
  const double threshold = cloud.voxel > 0.0 ? 2.0 * cloud.voxel : 0.01 * (hi - lo).norm();
  if (!(threshold > 0.0)) {
    g.note = "the points do not span any space";
    return g;
  }

  std::uint32_t s = 2463534242U;  // fixed seed: the same cloud always gives the same ground
  const auto next = [&s](std::size_t n) {
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    return static_cast<std::size_t>(s) % n;
  };
  const auto inliers_of = [&](const Vec3& n, const Vec3& through) {
    std::size_t count = 0;
    for (const auto& p : pts) {
      count += std::abs(n.dot(p - through)) < threshold ? 1U : 0U;
    }
    return count;
  };
  Vec3 best_n = Vec3::Zero();
  Vec3 best_p = Vec3::Zero();
  std::size_t best = 0;
  for (int it = 0; it < 400; ++it) {
    const Vec3& a = pts[next(pts.size())];
    const Vec3& b = pts[next(pts.size())];
    const Vec3& c = pts[next(pts.size())];
    Vec3 n = (b - a).cross(c - a);
    if (n.norm() < 1e-12) {
      continue;
    }
    n.normalize();
    const std::size_t count = inliers_of(n, a);
    if (count > best) {
      best = count;
      best_n = n;
      best_p = a;
    }
  }
  if (best < 3) {
    g.note = "no flat surface found";
    return g;
  }
  // Refine on the inliers: the plane through their centroid with the smallest spread.
  Vec3 centroid = Vec3::Zero();
  std::size_t n_in = 0;
  for (const auto& p : pts) {
    if (std::abs(best_n.dot(p - best_p)) < threshold) {
      centroid += p;
      ++n_in;
    }
  }
  centroid /= static_cast<double>(n_in);
  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  for (const auto& p : pts) {
    if (std::abs(best_n.dot(p - best_p)) < threshold) {
      cov += (p - centroid) * (p - centroid).transpose();
    }
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);
  Vec3 normal = solver.eigenvectors().col(0).normalized();
  const std::size_t refined = inliers_of(normal, centroid);
  g.inlier_fraction = static_cast<double>(refined) / static_cast<double>(pts.size());
  const Vec3 up = camera_up_in_world(project);
  if (normal.dot(up) < 0.0) {
    normal = -normal;
  }
  g.normal = normal;
  g.offset = normal.dot(centroid);
  g.tilt_from_camera_up_degrees = std::acos(std::clamp(normal.dot(up), -1.0, 1.0)) * 180.0 / 3.14159265358979323846;
  if (g.inlier_fraction < 0.15) {
    g.note = "no flat surface holds a good share of the points";
    return g;
  }
  g.found = true;
  g.note = g.tilt_from_camera_up_degrees > 30.0
               ? "the largest flat surface is not roughly level against the cameras: it may be a wall, not the ground"
               : "the largest flat surface, level against the cameras: a guess at the ground";
  return g;
}

Result<DepthMesh> depth_frame_mesh(const Project& project, const DepthPass& pass, const DepthAlignment& alignment,
                                   int frame, int plate_width, int plate_height, const FusionOptions& options) {
  const CameraDef& cam = project.camera;
  if (!(cam.fx > 0.0) || !(cam.fy > 0.0) || plate_width <= 0 || plate_height <= 0) {
    return Error{"the camera has no focal length yet: solve first"};
  }
  const Sophus::SE3d* pose = nullptr;
  for (const auto& p : project.poses) {
    if (p.frame == frame) {
      pose = &p.camera_from_world;
    }
  }
  const DepthFit* fit = nullptr;
  for (const auto& report : alignment.frames) {
    if (report.frame == frame && report.fit.ok) {
      fit = &report.fit;
    }
  }
  if (pose == nullptr || fit == nullptr || !pass.has_frame(frame)) {
    return Error{"frame " + std::to_string(frame) + " has no solved camera, depth pass or agreement with the solve"};
  }
  auto read = pass.frame(frame);
  if (!read.ok()) {
    return read.error();
  }
  const DepthMap& map = *read.value();
  const int stride = std::max(1, options.pixel_stride);
  const int cols = (map.width - 1) / stride + 1;
  const int rows = (map.height - 1) / stride + 1;
  const Sophus::SE3d world_from_camera = pose->inverse();
  DepthMesh out;
  std::vector<int> index(static_cast<std::size_t>(cols) * static_cast<std::size_t>(rows), -1);
  std::vector<double> depth(index.size(), 0.0);
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      const int i = c * stride;
      const int j = r * stride;
      const std::size_t idx = static_cast<std::size_t>(j) * static_cast<std::size_t>(map.width) + static_cast<std::size_t>(i);
      if (map.valid[idx] == 0) {
        continue;
      }
      double x = (i + 0.5) * plate_width / map.width - 0.5;
      double y = (j + 0.5) * plate_height / map.height - 0.5;
      if (options.undistort) {
        double ux = 0.0;
        double uy = 0.0;
        if (!options.undistort(x, y, ux, uy)) {
          continue;
        }
        x = ux;
        y = uy;
      }
      const double nx = (x - cam.cx) / cam.fx;
      const double ny = (y - cam.cy) / cam.fy;
      const double z = axis_depth(static_cast<double>(map.value[idx]), nx, ny, alignment.meaning, fit->scale, fit->shift);
      if (!std::isfinite(z)) {
        continue;
      }
      const auto at = static_cast<std::size_t>(r) * static_cast<std::size_t>(cols) + static_cast<std::size_t>(c);
      index[at] = static_cast<int>(out.vertices.size());
      depth[at] = z;
      out.vertices.push_back(world_from_camera * Vec3(nx * z, ny * z, z));
    }
  }
  // Two triangles a cell, each left out when it has a missing corner or spans a depth edge.
  const auto triangle = [&](std::size_t a, std::size_t b, std::size_t c) {
    if (index[a] < 0 || index[b] < 0 || index[c] < 0) {
      return;
    }
    const double lo = std::min({depth[a], depth[b], depth[c]});
    const double hi = std::max({depth[a], depth[b], depth[c]});
    if (hi - lo <= options.edge_jump * lo) {
      out.triangles.push_back({index[a], index[b], index[c]});
    }
  };
  for (int r = 0; r + 1 < rows; ++r) {
    for (int c = 0; c + 1 < cols; ++c) {
      const auto at = static_cast<std::size_t>(r) * static_cast<std::size_t>(cols) + static_cast<std::size_t>(c);
      const auto below = at + static_cast<std::size_t>(cols);
      triangle(at, below, at + 1);
      triangle(at + 1, below, below + 1);
    }
  }
  if (out.triangles.empty()) {
    return Error{"the depth pass gives no surface on that frame"};
  }
  return out;
}

ExportedFile depth_mesh_ply(const DepthMesh& mesh, double metres_per_unit, const std::string& name) {
  const double scale = metres_per_unit > 0.0 ? metres_per_unit : 1.0;
  std::ostringstream o;
  o.precision(9);
  o << "ply\nformat ascii 1.0\ncomment LibreCam surface of one frame of a depth pass: an estimate, not a measurement\n";
  o << (metres_per_unit > 0.0 ? "comment coordinates in metres (an estimated scale)\n"
                              : "comment coordinates in solve units\n");
  o << "element vertex " << mesh.vertices.size() << "\nproperty float x\nproperty float y\nproperty float z\n";
  o << "element face " << mesh.triangles.size() << "\nproperty list uchar int vertex_indices\nend_header\n";
  for (const Vec3& v : mesh.vertices) {
    o << v.x() * scale << ' ' << v.y() * scale << ' ' << v.z() * scale << '\n';
  }
  for (const auto& t : mesh.triangles) {
    o << "3 " << t[0] << ' ' << t[1] << ' ' << t[2] << '\n';
  }
  return ExportedFile{name, o.str()};
}

ExportedFile fused_cloud_ply(const FusedCloud& cloud, double metres_per_unit, const std::string& name) {
  const double scale = metres_per_unit > 0.0 ? metres_per_unit : 1.0;
  std::ostringstream o;
  o.precision(9);
  o << "ply\nformat ascii 1.0\n";
  o << "comment LibreCam rough scene from a depth pass: an estimate, not a measurement\n";
  if (metres_per_unit > 0.0) {
    o << "comment coordinates in metres, scaled by " << metres_per_unit << " metres per solve unit (also an estimate)\n";
  } else {
    o << "comment coordinates in solve units (the size is arbitrary until a scale is chosen)\n";
  }
  o << "comment voxel " << cloud.voxel * scale << ", support is the number of frames that saw the voxel\n";
  o << "element vertex " << cloud.points.size() << "\n";
  o << "property float x\nproperty float y\nproperty float z\nproperty int support\nend_header\n";
  for (const auto& p : cloud.points) {
    o << p.position.x() * scale << ' ' << p.position.y() * scale << ' ' << p.position.z() * scale << ' ' << p.support
      << '\n';
  }
  return ExportedFile{name, o.str()};
}

}  // namespace librecam
