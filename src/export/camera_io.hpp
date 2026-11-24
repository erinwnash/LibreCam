#pragma once

// Helpers shared by the plain exporters. Private to the export library.

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cstdio>
#include <nlohmann/json.hpp>
#include <sophus/se3.hpp>
#include <string>
#include <vector>

#include "librecam/export/basic.hpp"

namespace librecam::camera_io {

struct Settings {
  bool cg = false;
  bool has_range = false;
  int first = 0;
  int last = 0;
};

/// `default_cg` is the convention used when the settings do not name one.
inline Result<Settings> parse_settings(const nlohmann::json& s, bool default_cg) {
  Settings out;
  out.cg = default_cg;
  if (!s.is_object() && !s.is_null()) {
    return Error{"The export settings must be an object."};
  }
  if (s.is_object() && s.contains("convention")) {
    const nlohmann::json& c = s["convention"];
    if (!c.is_string() || (c.get<std::string>() != "native" && c.get<std::string>() != "cg")) {
      return Error{R"(The convention must be "native" or "cg".)"};
    }
    out.cg = c.get<std::string>() == "cg";
  }
  if (s.is_object() && s.contains("frames")) {
    const nlohmann::json& f = s["frames"];
    if (!f.is_array() || f.size() != 2 || !f[0].is_number_integer() || !f[1].is_number_integer()) {
      return Error{"The frame range must be [first, last], two whole numbers."};
    }
    out.has_range = true;
    out.first = f[0].get<int>();
    out.last = f[1].get<int>();
    if (out.first > out.last) {
      return Error{"The frame range ends before it starts."};
    }
  }
  return out;
}

/// The solved poses in frame order, within the range.
inline Result<std::vector<FramePose>> selected_poses(const Project& project, const Settings& s) {
  if (project.poses.empty()) {
    return Error{"The project has no solved camera path to export."};
  }
  std::vector<FramePose> poses;
  std::ranges::copy_if(project.poses, std::back_inserter(poses), [&](const FramePose& p) {
    return !s.has_range || (p.frame >= s.first && p.frame <= s.last);
  });
  if (poses.empty()) {
    return Error{"No solved frame lies in the chosen frame range."};
  }
  std::ranges::sort(poses, {}, &FramePose::frame);
  return poses;
}

inline Eigen::Matrix3d flip_yz() {
  return Eigen::Vector3d(1.0, -1.0, -1.0).asDiagonal();
}

/// Camera orientation in the world (camera-to-world), in the chosen convention.
inline Eigen::Matrix3d orientation(const Sophus::SE3d& camera_from_world, bool cg) {
  const Eigen::Matrix3d r = camera_from_world.inverse().rotationMatrix();
  return cg ? Eigen::Matrix3d(r * flip_yz()) : r;
}

inline Eigen::Vector3d position(const Sophus::SE3d& camera_from_world) {
  return camera_from_world.inverse().translation();
}

inline Sophus::SE3d from_orientation(const Eigen::Matrix3d& r, const Eigen::Vector3d& position,
                                     bool cg) {
  const Eigen::Matrix3d native = cg ? Eigen::Matrix3d(r * flip_yz()) : r;
  return Sophus::SE3d(librecam::rotation_from_matrix(native), position).inverse();
}

inline std::string num(double v) {
  std::array<char, 40> buf{};
  std::snprintf(buf.data(), buf.size(), "%.12g", v);
  return buf.data();
}

}  // namespace librecam::camera_io
