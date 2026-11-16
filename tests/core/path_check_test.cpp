// Tests for librecam/path_check.hpp, which src/core/pipeline.cpp uses to find wrong frames after a
// solve. Registered in tests/CMakeLists.txt.
#include <catch2/catch_test_macros.hpp>

#include "librecam/path_check.hpp"

namespace {

using librecam::FramePose;
using librecam::Project;

// A camera moving along x and turning slowly: a smooth path of `n` frames, frame numbers from 1.
Project smooth_path(int n) {
  Project p;
  for (int i = 0; i < n; ++i) {
    FramePose pose;
    pose.frame = i + 1;
    const Sophus::SO3d rotation = Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.002 * i, 0.0));
    const Eigen::Vector3d centre(0.05 * i, 0.001 * i, 0.0);
    pose.camera_from_world = Sophus::SE3d(rotation, -(rotation * centre));
    p.poses.push_back(pose);
  }
  return p;
}

void set_centre(Project& p, int frame, const Eigen::Vector3d& centre) {
  for (FramePose& pose : p.poses) {
    if (pose.frame == frame) {
      const Sophus::SO3d r = pose.camera_from_world.so3();
      pose.camera_from_world = Sophus::SE3d(r, -(r * centre));
    }
  }
}

void turn(Project& p, int frame, const Eigen::Vector3d& extra_rotation) {
  for (FramePose& pose : p.poses) {
    if (pose.frame == frame) {
      pose.camera_from_world = Sophus::SE3d(Sophus::SO3d::exp(extra_rotation) * pose.camera_from_world.so3(),
                                            pose.camera_from_world.translation());
    }
  }
}

}  // namespace

TEST_CASE("path check: a smooth path has no faults", "[core][path_check]") {
  CHECK_FALSE(librecam::check_camera_path(smooth_path(60)).any());
  CHECK_FALSE(librecam::check_camera_path(smooth_path(3)).any());  // too short to judge
}

TEST_CASE("path check: a frame whose camera is off the path is a bump", "[core][path_check]") {
  Project p = smooth_path(60);
  set_centre(p, 30, Eigen::Vector3d(0.05 * 29 + 0.6, 0.5, 0.2));
  const librecam::PathFaults faults = librecam::check_camera_path(p);
  REQUIRE(faults.bumps.size() == 1);
  CHECK(faults.bumps.front() == 30);
  CHECK(faults.flips.empty());
}

TEST_CASE("path check: a rotation no camera makes in a frame is a flip, however it is reached",
          "[core][path_check]") {
  Project p = smooth_path(60);
  turn(p, 20, Eigen::Vector3d(0.0, 3.0, 0.0));  // about 172 degrees about the vertical axis, one frame
  const librecam::PathFaults faults = librecam::check_camera_path(p);
  REQUIRE(faults.flips.size() == 1);
  CHECK(faults.flips.front() == 20);

  // A run of flipped frames: the shorter stretch is the faulty one.
  Project q = smooth_path(60);
  for (int f = 41; f <= 46; ++f) {
    turn(q, f, Eigen::Vector3d(3.0, 0.0, 0.0));
  }
  const librecam::PathFaults run = librecam::check_camera_path(q);
  CHECK(run.flips.size() == 6);
  CHECK(run.flips.front() == 41);
}

TEST_CASE("path check: a turn of a whole circle is the same rotation, not a flip", "[core][path_check]") {
  // 1 degree and 361 degrees are one rotation: the path does not jump (the wrapped angle does).
  Project p = smooth_path(40);
  turn(p, 10, Eigen::Vector3d(0.0, 6.283185307179586, 0.0));
  CHECK_FALSE(librecam::check_camera_path(p).any());
}
