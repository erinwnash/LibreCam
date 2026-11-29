// Untrackable sections: the frames left out of a solve, and the camera filled in across them.

#include "librecam/untrackable.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <vector>

using namespace librecam;

namespace {

// A camera on a smooth path: the centre moves along x and rises, the camera turns slowly about y.
Sophus::SE3d path_pose(int frame) {
  const double t = frame * 0.04;
  const Vec3 centre(t, 0.3 * std::sin(t), 0.1 * t * t);
  const Sophus::SO3d rotation = Sophus::SO3d::rotY(0.02 * frame) * Sophus::SO3d::rotX(0.01 * std::sin(0.1 * frame));
  return Sophus::SE3d(rotation, centre).inverse();
}

std::vector<FramePose> path(int first, int last) {
  std::vector<FramePose> out;
  for (int f = first; f <= last; ++f) {
    out.push_back(FramePose{f, path_pose(f)});
  }
  return out;
}

double centre_error(const FramePose& p) {
  return (p.camera_from_world.inverse().translation() - path_pose(p.frame).inverse().translation()).norm();
}

double angle_error(const FramePose& p) {
  return (p.camera_from_world.so3() * path_pose(p.frame).so3().inverse()).log().norm();
}

}  // namespace

TEST_CASE("untrackable: spans are sorted and joined", "[core][untrackable]") {
  const auto spans = normalised_spans({{30, 40}, {10, 12}, {13, 15}, {38, 45}, {50, 49}});
  REQUIRE(spans.size() == 2);
  CHECK(spans[0].first == 10);
  CHECK(spans[0].last == 15);
  CHECK(spans[1].first == 30);
  CHECK(spans[1].last == 45);
  CHECK(in_spans(spans, 14));
  CHECK_FALSE(in_spans(spans, 20));
}

TEST_CASE("untrackable: a solve sees no observation or pose inside a span, and they come back", "[core][untrackable]") {
  Project p;
  Track t;
  t.id = 7;
  for (int f = 1; f <= 20; ++f) {
    t.observations.push_back({f, Vec2(f, f), 0.0});
  }
  p.tracks.push_back(t);
  p.poses = path(1, 20);
  const std::vector<FrameSpan> spans = {{5, 9}, {15, 16}};
  Project cut = without_spans(p, spans);
  CHECK(cut.tracks[0].observations.size() == 13);
  CHECK(cut.poses.size() == 13);
  for (const auto& o : cut.tracks[0].observations) {
    CHECK_FALSE(in_spans(spans, o.frame));
  }
  restore_span_observations(cut, p, spans);
  CHECK(cut.tracks[0].observations.size() == 20);
  CHECK(cut.tracks[0].observations[6].frame == 7);  // back in frame order
}

TEST_CASE("untrackable: a camera between two solved sides follows their motion", "[core][untrackable]") {
  std::vector<FramePose> poses = path(1, 120);
  const std::vector<FrameSpan> spans = {{30, 45}, {80, 92}};  // two sections in one shot
  const auto filled = interpolate_span_poses(poses, spans);
  REQUIRE(filled.size() == 16 + 13);
  CHECK(filled.front() == 30);
  CHECK(filled.back() == 92);
  REQUIRE(poses.size() == 120);
  double worst_centre = 0.0;
  double worst_angle = 0.0;
  for (const FramePose& p : poses) {
    if (in_spans(spans, p.frame)) {
      worst_centre = std::max(worst_centre, centre_error(p));
      worst_angle = std::max(worst_angle, angle_error(p));
    }
  }
  // The path moves about 0.6 units and turns about 0.3 rad across a section: a smooth fill lands close.
  INFO("worst centre error " << worst_centre << ", worst angle error " << worst_angle);
  CHECK(worst_centre < 0.01);
  CHECK(worst_angle < 0.005);
}

TEST_CASE("untrackable: a straight, steady move is filled exactly", "[core][untrackable]") {
  std::vector<FramePose> poses;
  for (int f = 1; f <= 40; ++f) {
    poses.push_back(FramePose{f, Sophus::SE3d(Sophus::SO3d::rotZ(0.01 * f), Vec3(0.1 * f, 0.0, 0.0)).inverse()});
  }
  const std::vector<FramePose> truth = poses;
  CHECK(interpolate_span_poses(poses, {{12, 25}}).size() == 14);
  for (std::size_t i = 0; i < poses.size(); ++i) {
    CHECK((poses[i].camera_from_world.inverse().translation() - truth[i].camera_from_world.inverse().translation())
              .norm() < 1e-9);
    CHECK((poses[i].camera_from_world.so3() * truth[i].camera_from_world.so3().inverse()).log().norm() < 1e-9);
  }
}

TEST_CASE("untrackable: a section at the end of the shot continues the motion; nothing to go on gives nothing",
          "[core][untrackable]") {
  std::vector<FramePose> poses = path(1, 50);
  poses.erase(poses.begin() + 40, poses.end());  // frames 41-50 not solved
  const auto filled = interpolate_span_poses(poses, {{41, 50}});
  CHECK(filled.size() == 10);
  REQUIRE(poses.size() == 50);
  CHECK(centre_error(poses.back()) < 0.05);  // ten frames on at constant speed, on a gently curving path

  std::vector<FramePose> none;
  CHECK(interpolate_span_poses(none, {{1, 10}}).empty());
  CHECK(none.empty());
}
