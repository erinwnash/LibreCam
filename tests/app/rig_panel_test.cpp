#include "camera/rig_panel.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <string>
#include <vector>

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;
using nlohmann::json;

namespace {

RigPanelModel stereo() {
  RigPanelModel m;
  REQUIRE(m.add_camera("left").ok());
  REQUIRE(m.add_camera("right").ok());
  return m;
}

}  // namespace

TEST_CASE("rig_panel: cameras are added, the first is the reference", "[rig_panel]") {
  RigPanelModel m = stereo();
  REQUIRE(m.cameras().size() == 2);
  CHECK(m.reference() == 0);
  CHECK(m.cameras()[0].name == "left");
  CHECK_FALSE(m.add_camera("left").ok());  // names are unique
  CHECK_FALSE(m.add_camera("  ").ok());
  CHECK(m.index_of("right") == 1);
  CHECK(m.index_of("nope") == -1);
}

TEST_CASE("rig_panel: the reference can change and removal keeps the rig valid", "[rig_panel]") {
  RigPanelModel m = stereo();
  REQUIRE(m.add_camera("top").ok());
  REQUIRE(m.set_reference(1).ok());
  CHECK(m.reference() == 1);
  CHECK(m.cameras()[1].sync_offset == 0.0);  // the reference defines rig time
  CHECK_FALSE(m.set_reference(9).ok());

  REQUIRE(m.remove_camera(0).ok());  // a camera before the reference: the index moves with it
  CHECK(m.cameras().size() == 2);
  CHECK(m.cameras()[static_cast<std::size_t>(m.reference())].name == "right");
  REQUIRE(m.remove_camera(m.reference()).ok());  // removing the reference hands it on
  CHECK(m.reference() == 0);
  CHECK(m.remove_camera(0).ok() == false);  // the last camera stays
  CHECK_FALSE(m.remove_camera(5).ok());
}

TEST_CASE("rig_panel: cameras can share a lens or have their own", "[rig_panel]") {
  RigPanelModel m = stereo();
  CHECK(m.lens_group(0) != m.lens_group(1));  // own lens by default
  REQUIRE(m.share_lens(0, 1).ok());
  CHECK(m.lens_group(0) == m.lens_group(1));
  REQUIRE(m.add_camera("third").ok());
  CHECK(m.lens_group(2) != m.lens_group(0));
  REQUIRE(m.share_lens(2, 1).ok());
  CHECK(m.lens_group(2) == m.lens_group(0));
  REQUIRE(m.unshare_lens(1).ok());
  CHECK(m.lens_group(1) != m.lens_group(0));
  CHECK(m.lens_group(2) == m.lens_group(0));
  CHECK_FALSE(m.share_lens(0, 9).ok());
  CHECK_FALSE(m.share_lens(1, 1).ok());
}

TEST_CASE("rig_panel: the sync offset is set per camera, not on the reference", "[rig_panel]") {
  RigPanelModel m = stereo();
  REQUIRE(m.set_sync_offset(1, 0.35).ok());
  CHECK(m.cameras()[1].sync_offset == Approx(0.35));
  CHECK_FALSE(m.set_sync_offset(0, 0.5).ok());
  CHECK_FALSE(m.set_sync_offset(1, std::nan("")).ok());
  CHECK_FALSE(m.set_sync_offset(1, 1e9).ok());
  REQUIRE(m.set_solve_sync(1, true).ok());
  CHECK(m.cameras()[1].solve_sync);
  CHECK_FALSE(m.set_solve_sync(0, true).ok());
}

TEST_CASE("rig_panel: the relative pose is held or solved", "[rig_panel]") {
  RigPanelModel m = stereo();
  CHECK_FALSE(m.cameras()[1].fix_relative);
  Sophus::SE3d pose(Sophus::SO3d(), Vec3(-0.12, 0, 0));
  REQUIRE(m.set_relative_pose(1, pose, /*fixed=*/true).ok());
  CHECK(m.cameras()[1].fix_relative);
  CHECK(m.cameras()[1].camera_from_rig.translation().x() == Approx(-0.12));
  CHECK_FALSE(m.set_relative_pose(0, pose, true).ok());  // the reference is the origin
}

TEST_CASE("rig_panel: playback moves every camera together, allowing for sync", "[rig_panel]") {
  RigPanelModel m = stereo();
  REQUIRE(m.set_sync_offset(1, 2.0).ok());  // right's frame f is rig time f + 2
  m.set_rig_time(10);
  CHECK(m.frame_for(0) == 10);
  CHECK(m.frame_for(1) == 8);  // right shows its frame 8 at rig time 10
  m.step(1);
  CHECK(m.rig_time() == 11);
  CHECK(m.frame_for(1) == 9);
  m.step(-5);
  CHECK(m.frame_for(0) == 6);
  CHECK(m.frame_for(1) == 4);

  // A fractional offset shows the nearest frame.
  REQUIRE(m.set_sync_offset(1, 0.4).ok());
  m.set_rig_time(10);
  CHECK(m.frame_for(1) == 10);
  REQUIRE(m.set_sync_offset(1, 0.6).ok());
  CHECK(m.frame_for(1) == 9);
  CHECK(m.frame_for(7) == -1);  // no such camera
}

TEST_CASE("rig_panel: setting a camera's frame moves the rig", "[rig_panel]") {
  RigPanelModel m = stereo();
  REQUIRE(m.set_sync_offset(1, 3.0).ok());
  REQUIRE(m.seek_camera_frame(1, 20).ok());  // scrubbing the right view
  CHECK(m.rig_time() == 23);
  CHECK(m.frame_for(0) == 23);
  CHECK(m.frame_for(1) == 20);
  CHECK_FALSE(m.seek_camera_frame(9, 1).ok());
}

TEST_CASE("rig_panel: selecting a tracker selects the same point in the other cameras",
          "[rig_panel]") {
  RigPanelModel m = stereo();
  REQUIRE(m.link_trackers(0, 5, 1, 105).ok());
  REQUIRE(m.link_trackers(0, 6, 1, 106).ok());
  m.select_tracker(0, 5);
  CHECK(m.selected(0) == std::vector<int>{5});
  CHECK(m.selected(1) == std::vector<int>{105});
  m.select_tracker(1, 106, /*additive=*/true);
  CHECK(m.selected(0) == std::vector<int>{5, 6});
  CHECK(m.selected(1) == std::vector<int>{105, 106});
  m.select_tracker(1, 999);  // not linked: only that camera
  CHECK(m.selected(1) == std::vector<int>{999});
  CHECK(m.selected(0).empty());
  m.clear_selection();
  CHECK(m.selected(0).empty());
  CHECK(m.selected(1).empty());
}

TEST_CASE("rig_panel: tracker links are checked", "[rig_panel]") {
  RigPanelModel m = stereo();
  REQUIRE(m.link_trackers(0, 5, 1, 105).ok());
  CHECK_FALSE(m.link_trackers(0, 5, 1, 106).ok());  // 5 already pairs with 105
  CHECK_FALSE(m.link_trackers(0, 7, 0, 8).ok());    // same camera
  CHECK_FALSE(m.link_trackers(0, 7, 9, 8).ok());    // no such camera
  CHECK(m.linked_tracker(0, 5, 1) == 105);
  CHECK(m.linked_tracker(1, 105, 0) == 5);
  CHECK_FALSE(m.linked_tracker(0, 6, 1).has_value());
  REQUIRE(m.unlink_tracker(1, 105).ok());
  CHECK_FALSE(m.linked_tracker(0, 5, 1).has_value());
  CHECK_FALSE(m.unlink_tracker(1, 105).ok());
}

TEST_CASE("rig_panel: removing a camera drops its links", "[rig_panel]") {
  RigPanelModel m = stereo();
  REQUIRE(m.add_camera("top").ok());
  REQUIRE(m.link_trackers(0, 1, 1, 11).ok());
  REQUIRE(m.link_trackers(0, 1, 2, 21).ok());
  REQUIRE(m.remove_camera(1).ok());
  // "top" is camera 1 now and keeps its link to the left.
  CHECK(m.linked_tracker(0, 1, 1) == 21);
  m.select_tracker(0, 1);
  CHECK(m.selected(1) == std::vector<int>{21});
}

TEST_CASE("rig_panel: the side-by-side layout fills the width with equal tiles", "[rig_panel]") {
  RigPanelModel m = stereo();
  m.set_image_size(1920, 1080);
  const std::vector<RigTile> tiles = m.layout(1000.0, 400.0, 10.0);
  REQUIRE(tiles.size() == 2);
  CHECK(tiles[0].camera == 0);
  CHECK(tiles[0].x == Approx(0.0));
  CHECK(tiles[1].x == Approx(tiles[0].width + 10.0));
  CHECK(tiles[0].width == Approx(tiles[1].width));
  CHECK(tiles[0].width * 2 + 10.0 <= 1000.0 + 1e-9);
  CHECK(tiles[0].height <= 400.0 + 1e-9);
  CHECK(tiles[0].width / tiles[0].height == Approx(1920.0 / 1080.0));  // aspect kept

  // When the height is the limit the tiles are centred in the spare width.
  const std::vector<RigTile> tall = m.layout(2000.0, 200.0, 10.0);
  CHECK(tall[0].height == Approx(200.0));
  CHECK(tall[0].x > 0.0);
  CHECK(tall[0].x + 2 * tall[0].width + 10.0 + tall[0].x == Approx(2000.0));

  CHECK(m.layout(0.0, 400.0, 10.0).empty());
  CHECK(RigPanelModel().layout(100.0, 100.0, 0.0).empty());
}

TEST_CASE("rig_panel: the rig becomes a solver problem skeleton", "[rig_panel]") {
  RigPanelModel m = stereo();
  REQUIRE(m.add_camera("third").ok());
  REQUIRE(m.share_lens(1, 0).ok());
  REQUIRE(m.set_sync_offset(1, 0.5).ok());
  REQUIRE(m.set_solve_sync(1, true).ok());
  m.set_image_size(1280, 720);
  const RigProblem p = m.problem_skeleton(Intrinsics{.fx = 1000, .fy = 1000, .cx = 640, .cy = 360});
  REQUIRE(p.cameras.size() == 3);
  CHECK(p.cameras[1].sync_offset == 0.5);
  CHECK(p.cameras[1].solve_sync);
  CHECK(p.cameras[1].lens == p.cameras[0].lens);  // shared
  CHECK(p.cameras[2].lens != p.cameras[0].lens);  // own
  CHECK(p.lenses.size() == 2);                    // one per distinct group, no more
  CHECK(p.lenses[0].intrinsics.fx == 1000.0);
  CHECK(p.observations.empty());  // the tracks come from the project
}

TEST_CASE("rig_panel: the rig saves and loads", "[rig_panel]") {
  RigPanelModel m = stereo();
  REQUIRE(m.add_camera("top").ok());
  REQUIRE(m.share_lens(2, 0).ok());
  REQUIRE(m.set_sync_offset(1, 0.25).ok());
  REQUIRE(m.set_relative_pose(1, Sophus::SE3d(Sophus::SO3d(), Vec3(-0.12, 0, 0)), true).ok());
  REQUIRE(m.link_trackers(0, 5, 1, 105).ok());
  REQUIRE(m.set_reference(2).ok());
  m.set_image_size(1920, 1080);

  const json saved = m.to_json();
  const auto back = RigPanelModel::from_json(saved);
  REQUIRE(back.ok());
  CHECK(back.value().to_json() == saved);
  CHECK(back.value().reference() == 2);
  CHECK(back.value().lens_group(2) == back.value().lens_group(0));
  CHECK(back.value().linked_tracker(0, 5, 1) == 105);
  CHECK(back.value().cameras()[1].sync_offset == Approx(0.25));

  CHECK_FALSE(RigPanelModel::from_json(json::array()).ok());
  json bad = saved;
  bad["reference"] = 9;
  CHECK_FALSE(RigPanelModel::from_json(bad).ok());
  json dup = saved;
  dup["cameras"][1]["name"] = dup["cameras"][0]["name"];
  CHECK_FALSE(RigPanelModel::from_json(dup).ok());
}
