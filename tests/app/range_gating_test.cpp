#include "tracking/range_gating.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "librecam/bad_tracks.hpp"
#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/solver.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "viewer/overlay.hpp"

using Catch::Matchers::WithinAbs;
using namespace librecam;  // NOLINT(google-build-using-namespace)

namespace {

constexpr int kStartFrame = 1;
constexpr int kEndFrame = 20;

Tracker make_test_tracker(int id, int start_frame = kStartFrame, int end_frame = kEndFrame) {
  Tracker t;
  t.id = id;
  t.name = "Track_" + std::to_string(id);
  t.set_start(start_frame, Vec2(100.0, 50.0));
  t.set_key(10, Vec2(110.0, 55.0));
  t.set_end(end_frame, Vec2(120.0, 60.0));
  for (int f = start_frame; f < end_frame; ++f) {
    if (f != start_frame && f != 10) {
      REQUIRE(t.set_tracked(f, Vec2(100.0 + f, 50.0 + 0.5 * f)));
    }
  }
  return t;
}

Project make_solved_project(const std::vector<int>& bad_frames_track1,
                            bool include_bad_track = false) {
  Project project;
  project.camera.image_width = 640;
  project.camera.image_height = 480;
  project.camera.fx = 500.0;
  project.camera.fy = 500.0;
  project.camera.cx = 320.0;
  project.camera.cy = 240.0;

  const std::set<int> marked1(bad_frames_track1.begin(), bad_frames_track1.end());

  // Track 1
  const Vec3 point1(300.0, 200.0, 5.0);
  const double predX1 = 500.0 * 300.0 / 5.0 + 320.0;
  const double predY1 = 500.0 * 200.0 / 5.0 + 240.0;

  std::vector<Observation> obs1;
  for (int f = kStartFrame; f <= kEndFrame; ++f) {
    if (project.poses.size() < static_cast<std::size_t>(kEndFrame)) {
      project.poses.push_back(FramePose{.frame = f, .camera_from_world = Sophus::SE3d()});
    }
    const double xOff = marked1.count(f) ? 35.0 : 0.0;  // 35 px offset for bad frames
    obs1.push_back(Observation{.frame = f, .uv = Vec2(predX1 + xOff, predY1)});
  }

  project.points.push_back(PointEntry{.track_id = 1, .position = point1});
  project.tracks.push_back(Track{.id = 1, .observations = std::move(obs1)});
  project.trackers.push_back(make_test_tracker(1));

  // Track 2: clean track with zero residual everywhere
  const Vec3 point2(-200.0, 150.0, 4.0);
  const double predX2 = 500.0 * -200.0 / 4.0 + 320.0;
  const double predY2 = 500.0 * 150.0 / 4.0 + 240.0;
  std::vector<Observation> obs2;
  for (int f = kStartFrame; f <= kEndFrame; ++f) {
    obs2.push_back(Observation{.frame = f, .uv = Vec2(predX2, predY2)});
  }
  project.points.push_back(PointEntry{.track_id = 2, .position = point2});
  project.tracks.push_back(Track{.id = 2, .observations = std::move(obs2)});
  project.trackers.push_back(make_test_tracker(2));

  if (include_bad_track) {
    // Track 3: completely bad track with huge residuals everywhere
    const Vec3 point3(100.0, 100.0, 5.0);
    std::vector<Observation> obs3;
    for (int f = kStartFrame; f <= kEndFrame; ++f) {
      obs3.push_back(Observation{.frame = f, .uv = Vec2(500.0, 500.0)});
    }
    project.points.push_back(PointEntry{.track_id = 3, .position = point3});
    project.tracks.push_back(Track{.id = 3, .observations = std::move(obs3)});
    project.trackers.push_back(make_test_tracker(3));
  }

  return project;
}

LibreCam::OverlayContext make_test_context() {
  LibreCam::OverlayContext ctx;
  ctx.imageWidth = 640;
  ctx.imageHeight = 480;
  ctx.frame = 10;
  ctx.zoom = 1.0;
  return ctx;
}

}  // namespace

TEST_CASE("range_gating: error curve computation per tracker", "[range_gating]") {
  const Project project = make_solved_project({5, 6, 7, 8});

  // Track 1 has errors on frames 5, 6, 7, 8
  const ErrorCurve curve1 = compute_error_curve(project, 1, 3.0);
  REQUIRE(curve1.track_id == 1);
  REQUIRE_FALSE(curve1.empty());
  CHECK(curve1.size() == 20);

  CHECK(curve1.max_error_px > 30.0);
  CHECK(curve1.rms_error_px > 5.0);

  CHECK(curve1.is_frame_flagged(5));
  CHECK(curve1.is_frame_flagged(6));
  CHECK(curve1.is_frame_flagged(7));
  CHECK(curve1.is_frame_flagged(8));
  CHECK_FALSE(curve1.is_frame_flagged(2));
  CHECK_FALSE(curve1.is_frame_flagged(15));

  // Track 2 is clean
  const ErrorCurve curve2 = compute_error_curve(project, 2, 3.0);
  CHECK(curve2.max_error_px == 0.0);
  CHECK(curve2.rms_error_px == 0.0);
  CHECK_FALSE(curve2.is_frame_flagged(5));

  // Compute all curves
  const auto all_curves = compute_all_error_curves(project, 3.0);
  CHECK(all_curves.size() == 2);
}

TEST_CASE("range_gating: proposals from 05Q as suggestions (accept, edit, ignore)",
          "[range_gating]") {
  Project project = make_solved_project({10, 11, 12});
  EditStack edit_stack;
  SelectionModel selection;
  RangeGatingManager manager(project, &edit_stack, &selection);

  manager.refresh_proposals();
  const auto& proposals = manager.proposals();
  REQUIRE(proposals.size() == 1);

  const auto& prop = proposals[0];
  CHECK(prop.track_id == 1);
  CHECK(prop.original_range.first == 10);
  CHECK(prop.original_range.last == 12);
  CHECK(prop.active_range.first == 10);
  CHECK(prop.active_range.last == 12);
  CHECK(prop.state == ProposalState::kSuggested);
  CHECK(prop.max_error_px > 30.0);

  // Proposal has not modified tracker yet (pure suggestion)
  Tracker* t1 = &project.trackers[0];
  CHECK(t1->usable(10));
  CHECK(t1->usable(11));
  CHECK(t1->usable(12));

  SECTION("User accepts proposal -> gates the tracker, undoable") {
    REQUIRE(manager.accept_proposal(prop.id));
    CHECK(manager.find_proposal(prop.id)->state == ProposalState::kAccepted);

    // Tracker is now gated over 10..12
    CHECK_FALSE(t1->usable(10));
    CHECK_FALSE(t1->usable(11));
    CHECK_FALSE(t1->usable(12));
    CHECK(t1->usable(9));
    CHECK(t1->usable(13));

    // Undo restores the tracker state
    REQUIRE(edit_stack.can_undo());
    REQUIRE(edit_stack.undo(project));
    t1 = &project.trackers[0];
    CHECK(t1->usable(10));
    CHECK(t1->usable(11));
    CHECK(t1->usable(12));

    // Redo disables it again
    REQUIRE(edit_stack.can_redo());
    REQUIRE(edit_stack.redo(project));
    t1 = &project.trackers[0];
    CHECK_FALSE(t1->usable(11));
  }

  SECTION("User edits proposal range, then accepts") {
    // Edit range from [10..12] to [8..14]
    REQUIRE(manager.edit_proposal(prop.id, FrameRange{.first = 8, .last = 14}));
    CHECK(manager.find_proposal(prop.id)->state == ProposalState::kEdited);
    CHECK(manager.find_proposal(prop.id)->active_range.first == 8);
    CHECK(manager.find_proposal(prop.id)->active_range.last == 14);

    // Accept edited proposal
    REQUIRE(manager.accept_proposal(prop.id));
    CHECK_FALSE(t1->usable(8));
    CHECK_FALSE(t1->usable(14));
    CHECK(t1->usable(7));
    CHECK(t1->usable(15));
  }

  SECTION("User drags gate handles") {
    // Drag start handle to frame 9
    REQUIRE(manager.drag_gate_handle(prop.id, GateHandleKind::kStart, 9));
    CHECK(manager.find_proposal(prop.id)->active_range.first == 9);
    CHECK(manager.find_proposal(prop.id)->state == ProposalState::kEdited);

    // Drag end handle to frame 15
    REQUIRE(manager.drag_gate_handle(prop.id, GateHandleKind::kEnd, 15));
    CHECK(manager.find_proposal(prop.id)->active_range.last == 15);
    CHECK(manager.find_proposal(prop.id)->active_range.first == 9);
  }

  SECTION("User ignores proposal -> tracker is untouched") {
    REQUIRE(manager.ignore_proposal(prop.id));
    CHECK(manager.find_proposal(prop.id)->state == ProposalState::kIgnored);

    // accept_all skips ignored proposals
    CHECK(manager.accept_all_proposals() == 0);
    CHECK(t1->usable(10));
    CHECK(t1->usable(11));
    CHECK(t1->usable(12));
  }

  SECTION("User resets proposal back to original suggestion") {
    REQUIRE(manager.drag_gate_handle(prop.id, GateHandleKind::kStart, 5));
    CHECK(manager.find_proposal(prop.id)->state == ProposalState::kEdited);
    REQUIRE(manager.reset_proposal(prop.id));
    CHECK(manager.find_proposal(prop.id)->active_range.first == 10);
    CHECK(manager.find_proposal(prop.id)->state == ProposalState::kSuggested);
  }
}

TEST_CASE("range_gating: manual overrides are visible and always win over proposals",
          "[range_gating]") {
  Project project = make_solved_project({10, 11, 12, 13, 14});
  EditStack edit_stack;
  SelectionModel selection;
  RangeGatingManager manager(project, &edit_stack, &selection);

  // Human operator marks frames [10..12] as force-enabled: must stay usable
  REQUIRE(manager.force_enable_range(1, FrameRange{.first = 10, .last = 12}));
  CHECK(manager.is_forced_enabled(1, 10));
  CHECK(manager.is_forced_enabled(1, 11));
  CHECK(manager.is_forced_enabled(1, 12));
  CHECK_FALSE(manager.is_forced_enabled(1, 13));

  // Overrides are visible and queryable
  const auto overrides = manager.manual_overrides(1);
  REQUIRE(overrides.size() == 1);
  CHECK(overrides[0].kind == OverrideKind::kForcedEnable);
  CHECK(std::string(overrides[0].token) == "tracked");
  CHECK(overrides[0].range.first == 10);
  CHECK(overrides[0].range.last == 12);

  // Generate proposals from 05Q (which flags 10..14)
  manager.refresh_proposals();
  const auto& proposals = manager.proposals();
  REQUIRE(proposals.size() == 1);
  CHECK(proposals[0].has_manual_override);

  // Apply proposal: frames [10..12] must NOT be disabled because manual override wins!
  REQUIRE(manager.accept_proposal(proposals[0].id));

  Tracker* t1 = &project.trackers[0];
  CHECK(t1->usable(10));
  CHECK(t1->usable(11));
  CHECK(t1->usable(12));
  // Only the un-overridden frames [13..14] are disabled
  CHECK_FALSE(t1->usable(13));
  CHECK_FALSE(t1->usable(14));

  // Re-proposals and accept_all still never override the manual decision
  manager.refresh_proposals();
  manager.accept_all_proposals();
  CHECK(t1->usable(10));
  CHECK(t1->usable(11));
  CHECK(t1->usable(12));

  // Clearing overrides allows normal gating
  REQUIRE(manager.clear_manual_overrides(1));
  CHECK_FALSE(manager.is_forced_enabled(1, 11));
  CHECK(manager.manual_overrides(1).empty());
}

TEST_CASE("range_gating: clear all bad tracks is distinct, confirmed, and undoable",
          "[range_gating]") {
  Project project = make_solved_project({5, 6, 7}, /*include_bad_track=*/true);
  REQUIRE(project.trackers.size() == 3);
  REQUIRE(project.tracks.size() == 3);
  REQUIRE(project.points.size() == 3);

  EditStack edit_stack;
  SelectionModel selection;
  selection.select_track(3);
  RangeGatingManager manager(project, &edit_stack, &selection);

  // Track 3 has huge error residuals across all frames, making it bad
  const ClearConfirmation conf = manager.prepare_clear_bad_tracks(3.0);
  CHECK_FALSE(conf.confirmed);
  REQUIRE(conf.doomed_count == 1);
  REQUIRE(conf.doomed_track_ids.size() == 1);
  CHECK(conf.doomed_track_ids[0] == 3);
  CHECK(conf.message.find("Clear 1 bad track") != std::string::npos);

  // Calling without confirmation is rejected: nothing is removed!
  const auto unconfirmed = manager.execute_clear_bad_tracks(/*confirmed=*/false, 3.0);
  CHECK_FALSE(unconfirmed.ok());
  CHECK(project.trackers.size() == 3);
  CHECK(project.tracks.size() == 3);
  CHECK(project.points.size() == 3);

  // Calling with confirmation removes only the bad track
  const auto confirmed = manager.execute_clear_bad_tracks(/*confirmed=*/true, 3.0);
  REQUIRE(confirmed.ok());
  CHECK(confirmed.value() == 1);
  REQUIRE(project.trackers.size() == 2);
  REQUIRE(project.tracks.size() == 2);
  REQUIRE(project.points.size() == 2);
  CHECK(project.trackers[0].id == 1);
  CHECK(project.trackers[1].id == 2);
  CHECK(selection.selected_track() != std::optional<int>{3});

  // Action is undoable: undo completely restores the track at its exact place
  REQUIRE(edit_stack.can_undo());
  REQUIRE(edit_stack.undo(project));
  REQUIRE(project.trackers.size() == 3);
  REQUIRE(project.tracks.size() == 3);
  REQUIRE(project.points.size() == 3);
  CHECK(project.trackers[2].id == 3);
  CHECK(project.tracks[2].id == 3);
  CHECK(project.points[2].track_id == 3);
  CHECK(selection.selected_track() == std::optional<int>{3});

  // Invariant check: nothing is removed on solve, autotrack, or load
  const std::string serialized = serialize_project(project);
  const auto reloaded = parse_project(serialized);
  REQUIRE(reloaded.ok());
  CHECK(reloaded.value().trackers.size() == 3);
}

TEST_CASE("range_gating: overlay drawing, handles, and hit testing", "[range_gating]") {
  Project project = make_solved_project({10, 11, 12});
  RangeGatingManager manager(project);
  manager.refresh_proposals();
  manager.force_enable_range(1, FrameRange{.first = 5, .last = 7});

  RangeGatingOverlay overlay(manager);
  overlay.set_selected_track(1);
  overlay.set_viewport_rect(50.0, 30.0, 500.0, 100.0);

  // 1. Drawing
  std::vector<LibreCam::DrawCommand> draw_cmds;
  overlay.draw(make_test_context(), draw_cmds);
  REQUIRE(!draw_cmds.empty());

  bool found_threshold = false;
  bool found_proposal = false;
  bool found_override = false;
  for (const auto& cmd : draw_cmds) {
    if (cmd.kind == LibreCam::DrawKind::kLabel) {
      if (cmd.text.find("Threshold") != std::string::npos) found_threshold = true;
      if (cmd.text.find("Proposal #1") != std::string::npos) found_proposal = true;
      if (cmd.text.find("OVERRIDE: Force Enabled") != std::string::npos) found_override = true;
    }
  }
  CHECK(found_threshold);
  CHECK(found_proposal);
  CHECK(found_override);

  // 2. Handles
  const auto handles = overlay.handlesOf("proposal_1");
  REQUIRE(handles.size() == 2);
  CHECK(handles[0].id == "handle_start_1");
  CHECK(handles[1].id == "handle_end_1");
  CHECK(handles[0].position.x < handles[1].position.x);

  // 3. Drag handle through overlay: move start handle earlier so start and end do not overlap
  const double new_x = handles[0].position.x - 30.0;
  REQUIRE(overlay.dragHandle("proposal_1", "handle_start_1",
                             LibreCam::Point2{new_x, handles[0].position.y}));
  CHECK(manager.find_proposal(1)->state == ProposalState::kEdited);

  // 4. Hit testing
  const auto hit_handle = overlay.hitTest(handles[1].position, 5.0, make_test_context());
  REQUIRE(hit_handle.has_value());
  if (hit_handle.has_value()) {
    CHECK(hit_handle->handleId == "handle_end_1");
    CHECK(hit_handle->itemId == "proposal_1");
  }
}

TEST_CASE("range_gating: every action is scriptable from Python via JSON", "[range_gating]") {
  Project project = make_solved_project({10, 11, 12, 13}, /*include_bad_track=*/true);
  EditStack edit_stack;
  SelectionModel selection;
  RangeGatingManager manager(project, &edit_stack, &selection);
  manager.refresh_proposals();

  // 1. Inspect error curves as JSON
  const std::string curves_json = manager.get_error_curves_json();
  const auto parsed_curves = nlohmann::json::parse(curves_json);
  REQUIRE(parsed_curves.is_array());
  CHECK(parsed_curves.size() == project.trackers.size());

  // 2. Inspect proposals as JSON
  const std::string proposals_json = manager.list_proposals_json();
  const auto parsed_proposals = nlohmann::json::parse(proposals_json);
  REQUIRE(parsed_proposals.is_array());
  REQUIRE(!parsed_proposals.empty());
  const int pid = parsed_proposals[0]["id"].get<int>();

  // 3. Drag handle / edit proposal via JSON
  const std::string drag_spec =
      nlohmann::json{
          {"proposal_id", pid},
          {"handle", "start"},
          {"frame", 8},
      }
          .dump();
  CHECK(manager.drag_gate_handle_json(drag_spec));
  CHECK(manager.find_proposal(pid)->active_range.first == 8);

  const std::string edit_spec =
      nlohmann::json{
          {"proposal_id", pid},
          {"first", 9},
          {"last", 15},
      }
          .dump();
  CHECK(manager.edit_proposal_json(edit_spec));
  CHECK(manager.find_proposal(pid)->active_range.first == 9);
  CHECK(manager.find_proposal(pid)->active_range.last == 15);

  // 4. Manual overrides via JSON
  const std::string override_spec =
      nlohmann::json{
          {"track_id", 1},
          {"first", 9},
          {"last", 10},
          {"force_enable", true},
      }
          .dump();
  CHECK(manager.set_manual_override_json(override_spec));
  CHECK(manager.is_forced_enabled(1, 9));

  const std::string overrides_json = manager.get_manual_overrides_json();
  const auto parsed_overrides = nlohmann::json::parse(overrides_json);
  REQUIRE(parsed_overrides.is_array());
  CHECK(parsed_overrides.size() == 1);

  // 5. Accept proposal via JSON (respecting manual override)
  const std::string accept_spec = nlohmann::json{{"proposal_id", pid}}.dump();
  CHECK(manager.accept_proposal_json(accept_spec));
  CHECK(manager.find_proposal(pid)->state == ProposalState::kAccepted);
  // Manual override [9..10] wins and stays usable!
  CHECK(project.trackers[0].usable(9));
  CHECK_FALSE(project.trackers[0].usable(11));

  // 6. Clear bad tracks via JSON
  const std::string prep_clear_json = manager.prepare_clear_bad_tracks_json();
  const auto parsed_prep = nlohmann::json::parse(prep_clear_json);
  CHECK(parsed_prep["doomed_count"].get<int>() == 1);
  CHECK_FALSE(parsed_prep["confirmed"].get<bool>());

  // Reject unconfirmed
  CHECK_FALSE(manager.clear_bad_tracks_json(R"({"confirm": false})"));
  CHECK(project.trackers.size() == 3);

  // Execute confirmed
  CHECK(manager.clear_bad_tracks_json(R"({"confirm": true})"));
  CHECK(project.trackers.size() == 2);

  // 7. Generic script action dispatcher
  const std::string script_res =
      manager.execute_script_action("clear_manual_overrides", R"({"track_id": 1})");
  const auto parsed_res = nlohmann::json::parse(script_res);
  CHECK(parsed_res["success"].get<bool>());
  CHECK_FALSE(manager.is_forced_enabled(1, 9));
}

TEST_CASE("range_gating: command dispatcher execution and discovery", "[range_gating]") {
  Project project = make_solved_project({5, 6}, /*include_bad_track=*/true);
  RangeGatingManager manager(project);
  manager.refresh_proposals();

  CHECK(manager.has_command("track.clear_bad_tracks"));
  CHECK(manager.has_command("track.gate.accept_all"));
  CHECK(manager.has_command("track.gate.ignore_all"));
  CHECK(manager.has_command("track.gate.refresh"));
  CHECK_FALSE(manager.has_command("track.nonexistent"));

  const auto supported = manager.supported_commands();
  CHECK(supported.size() == 4);

  // Execute track.gate.ignore_all
  CHECK(manager.execute_command("track.gate.ignore_all"));
  CHECK(manager.proposals()[0].state == ProposalState::kIgnored);

  // Execute track.gate.refresh
  CHECK(manager.execute_command("track.gate.refresh"));
  CHECK(manager.proposals()[0].state == ProposalState::kSuggested);

  // Execute track.gate.accept_all
  CHECK(manager.execute_command("track.gate.accept_all"));
  CHECK(manager.proposals()[0].state == ProposalState::kAccepted);

  // Execute track.clear_bad_tracks
  CHECK(manager.execute_command("track.clear_bad_tracks"));
  CHECK(project.trackers.size() == 2);
}
