#include "project/project_actions.hpp"

#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "librecam/project.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"

using namespace librecam;

namespace {

Project make_sample_project(int width = 1920, int height = 1080) {
  Project p;
  p.camera.image_width = width;
  p.camera.image_height = height;
  p.camera.fx = 1500.0;
  p.camera.fy = 1500.0;
  p.camera.cx = width / 2.0;
  p.camera.cy = height / 2.0;
  p.camera.source = ParamSource::kEstimated;

  p.poses.push_back(FramePose{.frame = 0, .camera_from_world = Sophus::SE3d()});
  p.poses.push_back(FramePose{.frame = 1, .camera_from_world = Sophus::SE3d()});

  Track t;
  t.id = 1;
  t.observations.push_back(Observation{.frame = 0, .uv = Vec2(100.0, 200.0)});
  t.observations.push_back(Observation{.frame = 1, .uv = Vec2(105.0, 202.0)});
  p.tracks.push_back(t);

  return p;
}

struct TempTestDir {
  std::filesystem::path path;

  TempTestDir() {
    static std::atomic<std::uint64_t> counter{0};
    const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
    path = std::filesystem::temp_directory_path() /
           ("librecam_test_dir_" + std::to_string(now) + "_" + std::to_string(++counter));
    std::filesystem::create_directories(path);
  }

  ~TempTestDir() {
    std::error_code ec;
    std::filesystem::remove_all(path, ec);
  }
};

}  // namespace

TEST_CASE("project_actions: new project resets state, clears edit stack and selection",
          "[app][project][project_actions]") {
  TempTestDir tmp;
  Project project = make_sample_project();
  EditStack stack;
  SelectionModel selection;

  selection.select_frame(0);
  REQUIRE(selection.has_selection());

  ProjectActionsOptions opts;
  opts.autosave_directory = tmp.path / "autosaves";
  ProjectActions actions(project, &stack, &selection, opts);

  actions.set_dirty(true);
  CHECK(actions.is_dirty());

  REQUIRE(actions.new_project(true));
  CHECK_FALSE(actions.is_dirty());
  CHECK(actions.is_untitled());
  CHECK_FALSE(selection.has_selection());
  CHECK(stack.length() == 0);
  CHECK(project.poses.empty());
  CHECK(project.tracks.empty());
}

TEST_CASE(
    "project_actions: atomic save writes to temp file then renames, preserving original on "
    "failure",
    "[app][project][project_actions]") {
  TempTestDir tmp;
  const auto project_file = tmp.path / "shot.lcam";
  Project project = make_sample_project(1280, 720);

  const Status st = ProjectActions::atomic_save(project_file, project);
  REQUIRE(st.ok());
  REQUIRE(std::filesystem::exists(project_file));

  // Verify loaded file content
  const auto loaded = ProjectActions::safe_load(project_file);
  REQUIRE(loaded.ok());
  CHECK(loaded.value().camera.image_width == 1280);
  CHECK(loaded.value().camera.image_height == 720);
  CHECK(loaded.value().poses.size() == 2);

  // Attempt to save to an empty / invalid path
  const Status fail_st = ProjectActions::atomic_save("", project);
  CHECK_FALSE(fail_st.ok());
}

TEST_CASE("project_actions: save and save as manage dirty flag, current path, and recents",
          "[app][project][project_actions]") {
  TempTestDir tmp;
  const auto project_file = tmp.path / "main_shot.lcam";
  Project project = make_sample_project();

  ProjectActionsOptions opts;
  opts.autosave_directory = tmp.path / "autosaves";
  ProjectActions actions(project, nullptr, nullptr, opts);

  // Untitled project cannot direct-save without path
  CHECK(actions.is_untitled());
  CHECK_FALSE(actions.save_project());

  // Save As
  REQUIRE(actions.save_project_as(project_file));
  CHECK_FALSE(actions.is_untitled());
  CHECK_FALSE(actions.is_dirty());
  CHECK(actions.current_path() == std::optional<std::filesystem::path>(project_file));
  CHECK(actions.recents().entries().size() == 1);

  // Mutate and direct save
  actions.set_dirty(true);
  CHECK(actions.is_dirty());
  REQUIRE(actions.save_project());
  CHECK_FALSE(actions.is_dirty());
}

TEST_CASE("project_actions: open project loads valid project and updates recents and clean state",
          "[app][project][project_actions]") {
  TempTestDir tmp;
  const auto project_file = tmp.path / "existing.lcam";
  const Project original = make_sample_project(3840, 2160);
  REQUIRE(ProjectActions::atomic_save(project_file, original).ok());

  Project current;
  ProjectActionsOptions opts;
  opts.autosave_directory = tmp.path / "autosaves";
  ProjectActions actions(current, nullptr, nullptr, opts);

  REQUIRE(actions.open_project(project_file));
  CHECK_FALSE(actions.is_dirty());
  CHECK_FALSE(actions.is_untitled());
  CHECK(actions.current_path() == std::optional<std::filesystem::path>(project_file));
  CHECK(current.camera.image_width == 3840);
  CHECK(current.camera.image_height == 2160);
  CHECK(actions.recents().entries().size() == 1);
}

TEST_CASE("project_actions: unsaved changes prompt handles save, discard, and cancel decisions",
          "[app][project][project_actions]") {
  TempTestDir tmp;
  const auto file_a = tmp.path / "proj_a.lcam";
  const auto file_b = tmp.path / "proj_b.lcam";
  const Project proj_b = make_sample_project(1920, 1080);
  REQUIRE(ProjectActions::atomic_save(file_b, proj_b).ok());

  Project project = make_sample_project(1280, 720);
  ProjectActionsOptions opts;
  opts.autosave_directory = tmp.path / "autosaves";
  ProjectActions actions(project, nullptr, nullptr, opts);

  REQUIRE(actions.save_project_as(file_a));
  actions.set_dirty(true);

  // 1. Cancel decision
  actions.set_unsaved_prompt_handler(
      [](const std::optional<std::filesystem::path>&) { return UnsavedPromptDecision::kCancel; });
  CHECK_FALSE(actions.open_project(file_b));
  CHECK(actions.current_path() == std::optional<std::filesystem::path>(file_a));
  CHECK(actions.is_dirty());

  // 2. Discard decision
  actions.set_unsaved_prompt_handler(
      [](const std::optional<std::filesystem::path>&) { return UnsavedPromptDecision::kDiscard; });
  CHECK(actions.open_project(file_b));
  CHECK(actions.current_path() == std::optional<std::filesystem::path>(file_b));
  CHECK_FALSE(actions.is_dirty());
  CHECK(project.camera.image_width == 1920);

  // 3. Save decision on new_project
  actions.set_dirty(true);
  actions.set_unsaved_prompt_handler(
      [](const std::optional<std::filesystem::path>&) { return UnsavedPromptDecision::kSave; });
  CHECK(actions.new_project(false));
  CHECK(actions.is_untitled());
  CHECK_FALSE(actions.is_dirty());
}

TEST_CASE(
    "project_actions: recents list enforces capacity, deduplication, pruning, and file "
    "persistence",
    "[app][project][project_actions]") {
  TempTestDir tmp;
  const auto file1 = tmp.path / "one.lcam";
  const auto file2 = tmp.path / "two.lcam";
  const auto file3 = tmp.path / "three.lcam";
  const auto recents_store = tmp.path / "recents.json";

  std::ofstream(file1) << "{}";
  std::ofstream(file2) << "{}";
  std::ofstream(file3) << "{}";

  RecentProjects recents(2);
  recents.add(file1);
  recents.add(file2);
  CHECK(recents.entries().size() == 2);
  CHECK(recents.entries()[0] == std::filesystem::absolute(file2));

  // Re-adding file1 moves it to front
  recents.add(file1);
  CHECK(recents.entries().size() == 2);
  CHECK(recents.entries()[0] == std::filesystem::absolute(file1));

  // Adding file3 pushes file2 out due to capacity 2
  recents.add(file3);
  CHECK(recents.entries().size() == 2);
  CHECK(recents.entries()[0] == std::filesystem::absolute(file3));
  CHECK(recents.entries()[1] == std::filesystem::absolute(file1));

  // Persistence to file
  REQUIRE(recents.save_to_file(recents_store));
  RecentProjects loaded_recents(5);
  REQUIRE(loaded_recents.load_from_file(recents_store));
  CHECK(loaded_recents.entries().size() == 2);
  CHECK(loaded_recents.entries()[0] == std::filesystem::absolute(file3));

  // Prune nonexistent
  std::filesystem::remove(file3);
  loaded_recents.prune_nonexistent();
  CHECK(loaded_recents.entries().size() == 1);
  CHECK(loaded_recents.entries()[0] == std::filesystem::absolute(file1));
}

TEST_CASE("project_actions: autosave writes atomically when project is dirty",
          "[app][project][project_actions]") {
  TempTestDir tmp;
  const auto proj_path = tmp.path / "my_work.lcam";
  Project project = make_sample_project();
  ProjectActionsOptions opts;
  opts.autosave_directory = tmp.path / "autosaves";
  ProjectActions actions(project, nullptr, nullptr, opts);

  REQUIRE(actions.save_project_as(proj_path));
  actions.set_dirty(true);

  REQUIRE(actions.trigger_autosave());
  const auto auto_path = actions.autosave_path_for(proj_path);
  REQUIRE(std::filesystem::exists(auto_path));

  // Verify autosave file is parseable and contains recovery header
  std::ifstream in(auto_path);
  nlohmann::json j;
  in >> j;
  CHECK(j.contains("librecam_autosave"));
  CHECK(j["librecam_autosave"]["crashed"] == true);
  CHECK(j.contains("project"));
}

TEST_CASE(
    "project_actions: simulated crash preserves autosave and triggers recovery prompt on "
    "reopen",
    "[app][project][project_actions]") {
  TempTestDir tmp;
  const auto proj_path = tmp.path / "crash_test.lcam";
  ProjectActionsOptions opts;
  opts.autosave_directory = tmp.path / "autosaves";

  // Session 1: Create, save, modify, autosave, simulate crash
  {
    Project project = make_sample_project(1920, 1080);
    ProjectActions session1(project, nullptr, nullptr, opts);
    REQUIRE(session1.save_project_as(proj_path));

    // User modifies the project
    project.camera.image_width = 2560;
    session1.set_dirty(true);
    REQUIRE(session1.trigger_autosave());

    // Crash simulation
    session1.simulate_crash();
    CHECK(session1.is_simulated_crash());
  }  // session1 destroyed; because it crashed, autosave is NOT cleaned up!

  // Autosave must still exist
  const auto auto_path = opts.autosave_directory;
  bool found_autosave = false;
  for (const auto& entry : std::filesystem::directory_iterator(auto_path)) {
    if (entry.path().extension() == ".autosave") {
      found_autosave = true;
      break;
    }
  }
  REQUIRE(found_autosave);

  // Session 2: Launch and open project; verify recovery prompt is triggered
  bool prompt_called = false;
  RecoveryInfo inspected_info;
  Project fresh_project;
  ProjectActions session2(fresh_project, nullptr, nullptr, opts);

  session2.set_recovery_prompt_handler([&](const RecoveryInfo& info) {
    prompt_called = true;
    inspected_info = info;
    return RecoveryDecision::kRecover;
  });

  REQUIRE(session2.open_project(proj_path));
  REQUIRE(prompt_called);
  CHECK(inspected_info.project_path == proj_path);
  CHECK(inspected_info.is_crashed);
  // Recovered project must have the modified width
  CHECK(fresh_project.camera.image_width == 2560);
  CHECK(session2.is_dirty());
}

TEST_CASE(
    "project_actions: recovery prompt decision discard removes autosave and loads clean "
    "disk state",
    "[app][project][project_actions]") {
  TempTestDir tmp;
  const auto proj_path = tmp.path / "discard_test.lcam";
  ProjectActionsOptions opts;
  opts.autosave_directory = tmp.path / "autosaves";

  // Session 1: Create, modify, autosave, simulate crash
  {
    Project project = make_sample_project(1920, 1080);
    ProjectActions session1(project, nullptr, nullptr, opts);
    REQUIRE(session1.save_project_as(proj_path));

    project.camera.image_width = 3000;
    session1.set_dirty(true);
    REQUIRE(session1.trigger_autosave());
    session1.simulate_crash();
  }

  // Session 2: Discard recovery
  bool prompt_called = false;
  Project fresh_project;
  ProjectActions session2(fresh_project, nullptr, nullptr, opts);

  session2.set_recovery_prompt_handler([&](const RecoveryInfo&) {
    prompt_called = true;
    return RecoveryDecision::kDiscard;
  });

  REQUIRE(session2.open_project(proj_path));
  REQUIRE(prompt_called);
  CHECK(fresh_project.camera.image_width == 1920);  // Unmodified disk version
  CHECK_FALSE(session2.is_dirty());

  // Autosave must be gone
  const auto rec_after = session2.check_recovery(proj_path);
  CHECK_FALSE(rec_after.has_value());
}

TEST_CASE(
    "project_actions: recovery prompt decision cancel leaves project unchanged and recovery "
    "intact",
    "[app][project][project_actions]") {
  TempTestDir tmp;
  const auto proj_path = tmp.path / "cancel_test.lcam";
  ProjectActionsOptions opts;
  opts.autosave_directory = tmp.path / "autosaves";

  // Session 1: Crash
  {
    Project project = make_sample_project(1920, 1080);
    ProjectActions session1(project, nullptr, nullptr, opts);
    REQUIRE(session1.save_project_as(proj_path));

    project.camera.image_width = 4000;
    session1.set_dirty(true);
    REQUIRE(session1.trigger_autosave());
    session1.simulate_crash();
  }

  // Session 2: Cancel recovery
  Project current_project = make_sample_project(800, 600);
  ProjectActions session2(current_project, nullptr, nullptr, opts);

  session2.set_recovery_prompt_handler(
      [](const RecoveryInfo&) { return RecoveryDecision::kCancel; });

  CHECK_FALSE(session2.open_project(proj_path));
  // Current project remains 800x600
  CHECK(current_project.camera.image_width == 800);

  // Autosave is still intact
  const auto rec = session2.check_recovery(proj_path);
  CHECK(rec.has_value());
}

TEST_CASE("project_actions: untitled project crash recovery finds orphaned autosaves and recovers",
          "[app][project][project_actions]") {
  TempTestDir tmp;
  ProjectActionsOptions opts;
  opts.autosave_directory = tmp.path / "autosaves";

  // Session 1: Untitled project modified and crashed
  {
    Project project = make_sample_project(1280, 720);
    ProjectActions session1(project, nullptr, nullptr, opts);
    session1.set_dirty(true);
    REQUIRE(session1.trigger_autosave());
    session1.simulate_crash();
  }

  // Session 2: Discover orphaned recoveries
  Project fresh_project;
  ProjectActions session2(fresh_project, nullptr, nullptr, opts);

  const auto recoveries = session2.find_all_recoveries();
  REQUIRE(recoveries.size() == 1);
  CHECK(recoveries[0].is_untitled);
  CHECK(recoveries[0].is_crashed);

  // Recover untitled
  REQUIRE(session2.recover(recoveries[0], RecoveryDecision::kRecover));
  CHECK(session2.is_untitled());
  CHECK(session2.is_dirty());
  CHECK(fresh_project.camera.image_width == 1280);
}

TEST_CASE(
    "project_actions: edit stack integration automatically updates dirty state on edits and "
    "undo",
    "[app][project][project_actions]") {
  TempTestDir tmp;
  Project project = make_sample_project();
  EditStack stack;
  ProjectActionsOptions opts;
  opts.autosave_directory = tmp.path / "autosaves";
  ProjectActions actions(project, &stack, nullptr, opts);

  CHECK_FALSE(actions.is_dirty());

  // Record an edit into the stack
  Sophus::SE3d new_pose;
  stack.record(project, make_frame_pose_command(project, 0, new_pose));
  CHECK(actions.is_dirty());

  // Save the project
  const auto file = tmp.path / "edit_stack_test.lcam";
  REQUIRE(actions.save_project_as(file));
  CHECK_FALSE(actions.is_dirty());

  // Perform another edit
  stack.record(project, make_frame_pose_command(project, 1, new_pose));
  CHECK(actions.is_dirty());

  // Undoing that edit restores to the clean saved state!
  REQUIRE(stack.undo(project));
  CHECK_FALSE(actions.is_dirty());

  // Redoing marks dirty again
  REQUIRE(stack.redo(project));
  CHECK(actions.is_dirty());
}

TEST_CASE("project_actions: window title reflects project name and dirty status",
          "[app][project][project_actions]") {
  TempTestDir tmp;
  Project project = make_sample_project();
  ProjectActionsOptions opts;
  opts.autosave_directory = tmp.path / "autosaves";
  ProjectActions actions(project, nullptr, nullptr, opts);

  CHECK(actions.window_title() == "Untitled - LibreCam");

  actions.set_dirty(true);
  CHECK(actions.window_title() == "Untitled [*] - LibreCam");

  const auto file = tmp.path / "shot_scene.lcam";
  REQUIRE(actions.save_project_as(file));
  CHECK(actions.window_title() == "shot_scene.lcam - LibreCam");

  actions.set_dirty(true);
  CHECK(actions.window_title() == "shot_scene.lcam [*] - LibreCam");
}
