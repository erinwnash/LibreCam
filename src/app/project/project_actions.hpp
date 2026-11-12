#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

class EditStack;
class SelectionModel;

/// Decision returned by recovery prompt handler when recovering an autosaved project.
enum class RecoveryDecision : std::uint8_t {
  kRecover = 0,  ///< Restore unsaved project edits from autosave.
  kDiscard = 1,  ///< Discard autosaved changes and open original disk version.
  kCancel = 2    ///< Cancel opening / recovery; leave current project untouched.
};

/// Decision returned by unsaved prompt handler before replacing dirty project.
enum class UnsavedPromptDecision : std::uint8_t {
  kSave = 0,     ///< Save current project before proceeding.
  kDiscard = 1,  ///< Discard current changes and proceed.
  kCancel = 2    ///< Abort current operation.
};

/// Metadata regarding a detected recovery file / crash state.
struct RecoveryInfo {
  std::filesystem::path project_path;   ///< Original project file (empty for untitled).
  std::filesystem::path autosave_path;  ///< Path to the autosave file on disk.
  std::chrono::system_clock::time_point autosave_time{};
  std::chrono::system_clock::time_point project_mtime{};
  bool is_crashed = false;
  bool is_untitled = false;
};

/// Configuration options for project session and autosave behavior.
struct ProjectActionsOptions {
  std::filesystem::path autosave_directory;  ///< Directory for autosaves (default: temp/autosaves).
  std::filesystem::path recents_file;        ///< Optional file to load/save recents JSON.
  std::chrono::milliseconds autosave_interval{60000};
  std::size_t max_recents = 10;
  bool enable_autosave = true;
};

/// Tracks recent project paths, maintaining MRU order and enforcing capacity limits.
class RecentProjects {
 public:
  explicit RecentProjects(std::size_t max_entries = 10);

  [[nodiscard]] const std::vector<std::filesystem::path>& entries() const noexcept {
    return entries_;
  }
  [[nodiscard]] std::size_t max_entries() const noexcept {
    return max_entries_;
  }
  void set_max_entries(std::size_t max_entries);

  void add(const std::filesystem::path& path);
  void remove(const std::filesystem::path& path);
  void clear();
  void prune_nonexistent();

  [[nodiscard]] std::string serialize_json() const;
  bool deserialize_json(std::string_view json_text);

  [[nodiscard]] bool save_to_file(const std::filesystem::path& path) const;
  bool load_from_file(const std::filesystem::path& path);

 private:
  std::vector<std::filesystem::path> entries_;
  std::size_t max_entries_{10};
};

using RecoveryPromptHandler = std::function<RecoveryDecision(const RecoveryInfo& info)>;
using UnsavedPromptHandler =
    std::function<UnsavedPromptDecision(const std::optional<std::filesystem::path>& current_path)>;
using PathPromptHandler = std::function<std::optional<std::filesystem::path>()>;
using StateChangedCallback = std::function<void()>;

/// Controller managing project open, save, save as, recents, and crash-safe autosave with recovery.
class ProjectActions {
 public:
  explicit ProjectActions(Project& project, EditStack* edit_stack = nullptr,
                          SelectionModel* selection = nullptr, ProjectActionsOptions options = {});
  ~ProjectActions();

  ProjectActions(const ProjectActions&) = delete;
  ProjectActions& operator=(const ProjectActions&) = delete;
  ProjectActions(ProjectActions&& other) noexcept;
  ProjectActions& operator=(ProjectActions&& other) noexcept;

  // --- Core Lifecycle Actions ---
  bool new_project(bool force = false);
  bool open_project(const std::filesystem::path& path, bool force = false);
  bool save_project();
  bool save_project_as(const std::filesystem::path& path);

  // --- Autosave & Crash Recovery ---
  bool trigger_autosave();
  void simulate_crash() noexcept;
  [[nodiscard]] bool is_simulated_crash() const noexcept {
    return simulated_crash_;
  }

  [[nodiscard]] std::optional<RecoveryInfo> check_recovery(const std::filesystem::path& path) const;
  [[nodiscard]] std::vector<RecoveryInfo> find_all_recoveries() const;
  bool recover(const RecoveryInfo& info, RecoveryDecision decision);
  void discard_autosave(const std::filesystem::path& project_path);
  void cleanup_session_autosaves();

  // --- Recents ---
  [[nodiscard]] const RecentProjects& recents() const noexcept {
    return recents_;
  }
  [[nodiscard]] RecentProjects& recents() noexcept {
    return recents_;
  }

  // --- State & Inspect ---
  [[nodiscard]] bool is_dirty() const noexcept;
  void set_dirty(bool dirty);
  [[nodiscard]] bool is_untitled() const noexcept;
  [[nodiscard]] const std::optional<std::filesystem::path>& current_path() const noexcept {
    return current_path_;
  }
  [[nodiscard]] std::string window_title() const;

  [[nodiscard]] const Project& project() const noexcept {
    return project_;
  }
  [[nodiscard]] Project& project() noexcept {
    return project_;
  }

  [[nodiscard]] const ProjectActionsOptions& options() const noexcept {
    return options_;
  }

  // --- Handlers & Callbacks ---
  void set_recovery_prompt_handler(RecoveryPromptHandler handler) {
    recovery_handler_ = std::move(handler);
  }
  void set_unsaved_prompt_handler(UnsavedPromptHandler handler) {
    unsaved_handler_ = std::move(handler);
  }
  void set_save_as_handler(PathPromptHandler handler) {
    save_as_handler_ = std::move(handler);
  }
  void set_open_file_handler(PathPromptHandler handler) {
    open_file_handler_ = std::move(handler);
  }
  void set_state_changed_callback(StateChangedCallback callback) {
    state_changed_callback_ = std::move(callback);
  }

  // --- Static Utilities ---
  static Status atomic_save(const std::filesystem::path& path, const Project& project);
  static Result<Project> safe_load(const std::filesystem::path& path);
  static std::filesystem::path default_autosave_dir();
  [[nodiscard]] std::filesystem::path autosave_path_for(const std::filesystem::path& path) const;
  [[nodiscard]] std::filesystem::path untitled_autosave_path() const;

 private:
  void notify_state_changed();
  [[nodiscard]] bool prompt_unsaved_changes();

  Project& project_;
  EditStack* edit_stack_{nullptr};
  SelectionModel* selection_{nullptr};
  ProjectActionsOptions options_;
  std::optional<std::filesystem::path> current_path_;
  RecentProjects recents_;
  bool explicit_dirty_{false};
  std::size_t saved_undo_length_{0};
  std::string session_id_;
  bool simulated_crash_{false};
  std::filesystem::path current_autosave_path_;

  RecoveryPromptHandler recovery_handler_;
  UnsavedPromptHandler unsaved_handler_;
  PathPromptHandler save_as_handler_;
  PathPromptHandler open_file_handler_;
  StateChangedCallback state_changed_callback_;
};

}  // namespace librecam
