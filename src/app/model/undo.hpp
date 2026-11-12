// Undo/redo stack of project edits (chunk S08 08I): every mutating action is a command object that
// names the item it touches, the value before the change and the value after it. The EditStack owns
// unlimited history up to the byte budget and folds consecutive commands about the same item into
// one so the long continuous drags of a keyframe or a track collapse into a single undo step.

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/project.hpp"

namespace librecam {

class SelectionModel;

/// An immutable description of one reversible change to a project.
class Command {
 public:
  enum class Kind : std::uint8_t { kNone = 0, kFramePose = 1, kPointMove = 2, kTrackDrag = 3 };

  virtual ~Command();

  // What kind of edit this performs and which item it refers to (-1 for the global case).
  [[nodiscard]] virtual Kind kind() const noexcept = 0;
  [[nodiscard]] virtual int target() const noexcept {
    return -1;
  }

  /// Writes the change onto `project`.
  virtual void do_edit(Project& project) const = 0;
  /// Restores the pre-change value onto `project`.
  virtual void undid_on(Project& project) const = 0;

  /// A second command for the same item can be absorbed into this one so a long drag stays a single
  /// undo step; the default merges nothing at all.
  [[nodiscard]] virtual bool mergeable_with(const Command& other) const;
  virtual void absorb(const Command& other);

  /// Cheap estimate of this entry's bytes when accounting for the undo memory budget.
  [[nodiscard]] virtual std::size_t byte_cost() const noexcept;

 protected:
  explicit Command(Kind kind);
  Kind kind_{Kind::kNone};
};

// Replaces the pose of one frame with a new value; the build captures the old pose read from a copy
// of the project so that the round trip is exact.
class FramePoseCommand final : public Command {
 public:
  FramePoseCommand(int frame, Sophus::SE3d before, Sophus::SE3d after);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kFramePose;
  }
  [[nodiscard]] int target() const noexcept override {
    return frame_;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

  [[nodiscard]] bool mergeable_with(const Command& other) const override;
  void absorb(const Command& other) override;

 private:
  int frame_{-1};
  Sophus::SE3d before_{};
  Sophus::SE3d after_{};
};

// Moves one tracked point (keyed by track id) to a new 3D location.
class PointMoveCommand final : public Command {
 public:
  PointMoveCommand(int id, Vec3 before, Vec3 after);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kPointMove;
  }
  [[nodiscard]] int target() const noexcept override {
    return id_;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

  [[nodiscard]] bool mergeable_with(const Command& other) const override;
  void absorb(const Command& other) override;

 private:
  int id_{-1};
  Vec3 before_{Vec3::Zero()};
  Vec3 after_{Vec3::Zero()};
};

// Builds a command reading the current value of its item out of a copy of `snapshot`.
[[nodiscard]] std::unique_ptr<Command> make_frame_pose_command(const Project& snapshot, int frame,
                                                               Sophus::SE3d next);
[[nodiscard]] std::unique_ptr<Command> make_point_move_command(const Project& snapshot, int id,
                                                               Vec3 next);

// ---------------------------------------------------------------------------
// Stack of commands with unlimited undo under a memory budget
// ---------------------------------------------------------------------------

/// Default retained size of all undone entries before oldest entries are dropped.
inline constexpr std::size_t kDefaultMemoryBudgetBytes = 64UL * 1024UL * 1024UL;

/// Pushes are applied and recorded together; commands are reversed when undone and redone.
class EditStack {
 public:
  explicit EditStack(std::size_t budget = kDefaultMemoryBudgetBytes);

  /// Records a command after it has changed `project` and drops any pending redo branch. Inside a
  /// drag session (begin_drag .. end_drag) a command touching the same item as the session's
  /// latest command is folded into it, so a long drag is one undo step. Outside a session every
  /// command is its own step, however small.
  void record(Project& project, std::unique_ptr<Command> command);

  /// A drag starts: commands recorded until end_drag may fold into one another.
  void begin_drag();
  void end_drag();

  /// Reverts the most recent recorded change; returns false when the stack is empty.
  bool undo(Project& project);
  /// Replays the most recently reverted change; returns false when there is none to replay.
  bool redo(Project& project);

  [[nodiscard]] bool can_undo() const;
  [[nodiscard]] bool can_redo() const;

  /// Approximate retained size in bytes across the history that still holds entries to undo.
  [[nodiscard]] std::size_t used_bytes() const;

  /// Discards both branches entirely.
  void clear();

  /// Steps that can be undone, and steps that can be redone.
  [[nodiscard]] std::size_t length() const;
  [[nodiscard]] std::size_t redo_length() const;
  [[nodiscard]] const Command* head_of_history() const;

 private:
  void commit(std::unique_ptr<Command> command);
  void evict_until_fits();

  std::vector<std::unique_ptr<Command>> past_;
  std::vector<std::unique_ptr<Command>> future_;
  std::size_t budget_{kDefaultMemoryBudgetBytes};
  bool dragging_{false};
  std::size_t drag_first_{0};  ///< Index in past_ of the first command of the current drag.
};

}  // namespace librecam
