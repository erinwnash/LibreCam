// Implementation of the command objects and EditStack of chunk S08 08I.

// Undo stack --------------------------------------------------------------

#include "model/undo.hpp"

namespace librecam {

namespace {

// Looks up the entry of `project` keyed the same way the commands key theirs so the build can read
// the pre-change value out of it and hand the new one in separately.
FramePose* mutable_pose(Project& project, int frame) {
  for (FramePose& pose : project.poses) {
    if (pose.frame == frame) {
      return &pose;
    }
  }
  return nullptr;
}

const FramePose* pose_in(const Project& project, int frame) {
  for (const FramePose& pose : project.poses) {
    if (pose.frame == frame) {
      return &pose;
    }
  }
  return nullptr;
}

PointEntry* mutable_point(Project& project, int id) {
  for (PointEntry& point : project.points) {
    if (point.track_id == id) {
      return &point;
    }
  }
  return nullptr;
}

const PointEntry* point_in(const Project& project, int id) {
  for (const PointEntry& point : project.points) {
    if (point.track_id == id) {
      return &point;
    }
  }
  return nullptr;
}

Sophus::SE3d pose_before(const Project& project, int frame) {
  const FramePose* found = pose_in(project, frame);
  return found ? found->camera_from_world : Sophus::SE3d{};
}

Vec3 point_before(const Project& project, int id) {
  const PointEntry* found = point_in(project, id);
  return found ? found->position : Vec3::Zero();
}

}  // namespace

Command::Command(Kind kind) : kind_(kind) {}

Command::~Command() = default;

std::size_t Command::byte_cost() const noexcept {
  return 128u;
}

bool Command::mergeable_with(const Command& /*other*/) const {
  return false;
}
void Command::absorb(const Command& /*other*/) {}

FramePoseCommand::FramePoseCommand(int frame, Sophus::SE3d before, Sophus::SE3d after)
    : Command(Kind::kFramePose), frame_(frame), before_(before), after_(after) {}

void FramePoseCommand::do_edit(Project& project) const {
  if (FramePose* slot = mutable_pose(project, frame_)) {
    slot->camera_from_world = after_;
  }
}

void FramePoseCommand::undid_on(Project& project) const {
  if (FramePose* slot = mutable_pose(project, frame_)) {
    slot->camera_from_world = before_;
  }
}

bool FramePoseCommand::mergeable_with(const Command& other) const {
  if (kind() != other.kind()) {
    return false;
  }
  return other.target() == frame_ && frame_ >= 0;
}

void FramePoseCommand::absorb(const Command& other) {
  if (other.kind() == Kind::kFramePose && other.target() == frame_) {
    const auto& typed = static_cast<const FramePoseCommand&>(other);
    after_ = typed.after_;
  }
}

PointMoveCommand::PointMoveCommand(int id, Vec3 before, Vec3 after)
    : Command(Kind::kPointMove), id_(id), before_(before), after_(after) {}

void PointMoveCommand::do_edit(Project& project) const {
  if (PointEntry* slot = mutable_point(project, id_)) {
    slot->position = after_;
  }
}

void PointMoveCommand::undid_on(Project& project) const {
  if (PointEntry* slot = mutable_point(project, id_)) {
    slot->position = before_;
  }
}

bool PointMoveCommand::mergeable_with(const Command& other) const {
  if (kind() != other.kind()) {
    return false;
  }
  return other.target() == id_ && id_ >= 0;
}

void PointMoveCommand::absorb(const Command& other) {
  if (other.kind() == Kind::kPointMove && other.target() == id_) {
    const auto& typed = static_cast<const PointMoveCommand&>(other);
    after_ = typed.after_;
  }
}

std::unique_ptr<Command> make_frame_pose_command(const Project& snapshot, int frame,
                                                 Sophus::SE3d next) {
  Sophus::SE3d previous = pose_before(snapshot, frame);
  return std::make_unique<FramePoseCommand>(frame, previous, next);
}

std::unique_ptr<Command> make_point_move_command(const Project& snapshot, int id, Vec3 next) {
  Vec3 previous = point_before(snapshot, id);
  return std::make_unique<PointMoveCommand>(id, previous, next);
}

EditStack::EditStack(std::size_t budget)
    : budget_(budget > 0 ? budget : kDefaultMemoryBudgetBytes) {}

void EditStack::commit(std::unique_ptr<Command> command) {
  // Any fresh work while an entry is still waiting to be redone wipes that branch: the way a redo
  // history dies as soon as a new edit lands.
  if (!future_.empty()) {
    future_.clear();
  }

  if (dragging_ && past_.size() > drag_first_) {
    Command& tail = *past_.back();
    if (tail.mergeable_with(*command)) {
      tail.absorb(*command);
      evict_until_fits();
      return;
    }
  }
  past_.push_back(std::move(command));
  evict_until_fits();
}

void EditStack::begin_drag() {
  dragging_ = true;
  drag_first_ = past_.size();
}

void EditStack::end_drag() {
  dragging_ = false;
}

void EditStack::record(Project& project, std::unique_ptr<Command> command) {
  if (command == nullptr) {
    return;
  }
  command->do_edit(project);
  commit(std::move(command));
}

bool EditStack::undo(Project& project) {
  if (past_.empty()) {
    return false;
  }
  std::unique_ptr<Command> command = std::move(past_.back());
  past_.pop_back();

  command->undid_on(project);
  future_.push_back(std::move(command));
  return true;
}

bool EditStack::redo(Project& project) {
  if (future_.empty()) {
    return false;
  }
  std::unique_ptr<Command> command = std::move(future_.back());
  future_.pop_back();

  command->do_edit(project);
  past_.push_back(std::move(command));
  return true;
}

bool EditStack::can_undo() const {
  return !past_.empty();
}

bool EditStack::can_redo() const {
  return !future_.empty();
}

std::size_t EditStack::used_bytes() const {
  std::size_t total = 0;
  for (const std::unique_ptr<Command>& entry : past_) {
    total += entry->byte_cost();
  }
  for (const std::unique_ptr<Command>& entry : future_) {
    total += entry->byte_cost();
  }
  return total;
}

void EditStack::evict_until_fits() {
  while (!past_.empty() && used_bytes() > budget_ && past_.size() > 1) {
    past_.erase(past_.begin());
    if (drag_first_ > 0) {
      --drag_first_;
    }
  }
}

void EditStack::clear() {
  past_.clear();
  future_.clear();
}

std::size_t EditStack::length() const {
  return past_.size();
}

std::size_t EditStack::redo_length() const {
  return future_.size();
}

const Command* EditStack::head_of_history() const {
  return past_.empty() ? nullptr : past_.front().get();
}

}  // namespace librecam
