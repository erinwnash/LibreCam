// Path editing with consistency restoration (chunk 07M). Move a camera by hand and the tracks no
// longer agree with it: points land away from where they were tracked. Restoring consistency
// re-solves the other half of the pose (rotation after a position edit, position after a
// rotation edit) to bring the points back. Every edit can be undone and redone.

#pragma once

#include <map>
#include <vector>

#include "librecam/project.hpp"

namespace librecam {

class PathEditor {
 public:
  /// Takes the project's solved poses, points, tracks and intrinsics.
  explicit PathEditor(const Project& solved);

  /// RMS reprojection error of a frame's observations with the current pose, in pixels. 0 when the
  /// frame has none.
  [[nodiscard]] double deviation(int frame) const;

  [[nodiscard]] std::optional<Sophus::SE3d> pose(int frame) const;

  /// Move the camera centre. The rotation is left as it is.
  bool edit_position(int frame, const Vec3& new_centre);
  /// Set the orientation. The centre is left as it is.
  bool edit_rotation(int frame, const Sophus::SO3d& camera_from_world);

  /// After a position edit: solve the rotation that minimises the deviation, centre held.
  bool restore_rotation(int frame);
  /// After a rotation edit: solve the centre that minimises the deviation, rotation held.
  bool restore_position(int frame);

  [[nodiscard]] bool can_undo() const {
    return !undo_.empty();
  }
  [[nodiscard]] bool can_redo() const {
    return !redo_.empty();
  }
  /// Reverse the latest edit or restore exactly. False when there is nothing to undo.
  bool undo();
  bool redo();

  /// The project with the edited poses written back.
  [[nodiscard]] Project project() const;

 private:
  struct Change {
    int frame = 0;
    Sophus::SE3d before;
    Sophus::SE3d after;
  };
  bool apply(int frame, const Sophus::SE3d& pose);

  Project base_;
  std::map<int, Sophus::SE3d> poses_;
  std::map<int, Vec3> points_;
  std::map<int, std::vector<std::pair<int, Vec2>>> by_frame_;  // frame -> (track, pixel)
  Intrinsics k_;
  std::vector<Change> undo_;
  std::vector<Change> redo_;
};

}  // namespace librecam
