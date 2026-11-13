#pragma once

// Rig panel model (chunk 13B): create a rig, link its cameras, watch them side by side. Qt-free;
// the view draws what this model lays out.
//
// A rig is a list of cameras, the first being the reference whose frames define rig time. Camera c
// shows frame f at rig time f + offset_c, so playback holds one rig time and each view displays the
// frame nearest to it. Trackers in different cameras that see the same 3D point are linked, and
// selecting one selects its partners.

#include <cstdint>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/result.hpp"
#include "librecam/rig.hpp"

namespace librecam {

struct RigCameraInfo {
  std::string name;
  double sync_offset = 0.0;  ///< Frames; 0 for the reference.
  bool solve_sync = false;
  Sophus::SE3d camera_from_rig;
  bool fix_relative = false;
  int lens_group = 0;  ///< Cameras with the same group share a lens.
};

/// Where a camera's view goes in the side-by-side display.
struct RigTile {
  int camera = 0;
  double x = 0.0;
  double y = 0.0;
  double width = 0.0;
  double height = 0.0;
};

class RigPanelModel {
 public:
  // --- Cameras ---
  [[nodiscard]] const std::vector<RigCameraInfo>& cameras() const {
    return cameras_;
  }
  [[nodiscard]] int reference() const {
    return reference_;
  }
  [[nodiscard]] int index_of(const std::string& name) const;
  /// Appends a camera with its own lens. The first one added is the reference.
  [[nodiscard]] Status add_camera(const std::string& name);
  /// The last camera cannot be removed. Removing the reference hands the role to camera 0.
  [[nodiscard]] Status remove_camera(int index);
  /// Re-expresses the others relative to the new reference, so the rig itself does not move.
  [[nodiscard]] Status set_reference(int index);

  // --- Lenses ---
  [[nodiscard]] int lens_group(int camera) const;
  [[nodiscard]] Status share_lens(int camera, int with_camera);
  [[nodiscard]] Status unshare_lens(int camera);

  // --- Sync and relative pose ---
  [[nodiscard]] Status set_sync_offset(int camera, double frames);
  [[nodiscard]] Status set_solve_sync(int camera, bool solve);
  [[nodiscard]] Status set_relative_pose(int camera, const Sophus::SE3d& camera_from_rig,
                                         bool fixed);

  // --- Playback: one rig time for every view ---
  [[nodiscard]] int rig_time() const {
    return rig_time_;
  }
  void set_rig_time(int time) {
    rig_time_ = time;
  }
  void step(int frames) {
    rig_time_ += frames;
  }
  /// The frame camera `camera` shows now, the one nearest rig time; -1 for an unknown camera.
  [[nodiscard]] int frame_for(int camera) const;
  /// The user scrubbed one view: move the rig so that camera shows `frame`.
  [[nodiscard]] Status seek_camera_frame(int camera, int frame);

  // --- Selection across cameras ---
  [[nodiscard]] Status link_trackers(int camera_a, int tracker_a, int camera_b, int tracker_b);
  [[nodiscard]] Status unlink_tracker(int camera, int tracker);
  [[nodiscard]] std::optional<int> linked_tracker(int camera, int tracker, int in_camera) const;
  /// Selects `tracker` in `camera` and its partners in the other cameras.
  void select_tracker(int camera, int tracker, bool additive = false);
  void clear_selection();
  [[nodiscard]] std::vector<int> selected(int camera) const;

  // --- Display ---
  void set_image_size(int width, int height);
  /// Equal tiles in a row, aspect kept, centred in the area.
  [[nodiscard]] std::vector<RigTile> layout(double area_width, double area_height,
                                            double gap) const;

  // --- Solver ---
  /// Cameras and lenses for `solve_rig`; the times, poses and observations come from the project.
  [[nodiscard]] RigProblem problem_skeleton(const Intrinsics& starting_intrinsics) const;

  // --- Persistence ---
  [[nodiscard]] nlohmann::json to_json() const;
  [[nodiscard]] static Result<RigPanelModel> from_json(const nlohmann::json& json);

 private:
  using Link = std::map<int, int>;  ///< Camera -> tracker: one 3D point seen by several cameras.

  [[nodiscard]] bool valid(int camera) const {
    return camera >= 0 && static_cast<std::size_t>(camera) < cameras_.size();
  }
  [[nodiscard]] int find_link(int camera, int tracker) const;

  std::vector<RigCameraInfo> cameras_;
  int reference_ = 0;
  int next_group_ = 0;
  int rig_time_ = 0;
  int image_width_ = 1920;
  int image_height_ = 1080;
  std::vector<Link> links_;
  std::map<int, std::vector<int>> selection_;  ///< Sorted tracker ids per camera.
};

}  // namespace librecam
