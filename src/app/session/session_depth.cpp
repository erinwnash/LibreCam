// The depth pass's rough scene through the session (depth_fusion.hpp): the lens taken out of the pass's pixels, and a
// scale applied to the world as one undoable step. Kept apart from session.cpp, which is at the object-file limit of
// one compiler.

#include <cmath>
#include <string>

#include "session/session.hpp"

namespace librecam {

FusionOptions Session::through_lens(FusionOptions options) const {
  if (project_.lens.has_value()) {
    options.undistort = [this](double x, double y, double& ux, double& uy) {
      const Vec2 u = undistort_point(Vec2(x, y));
      ux = u.x();
      uy = u.y();
      return true;
    };
  }
  return options;
}

Result<DepthScene> Session::build_depth_scene(const FusionOptions& options) {
  const auto aligned = align_depth_pass();
  if (!aligned.ok()) {
    return aligned.error();
  }
  auto fused = fuse_depth_pass(project_, *depth_, aligned.value(), project_.camera.image_width,
                               project_.camera.image_height, through_lens(options));
  if (!fused.ok()) {
    return fused.error();
  }
  DepthScene scene;
  scene.cloud = std::move(fused.value());
  scene.ground = estimate_ground(scene.cloud, project_);
  scene.camera = camera_signature();
  depth_scene_ = scene;
  return scene;
}

const DepthScene* Session::depth_scene() const {
  return depth_scene_ && depth_scene_->camera == camera_signature() ? &*depth_scene_ : nullptr;
}

Result<DepthMesh> Session::depth_mesh(int frame, const FusionOptions& options) const {
  const auto aligned = align_depth_pass();
  if (!aligned.ok()) {
    return aligned.error();
  }
  return depth_frame_mesh(project_, *depth_, aligned.value(), frame, project_.camera.image_width,
                          project_.camera.image_height, through_lens(options));
}

Status Session::apply_scale(double metres_per_unit, const std::string& source, bool measured) {
  const double now = meters_per_unit(project_units(project_));
  if (!(metres_per_unit > 0.0) || !std::isfinite(metres_per_unit) || !(now > 0.0)) {
    return Error{"the scale must be a positive number of metres per unit"};
  }
  Similarity move;
  move.scale = metres_per_unit / now;  // after it, one scene unit is the length the project says it is
  if (std::abs(move.scale - 1.0) < 1e-9) {
    return Error{"the world is already at that scale"};
  }
  if (const Status done = transform_world(move); !done.ok()) {
    return done.error();
  }
  project_.extra["applied_scale"] = {{"source", source}, {"measured", measured}, {"factor", move.scale}};
  return ok_status();
}

}  // namespace librecam
