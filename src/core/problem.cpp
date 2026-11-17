#include "librecam/problem.hpp"

#include <algorithm>
#include <map>
#include <memory>
#include <utility>

#include "librecam/lens_model.hpp"

namespace librecam {

namespace {

Error fail(const std::string& message) {
  return Error{message};
}

}  // namespace

Result<SolveProblem> build_problem(const Project& project, const ProblemOptions& options) {
  SolveProblem sp;

  // Cameras, keyed by frame.
  std::map<int, Sophus::SE3d> poses;
  for (const FramePose& fp : project.poses) {
    if (!poses.emplace(fp.frame, fp.camera_from_world).second) {
      return fail("duplicate pose for frame " + std::to_string(fp.frame));
    }
  }
  std::map<int, int> frame_index;
  for (const auto& [frame, pose] : poses) {
    frame_index[frame] = static_cast<int>(sp.frames.size());
    sp.frames.push_back(frame);
    sp.cameras.push_back(pose);
  }

  // Tracks and points, keyed by track id.
  std::map<int, const Track*> tracks;
  for (const Track& t : project.tracks) {
    if (!tracks.emplace(t.id, &t).second) {
      return fail("duplicate track id " + std::to_string(t.id));
    }
  }
  std::map<int, Vec3> points;
  for (const PointEntry& p : project.points) {
    if (tracks.find(p.track_id) == tracks.end()) {
      return fail("point refers to unknown track id " + std::to_string(p.track_id));
    }
    if (!points.emplace(p.track_id, p.position).second) {
      return fail("duplicate point for track id " + std::to_string(p.track_id));
    }
  }
  std::map<int, int> point_index;
  for (const auto& [id, track] : tracks) {
    const auto pt = points.find(id);
    if (pt == points.end()) {
      return fail("track " + std::to_string(id) + " has no initial point");
    }
    point_index[id] = static_cast<int>(sp.track_ids.size());
    sp.track_ids.push_back(id);
    sp.points.push_back(pt->second);
  }

  // Observations in deterministic (track id, then input) order.
  int min_len = 0;
  int max_len = 0;
  long total = 0;
  bool first = true;
  for (const auto& [id, track] : tracks) {
    int len = 0;
    for (const Observation& o : track->observations) {
      const auto cam = frame_index.find(o.frame);
      if (cam == frame_index.end()) {
        if (options.ignore_unplaced_frames) {
          // A frame the solve could not place has no camera to project through: its observations
          // take no part rather than stopping the whole problem.
          continue;
        }
        return fail("track " + std::to_string(id) + " observes frame " + std::to_string(o.frame) +
                    " which has no pose");
      }
      sp.observations.push_back(ProblemObservation{cam->second, point_index.at(id), o.uv,
                                                    track->weight * observation_weight(o.sigma_px)});
      ++len;
    }
    min_len = first ? len : std::min(min_len, len);
    max_len = first ? len : std::max(max_len, len);
    first = false;
    total += len;
  }

  sp.intrinsics = ParamBlock::from_intrinsics(
      Intrinsics{project.camera.fx, project.camera.fy, project.camera.cx, project.camera.cy});
  if (project.lens) {
    auto made = make_lens_model(project.lens->model, project.lens->version);
    if (!made.ok()) {
      return fail("project lens: " + made.error().message);
    }
    std::shared_ptr<const LensModel> model(std::move(made.value()));
    if (static_cast<int>(project.lens->params.size()) != model->parameter_count()) {
      return fail("project lens " + project.lens->model + " takes " +
                  std::to_string(model->parameter_count()) + " parameters, the file has " +
                  std::to_string(project.lens->params.size()));
    }
    sp.lens = make_lens_block(model);
    sp.lens.parameters.values = project.lens->params;
    if (project.lens->source == ParamSource::kKnown) {
      for (int i = 0; i < sp.lens.parameter_count(); ++i) {
        sp.lens.fix(i);
      }
    }
  }
  sp.stats.observation_count = static_cast<int>(sp.observations.size());
  sp.stats.track_count = static_cast<int>(tracks.size());
  sp.stats.min_track_length = min_len;
  sp.stats.max_track_length = max_len;
  sp.stats.mean_track_length =
      tracks.empty() ? 0.0 : static_cast<double>(total) / static_cast<double>(tracks.size());
  return sp;
}

}  // namespace librecam
