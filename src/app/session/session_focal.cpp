// After a solve that estimated the focal length: how well the shot measures it (focal_confidence.hpp), kept with the
// project and said in the solve's notes. Kept apart from session.cpp, which is at the object-file limit of one
// compiler.

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <string>

#include "librecam/focal_confidence.hpp"
#include "librecam/problem.hpp"
#include "session/session.hpp"

namespace librecam {

void Session::measure_focal(std::vector<std::string>& notes) {
  project_.extra.erase("focal_confidence");
  // A fixed lens keeps a flat curve too: only a focal length that really changes is a zoom.
  const ZoomCurve curve = zoom_curve();
  const bool zooming = !curve.focal.empty() && *std::ranges::max_element(curve.focal) >
                                                   1.01 * *std::ranges::min_element(curve.focal);
  if (project_.camera.source == ParamSource::kKnown || zooming || project_.poses.size() < 3 ||
      project_.points.size() < 12) {
    return;
  }
  // The solved scene as a pinhole camera saw it: the lens, as solved, is taken out and held.
  Project scene = pinhole_project();
  scene.lens.reset();
  std::set<int> frames;
  for (const FramePose& p : scene.poses) {
    frames.insert(p.frame);
  }
  std::set<int> solved;
  for (const PointEntry& p : scene.points) {
    solved.insert(p.track_id);
  }
  std::erase_if(scene.tracks, [&](Track& t) {
    std::erase_if(t.observations, [&](const Observation& o) { return !frames.contains(o.frame); });
    return !solved.contains(t.id) || !(t.weight > 0.0) || t.observations.size() < 2;
  });
  auto problem = build_problem(scene);
  if (!problem.ok()) {
    return;
  }
  SolveOutput at;
  at.problem = std::move(problem.value());
  at.problem.intrinsics.fix(2);
  at.problem.intrinsics.fix(3);
  at.problem.pixel_aspect_sigma = 1e-3;
  SolverOptions options;
  options.loss = LossConfig{LossKind::kCauchy, 2.0};
  const auto confidence = focal_confidence(at, options);
  if (!confidence.ok()) {
    return;
  }
  const FocalConfidence& c = confidence.value();
  project_.extra["focal_confidence"] = {{"focal_px", c.focal_px},       {"low_px", c.low_px},
                                        {"high_px", c.high_px},         {"bounded_low", c.bounded_low},
                                        {"bounded_high", c.bounded_high}, {"measured", c.measured()}};
  if (!c.measured()) {
    const std::string low = (c.bounded_low ? "" : "under ") + std::to_string(std::llround(c.low_px));
    const std::string high = (c.bounded_high ? "" : "over ") + std::to_string(std::llround(c.high_px));
    notes.push_back("this shot does not measure the focal length: anything from " + low + " to " + high +
                    " px fits the tracks. Enter the lens and sensor if you know them (a camera that moves without "
                    "turning, or barely moves, cannot tell)");
  }
}

std::optional<FocalReport> Session::focal_report() const {
  const auto it = project_.extra.find("focal_confidence");
  if (it == project_.extra.end() || !it->is_object() || project_.camera.source == ParamSource::kKnown) {
    return std::nullopt;
  }
  FocalReport r;
  try {
    r.focal_px = it->at("focal_px").get<double>();
    r.low_px = it->at("low_px").get<double>();
    r.high_px = it->at("high_px").get<double>();
    r.bounded_low = it->at("bounded_low").get<bool>();
    r.bounded_high = it->at("bounded_high").get<bool>();
    r.measured = it->at("measured").get<bool>();
  } catch (const nlohmann::json::exception&) {
    return std::nullopt;
  }
  // Made for another focal length: out of date.
  if (!(project_.camera.fx > 0.0) || std::abs(r.focal_px / project_.camera.fx - 1.0) > 0.02) {
    return std::nullopt;
  }
  return r;
}

}  // namespace librecam
