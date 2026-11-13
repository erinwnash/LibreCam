#include "curves/lens_curves.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "curves/curve_editor.hpp"
#include "librecam/camera_model.hpp"
#include "librecam/geometry.hpp"
#include "librecam/lens_block.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/problem.hpp"
#include "librecam/project.hpp"
#include "librecam/zoom.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"

namespace librecam {

namespace {

constexpr double kPi = std::numbers::pi;

// Pearson correlation coefficient between two equal-length numeric vectors.
double compute_pearson_correlation(const std::vector<double>& x, const std::vector<double>& y) {
  if (x.size() != y.size() || x.size() < 2) {
    return 0.0;
  }
  const std::size_t n = x.size();
  double sum_x = 0.0;
  double sum_y = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    sum_x += x[i];
    sum_y += y[i];
  }
  const double mean_x = sum_x / static_cast<double>(n);
  const double mean_y = sum_y / static_cast<double>(n);

  double numer = 0.0;
  double var_x = 0.0;
  double var_y = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    const double dx = x[i] - mean_x;
    const double dy = y[i] - mean_y;
    numer += dx * dy;
    var_x += dx * dx;
    var_y += dy * dy;
  }
  const double denom = std::sqrt(var_x * var_y);
  if (denom < 1e-12) {
    return 0.0;
  }
  return std::clamp(numer / denom, -1.0, 1.0);
}

}  // namespace

// ---------------------------------------------------------------------------
// DistortionCurve
// ---------------------------------------------------------------------------

double DistortionCurve::at(int frame) const noexcept {
  if (frames.empty()) {
    return 0.0;
  }
  if (frame <= frames.front()) {
    return values.front();
  }
  if (frame >= frames.back()) {
    return values.back();
  }
  const auto it = std::ranges::upper_bound(frames, frame);
  const auto hi = static_cast<std::size_t>(it - frames.begin());
  const double t = static_cast<double>(frame - frames[hi - 1]) /
                   static_cast<double>(frames[hi] - frames[hi - 1]);
  return values[hi - 1] + t * (values[hi] - values[hi - 1]);
}

DistortionCurve DistortionCurve::filtered(double strength) const {
  DistortionCurve out = *this;
  const std::size_t n = values.size();
  if (strength <= 0.0 || n < 3) {
    return out;
  }
  const double s = std::clamp(strength, 0.0, 1.0);
  const auto count = static_cast<long>(n);
  const double sigma = std::max(0.75, s * static_cast<double>(count) / 16.0);
  const int reach = std::min(30, static_cast<int>(std::ceil(3.0 * sigma)));

  const auto sample = [&](long j) {
    if (j < 0) {
      return 2.0 * values.front() - values[static_cast<std::size_t>(std::min(-j, count - 1))];
    }
    if (j >= count) {
      return 2.0 * values.back() -
             values[static_cast<std::size_t>(std::max(2 * count - 2 - j, 0L))];
    }
    return values[static_cast<std::size_t>(j)];
  };

  for (long i = 0; i < count; ++i) {
    double sum = 0.0;
    double weight = 0.0;
    for (int d = -reach; d <= reach; ++d) {
      const double w = std::exp(-0.5 * static_cast<double>(d * d) / (sigma * sigma));
      sum += w * sample(i + d);
      weight += w;
    }
    out.values[static_cast<std::size_t>(i)] = sum / weight;
  }
  return out;
}

DistortionCurve DistortionCurve::edited(int frame, double value, int falloff_frames) const {
  DistortionCurve out = *this;
  const double current = at(frame);
  for (std::size_t i = 0; i < frames.size(); ++i) {
    const int distance = std::abs(frames[i] - frame);
    if (distance <= falloff_frames) {
      const double t = falloff_frames > 0 ? static_cast<double>(distance) / falloff_frames : 0.0;
      out.values[i] += (value - current) * 0.5 * (1.0 + std::cos(kPi * t));
    }
  }
  return out;
}

void DistortionCurve::set_value(int frame, double val) {
  for (std::size_t i = 0; i < frames.size(); ++i) {
    if (frames[i] == frame) {
      values[i] = val;
      return;
    }
  }
  insert_point(frame, val);
}

void DistortionCurve::insert_point(int frame, double val) {
  const auto it = std::ranges::upper_bound(frames, frame);
  const auto idx = static_cast<std::ptrdiff_t>(it - frames.begin());
  frames.insert(frames.begin() + idx, frame);
  values.insert(values.begin() + idx, val);
}

bool DistortionCurve::remove_point(int frame) {
  for (std::size_t i = 0; i < frames.size(); ++i) {
    if (frames[i] == frame) {
      frames.erase(frames.begin() + static_cast<std::ptrdiff_t>(i));
      values.erase(values.begin() + static_cast<std::ptrdiff_t>(i));
      return true;
    }
  }
  return false;
}

// ---------------------------------------------------------------------------
// LensCurveLockCommand
// ---------------------------------------------------------------------------

LensCurveLockCommand::LensCurveLockCommand(TargetKind target, int param_index, bool before_locked,
                                           bool after_locked, std::function<void(bool)> apply_fn)
    : Command(Kind::kNone),
      target_(target),
      param_index_(param_index),
      before_locked_(before_locked),
      after_locked_(after_locked),
      apply_fn_(std::move(apply_fn)) {}

void LensCurveLockCommand::do_edit(Project& project) const {
  if (apply_fn_) {
    apply_fn_(after_locked_);
  }
  if (target_ == TargetKind::kZoom) {
    project.camera.source = after_locked_ ? ParamSource::kKnown : ParamSource::kEstimated;
    project.extra["zoom_locked"] = after_locked_;
  }
}

void LensCurveLockCommand::undid_on(Project& project) const {
  if (apply_fn_) {
    apply_fn_(before_locked_);
  }
  if (target_ == TargetKind::kZoom) {
    project.camera.source = before_locked_ ? ParamSource::kKnown : ParamSource::kEstimated;
    project.extra["zoom_locked"] = before_locked_;
  }
}

// ---------------------------------------------------------------------------
// LensCurveEditCommand
// ---------------------------------------------------------------------------

LensCurveEditCommand::LensCurveEditCommand(
    TargetKind target, int param_index, std::vector<Delta> deltas,
    std::function<void(const std::vector<Delta>&, bool undo)> apply_fn, bool is_drag)
    : Command(Kind::kNone),
      target_(target),
      param_index_(param_index),
      deltas_(std::move(deltas)),
      apply_fn_(std::move(apply_fn)),
      is_drag_(is_drag) {}

void LensCurveEditCommand::do_edit(Project& /*project*/) const {
  if (apply_fn_) {
    apply_fn_(deltas_, false);
  }
}

void LensCurveEditCommand::undid_on(Project& /*project*/) const {
  if (apply_fn_) {
    apply_fn_(deltas_, true);
  }
}

bool LensCurveEditCommand::mergeable_with(const Command& other) const {
  if (!is_drag_) {
    return false;
  }
  const auto* o = dynamic_cast<const LensCurveEditCommand*>(&other);
  return o != nullptr && o->is_drag_ && o->target_ == target_ && o->param_index_ == param_index_;
}

void LensCurveEditCommand::absorb(const Command& other) {
  const auto* o = dynamic_cast<const LensCurveEditCommand*>(&other);
  if (!o) {
    return;
  }
  for (const auto& od : o->deltas_) {
    bool found = false;
    for (auto& d : deltas_) {
      if (d.frame == od.frame) {
        d.after_val = od.after_val;
        found = true;
        break;
      }
    }
    if (!found) {
      deltas_.push_back(od);
    }
  }
}

// ---------------------------------------------------------------------------
// LensCurves
// ---------------------------------------------------------------------------

LibreCam::PanelRegistry::Descriptor LensCurves::descriptor() {
  return LibreCam::PanelRegistry::Descriptor{
      .id = std::string(kPanelId),
      .name = "Lens Curves",
  };
}

LensCurves::LensCurves() {
  curve_editor_.clear_channels();
}

LensCurves::LensCurves(Project* project, EditStack* edit_stack, SelectionModel* selection)
    : project_(project), edit_stack_(edit_stack), selection_(selection) {
  curve_editor_.set_project(project);
  curve_editor_.set_edit_stack(edit_stack);
  curve_editor_.set_selection_model(selection);
  if (project_) {
    load_from_project(*project_);
  }
}

LensCurves::LensCurves(Project& project, EditStack* edit_stack, SelectionModel* selection)
    : LensCurves(&project, edit_stack, selection) {}

LensCurves::LensCurves(LensCurves&&) noexcept = default;
LensCurves& LensCurves::operator=(LensCurves&&) noexcept = default;

void LensCurves::set_project(Project* project) {
  project_ = project;
  curve_editor_.set_project(project);
  if (project_) {
    load_from_project(*project_);
  }
}

void LensCurves::set_selection_model(SelectionModel* selection) noexcept {
  selection_ = selection;
  curve_editor_.set_selection_model(selection);
  if (selection_) {
    selection_->observe([this]() {
      if (selection_->selected_frame().has_value()) {
        scrub_to_frame(*selection_->selected_frame());
      }
    });
  }
}

void LensCurves::load_from_project(const Project& project) {
  project_ = const_cast<Project*>(&project);
  curve_editor_.load_from_project(project);

  // 1. Zoom curve
  zoom_curve_.frames.clear();
  zoom_curve_.focal.clear();

  if (project.extra.contains("zoom_curve") && project.extra["zoom_curve"].is_object()) {
    const auto& zc = project.extra["zoom_curve"];
    if (zc.contains("frames") && zc.contains("focal")) {
      zoom_curve_.frames = zc["frames"].get<std::vector<int>>();
      zoom_curve_.focal = zc["focal"].get<std::vector<double>>();
    }
  }

  if (zoom_curve_.frames.empty()) {
    const double default_focal = project.camera.fx > 0.0 ? project.camera.fx : 1200.0;
    if (!project.poses.empty()) {
      for (const auto& pose : project.poses) {
        zoom_curve_.frames.push_back(pose.frame);
        zoom_curve_.focal.push_back(default_focal);
      }
    } else {
      zoom_curve_.frames.push_back(0);
      zoom_curve_.focal.push_back(default_focal);
    }
  }

  zoom_locked_ = (project.camera.source == ParamSource::kKnown);
  if (project.extra.contains("zoom_locked")) {
    zoom_locked_ = project.extra["zoom_locked"].get<bool>();
  }

  // 2. Distortion curves
  distortion_curves_.clear();
  if (project.extra.contains("distortion_curves") &&
      project.extra["distortion_curves"].is_array()) {
    for (const auto& item : project.extra["distortion_curves"]) {
      DistortionCurve dc;
      dc.param_index = item.value("param_index", 0);
      dc.name = item.value("name", "k1");
      dc.unit = item.value("unit", "");
      dc.locked = item.value("locked", false);
      if (item.contains("frames") && item.contains("values")) {
        dc.frames = item["frames"].get<std::vector<int>>();
        dc.values = item["values"].get<std::vector<double>>();
      }
      distortion_curves_.push_back(std::move(dc));
    }
  }

  if (distortion_curves_.empty()) {
    // Initialize standard radial distortion curves k1 and k2
    DistortionCurve k1{.param_index = 0, .name = "Distortion k1", .unit = ""};
    DistortionCurve k2{.param_index = 1, .name = "Distortion k2", .unit = ""};
    for (int f : zoom_curve_.frames) {
      k1.frames.push_back(f);
      k1.values.push_back(0.0);
      k2.frames.push_back(f);
      k2.values.push_back(0.0);
    }
    distortion_curves_.push_back(std::move(k1));
    distortion_curves_.push_back(std::move(k2));
  }

  update_deviation_from_project();
  sync_to_curve_editor();
  mark_relation_dirty();
  notify_changed();
}

void LensCurves::apply_to_project(Project& project) const {
  project.camera.source = zoom_locked_ ? ParamSource::kKnown : ParamSource::kEstimated;
  project.extra["zoom_locked"] = zoom_locked_;

  if (!zoom_curve_.focal.empty()) {
    project.camera.fx = zoom_curve_.focal.front();
    project.camera.fy = zoom_curve_.focal.front();
    project.extra["zoom_curve"] = {
        {"frames", zoom_curve_.frames},
        {"focal", zoom_curve_.focal},
    };
  }

  nlohmann::json dist_json = nlohmann::json::array();
  for (const auto& dc : distortion_curves_) {
    dist_json.push_back({
        {"param_index", dc.param_index},
        {"name", dc.name},
        {"unit", dc.unit},
        {"locked", dc.locked},
        {"frames", dc.frames},
        {"values", dc.values},
    });
  }
  project.extra["distortion_curves"] = dist_json;
}

void LensCurves::load_from_problem(const SolveProblem& problem) {
  // 1. Zoom curve
  zoom_curve_ = zoom_curve_of(problem);
  if (!problem.intrinsics.states.empty()) {
    zoom_locked_ = (problem.intrinsics.states[0].state == ParamState::kFixed);
  }

  // 2. Distortion curves
  distortion_curves_.clear();
  if (problem.lens.model) {
    const int num_params = problem.lens.parameter_count();
    for (int p = 0; p < num_params; ++p) {
      DistortionCurve dc;
      dc.param_index = p;
      dc.name = std::string(problem.lens.model->parameter_name(p));
      dc.locked =
          (problem.lens.parameters.states[static_cast<std::size_t>(p)].state == ParamState::kFixed);
      const double val = std::cmp_less(p, problem.lens.parameters.values.size())
                             ? problem.lens.parameters.values[static_cast<std::size_t>(p)]
                             : 0.0;
      for (int f : problem.frames) {
        dc.frames.push_back(f);
        dc.values.push_back(val);
      }
      distortion_curves_.push_back(std::move(dc));
    }
  }

  sync_to_curve_editor();
  mark_relation_dirty();
  notify_changed();
}

void LensCurves::apply_to_problem(SolveProblem& problem) const {
  const ParamState focal_state = zoom_solver_state();
  if (problem.intrinsics.states.size() >= 2) {
    problem.intrinsics.states[0].state = focal_state;
    problem.intrinsics.states[1].state = focal_state;
  }
  for (auto& extra : problem.extra_intrinsics) {
    if (extra.states.size() >= 2) {
      extra.states[0].state = focal_state;
      extra.states[1].state = focal_state;
    }
  }

  if (!zoom_curve_.frames.empty()) {
    if (problem.extra_intrinsics.empty() && problem.cameras.size() > 1 && is_zoom_shot()) {
      give_each_camera_own_focal(problem);
    }

    for (std::size_t i = 0; i < problem.cameras.size(); ++i) {
      const int f = problem.frames[i];
      const double f_val = zoom_curve_.at(f);
      const std::size_t set = problem.camera_intrinsics.empty()
                                  ? 0
                                  : static_cast<std::size_t>(problem.camera_intrinsics[i]);
      if (set == 0) {
        problem.intrinsics.values[0] = f_val;
        problem.intrinsics.values[1] = f_val;
        problem.intrinsics.states[0].state = focal_state;
        problem.intrinsics.states[1].state = focal_state;
      } else {
        problem.extra_intrinsics[set - 1].values[0] = f_val;
        problem.extra_intrinsics[set - 1].values[1] = f_val;
        problem.extra_intrinsics[set - 1].states[0].state = focal_state;
        problem.extra_intrinsics[set - 1].states[1].state = focal_state;
      }
    }
  }

  for (const auto& dc : distortion_curves_) {
    if (dc.param_index >= 0 &&
        std::cmp_less(dc.param_index, problem.lens.parameters.states.size())) {
      problem.lens.parameters.states[static_cast<std::size_t>(dc.param_index)].state =
          dc.locked ? ParamState::kFixed : ParamState::kFree;
      if (!dc.values.empty() &&
          std::cmp_less(dc.param_index, problem.lens.parameters.values.size())) {
        problem.lens.parameters.values[static_cast<std::size_t>(dc.param_index)] =
            dc.values.front();
      }
    }
  }
}

void LensCurves::sync_solver_state(SolveProblem& problem) const {
  const ParamState focal_state = zoom_solver_state();
  if (problem.intrinsics.states.size() >= 2) {
    problem.intrinsics.states[0].state = focal_state;
    problem.intrinsics.states[1].state = focal_state;
  }
  for (auto& extra : problem.extra_intrinsics) {
    if (extra.states.size() >= 2) {
      extra.states[0].state = focal_state;
      extra.states[1].state = focal_state;
    }
  }

  for (const auto& dc : distortion_curves_) {
    if (dc.param_index >= 0 &&
        std::cmp_less(dc.param_index, problem.lens.parameters.states.size())) {
      problem.lens.parameters.states[static_cast<std::size_t>(dc.param_index)].state =
          dc.locked ? ParamState::kFixed : ParamState::kFree;
    }
  }
}

// ---- Zoom Curve Queries & Edits ----

void LensCurves::set_zoom_curve(ZoomCurve curve) {
  zoom_curve_ = std::move(curve);
  sync_to_curve_editor();
  mark_relation_dirty();
  notify_changed();
}

bool LensCurves::is_zoom_shot() const noexcept {
  if (zoom_curve_.focal.size() < 2) {
    return false;
  }
  const double min_f = min_focal();
  const double max_f = max_focal();
  return (max_f - min_f) / std::max(min_f, 1e-4) > 0.01;
}

double LensCurves::focal_at(int frame) const {
  return zoom_curve_.at(frame);
}

double LensCurves::min_focal() const noexcept {
  if (zoom_curve_.focal.empty()) {
    return 0.0;
  }
  return *std::ranges::min_element(zoom_curve_.focal);
}

double LensCurves::max_focal() const noexcept {
  if (zoom_curve_.focal.empty()) {
    return 0.0;
  }
  return *std::ranges::max_element(zoom_curve_.focal);
}

double LensCurves::zoom_range_ratio() const noexcept {
  const double min_f = min_focal();
  if (min_f <= 1e-6) {
    return 1.0;
  }
  return max_focal() / min_f;
}

// Requirement 1: Locking a curve changes its solver state.
void LensCurves::set_zoom_locked(bool locked) {
  if (zoom_locked_ == locked) {
    return;
  }
  const bool before = zoom_locked_;
  zoom_locked_ = locked;

  push_command(std::make_unique<LensCurveLockCommand>(LensCurveLockCommand::TargetKind::kZoom, 0,
                                                      before, locked, [this](bool val) {
                                                        zoom_locked_ = val;
                                                        sync_to_curve_editor();
                                                        notify_changed();
                                                      }));

  if (project_) {
    project_->camera.source = locked ? ParamSource::kKnown : ParamSource::kEstimated;
    project_->extra["zoom_locked"] = locked;
  }

  sync_to_curve_editor();
  notify_changed();
}

bool LensCurves::set_zoom_focal(int frame, double focal_px) {
  const double before = focal_at(frame);
  if (std::abs(before - focal_px) < 1e-9) {
    return false;
  }

  std::vector<LensCurveEditCommand::Delta> deltas;
  deltas.push_back(
      LensCurveEditCommand::Delta{.frame = frame, .before_val = before, .after_val = focal_px});

  push_command(std::make_unique<LensCurveEditCommand>(
      LensCurveEditCommand::TargetKind::kZoom, 0, deltas,
      [this](const std::vector<LensCurveEditCommand::Delta>& ds, bool undo) {
        for (const auto& d : ds) {
          const double target_val = undo ? d.before_val : d.after_val;
          zoom_curve_ = zoom_curve_.edited(d.frame, target_val, 0);
        }
        sync_to_curve_editor();
        mark_relation_dirty();
        notify_changed();
      }));

  zoom_curve_ = zoom_curve_.edited(frame, focal_px, 0);
  sync_to_curve_editor();
  mark_relation_dirty();
  notify_changed();
  return true;
}

bool LensCurves::drag_zoom(int frame, double new_focal_px, int falloff_frames) {
  const double current = focal_at(frame);
  if (std::abs(current - new_focal_px) < 1e-9) {
    return false;
  }

  std::vector<LensCurveEditCommand::Delta> deltas;
  for (std::size_t i = 0; i < zoom_curve_.frames.size(); ++i) {
    const int f = zoom_curve_.frames[i];
    const int dist = std::abs(f - frame);
    if (dist <= falloff_frames) {
      const double t = falloff_frames > 0 ? static_cast<double>(dist) / falloff_frames : 0.0;
      const double new_val =
          zoom_curve_.focal[i] + (new_focal_px - current) * 0.5 * (1.0 + std::cos(kPi * t));
      deltas.push_back(LensCurveEditCommand::Delta{
          .frame = f, .before_val = zoom_curve_.focal[i], .after_val = new_val});
    }
  }

  push_command(std::make_unique<LensCurveEditCommand>(
      LensCurveEditCommand::TargetKind::kZoom, 0, deltas,
      [this](const std::vector<LensCurveEditCommand::Delta>& ds, bool undo) {
        for (const auto& d : ds) {
          for (std::size_t i = 0; i < zoom_curve_.frames.size(); ++i) {
            if (zoom_curve_.frames[i] == d.frame) {
              zoom_curve_.focal[i] = undo ? d.before_val : d.after_val;
              break;
            }
          }
        }
        sync_to_curve_editor();
        mark_relation_dirty();
        notify_changed();
      },
      dragging_));

  zoom_curve_ = zoom_curve_.edited(frame, new_focal_px, falloff_frames);
  sync_to_curve_editor();
  mark_relation_dirty();
  notify_changed();
  return true;
}

bool LensCurves::insert_zoom_point(int frame, double focal_px) {
  const auto it = std::ranges::upper_bound(zoom_curve_.frames, frame);
  const auto idx = static_cast<std::size_t>(it - zoom_curve_.frames.begin());
  if (it != zoom_curve_.frames.end() && *it == frame) {
    return set_zoom_focal(frame, focal_px);
  }

  std::vector<LensCurveEditCommand::Delta> deltas;
  deltas.push_back(LensCurveEditCommand::Delta{
      .frame = frame, .before_val = focal_at(frame), .after_val = focal_px});

  push_command(std::make_unique<LensCurveEditCommand>(
      LensCurveEditCommand::TargetKind::kZoom, 0, deltas,
      [this](const std::vector<LensCurveEditCommand::Delta>& ds, bool undo) {
        for (const auto& d : ds) {
          if (undo) {
            remove_zoom_point(d.frame);
          } else {
            zoom_curve_.frames.push_back(d.frame);
            zoom_curve_.focal.push_back(d.after_val);
          }
        }
        sync_to_curve_editor();
        mark_relation_dirty();
        notify_changed();
      }));

  zoom_curve_.frames.insert(zoom_curve_.frames.begin() + static_cast<std::ptrdiff_t>(idx), frame);
  zoom_curve_.focal.insert(zoom_curve_.focal.begin() + static_cast<std::ptrdiff_t>(idx), focal_px);
  sync_to_curve_editor();
  mark_relation_dirty();
  notify_changed();
  return true;
}

bool LensCurves::remove_zoom_point(int frame) {
  for (std::size_t i = 0; i < zoom_curve_.frames.size(); ++i) {
    if (zoom_curve_.frames[i] == frame) {
      zoom_curve_.frames.erase(zoom_curve_.frames.begin() + static_cast<std::ptrdiff_t>(i));
      zoom_curve_.focal.erase(zoom_curve_.focal.begin() + static_cast<std::ptrdiff_t>(i));
      sync_to_curve_editor();
      mark_relation_dirty();
      notify_changed();
      return true;
    }
  }
  return false;
}

bool LensCurves::filter_zoom(double strength, std::optional<int> min_frame,
                             std::optional<int> max_frame) {
  if (strength <= 0.0 || zoom_curve_.focal.size() < 3) {
    return false;
  }
  const double s = std::clamp(strength, 0.0, 1.0);
  const auto count = static_cast<long>(zoom_curve_.focal.size());
  const double sigma = std::max(0.75, s * static_cast<double>(count) / 16.0);
  const int reach = std::min(30, static_cast<int>(std::ceil(3.0 * sigma)));

  const auto sample = [&](long j) {
    if (j < 0) {
      return 2.0 * zoom_curve_.focal.front() -
             zoom_curve_.focal[static_cast<std::size_t>(std::min(-j, count - 1))];
    }
    if (j >= count) {
      return 2.0 * zoom_curve_.focal.back() -
             zoom_curve_.focal[static_cast<std::size_t>(std::max(2 * count - 2 - j, 0L))];
    }
    return zoom_curve_.focal[static_cast<std::size_t>(j)];
  };

  std::vector<double> filtered_all(zoom_curve_.focal.size());
  for (long i = 0; i < count; ++i) {
    double sum = 0.0;
    double weight = 0.0;
    for (int d = -reach; d <= reach; ++d) {
      const double w = std::exp(-0.5 * static_cast<double>(d * d) / (sigma * sigma));
      sum += w * sample(i + d);
      weight += w;
    }
    filtered_all[static_cast<std::size_t>(i)] = sum / weight;
  }

  std::vector<LensCurveEditCommand::Delta> deltas;
  for (std::size_t i = 0; i < zoom_curve_.frames.size(); ++i) {
    const int f = zoom_curve_.frames[i];
    if ((min_frame && f < *min_frame) || (max_frame && f > *max_frame)) {
      continue;
    }
    deltas.push_back(LensCurveEditCommand::Delta{
        .frame = f, .before_val = zoom_curve_.focal[i], .after_val = filtered_all[i]});
    zoom_curve_.focal[i] = filtered_all[i];
  }

  if (deltas.empty()) {
    return false;
  }

  push_command(std::make_unique<LensCurveEditCommand>(
      LensCurveEditCommand::TargetKind::kZoom, 0, deltas,
      [this](const std::vector<LensCurveEditCommand::Delta>& ds, bool undo) {
        for (const auto& d : ds) {
          for (std::size_t i = 0; i < zoom_curve_.frames.size(); ++i) {
            if (zoom_curve_.frames[i] == d.frame) {
              zoom_curve_.focal[i] = undo ? d.before_val : d.after_val;
              break;
            }
          }
        }
        sync_to_curve_editor();
        mark_relation_dirty();
        notify_changed();
      }));

  sync_to_curve_editor();
  mark_relation_dirty();
  notify_changed();
  return true;
}

bool LensCurves::smooth_zoom(int window_size, double strength, std::optional<int> min_frame,
                             std::optional<int> max_frame) {
  if (zoom_curve_.focal.empty() || window_size < 3) {
    return false;
  }
  const int half = window_size / 2;
  const auto count = static_cast<long>(zoom_curve_.focal.size());

  std::vector<double> smoothed_vals(zoom_curve_.focal.size());
  for (long i = 0; i < count; ++i) {
    const int f = zoom_curve_.frames[static_cast<std::size_t>(i)];
    if ((min_frame && f < *min_frame) || (max_frame && f > *max_frame)) {
      smoothed_vals[static_cast<std::size_t>(i)] = zoom_curve_.focal[static_cast<std::size_t>(i)];
      continue;
    }

    double sum = 0.0;
    int samples = 0;
    for (int d = -half; d <= half; ++d) {
      const long idx = std::clamp(i + d, 0L, count - 1);
      sum += zoom_curve_.focal[static_cast<std::size_t>(idx)];
      ++samples;
    }
    const double avg = sum / static_cast<double>(samples);
    smoothed_vals[static_cast<std::size_t>(i)] =
        zoom_curve_.focal[static_cast<std::size_t>(i)] * (1.0 - strength) + avg * strength;
  }

  std::vector<LensCurveEditCommand::Delta> deltas;
  for (long i = 0; i < count; ++i) {
    const int f = zoom_curve_.frames[static_cast<std::size_t>(i)];
    if ((min_frame && f < *min_frame) || (max_frame && f > *max_frame)) {
      continue;
    }
    deltas.push_back(
        LensCurveEditCommand::Delta{.frame = f,
                                    .before_val = zoom_curve_.focal[static_cast<std::size_t>(i)],
                                    .after_val = smoothed_vals[static_cast<std::size_t>(i)]});
    zoom_curve_.focal[static_cast<std::size_t>(i)] = smoothed_vals[static_cast<std::size_t>(i)];
  }

  if (deltas.empty()) {
    return false;
  }

  push_command(std::make_unique<LensCurveEditCommand>(
      LensCurveEditCommand::TargetKind::kZoom, 0, deltas,
      [this](const std::vector<LensCurveEditCommand::Delta>& ds, bool undo) {
        for (const auto& d : ds) {
          for (std::size_t i = 0; i < zoom_curve_.frames.size(); ++i) {
            if (zoom_curve_.frames[i] == d.frame) {
              zoom_curve_.focal[i] = undo ? d.before_val : d.after_val;
              break;
            }
          }
        }
        sync_to_curve_editor();
        mark_relation_dirty();
        notify_changed();
      }));

  sync_to_curve_editor();
  mark_relation_dirty();
  notify_changed();
  return true;
}

bool LensCurves::filter_zoom_outliers(double threshold_ratio) {
  if (zoom_curve_.focal.size() < 3) {
    return false;
  }
  std::vector<LensCurveEditCommand::Delta> deltas;
  for (std::size_t i = 1; i + 1 < zoom_curve_.focal.size(); ++i) {
    const double prev = zoom_curve_.focal[i - 1];
    const double curr = zoom_curve_.focal[i];
    const double next = zoom_curve_.focal[i + 1];
    const double expected = 0.5 * (prev + next);
    const double diff = std::abs(curr - expected);
    if (diff > threshold_ratio * std::abs(next - prev) + 1e-4) {
      deltas.push_back(LensCurveEditCommand::Delta{
          .frame = zoom_curve_.frames[i], .before_val = curr, .after_val = expected});
      zoom_curve_.focal[i] = expected;
    }
  }

  if (deltas.empty()) {
    return false;
  }

  push_command(std::make_unique<LensCurveEditCommand>(
      LensCurveEditCommand::TargetKind::kZoom, 0, deltas,
      [this](const std::vector<LensCurveEditCommand::Delta>& ds, bool undo) {
        for (const auto& d : ds) {
          for (std::size_t i = 0; i < zoom_curve_.frames.size(); ++i) {
            if (zoom_curve_.frames[i] == d.frame) {
              zoom_curve_.focal[i] = undo ? d.before_val : d.after_val;
              break;
            }
          }
        }
        sync_to_curve_editor();
        mark_relation_dirty();
        notify_changed();
      }));

  sync_to_curve_editor();
  mark_relation_dirty();
  notify_changed();
  return true;
}

bool LensCurves::smooth_zoom_flagged_regions(int window_size, double strength) {
  if (deviation_overlay_.empty()) {
    return false;
  }
  bool any_smoothed = false;
  int run_start = -1;
  int run_end = -1;

  for (const auto& pt : deviation_overlay_.points) {
    if (pt.flagged) {
      if (run_start == -1) {
        run_start = pt.frame;
      }
      run_end = pt.frame;
    } else if (run_start != -1) {
      any_smoothed |= smooth_zoom(window_size, strength, run_start, run_end);
      run_start = -1;
      run_end = -1;
    }
  }
  if (run_start != -1) {
    any_smoothed |= smooth_zoom(window_size, strength, run_start, run_end);
  }
  return any_smoothed;
}

FocusBreathing LensCurves::fit_breathing(const std::vector<double>& focus_distance_m) const {
  return fit_focus_breathing(zoom_curve_, focus_distance_m);
}

// ---- Distortion Curves Queries & Edits ----

const DistortionCurve* LensCurves::find_distortion_curve(int param_index) const noexcept {
  for (const auto& dc : distortion_curves_) {
    if (dc.param_index == param_index) {
      return &dc;
    }
  }
  return nullptr;
}

const DistortionCurve* LensCurves::find_distortion_curve(std::string_view name) const noexcept {
  for (const auto& dc : distortion_curves_) {
    if (dc.name == name) {
      return &dc;
    }
  }
  return nullptr;
}

int LensCurves::add_distortion_curve(DistortionCurve curve) {
  const int p = curve.param_index;
  remove_distortion_curve(p);
  distortion_curves_.push_back(std::move(curve));
  sync_to_curve_editor();
  notify_changed();
  return p;
}

bool LensCurves::remove_distortion_curve(int param_index) {
  for (std::size_t i = 0; i < distortion_curves_.size(); ++i) {
    if (distortion_curves_[i].param_index == param_index) {
      distortion_curves_.erase(distortion_curves_.begin() + static_cast<std::ptrdiff_t>(i));
      sync_to_curve_editor();
      notify_changed();
      return true;
    }
  }
  return false;
}

bool LensCurves::is_distortion_locked(int param_index) const {
  const auto* dc = find_distortion_curve(param_index);
  return dc ? dc->locked : false;
}

// Requirement 1: Locking a distortion curve changes its solver state.
void LensCurves::set_distortion_locked(int param_index, bool locked) {
  for (auto& dc : distortion_curves_) {
    if (dc.param_index == param_index) {
      if (dc.locked == locked) {
        return;
      }
      const bool before = dc.locked;
      dc.locked = locked;

      push_command(std::make_unique<LensCurveLockCommand>(
          LensCurveLockCommand::TargetKind::kDistortion, param_index, before, locked,
          [this, param_index](bool val) {
            for (auto& d : distortion_curves_) {
              if (d.param_index == param_index) {
                d.locked = val;
                break;
              }
            }
            sync_to_curve_editor();
            notify_changed();
          }));

      sync_to_curve_editor();
      notify_changed();
      return;
    }
  }
}

ParamState LensCurves::distortion_solver_state(int param_index) const {
  return is_distortion_locked(param_index) ? ParamState::kFixed : ParamState::kFree;
}

bool LensCurves::set_distortion_value(int param_index, int frame, double value) {
  for (auto& dc : distortion_curves_) {
    if (dc.param_index == param_index) {
      const double before = dc.at(frame);
      if (std::abs(before - value) < 1e-9) {
        return false;
      }

      std::vector<LensCurveEditCommand::Delta> deltas;
      deltas.push_back(
          LensCurveEditCommand::Delta{.frame = frame, .before_val = before, .after_val = value});

      push_command(std::make_unique<LensCurveEditCommand>(
          LensCurveEditCommand::TargetKind::kDistortion, param_index, deltas,
          [this, param_index](const std::vector<LensCurveEditCommand::Delta>& ds, bool undo) {
            for (auto& d_curve : distortion_curves_) {
              if (d_curve.param_index == param_index) {
                for (const auto& d : ds) {
                  d_curve.set_value(d.frame, undo ? d.before_val : d.after_val);
                }
                break;
              }
            }
            sync_to_curve_editor();
            notify_changed();
          }));

      dc.set_value(frame, value);
      sync_to_curve_editor();
      notify_changed();
      return true;
    }
  }
  return false;
}

bool LensCurves::drag_distortion(int param_index, int frame, double new_value, int falloff_frames) {
  for (auto& dc : distortion_curves_) {
    if (dc.param_index == param_index) {
      const double current = dc.at(frame);
      if (std::abs(current - new_value) < 1e-9) {
        return false;
      }

      std::vector<LensCurveEditCommand::Delta> deltas;
      for (std::size_t i = 0; i < dc.frames.size(); ++i) {
        const int f = dc.frames[i];
        const int dist = std::abs(f - frame);
        if (dist <= falloff_frames) {
          const double t = falloff_frames > 0 ? static_cast<double>(dist) / falloff_frames : 0.0;
          const double nv = dc.values[i] + (new_value - current) * 0.5 * (1.0 + std::cos(kPi * t));
          deltas.push_back(
              LensCurveEditCommand::Delta{.frame = f, .before_val = dc.values[i], .after_val = nv});
        }
      }

      push_command(std::make_unique<LensCurveEditCommand>(
          LensCurveEditCommand::TargetKind::kDistortion, param_index, deltas,
          [this, param_index](const std::vector<LensCurveEditCommand::Delta>& ds, bool undo) {
            for (auto& d_curve : distortion_curves_) {
              if (d_curve.param_index == param_index) {
                for (const auto& d : ds) {
                  d_curve.set_value(d.frame, undo ? d.before_val : d.after_val);
                }
                break;
              }
            }
            sync_to_curve_editor();
            notify_changed();
          },
          dragging_));

      dc = dc.edited(frame, new_value, falloff_frames);
      sync_to_curve_editor();
      notify_changed();
      return true;
    }
  }
  return false;
}

bool LensCurves::insert_distortion_point(int param_index, int frame, double value) {
  for (auto& dc : distortion_curves_) {
    if (dc.param_index == param_index) {
      dc.insert_point(frame, value);
      sync_to_curve_editor();
      notify_changed();
      return true;
    }
  }
  return false;
}

bool LensCurves::remove_distortion_point(int param_index, int frame) {
  for (auto& dc : distortion_curves_) {
    if (dc.param_index == param_index) {
      const bool ok = dc.remove_point(frame);
      if (ok) {
        sync_to_curve_editor();
        notify_changed();
      }
      return ok;
    }
  }
  return false;
}

bool LensCurves::filter_distortion(int param_index, double strength, std::optional<int> min_frame,
                                   std::optional<int> max_frame) {
  for (auto& dc : distortion_curves_) {
    if (dc.param_index == param_index) {
      if (strength <= 0.0 || dc.values.empty()) {
        return false;
      }
      const DistortionCurve filtered_all = dc.filtered(strength);

      std::vector<LensCurveEditCommand::Delta> deltas;
      for (std::size_t i = 0; i < dc.frames.size(); ++i) {
        const int f = dc.frames[i];
        if ((min_frame && f < *min_frame) || (max_frame && f > *max_frame)) {
          continue;
        }
        deltas.push_back(LensCurveEditCommand::Delta{
            .frame = f, .before_val = dc.values[i], .after_val = filtered_all.values[i]});
        dc.values[i] = filtered_all.values[i];
      }

      if (deltas.empty()) {
        return false;
      }

      push_command(std::make_unique<LensCurveEditCommand>(
          LensCurveEditCommand::TargetKind::kDistortion, param_index, deltas,
          [this, param_index](const std::vector<LensCurveEditCommand::Delta>& ds, bool undo) {
            for (auto& d_curve : distortion_curves_) {
              if (d_curve.param_index == param_index) {
                for (const auto& d : ds) {
                  d_curve.set_value(d.frame, undo ? d.before_val : d.after_val);
                }
                break;
              }
            }
            sync_to_curve_editor();
            notify_changed();
          }));

      sync_to_curve_editor();
      notify_changed();
      return true;
    }
  }
  return false;
}

bool LensCurves::smooth_distortion(int param_index, int window_size, double strength,
                                   std::optional<int> min_frame, std::optional<int> max_frame) {
  for (auto& dc : distortion_curves_) {
    if (dc.param_index == param_index) {
      if (dc.values.empty() || window_size < 3) {
        return false;
      }
      const int half = window_size / 2;
      const auto count = static_cast<long>(dc.values.size());

      std::vector<double> smoothed_vals(dc.values.size());
      for (long i = 0; i < count; ++i) {
        const int f = dc.frames[static_cast<std::size_t>(i)];
        if ((min_frame && f < *min_frame) || (max_frame && f > *max_frame)) {
          smoothed_vals[static_cast<std::size_t>(i)] = dc.values[static_cast<std::size_t>(i)];
          continue;
        }

        double sum = 0.0;
        int samples = 0;
        for (int d = -half; d <= half; ++d) {
          const long idx = std::clamp(i + d, 0L, count - 1);
          sum += dc.values[static_cast<std::size_t>(idx)];
          ++samples;
        }
        const double avg = sum / static_cast<double>(samples);
        smoothed_vals[static_cast<std::size_t>(i)] =
            dc.values[static_cast<std::size_t>(i)] * (1.0 - strength) + avg * strength;
      }

      std::vector<LensCurveEditCommand::Delta> deltas;
      for (long i = 0; i < count; ++i) {
        const int f = dc.frames[static_cast<std::size_t>(i)];
        if ((min_frame && f < *min_frame) || (max_frame && f > *max_frame)) {
          continue;
        }
        deltas.push_back(
            LensCurveEditCommand::Delta{.frame = f,
                                        .before_val = dc.values[static_cast<std::size_t>(i)],
                                        .after_val = smoothed_vals[static_cast<std::size_t>(i)]});
        dc.values[static_cast<std::size_t>(i)] = smoothed_vals[static_cast<std::size_t>(i)];
      }

      if (deltas.empty()) {
        return false;
      }

      push_command(std::make_unique<LensCurveEditCommand>(
          LensCurveEditCommand::TargetKind::kDistortion, param_index, deltas,
          [this, param_index](const std::vector<LensCurveEditCommand::Delta>& ds, bool undo) {
            for (auto& d_curve : distortion_curves_) {
              if (d_curve.param_index == param_index) {
                for (const auto& d : ds) {
                  d_curve.set_value(d.frame, undo ? d.before_val : d.after_val);
                }
                break;
              }
            }
            sync_to_curve_editor();
            notify_changed();
          }));

      sync_to_curve_editor();
      notify_changed();
      return true;
    }
  }
  return false;
}

bool LensCurves::filter_distortion_outliers(int param_index, double threshold_sigma) {
  for (auto& dc : distortion_curves_) {
    if (dc.param_index == param_index) {
      if (dc.values.size() < 3) {
        return false;
      }
      std::vector<LensCurveEditCommand::Delta> deltas;
      for (std::size_t i = 1; i + 1 < dc.values.size(); ++i) {
        const double prev = dc.values[i - 1];
        const double curr = dc.values[i];
        const double next = dc.values[i + 1];
        const double expected = 0.5 * (prev + next);
        const double diff = std::abs(curr - expected);
        if (diff > threshold_sigma * std::abs(next - prev) + 1e-6) {
          deltas.push_back(LensCurveEditCommand::Delta{
              .frame = dc.frames[i], .before_val = curr, .after_val = expected});
          dc.values[i] = expected;
        }
      }

      if (deltas.empty()) {
        return false;
      }

      push_command(std::make_unique<LensCurveEditCommand>(
          LensCurveEditCommand::TargetKind::kDistortion, param_index, deltas,
          [this, param_index](const std::vector<LensCurveEditCommand::Delta>& ds, bool undo) {
            for (auto& d_curve : distortion_curves_) {
              if (d_curve.param_index == param_index) {
                for (const auto& d : ds) {
                  d_curve.set_value(d.frame, undo ? d.before_val : d.after_val);
                }
                break;
              }
            }
            sync_to_curve_editor();
            notify_changed();
          }));

      sync_to_curve_editor();
      notify_changed();
      return true;
    }
  }
  return false;
}

// ---- Deviation Overlay ----

void LensCurves::set_deviation_overlay(DeviationOverlay overlay) {
  deviation_overlay_ = std::move(overlay);
  curve_editor_.set_deviation_overlay(deviation_overlay_);
  mark_relation_dirty();
  notify_changed();
}

void LensCurves::update_deviation_from_project() {
  if (!project_) {
    return;
  }
  curve_editor_.update_deviation_from_project();
  deviation_overlay_ = curve_editor_.deviation_overlay();
  mark_relation_dirty();
}

// ---- Requirement 2: Relation between zoom curve, path and deviation ----

ZoomPathRelation LensCurves::compute_relation() const {
  ZoomPathRelation rel;

  if (zoom_curve_.frames.empty()) {
    rel.summary_text = "No curve frames available.";
    return rel;
  }

  // Build sorted list of frame ids
  std::vector<int> frames = zoom_curve_.frames;
  std::ranges::sort(frames);
  const auto ret = std::ranges::unique(frames);
  frames.erase(ret.begin(), ret.end());

  // Extract poses by frame
  std::map<int, Sophus::SE3d> poses_by_frame;
  if (project_) {
    for (const auto& fp : project_->poses) {
      poses_by_frame[fp.frame] = fp.camera_from_world;
    }
  }

  const double f_start = focal_at(frames.front());
  rel.min_focal_px = min_focal();
  rel.max_focal_px = max_focal();
  rel.zoom_range_ratio = zoom_range_ratio();
  rel.is_zoom_shot = is_zoom_shot();

  std::vector<double> focals;
  std::vector<double> focal_changes;
  std::vector<double> path_displacements;
  std::vector<double> path_speeds;
  std::vector<double> deviations;

  double total_zoom_dev = 0.0;
  int zoom_dev_count = 0;
  double total_steady_dev = 0.0;
  int steady_dev_count = 0;

  int dolly_zoom_count = 0;
  int valid_motion_count = 0;

  Vec3 prev_pos = Vec3::Zero();
  double prev_speed = 0.0;
  double prev_focal = f_start;
  bool has_prev = false;

  for (int f : frames) {
    ZoomPathRelationPoint pt;
    pt.frame = f;
    pt.focal_px = focal_at(f);
    pt.focal_ratio = f_start > 1e-6 ? (pt.focal_px / f_start) : 1.0;

    // Camera pose & path metrics
    const auto pose_it = poses_by_frame.find(f);
    if (pose_it != poses_by_frame.end()) {
      const Sophus::SE3d& cam_from_world = pose_it->second;
      const Sophus::SE3d world_from_cam = cam_from_world.inverse();
      pt.camera_position = world_from_cam.translation();
      pt.optical_axis = world_from_cam.rotationMatrix().col(2);  // +Z camera axis in world
    }

    if (has_prev) {
      const Vec3 move_vec = pt.camera_position - prev_pos;
      pt.path_speed = move_vec.norm();
      pt.path_acceleration = pt.path_speed - prev_speed;
      pt.optical_displacement = move_vec.dot(pt.optical_axis);
      pt.focal_change_rate = pt.focal_px - prev_focal;

      // Dolly-zoom detection: camera moves along optical axis while focal length changes inversely
      const bool has_movement = pt.path_speed > 1e-4;
      const bool has_zoom = std::abs(pt.focal_change_rate) > 1e-3;

      if (has_movement && has_zoom) {
        ++valid_motion_count;
        if (pt.optical_displacement * pt.focal_change_rate < 0.0) {
          pt.is_dolly_zoom = true;
          ++dolly_zoom_count;
          pt.dolly_zoom_ratio = -(pt.focal_change_rate / std::max(prev_focal, 1.0)) /
                                (pt.optical_displacement / std::max(pt.path_speed, 1e-4));
        }
      }
    }

    // Deviation
    pt.deviation_px = deviation_overlay_.deviation_at_frame(f);
    pt.is_deviation_flagged = deviation_overlay_.is_flagged_at_frame(f);

    if (pt.deviation_px > rel.worst_deviation_px) {
      rel.worst_deviation_px = pt.deviation_px;
      rel.worst_deviation_frame = f;
    }

    if (std::abs(pt.focal_change_rate) > 1e-3) {
      total_zoom_dev += pt.deviation_px;
      ++zoom_dev_count;
    } else {
      total_steady_dev += pt.deviation_px;
      ++steady_dev_count;
    }

    focals.push_back(pt.focal_px);
    focal_changes.push_back(std::abs(pt.focal_change_rate));
    path_displacements.push_back(pt.camera_position.norm());
    path_speeds.push_back(pt.path_speed);
    deviations.push_back(pt.deviation_px);

    prev_pos = pt.camera_position;
    prev_speed = pt.path_speed;
    prev_focal = pt.focal_px;
    has_prev = true;

    rel.frame_samples.push_back(std::move(pt));
  }

  // Aggregate stats
  rel.avg_deviation_during_zoom =
      zoom_dev_count > 0 ? (total_zoom_dev / static_cast<double>(zoom_dev_count)) : 0.0;
  rel.avg_deviation_during_steady =
      steady_dev_count > 0 ? (total_steady_dev / static_cast<double>(steady_dev_count)) : 0.0;

  rel.dolly_zoom_score =
      valid_motion_count > 0
          ? (static_cast<double>(dolly_zoom_count) / static_cast<double>(valid_motion_count))
          : 0.0;
  rel.has_dolly_zoom = (dolly_zoom_count >= 2 && rel.dolly_zoom_score > 0.4);

  // Correlations
  rel.zoom_path_correlation = compute_pearson_correlation(focals, path_displacements);
  rel.zoom_speed_path_speed_correlation = compute_pearson_correlation(focal_changes, path_speeds);
  rel.zoom_deviation_correlation = compute_pearson_correlation(focal_changes, deviations);
  rel.path_deviation_correlation = compute_pearson_correlation(path_speeds, deviations);

  // Generate plain-language summary showing relation between zoom curve, path and deviation
  std::ostringstream ss;
  if (rel.is_zoom_shot) {
    ss << "Zoom Shot (" << rel.zoom_range_ratio << "x range: " << rel.min_focal_px << "px to "
       << rel.max_focal_px << "px). ";
  } else {
    ss << "Fixed Focal Shot (" << rel.min_focal_px << "px). ";
  }

  if (rel.has_dolly_zoom) {
    ss << "Dolly-zoom detected (score: " << rel.dolly_zoom_score
       << ", camera displacement opposes focal zoom to maintain framing). ";
  } else {
    ss << "Zoom-path correlation: r = " << rel.zoom_path_correlation << ". ";
  }

  ss << "Zoom-deviation correlation: r = " << rel.zoom_deviation_correlation
     << " (avg dev during zoom: " << rel.avg_deviation_during_zoom << "px, "
     << "steady: " << rel.avg_deviation_during_steady << "px, "
     << "worst: " << rel.worst_deviation_px << "px at frame " << rel.worst_deviation_frame << ").";

  rel.summary_text = ss.str();
  cached_relation_ = rel;
  relation_dirty_ = false;
  return rel;
}

const ZoomPathRelation& LensCurves::relation() const {
  if (relation_dirty_) {
    std::ignore = compute_relation();
  }
  return cached_relation_;
}

double LensCurves::zoom_path_correlation() const {
  return relation().zoom_path_correlation;
}

double LensCurves::zoom_deviation_correlation() const {
  return relation().zoom_deviation_correlation;
}

bool LensCurves::is_dolly_zoom_detected() const {
  return relation().has_dolly_zoom;
}

double LensCurves::dolly_zoom_score() const {
  return relation().dolly_zoom_score;
}

std::string LensCurves::relation_summary() const {
  return relation().summary_text;
}

const ZoomPathRelationPoint* LensCurves::relation_at_frame(int frame) const {
  const auto& rel = relation();
  for (const auto& s : rel.frame_samples) {
    if (s.frame == frame) {
      return &s;
    }
  }
  return nullptr;
}

const std::vector<ZoomPathRelationPoint>& LensCurves::relation_samples() const {
  return relation().frame_samples;
}

// ---- Interactive Drag Sessions ----

void LensCurves::begin_drag(LensCurveEditCommand::TargetKind target, int param_index) {
  dragging_ = true;
  drag_target_ = target;
  drag_param_index_ = param_index;
  drag_initial_deltas_.clear();
  if (edit_stack_) {
    edit_stack_->begin_drag();
  }
}

bool LensCurves::drag_to(int frame, double new_value, int falloff_frames) {
  if (!dragging_) {
    return false;
  }
  if (drag_target_ == LensCurveEditCommand::TargetKind::kZoom) {
    return drag_zoom(frame, new_value, falloff_frames);
  }
  return drag_distortion(drag_param_index_, frame, new_value, falloff_frames);
}

void LensCurves::end_drag() {
  dragging_ = false;
  drag_initial_deltas_.clear();
  if (edit_stack_) {
    edit_stack_->end_drag();
  }
}

// ---- CurveEditor Synchronization ----

void LensCurves::sync_to_curve_editor() {
  // Sync focal curve channel
  auto focal_opt = curve_editor_.find_channel_by_kind_and_source(CurveKind::kFocal, -1);
  int focal_id = -1;
  if (focal_opt.has_value()) {
    focal_id = focal_opt.value();
    auto* ch = curve_editor_.find_channel_mut(focal_id);
    if (ch) {
      ch->points.clear();
      ch->locked = zoom_locked_;
      for (std::size_t i = 0; i < zoom_curve_.frames.size(); ++i) {
        ch->points.push_back(
            CurvePoint{.frame = zoom_curve_.frames[i], .value = zoom_curve_.focal[i]});
      }
      ch->mark_bounds_dirty();
    }
  } else if (!zoom_curve_.frames.empty()) {
    CurveChannel ch{
        .source_id = -1,
        .name = "Focal Length",
        .kind = CurveKind::kFocal,
        .unit = "px",
        .color = "#ffff4d",
        .locked = zoom_locked_,
    };
    for (std::size_t i = 0; i < zoom_curve_.frames.size(); ++i) {
      ch.points.push_back(
          CurvePoint{.frame = zoom_curve_.frames[i], .value = zoom_curve_.focal[i]});
    }
    curve_editor_.add_channel(std::move(ch));
  }

  // Sync distortion channels
  for (const auto& dc : distortion_curves_) {
    const CurveKind kind = (dc.param_index == 0)   ? CurveKind::kDistortionK1
                           : (dc.param_index == 1) ? CurveKind::kDistortionK2
                                                   : CurveKind::kCustom;
    auto dist_opt = curve_editor_.find_channel_by_kind_and_source(kind, dc.param_index);
    if (dist_opt.has_value()) {
      auto* ch = curve_editor_.find_channel_mut(dist_opt.value());
      if (ch) {
        ch->points.clear();
        ch->locked = dc.locked;
        for (std::size_t i = 0; i < dc.frames.size(); ++i) {
          ch->points.push_back(CurvePoint{.frame = dc.frames[i], .value = dc.values[i]});
        }
        ch->mark_bounds_dirty();
      }
    } else {
      CurveChannel ch{
          .source_id = dc.param_index,
          .name = dc.name,
          .kind = kind,
          .unit = dc.unit,
          .color = (dc.param_index == 0) ? "#ff8800" : "#ff44aa",
          .locked = dc.locked,
      };
      for (std::size_t i = 0; i < dc.frames.size(); ++i) {
        ch.points.push_back(CurvePoint{.frame = dc.frames[i], .value = dc.values[i]});
      }
      curve_editor_.add_channel(std::move(ch));
    }
  }
}

void LensCurves::sync_from_curve_editor() {
  const auto focal_opt = curve_editor_.find_channel_by_kind_and_source(CurveKind::kFocal, -1);
  if (focal_opt.has_value()) {
    const auto* ch = curve_editor_.find_channel(focal_opt.value());
    if (ch) {
      zoom_locked_ = ch->locked;
      zoom_curve_.frames.clear();
      zoom_curve_.focal.clear();
      for (const auto& pt : ch->points) {
        zoom_curve_.frames.push_back(pt.frame);
        zoom_curve_.focal.push_back(pt.value);
      }
    }
  }

  for (auto& dc : distortion_curves_) {
    const CurveKind kind = (dc.param_index == 0)   ? CurveKind::kDistortionK1
                           : (dc.param_index == 1) ? CurveKind::kDistortionK2
                                                   : CurveKind::kCustom;
    const auto dist_opt = curve_editor_.find_channel_by_kind_and_source(kind, dc.param_index);
    if (dist_opt.has_value()) {
      const auto* ch = curve_editor_.find_channel(dist_opt.value());
      if (ch) {
        dc.locked = ch->locked;
        dc.frames.clear();
        dc.values.clear();
        for (const auto& pt : ch->points) {
          dc.frames.push_back(pt.frame);
          dc.values.push_back(pt.value);
        }
      }
    }
  }
  mark_relation_dirty();
  notify_changed();
}

void LensCurves::scrub_to_frame(int frame) {
  if (current_frame_ == frame) {
    return;
  }
  current_frame_ = frame;
  curve_editor_.scrub_to_frame(frame);
}

void LensCurves::notify_changed() {
  if (on_changed_) {
    on_changed_();
  }
}

void LensCurves::push_command(std::unique_ptr<Command> cmd) {
  if (edit_stack_ && project_) {
    edit_stack_->record(*project_, std::move(cmd));
  }
}

}  // namespace librecam
