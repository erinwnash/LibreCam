#include "lens/lens_panel.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <utility>

#include "librecam/lens_block.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/version.hpp"

namespace librecam {

namespace {

constexpr std::size_t kIntrinsicsSize = 4;

nlohmann::json intrinsics_json(const Intrinsics& k) {
  return {{"fx", k.fx}, {"fy", k.fy}, {"cx", k.cx}, {"cy", k.cy}};
}

}  // namespace

LensPanelModel::LensPanelModel(GridSpec spec, int width, int height,
                               std::shared_ptr<const LensModel> model)
    : spec_(spec),
      width_(width),
      height_(height),
      model_(std::move(model)),
      // A guess: a focal length about the size of the image. Carried as estimated until a fit.
      intrinsics_{.fx = static_cast<double>(std::max(width, height)),
                  .fy = static_cast<double>(std::max(width, height)),
                  .cx = width / 2.0,
                  .cy = height / 2.0},
      params_(model_->default_parameters()),
      grid_(spec) {}

Result<LensPanelModel> LensPanelModel::create(const GridSpec& spec, int image_width,
                                              int image_height, const std::string& model_id) {
  if (image_width <= 0 || image_height <= 0) {
    return Error{"The image size must be positive."};
  }
  auto made = make_lens_model(model_id);
  if (!made.ok()) {
    return Error{made.error().message};
  }
  return LensPanelModel(spec, image_width, image_height,
                        std::shared_ptr<const LensModel>(std::move(made.value())));
}

// --- handles ---------------------------------------------------------------------------------

void LensPanelModel::set_centre(double cx, double cy) {
  intrinsics_.cx = cx;
  intrinsics_.cy = cy;
}

void LensPanelModel::set_focal(double focal_px) {
  intrinsics_.fx = focal_px;
  intrinsics_.fy = focal_px;
}

Status LensPanelModel::set_param(int index, double value) {
  if (index < 0 || static_cast<std::size_t>(index) >= params_.size()) {
    return Error{"The lens has no parameter " + std::to_string(index) + "."};
  }
  params_[static_cast<std::size_t>(index)] = value;
  return ok_status();
}

// --- grid views ------------------------------------------------------------------------------

std::size_t LensPanelModel::add_view(GridDetection detection) {
  views_.push_back(std::move(detection));
  active_ = views_.size() - 1;
  return active_;
}

Result<std::size_t> LensPanelModel::detect_view(const GridImage& image) {
  GridDetection detection = detect_grid(image, spec_);
  if (!detection.found) {
    return Error{
        "No grid was found in the image. Check that the whole grid is in frame, evenly lit and "
        "in focus, and that the grid type and size match the target."};
  }
  return add_view(std::move(detection));
}

Status LensPanelModel::set_active_view(std::size_t index) {
  if (index >= views_.size()) {
    return Error{"There is no view " + std::to_string(index) + "."};
  }
  active_ = index;
  return ok_status();
}

GridResidual LensPanelModel::residual() const {
  if (views_.empty()) {
    return {};
  }
  return grid_.residual(views_[active_], *model_, params_, intrinsics_);
}

Status LensPanelModel::fit_grid_to_view() {
  if (views_.empty()) {
    return Error{"Add or detect a grid view first."};
  }
  auto placement = grid_.fit_placement(views_[active_], *model_, params_, intrinsics_);
  if (!placement.ok()) {
    return Error{placement.error().message};
  }
  grid_.set_placement(placement.value());
  return ok_status();
}

// --- lines -----------------------------------------------------------------------------------

void LensPanelModel::add_line(LineConstraint line) {
  lines_.push_back(std::move(line));
}

Status LensPanelModel::remove_line(std::size_t index) {
  if (index >= lines_.size()) {
    return Error{"There is no line " + std::to_string(index) + "."};
  }
  lines_.erase(lines_.begin() + static_cast<std::ptrdiff_t>(index));
  return ok_status();
}

std::vector<LineDiagnostics> LensPanelModel::line_diagnostics() const {
  std::vector<LineDiagnostics> out;
  out.reserve(lines_.size());
  const Vec2 centre(intrinsics_.cx, intrinsics_.cy);
  for (const LineConstraint& line : lines_) {
    out.push_back(analyse_line(line, centre));
  }
  return out;
}

double LensPanelModel::line_rms() const {
  const std::vector<LineDiagnostics> diag = line_diagnostics();
  const std::array<double, kIntrinsicsSize> k = {intrinsics_.fx, intrinsics_.fy, intrinsics_.cx,
                                                 intrinsics_.cy};
  double sum_sq = 0.0;
  std::size_t count = 0;
  for (std::size_t i = 0; i < lines_.size(); ++i) {
    if (!diag[i].informative) {
      continue;
    }
    auto cost = make_line_cost(model_, lines_[i]);
    if (!cost.ok()) {
      continue;
    }
    std::vector<double> residuals(static_cast<std::size_t>(cost.value()->num_residuals()));
    const std::array<const double*, 2> blocks = {k.data(), params_.data()};
    if (!cost.value()->Evaluate(blocks.data(), residuals.data(), nullptr)) {
      continue;
    }
    // Residuals are distances over sigma; scale back to pixels.
    for (const double r : residuals) {
      const double px = r * lines_[i].sigma_px;
      sum_sq += px * px;
      ++count;
    }
  }
  return count > 0 ? std::sqrt(sum_sq / static_cast<double>(count)) : 0.0;
}

// --- results ---------------------------------------------------------------------------------

CalibrationProfile LensPanelModel::make_profile(Provenance provenance, const std::string& mode,
                                                const nlohmann::json& fit) const {
  CalibrationProfile out;
  out.profile = make_lens_profile(model_, provenance);
  out.profile.parameters = params_;
  out.software = "LibreCam " + std::string(version());
  nlohmann::json calibration = {{"mode", mode},
                                {"image_size", {width_, height_}},
                                {"intrinsics", intrinsics_json(intrinsics_)}};
  if (fit.is_object()) {
    calibration.update(fit);
  }
  out.profile.extra["calibration"] = calibration;
  return out;
}

CalibrationProfile LensPanelModel::current_profile() const {
  CalibrationProfile out =
      make_profile(Provenance::kEstimated, mode_ == LensMode::kAuto ? "auto" : "manual",
                   {{"intrinsics_estimated", true}});
  out.notes = "Set by hand with the grid and lens handles; not fitted.";
  return out;
}

Result<CalibrationProfile> LensPanelModel::fit_views(const std::vector<GridDetection>& views,
                                                     const std::string& mode) {
  std::vector<GridDetection> usable;
  std::ranges::copy_if(views, std::back_inserter(usable),
                       [](const GridDetection& v) { return v.found; });
  if (usable.empty()) {
    return Error{"There are no grid views to calibrate from."};
  }
  GridCalibOptions options;
  options.model_id = std::string(model_->id()) + "@v" + std::to_string(model_->version());  // the panel's own version
  auto cal = calibrate_grid(usable, spec_, width_, height_, options);
  if (!cal.ok()) {
    return Error{cal.error().message};
  }
  const GridCalibration& c = cal.value();
  if (c.profile.parameters.size() != params_.size()) {
    return Error{"The calibration returned a different lens model."};
  }
  intrinsics_ = c.intrinsics;
  params_ = c.profile.parameters;

  CalibrationProfile out;
  out.profile = c.profile;
  out.profile.provenance = Provenance::kMeasured;
  out.profile.extra["calibration"]["mode"] = mode;
  out.profile.extra["calibration"]["views_used"] = c.views_used;
  out.profile.extra["calibration"]["rms_px"] = c.rms_px;
  out.software = "LibreCam " + std::string(version());
  out.notes = "Fitted from " + std::to_string(c.views_used) + " grid view(s).";
  return out;
}

Result<CalibrationProfile> LensPanelModel::calibrate_grid_views() {
  return fit_views(views_, "auto");
}

Result<CalibrationProfile> LensPanelModel::refine_manual() {
  if (views_.empty()) {
    return Error{"Add or detect a grid view first."};
  }
  return fit_views({views_[active_]}, "manual");
}

Result<CalibrationProfile> LensPanelModel::calibrate_lines() {
  if (lines_.empty()) {
    return Error{"Draw at least one straight line first."};
  }
  LensBlock start = make_lens_block(model_);
  start.parameters.values = params_;
  auto fit = calibrate_lens_from_lines(lines_, intrinsics_, start);
  if (!fit.ok()) {
    return Error{fit.error().message};
  }
  params_ = fit.value().lens.parameters.values;
  CalibrationProfile out = make_profile(Provenance::kMeasured, "lines",
                                        {{"intrinsics_estimated", true},
                                         {"informative_lines", fit.value().informative_lines},
                                         {"rms_px", fit.value().rms_px}});
  out.notes = "Fitted from " + std::to_string(fit.value().informative_lines) +
              " straight line(s); the focal length was not fitted.";
  return out;
}

std::vector<std::string> LensPanelModel::guidance() {
  return {
      "Grid: hold it flat and perpendicular to the optical axis. The move, turn and scale handles "
      "only model a grid square on to the camera; for a tilted grid use the automatic mode, which "
      "fits the full pose.",
      "Grid: fill the frame, including the corners, where distortion is largest, and keep it in "
      "focus and evenly lit.",
      "Lines: draw them far from the centre of the image. A line through the centre stays straight "
      "under radial distortion and says nothing about the lens; lines near the edges and corners "
      "carry the most information.",
      "Lines: follow something that is truly straight in the scene, and place at least five points "
      "along its full length.",
  };
}

}  // namespace librecam
