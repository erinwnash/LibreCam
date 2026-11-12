#include <cmath>
#include <iomanip>
#include <sstream>
#include <utility>

#include "solve/solve_actions.hpp"

namespace librecam {

LibreCam::PanelRegistry::Descriptor ProgressPanel::descriptor() {
  return LibreCam::PanelRegistry::Descriptor{std::string(kPanelId), "Solve Progress"};
}

ProgressPanel::ProgressPanel(SolveActions& actions) : actions_(&actions) {
  actions_->set_progress_callback([this](const SolveProgress& /*unused*/) { notify_listeners(); });
}

ProgressPanel::ProgressPanel(Project& project, EditStack* edit_stack,
                             LibreCam::JobSystem* job_system)
    : owned_actions_(std::make_unique<SolveActions>(project, edit_stack, job_system)),
      actions_(owned_actions_.get()) {
  actions_->set_progress_callback([this](const SolveProgress& /*unused*/) { notify_listeners(); });
}

ProgressPanel::~ProgressPanel() = default;

ProgressPanel::ProgressPanel(ProgressPanel&& other) noexcept
    : owned_actions_(std::move(other.owned_actions_)),
      actions_(owned_actions_ ? owned_actions_.get() : other.actions_),
      listeners_(std::move(other.listeners_)) {
  if (actions_ != nullptr) {
    actions_->set_progress_callback(
        [this](const SolveProgress& /*unused*/) { notify_listeners(); });
  }
}

ProgressPanel& ProgressPanel::operator=(ProgressPanel&& other) noexcept {
  if (this != &other) {
    owned_actions_ = std::move(other.owned_actions_);
    actions_ = owned_actions_ ? owned_actions_.get() : other.actions_;
    listeners_ = std::move(other.listeners_);
    if (actions_ != nullptr) {
      actions_->set_progress_callback(
          [this](const SolveProgress& /*unused*/) { notify_listeners(); });
    }
  }
  return *this;
}

SolveActions& ProgressPanel::actions() noexcept {
  return *actions_;
}

const SolveActions& ProgressPanel::actions() const noexcept {
  return *actions_;
}

std::string ProgressPanel::stage_name() const {
  if (!actions_->is_running() && actions_->cost_curve().empty()) {
    return "idle";
  }
  return actions_->current_progress().stage_name;
}

double ProgressPanel::current_rms() const {
  return actions_->current_progress().current_rms;
}

double ProgressPanel::best_rms() const {
  return actions_->best_rms();
}

double ProgressPanel::current_cost() const {
  return actions_->current_progress().current_cost;
}

double ProgressPanel::progress_fraction() const {
  return actions_->current_progress().progress_fraction;
}

std::string ProgressPanel::status_message() const {
  return actions_->current_progress().message;
}

bool ProgressPanel::is_running() const {
  return actions_->is_running();
}

bool ProgressPanel::can_solve() const {
  return !actions_->is_running();
}

bool ProgressPanel::can_stop() const {
  return actions_->is_running();
}

bool ProgressPanel::trigger_solve() {
  const bool res = actions_->solve();
  notify_listeners();
  return res;
}

void ProgressPanel::trigger_stop() {
  actions_->stop();
  notify_listeners();
}

const CostCurve& ProgressPanel::cost_curve() const {
  return actions_->cost_curve();
}

SolvePrecision ProgressPanel::precision() const {
  return actions_->precision();
}

void ProgressPanel::set_precision(SolvePrecision precision) {
  actions_->set_precision(precision);
  notify_listeners();
}

int ProgressPanel::fine_tuning_cycles() const {
  return actions_->fine_tuning_cycles();
}

void ProgressPanel::set_fine_tuning_cycles(int cycles) {
  actions_->set_fine_tuning_cycles(cycles);
  notify_listeners();
}

std::string ProgressPanel::formatted_current_rms() const {
  if (stage_name() == "idle") {
    return "--";
  }
  const double rms = current_rms();
  if (std::isinf(rms) || std::isnan(rms) || rms <= 0.0) {
    return "--";
  }
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(3) << rms << " px";
  return ss.str();
}

std::string ProgressPanel::formatted_best_rms() const {
  if (stage_name() == "idle") {
    return "--";
  }
  const double rms = best_rms();
  if (std::isinf(rms) || std::isnan(rms) || rms <= 0.0) {
    return "--";
  }
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(3) << rms << " px";
  return ss.str();
}

std::string ProgressPanel::formatted_stage_name() const {
  const std::string name = stage_name();
  if (name == "init") {
    return "Init";
  }
  if (name == "calibrate") {
    return "Calibrate";
  }
  if (name == "refine") {
    return "Refine";
  }
  if (name == "idle") {
    return "Idle";
  }
  return name;
}

void ProgressPanel::add_listener(Listener listener) {
  listeners_.push_back(std::move(listener));
}

void ProgressPanel::notify_listeners() {
  for (const auto& listener : listeners_) {
    if (listener) {
      listener();
    }
  }
}

}  // namespace librecam
