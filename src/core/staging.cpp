#include "librecam/staging.hpp"

#include <array>
#include <cstddef>
#include <string_view>
#include <utility>

namespace librecam {

namespace {

constexpr std::array<std::string_view, 4> kIntrinsicNames = {"fx", "fy", "cx", "cy"};

bool adjustable(const ParamBlockState& state) {
  return state.state != ParamState::kFixed;
}

// Which adjustable parameters are currently released.
struct Released {
  std::vector<bool> intrinsics;
  std::vector<bool> lens;
};

// Mark `name` as released. Returns false when the problem has no such parameter; `was_adjustable`
// tells whether the release changes anything.
bool release(const SolveProblem& problem, const std::string& name, Released& released,
             bool& was_adjustable) {
  for (std::size_t i = 0; i < kIntrinsicNames.size(); ++i) {
    if (name == kIntrinsicNames.at(i) && i < problem.intrinsics.states.size()) {
      was_adjustable = adjustable(problem.intrinsics.states[i]);
      released.intrinsics[i] = was_adjustable;
      return true;
    }
  }
  if (problem.lens.model) {
    for (int i = 0; i < problem.lens.model->parameter_count(); ++i) {
      if (name == problem.lens.model->parameter_name(i)) {
        const auto index = static_cast<std::size_t>(i);
        was_adjustable = adjustable(problem.lens.parameters.states.at(index));
        released.lens[index] = was_adjustable;
        return true;
      }
    }
  }
  return false;
}

// States for one stage: the input states where released, fixed elsewhere, with the regulariser on
// released lens parameters that have no prior of their own.
void apply_stage_states(const SolveProblem& input, const Released& released, double lens_sigma,
                        SolveProblem& stage) {
  stage.intrinsics.states = input.intrinsics.states;
  for (std::size_t i = 0; i < stage.intrinsics.states.size(); ++i) {
    if (!released.intrinsics[i]) {
      stage.intrinsics.states[i].state = ParamState::kFixed;
    }
  }
  stage.lens.parameters.states = input.lens.parameters.states;
  if (!input.lens.model) {
    return;
  }
  const std::vector<double> neutral = input.lens.model->default_parameters();
  for (std::size_t i = 0; i < stage.lens.parameters.states.size(); ++i) {
    ParamBlockState& state = stage.lens.parameters.states[i];
    if (!released.lens[i]) {
      state.state = ParamState::kFixed;
    } else if (state.state == ParamState::kFree && lens_sigma > 0.0) {
      state = ParamBlockState{
          .state = ParamState::kPrior, .prior_value = neutral.at(i), .prior_sigma = lens_sigma};
    }
  }
}

}  // namespace

StageSchedule default_stage_schedule(const SolveProblem& problem) {
  StageSchedule schedule;
  const auto intrinsic_adjustable = [&](std::size_t i) {
    return i < problem.intrinsics.states.size() && adjustable(problem.intrinsics.states[i]);
  };
  Stage focal{.name = "focal", .release = {}};
  for (const std::size_t i : {std::size_t{0}, std::size_t{1}}) {
    if (intrinsic_adjustable(i)) {
      focal.release.emplace_back(kIntrinsicNames.at(i));
    }
  }
  // The first stage always exists: with nothing to release it is the plain pose and point solve.
  schedule.stages.push_back(std::move(focal));

  if (problem.lens.model) {
    for (int i = 0; i < problem.lens.model->parameter_count(); ++i) {
      const auto index = static_cast<std::size_t>(i);
      if (index < problem.lens.parameters.states.size() &&
          adjustable(problem.lens.parameters.states[index])) {
        const std::string name(problem.lens.model->parameter_name(i));
        schedule.stages.push_back(Stage{.name = "lens:" + name, .release = {name}});
      }
    }
  }
  Stage centre{.name = "principal_point", .release = {}};
  for (const std::size_t i : {std::size_t{2}, std::size_t{3}}) {
    if (intrinsic_adjustable(i)) {
      centre.release.emplace_back(kIntrinsicNames.at(i));
    }
  }
  if (!centre.release.empty()) {
    schedule.stages.push_back(std::move(centre));
  }
  return schedule;
}

Result<StagedOutput> solve_staged(const SolveProblem& problem, const StageSchedule& schedule,
                                  const SolverOptions& options) {
  if (schedule.stages.empty()) {
    return Error{"stage schedule has no stages"};
  }
  if (problem.intrinsics.states.size() != problem.intrinsics.values.size() ||
      problem.lens.parameters.states.size() != problem.lens.parameters.values.size()) {
    return Error{"parameter values and states differ in length"};
  }

  Released released;
  released.intrinsics.assign(problem.intrinsics.states.size(), false);
  released.lens.assign(problem.lens.parameters.states.size(), false);

  StagedOutput staged;
  SolveProblem current = problem;  // Values of the last accepted stage.
  bool have_accepted = false;
  double accepted_cost = 0.0;

  for (const Stage& stage : schedule.stages) {
    StageRecord record;
    record.name = stage.name;
    Released next = released;
    for (const std::string& name : stage.release) {
      bool was_adjustable = false;
      if (!release(problem, name, next, was_adjustable)) {
        return Error{"stage \"" + stage.name + "\" releases unknown parameter \"" + name + "\""};
      }
      if (was_adjustable) {
        record.released.push_back(name);
      }
    }

    SolveProblem stage_problem = current;
    apply_stage_states(problem, next, schedule.lens_regularisation_sigma, stage_problem);
    Result<SolveOutput> solved = solve(stage_problem, options);
    if (!solved.ok()) {
      return Error{"stage \"" + stage.name + "\": " + solved.error().message};
    }
    const SolveSummary& summary = solved.value().summary;
    record.initial_cost = summary.initial_cost;
    record.final_cost = summary.final_cost;
    record.iterations = summary.iterations;
    record.status = summary.status;
    if (have_accepted) {
      record.relative_improvement =
          accepted_cost > 0.0 ? (accepted_cost - summary.final_cost) / accepted_cost : 0.0;
    }
    record.accepted =
        !have_accepted || record.relative_improvement >= schedule.min_relative_improvement;
    staged.log.push_back(record);
    if (!record.accepted) {
      staged.stopped_early = true;
      break;
    }
    released = std::move(next);
    accepted_cost = summary.final_cost;
    have_accepted = true;
    current = solved.value().problem;
    staged.output = std::move(solved.value());
  }

  // Hand back the caller's states, not the per-stage ones.
  staged.output.problem.intrinsics.states = problem.intrinsics.states;
  staged.output.problem.lens.parameters.states = problem.lens.parameters.states;
  return staged;
}

nlohmann::json stage_log_to_json(const std::vector<StageRecord>& log) {
  nlohmann::json out = nlohmann::json::array();
  for (const StageRecord& record : log) {
    out.push_back({{"name", record.name},
                   {"released", record.released},
                   {"initial_cost", record.initial_cost},
                   {"final_cost", record.final_cost},
                   {"relative_improvement", record.relative_improvement},
                   {"iterations", record.iterations},
                   {"status", to_string(record.status)},
                   {"accepted", record.accepted}});
  }
  return out;
}

}  // namespace librecam
