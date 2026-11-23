#include "librecam/lens_block.hpp"

namespace librecam {

LensBlock make_lens_block(std::shared_ptr<const LensModel> model) {
  LensBlock block;
  if (!model) {
    block.model = std::shared_ptr<const LensModel>(make_identity_lens_model());
  } else {
    block.model = model;
  }
  block.parameters = make_lens_param_block(*block.model);
  return block;
}

// Hold the fixed entries of a param block constant in the optimiser: the block is pinned entirely
// when all of its entries are kFixed, a subset manifold is used when only some of them are fixed.
template <typename StatesT>
void apply_param_states(ceres::Problem& problem, double* values, const StatesT& states) {
  std::vector<int> fixed;
  for (std::size_t i = 0; i < states.size(); ++i) {
    if (states[i].state == ParamState::kFixed) {
      fixed.push_back(static_cast<int>(i));
    }
  }
  const int total = static_cast<int>(states.size());
  if (fixed.empty() || !problem.HasParameterBlock(values)) {
    return;
  }
  if (fixed.size() == total) {
    problem.SetParameterBlockConstant(values);
  } else {
    problem.SetManifold(values, new ceres::SubsetManifold(total, fixed));
  }
}

void apply_lens_states(ceres::Problem& problem, double* values,
                       const std::vector<ParamBlockState>& states) {
  apply_param_states(problem, values, states);
}

}  // namespace librecam
