#pragma once

#include <ceres/ceres.h>

#include <memory>

#include "librecam/camera_model.hpp"
#include "librecam/lens_model.hpp"

namespace librecam {

/// One parameter of the delivered undistorted workflow: which family of distortion maps a shot,
/// plus its scalar parameter values (in `model->parameters()` order) and the per-parameter preset
/// (fixed, fine adjust or unknown) controlling whether the optimiser may move it.
struct LensBlock {
  std::shared_ptr<const LensModel> model;  ///< Null model means the ideal (undistorted) plate.
  ParamBlock parameters;  ///< Length == model->parameter_count(); named by the model.

  [[nodiscard]] int parameter_count() const {
    return model ? model->parameter_count() : static_cast<int>(parameters.values.size());
  }

  void fix(int index) {
    parameters.fix(index);
  }
  void set_prior(int index, double value, double sigma) {
    parameters.set_prior(index, value, sigma);
  }
  int free_count() const {
    return parameters.free_count();
  }
};

/// Build a LensBlock for the model using its default (neutral/identity) parameters, every
/// parameter free. Fails when the model is null (an empty model is treated as the identity lens).
[[nodiscard]] LensBlock make_lens_block(std::shared_ptr<const LensModel> model);

/// Hold the fixed entries of a lens or intrinsic block constant in the optimiser: a whole block is
/// pinned when all of its parameters are fixed, a subset manifold is used when only a subset is.
void apply_lens_states(ceres::Problem& problem, double* values,
                       const std::vector<ParamBlockState>& states);

}  // namespace librecam
