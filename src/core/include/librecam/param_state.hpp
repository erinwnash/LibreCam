#pragma once

#include <ceres/ceres.h>

#include <cmath>

#include "librecam/camera_model.hpp"

namespace librecam {

/// User-facing control for a camera parameter, matching the conventional fixed / fine adjust /
/// unknown choice. Each preset is a Gaussian prior with a different strength.
enum class ParamPreset {
  kFixed,       ///< Known exactly: held constant.
  kFineAdjust,  ///< Approximately known: refined near the entered value (tight prior).
  kUnknown,     ///< No idea: free, with only a very weak prior.
};

/// Default prior sigma for a preset, given a characteristic scale of the parameter (for example
/// the value itself for a focal length, or the image width for a principal point).
inline double preset_sigma(ParamPreset preset, double scale) {
  switch (preset) {
    case ParamPreset::kFixed:
      return 0.0;
    case ParamPreset::kFineAdjust:
      return 0.02 * std::abs(scale);
    case ParamPreset::kUnknown:
      return 10.0 * std::abs(scale);
  }
  return 0.0;
}

/// Apply a preset to one parameter of a block. `value` is the entered value; `scale` is the
/// characteristic size used to derive sigma.
inline void apply_preset(ParamBlock& block, int index, ParamPreset preset, double value,
                         double scale) {
  block.values.at(static_cast<std::size_t>(index)) = value;
  if (preset == ParamPreset::kFixed) {
    block.fix(index);
  } else {
    block.set_prior(index, value, preset_sigma(preset, scale));
  }
}

/// Gaussian prior on one element of a parameter block: residual = (x[index] - value) / sigma.
class PriorCost {
 public:
  PriorCost(int index, double value, double sigma)
      : index_(index), value_(value), inv_sigma_(1.0 / sigma) {}

  template <typename T>
  bool operator()(const T* block, T* residual) const {
    residual[0] = (block[index_] - T(value_)) * T(inv_sigma_);
    return true;
  }

  template <int N>
  static ceres::CostFunction* create(int index, double value, double sigma) {
    return new ceres::AutoDiffCostFunction<PriorCost, 1, N>(new PriorCost(index, value, sigma));
  }

 private:
  int index_;
  double value_;
  double inv_sigma_;
};

}  // namespace librecam
