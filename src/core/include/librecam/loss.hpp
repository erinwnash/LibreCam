#pragma once

#include <ceres/ceres.h>

#include <nlohmann/json.hpp>

#include "librecam/result.hpp"

namespace librecam {

/// kTukey is redescending (zero influence beyond the scale), so it needs a good starting point;
/// use it only for refinement after a Huber / Cauchy pass.
enum class LossKind { kNone, kHuber, kCauchy, kTukey };

/// Robust loss applied to pixel residuals. scale_px is the residual size (in pixels) at which the
/// loss starts to down-weight an observation.
struct LossConfig {
  LossKind kind = LossKind::kNone;
  double scale_px = 1.0;
};

const char* to_string(LossKind kind);

/// New Ceres loss function (owned by the caller / Ceres problem), or nullptr for kNone.
ceres::LossFunction* make_loss(const LossConfig& config);

/// Serialisation for the solve log.
nlohmann::json loss_config_to_json(const LossConfig& config);
Result<LossConfig> loss_config_from_json(const nlohmann::json& j);

}  // namespace librecam
