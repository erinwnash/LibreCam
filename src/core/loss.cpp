#include "librecam/loss.hpp"

namespace librecam {

const char* to_string(LossKind kind) {
  switch (kind) {
    case LossKind::kNone:
      return "none";
    case LossKind::kHuber:
      return "huber";
    case LossKind::kCauchy:
      return "cauchy";
    case LossKind::kTukey:
      return "tukey";
  }
  return "none";
}

ceres::LossFunction* make_loss(const LossConfig& config) {
  switch (config.kind) {
    case LossKind::kNone:
      return nullptr;
    case LossKind::kHuber:
      return new ceres::HuberLoss(config.scale_px);
    case LossKind::kCauchy:
      return new ceres::CauchyLoss(config.scale_px);
    case LossKind::kTukey:
      return new ceres::TukeyLoss(config.scale_px);
  }
  return nullptr;
}

nlohmann::json loss_config_to_json(const LossConfig& config) {
  return nlohmann::json{{"kind", to_string(config.kind)}, {"scale_px", config.scale_px}};
}

Result<LossConfig> loss_config_from_json(const nlohmann::json& j) {
  if (!j.is_object() || !j.contains("kind") || !j["kind"].is_string() || !j.contains("scale_px") ||
      !j["scale_px"].is_number()) {
    return Error{"loss config needs a string kind and a numeric scale_px"};
  }
  const std::string kind = j["kind"].get<std::string>();
  LossConfig out;
  bool found = false;
  for (const LossKind k :
       {LossKind::kNone, LossKind::kHuber, LossKind::kCauchy, LossKind::kTukey}) {
    if (kind == to_string(k)) {
      out.kind = k;
      found = true;
    }
  }
  if (!found) {
    return Error{"unknown loss kind \"" + kind + "\" (none, huber, cauchy or tukey)"};
  }
  out.scale_px = j["scale_px"].get<double>();
  if (!(out.scale_px > 0.0)) {
    return Error{"loss scale_px must be positive"};
  }
  return out;
}

}  // namespace librecam
