#include "librecam/lens_model.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "lens/anamorphic.hpp"
#include "lens/brown_conrady.hpp"
#include "lens/division.hpp"
#include "lens/fisheye.hpp"
#include "lens/rational.hpp"
#include "lens/smooth_warp.hpp"
#include "lens/tilt_shift.hpp"

namespace librecam {

std::vector<double> LensModel::default_parameters() const {
  const auto metas = parameters();
  std::vector<double> defaults;
  defaults.reserve(metas.size());
  for (const LensParamMeta& meta : metas) {
    defaults.push_back(meta.default_value);
  }
  return defaults;
}

bool LensModel::parameters_within_bounds(const double* params) const {
  const auto metas = parameters();
  if (metas.empty()) {
    return true;
  }
  if (params == nullptr) {
    return false;
  }
  for (std::size_t i = 0; i < metas.size(); ++i) {
    const double val = params[i];
    if (!std::isfinite(val) || val < metas[i].min_value || val > metas[i].max_value) {
      return false;
    }
  }
  return true;
}

ParamBlock make_lens_param_block(const LensModel& model) {
  ParamBlock block;
  block.values = model.default_parameters();
  block.states.assign(block.values.size(), ParamBlockState{});
  return block;
}

namespace {

class IdentityLensModel final : public LensModel {
 public:
  [[nodiscard]] std::string_view id() const override {
    return "identity";
  }

  [[nodiscard]] int version() const override {
    return 1;
  }

  [[nodiscard]] int parameter_count() const override {
    return 0;
  }

  [[nodiscard]] std::span<const LensParamMeta> parameters() const override {
    return {};
  }

  ValidityDomain validity_domain(const double* /*params*/) const override {
    constexpr double kMaxRadius = 10.0;
    return ValidityDomain{
        .max_undistorted_radius = kMaxRadius,
        .max_distorted_radius = kMaxRadius,
        .max_angle_rad = std::atan(kMaxRadius),
    };
  }

  bool distort(const double* params, const Vec2& undistorted, Vec2& distorted, double* /*d_params*/,
               double* d_point) const override {
    if (!is_valid_undistorted(params, undistorted)) {
      return false;
    }
    distorted = undistorted;
    if (d_point != nullptr) {
      d_point[0] = 1.0;
      d_point[1] = 0.0;
      d_point[2] = 0.0;
      d_point[3] = 1.0;
    }
    return true;
  }

  bool undistort(const double* params, const Vec2& distorted, Vec2& undistorted) const override {
    if (!is_valid_distorted(params, distorted)) {
      return false;
    }
    undistorted = distorted;
    return true;
  }
};

class LensCameraModel final : public CameraModel {
 public:
  explicit LensCameraModel(std::shared_ptr<const LensModel> lens)
      : lens_(lens != nullptr ? std::move(lens)
                              : std::shared_ptr<const LensModel>(make_identity_lens_model())) {}

  [[nodiscard]] std::string_view id() const override {
    return lens_->id();
  }

  [[nodiscard]] int parameter_count() const override {
    return 4 + lens_->parameter_count();
  }

  [[nodiscard]] std::string_view parameter_name(int index) const override {
    static constexpr std::array<std::string_view, 4> kIntrinsicNames = {"fx", "fy", "cx", "cy"};
    if (index < 4) {
      return kIntrinsicNames.at(static_cast<std::size_t>(index));
    }
    return lens_->parameter_name(index - 4);
  }

  bool project(const double* params, const Vec3& point_cam, Vec2& pixel, double* d_params,
               double* d_point) const override {
    if (!point_cam.allFinite() || point_cam.z() <= 0.0) {
      return false;
    }
    const double fx = params[0];
    const double fy = params[1];
    const double cx = params[2];
    const double cy = params[3];
    const double inv_z = 1.0 / point_cam.z();
    const Vec2 u_norm(point_cam.x() * inv_z, point_cam.y() * inv_z);

    const int n_lens = lens_->parameter_count();
    const double* lens_params = n_lens > 0 ? (params + 4) : nullptr;

    constexpr std::size_t kMaxStackLensParams = 64;
    std::array<double, 2U * kMaxStackLensParams> stack_d_lens{};
    std::vector<double> heap_d_lens;
    double* d_lens_params = nullptr;
    if (d_params != nullptr && n_lens > 0) {
      const auto n_lens_sz = static_cast<std::size_t>(n_lens);
      if (n_lens_sz <= kMaxStackLensParams) {
        d_lens_params = stack_d_lens.data();
      } else {
        heap_d_lens.resize(2U * n_lens_sz);
        d_lens_params = heap_d_lens.data();
      }
    }

    std::array<double, 4> d_lens_point{};
    double* d_lens_point_ptr = d_point != nullptr ? d_lens_point.data() : nullptr;

    Vec2 d_norm = Vec2::Zero();
    if (!lens_->distort(lens_params, u_norm, d_norm, d_lens_params, d_lens_point_ptr)) {
      return false;
    }

    pixel = normalized_to_pixel(Intrinsics{.fx = fx, .fy = fy, .cx = cx, .cy = cy}, d_norm);

    if (d_params != nullptr) {
      const int total_params = 4 + n_lens;
      // Row 0: u = fx * xd + cx
      d_params[0] = d_norm.x();
      d_params[1] = 0.0;
      d_params[2] = 1.0;
      d_params[3] = 0.0;
      for (int j = 0; j < n_lens; ++j) {
        d_params[4 + j] = fx * d_lens_params[j];
      }
      // Row 1: v = fy * yd + cy
      d_params[total_params + 0] = 0.0;
      d_params[total_params + 1] = d_norm.y();
      d_params[total_params + 2] = 0.0;
      d_params[total_params + 3] = 1.0;
      for (int j = 0; j < n_lens; ++j) {
        d_params[total_params + 4 + j] = fy * d_lens_params[n_lens + j];
      }
    }

    if (d_point != nullptr) {
      const double inv_z2 = inv_z * inv_z;
      const double dxu_dx = inv_z;
      const double dxu_dz = -point_cam.x() * inv_z2;
      const double dyu_dy = inv_z;
      const double dyu_dz = -point_cam.y() * inv_z2;

      const double dxd_dx = d_lens_point[0] * dxu_dx;
      const double dxd_dy = d_lens_point[1] * dyu_dy;
      const double dxd_dz = d_lens_point[0] * dxu_dz + d_lens_point[1] * dyu_dz;

      const double dyd_dx = d_lens_point[2] * dxu_dx;
      const double dyd_dy = d_lens_point[3] * dyu_dy;
      const double dyd_dz = d_lens_point[2] * dxu_dz + d_lens_point[3] * dyu_dz;

      d_point[0] = fx * dxd_dx;
      d_point[1] = fx * dxd_dy;
      d_point[2] = fx * dxd_dz;
      d_point[3] = fy * dyd_dx;
      d_point[4] = fy * dyd_dy;
      d_point[5] = fy * dyd_dz;
    }

    return true;
  }

  Vec3 unproject(const double* params, const Vec2& pixel) const override {
    const Intrinsics k{.fx = params[0], .fy = params[1], .cx = params[2], .cy = params[3]};
    const Vec2 d_norm = pixel_to_normalized(k, pixel);
    const double* lens_params = lens_->parameter_count() > 0 ? (params + 4) : nullptr;
    Vec2 u_norm = d_norm;
    if (!lens_->undistort(lens_params, d_norm, u_norm)) {
      u_norm = d_norm;
    }
    return Vec3(u_norm.x(), u_norm.y(), 1.0).normalized();
  }

 private:
  std::shared_ptr<const LensModel> lens_;
};

struct ParsedModelSpec {
  std::string_view base_id;
  std::optional<int> version;
};

Result<ParsedModelSpec> parse_model_spec(std::string_view spec) {
  if (spec.empty()) {
    return Error{"lens model id must not be empty"};
  }
  const std::size_t at_pos = spec.find('@');
  if (at_pos == std::string_view::npos) {
    return ParsedModelSpec{.base_id = spec, .version = std::nullopt};
  }
  const std::string_view base = spec.substr(0, at_pos);
  const std::string_view suffix = spec.substr(at_pos + 1);
  if (base.empty() || suffix.size() < 2 || suffix[0] != 'v') {
    return Error{"invalid versioned lens model spec '" + std::string(spec) +
                 "' (expected '<id>@v<version>')"};
  }
  const std::string_view digits = suffix.substr(1);
  int parsed_version = 0;
  const auto [ptr, ec] =
      std::from_chars(digits.data(), digits.data() + digits.size(), parsed_version);
  if (ec != std::errc{} || ptr != digits.data() + digits.size() || parsed_version < 1) {
    return Error{"invalid version number in lens model spec '" + std::string(spec) + "'"};
  }
  return ParsedModelSpec{.base_id = base, .version = parsed_version};
}

}  // namespace

std::unique_ptr<LensModel> make_identity_lens_model() {
  return std::make_unique<IdentityLensModel>();
}

std::unique_ptr<CameraModel> make_camera_model_with_lens(std::shared_ptr<const LensModel> lens) {
  return std::make_unique<LensCameraModel>(std::move(lens));
}

LensModelRegistry LensModelRegistry::with_builtins() {
  LensModelRegistry registry;

  // Every built-in family is registered under its canonical string id at formulation version 1 so
  // that a profile's model id resolves to a concrete model. Families with a variable order are
  // registered at their default order; profiles of other orders are checked by `lens_profile`.
  struct Entry {
    const char* id;
    LensModelRegistry::Factory factory;
  };
  std::vector<Entry> entries;
  entries.push_back({.id = "identity", .factory = []() -> std::unique_ptr<LensModel> {
                       return make_identity_lens_model();
                     }});
  entries.push_back({.id = "brown_conrady", .factory = []() -> std::unique_ptr<LensModel> {
                       auto created = make_brown_conrady_lens_model(kBrownConradyDefaultOrder);
                       return created.ok() ? std::move(created.value()) : nullptr;
                     }});
  entries.push_back({.id = "division", .factory = []() -> std::unique_ptr<LensModel> {
                       auto created = make_division_lens_model(kDivisionDefaultOrder);
                       return created.ok() ? std::move(created.value()) : nullptr;
                     }});
  entries.push_back({.id = "rational", .factory = []() -> std::unique_ptr<LensModel> {
                       return make_rational_lens_model();
                     }});
  entries.push_back({.id = "anamorphic", .factory = []() -> std::unique_ptr<LensModel> {
                       return make_anamorphic_lens_model();
                     }});
  entries.push_back({.id = "smooth_warp", .factory = []() -> std::unique_ptr<LensModel> {
                       auto created = make_smooth_warp_lens_model();
                       return created.ok() ? std::move(created.value()) : nullptr;
                     }});
  entries.push_back({.id = "tilt_shift", .factory = []() -> std::unique_ptr<LensModel> {
                       return make_tilt_shift_lens_model();
                     }});
  // One registration per fisheye base projection.
  const std::array<std::pair<FisheyeBase, const char*>, 4> fisheyes = {
      {{FisheyeBase::kEquidistant, "fisheye_equidistant"},
       {FisheyeBase::kEquisolid, "fisheye_equisolid"},
       {FisheyeBase::kStereographic, "fisheye_stereographic"},
       {FisheyeBase::kOrthographic, "fisheye_orthographic"}}};
  for (const auto& [base, id] : fisheyes) {
    entries.push_back({.id = id, .factory = [base]() -> std::unique_ptr<LensModel> {
                         return make_fisheye_lens_model(base);
                       }});
  }

  for (Entry& entry : entries) {
    // Ids are unique literals above, so registration cannot fail.
    const Status status = registry.register_model(entry.id, 1, std::move(entry.factory));
    (void)status;
  }
  // Brown-Conrady version 2 (a third radial term) and anamorphic version 2 (angular terms): new fits take it, projects and profiles saved with version 1 keep it.
  const Status v2 = registry.register_model("anamorphic", 2, []() -> std::unique_ptr<LensModel> {
    return make_anamorphic_lens_model(2);
  });
  (void)v2;
  const Status bc2 = registry.register_model("brown_conrady", 2, []() -> std::unique_ptr<LensModel> {
    return make_brown_conrady_v2_lens_model();
  });
  (void)bc2;
  return registry;
}

Status LensModelRegistry::register_model(std::string_view id, int version, Factory factory) {
  if (id.empty()) {
    return Error{"lens model id must not be empty"};
  }
  if (id.find('@') != std::string_view::npos) {
    return Error{"lens model id '" + std::string(id) + "' must not contain '@'"};
  }
  if (version < 1) {
    return Error{"lens model version must be >= 1"};
  }
  if (!factory) {
    return Error{"lens model factory must not be empty"};
  }
  if (contains(id, version)) {
    return Error{"lens model '" + std::string(id) + "@v" + std::to_string(version) +
                 "' is already registered"};
  }
  factories_.push_back(RegisteredFactory{
      .id = std::string(id),
      .version = version,
      .factory = std::move(factory),
  });
  return ok_status();
}

Status LensModelRegistry::register_model(Factory factory) {
  if (!factory) {
    return Error{"lens model factory must not be empty"};
  }
  const std::unique_ptr<LensModel> prototype = factory();
  if (!prototype) {
    return Error{"lens model factory returned nullptr"};
  }
  return register_model(prototype->id(), prototype->version(), std::move(factory));
}

bool LensModelRegistry::contains(std::string_view id) const {
  const auto parsed = parse_model_spec(id);
  if (!parsed.ok()) {
    return false;
  }
  if (parsed.value().version.has_value()) {
    return contains(parsed.value().base_id, *parsed.value().version);
  }
  return std::ranges::any_of(
      factories_, [&](const RegisteredFactory& f) { return f.id == parsed.value().base_id; });
}

bool LensModelRegistry::contains(std::string_view id, int version) const {
  return std::ranges::any_of(
      factories_, [&](const RegisteredFactory& f) { return f.id == id && f.version == version; });
}

Result<int> LensModelRegistry::latest_version(std::string_view id) const {
  int best = -1;
  for (const RegisteredFactory& f : factories_) {
    if (f.id == id && f.version > best) {
      best = f.version;
    }
  }
  if (best < 1) {
    return Error{"unknown lens model '" + std::string(id) + "'"};
  }
  return best;
}

Result<std::unique_ptr<LensModel>> LensModelRegistry::create(std::string_view id) const {
  const auto parsed = parse_model_spec(id);
  if (!parsed.ok()) {
    return parsed.error();
  }
  if (parsed.value().version.has_value()) {
    return create(parsed.value().base_id, *parsed.value().version);
  }
  const auto ver = latest_version(parsed.value().base_id);
  if (!ver.ok()) {
    return ver.error();
  }
  return create(parsed.value().base_id, ver.value());
}

Result<std::unique_ptr<LensModel>> LensModelRegistry::create(std::string_view id,
                                                             int version) const {
  for (const RegisteredFactory& f : factories_) {
    if (f.id == id && f.version == version) {
      std::unique_ptr<LensModel> instance = f.factory();
      if (!instance) {
        return Error{"factory for '" + std::string(id) + "@v" + std::to_string(version) +
                     "' returned nullptr"};
      }
      return instance;
    }
  }
  if (contains(id)) {
    return Error{"unknown version v" + std::to_string(version) + " for lens model '" +
                 std::string(id) + "'"};
  }
  return Error{"unknown lens model '" + std::string(id) + "'"};
}

std::vector<LensModelEntry> LensModelRegistry::entries() const {
  std::vector<LensModelEntry> out;
  out.reserve(factories_.size());
  for (const RegisteredFactory& f : factories_) {
    out.push_back(LensModelEntry{.id = f.id, .version = f.version});
  }
  std::ranges::sort(out, [](const LensModelEntry& a, const LensModelEntry& b) {
    if (a.id != b.id) {
      return a.id < b.id;
    }
    return a.version < b.version;
  });
  return out;
}

const LensModelRegistry& builtin_lens_registry() {
  static const LensModelRegistry builtins = LensModelRegistry::with_builtins();
  return builtins;
}

Result<std::unique_ptr<LensModel>> make_lens_model(std::string_view id) {
  return builtin_lens_registry().create(id);
}

Result<std::unique_ptr<LensModel>> make_lens_model_for_count(std::string_view id, std::size_t count) {
  auto latest = make_lens_model(id);
  if (!latest.ok() || static_cast<std::size_t>(latest.value()->parameter_count()) == count) {
    return latest;
  }
  for (int v = latest.value()->version() - 1; v >= 1; --v) {
    auto older = make_lens_model(id, v);
    if (older.ok() && static_cast<std::size_t>(older.value()->parameter_count()) == count) {
      return older;
    }
  }
  return latest;
}

Result<std::unique_ptr<LensModel>> make_lens_model(std::string_view id, int version) {
  return builtin_lens_registry().create(id, version);
}

}  // namespace librecam
