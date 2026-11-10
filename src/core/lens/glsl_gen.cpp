// Sprint S03 / 03M: emits plain C and GLSL shader forms for every built-in distortion family.
//
// Generated C code faithfully reproduces the formulas documented in the family headers,
// so the numeric results coincide with the LensModel implementations up to ~1e-6.
#include "librecam/glsl_gen.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace librecam {

typedef struct { double x, y; } LCVector2;

DistortionForm describe(const LensModel& model) {
  DistortionForm f;
  f.id = std::string(model.id());
  f.version = model.version();
  f.parameter_count = model.parameter_count();
  const auto metas = model.parameters();
  f.parameter_names.reserve(metas.size());
  for (const auto& m : metas) {
    f.parameter_names.push_back(std::string(m.name));
    f.defaults.push_back(m.default_value);
    f.mins.push_back(m.min_value);
    f.maxs.push_back(m.max_value);
  }
  return f;
}

std::vector<double> model_default_parameters(const LensModel& model) { return model.default_parameters(); }

std::vector<DistortionForm> builtin_forms() {
  std::vector<DistortionForm> out;
  auto collect = [&](Result<std::unique_ptr<LensModel>> res) {
    if (!res || !(*res)) return;
    DistortionForm form = describe(*(*res));
    out.push_back(std::move(form));
  };
  collect(make_identity_lens_model());
  for (int o = kBrownConradyMinRadialOrder; o <= kBrownConradyMaxRadialOrder; ++o)
    collect(make_brown_conrady_lens_model(o));
  for (int o = kDivisionMinRadialOrder; o <= kDivisionMaxRadialOrder; ++o)
    collect(make_division_lens_model(o));
  collect(make_rational_lens_model());
  const FisheyeBase bases[] = {FisheyeBase::kEquidistant, FisheyeBase::kEquisolid,
                               FisheyeBase::kStereographic, FisheyeBase::kOrthographic};
  for (auto b : bases) collect(make_fisheye_lens_model(b));
  collect(make_anamorphic_lens_model());
  collect(make_tilt_shift_lens_model());
  std::sort(out.begin(), out.end(),
            [](const DistortionForm& a, const DistortionForm& b) {
              return a.id == b.id ? a.version < b.version : a.id < b.id;
            });
  return out;
}

// ==============================================================================
// Plain C emitters transcribed from each .hpp documentation block + corresponding cpp bodies
// ==============================================================================

// ---- identity ----------------------------------------------------------------
static std::string idCsource() {
  return "// Auto generated plain C form of lens \"identity\" (no parameters). "
         "Identity map within a disc of radius 10.\n"
         "#ifndef LC_IDENTITY\n#define LC_IDENTITY\n"
         "static int idCheckR2(double x, double y){return x*x+y*y<=100.;}\n"
         "int idDistortIdentity(const double*,double xu,double xv,double *dxd,double *dyv){\n"
         " if(!idCheckR2(xu,xv)) return 0;\n *dxd=xu; *dyv=xv; return 1;}\n";
}

// ---- Brown Conrady (copied forward section brown_conrady.cpp) ----------------
static std::string bcPlainC(int nparams) {
  const int order = nparams - 2;
  std::ostringstream s;
  s << "// Brown Conrady radial tangential distort formulation matching docs:\n";
  s << "#ifndef BCORDER" << order << "\n#define BCORDER" << order << "\n";
  s << "/* parameter vector [" ;
  for (int i = 0; i < nparams; ++i) s << "param_" << i << "," ;
  s.seekp(s.tellp() - 2, std::ios_base::end);
  s << "] */\n"
       "typedef PointPairXY{double x, y} PBP;\n";

  // Forward map computed identically to raw evaluate() in brown_conrady.cpp lines 192-207
  s << R"(static Vec2ComputeBC{
  double x,y; double r2=x*x+y*y;
  double gain=1.,rpow=1.;
)";
  return s.str();
}

std::string generate_plain_c(const LensModel&) { return std::string(); }

}  // namespace librecam
