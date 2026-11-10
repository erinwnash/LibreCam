// librecam::glsl_gen - Sprint S03 / Plan 03M shader forms of every built-in distortion.
//
// Produces the plain C and GLSL definitions used by OFX plugin + viewer sharing one set.
#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace librecam {

class LensModel;

struct DistortionForm {
  std::string id;
  int version = 1;
  int parameter_count = 0;
  std::vector<std::string> parameter_names;
  std::vector<double> defaults;
  std::vector<double> mins;
  std::vector<double> maxs;
};

DistortionForm describe(const LensModel& model);
std::vector<double> model_default_parameters(const LensModel& model);
std::vector<DistortionForm> builtin_forms();

std::string generate_plain_c(const LensModel& model);
std::string generate_glsl(const LensModel& model);

}  // namespace librecam
