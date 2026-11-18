// Python bindings (nanobind). The core library never throws; this layer turns failed Results into
// Python exceptions and hands bulk numeric data to NumPy without copying.

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "librecam/problem.hpp"
#include "librecam/project.hpp"
#include "librecam/solver.hpp"
#include "librecam/version.hpp"

namespace nb = nanobind;

namespace {

[[noreturn]] void raise_value_error(const std::string& message) {
  throw nb::value_error(message.c_str());
}

librecam::Project parse_or_raise(const std::string& json_text) {
  auto r = librecam::parse_project(json_text);
  if (!r.ok()) {
    raise_value_error(r.error().message);
  }
  return std::move(r.value());
}

// Wrap a vector in a 1-D NumPy array without copying; the capsule owns the vector.
nb::object vector_to_numpy(std::vector<double>&& values) {
  auto* owner = new std::vector<double>(std::move(values));
  nb::capsule capsule(owner, [](void* p) noexcept { delete static_cast<std::vector<double>*>(p); });
  const std::size_t shape[1] = {owner->size()};
  return nb::cast(nb::ndarray<nb::numpy, double, nb::ndim<1>>(owner->data(), 1, shape, capsule));
}

}  // namespace

#ifdef LIBRECAM_PYTHON_SESSION
void bind_session(nb::module_& m);  // session_bindings.cpp: the shot as a Python object
#endif

NB_MODULE(librecam, m) {
  m.doc() = "LibreCam: open source match-move tracker core bindings";
#ifdef LIBRECAM_PYTHON_SESSION
  bind_session(m);
#endif
  m.def("version", []() { return std::string(librecam::version()); }, "Library version string.");

  m.def(
      "normalize_project",
      [](const std::string& json_text) {
        // Validates and re-serialises: unknown fields are preserved, formatting is canonical.
        return librecam::serialize_project(parse_or_raise(json_text));
      },
      nb::arg("project_json"), "Validate a project JSON string and return it in canonical form.");

  m.def(
      "solve",
      [](const std::string& project_json, const std::string& loss, double loss_scale_px,
         int max_iterations, bool fix_intrinsics) {
        librecam::Project project = parse_or_raise(project_json);
        auto problem = librecam::build_problem(project);
        if (!problem.ok()) {
          raise_value_error(problem.error().message);
        }
        if (fix_intrinsics) {
          for (int i = 0; i < 4; ++i) {
            problem.value().intrinsics.fix(i);
          }
        }
        librecam::SolverOptions options;
        options.max_iterations = max_iterations;
        const auto loss_config = librecam::loss_config_from_json(
            nlohmann::json{{"kind", loss}, {"scale_px", loss_scale_px}});
        if (!loss_config.ok()) {
          raise_value_error(loss_config.error().message);
        }
        options.loss = loss_config.value();

        librecam::Result<librecam::SolveOutput> solved = librecam::Error{"not run"};
        {
          nb::gil_scoped_release release;  // the solve can take a long time
          solved = librecam::solve(problem.value(), options);
        }
        if (!solved.ok()) {
          throw std::runtime_error(solved.error().message);
        }
        librecam::SolveOutput& out = solved.value();
        const std::string solved_json =
            librecam::serialize_project(librecam::apply_solution(project, out));

        nb::dict summary;
        summary["status"] = librecam::to_string(out.summary.status);
        summary["iterations"] = out.summary.iterations;
        summary["initial_cost"] = out.summary.initial_cost;
        summary["final_cost"] = out.summary.final_cost;
        summary["rms_px"] = out.summary.rms_px;
        summary["seconds"] = out.summary.seconds;
        summary["residuals_px"] = vector_to_numpy(std::move(out.summary.residuals_px));
        return nb::make_tuple(solved_json, summary);
      },
      nb::arg("project_json"), nb::arg("loss") = "none", nb::arg("loss_scale_px") = 2.0,
      nb::arg("max_iterations") = 100, nb::arg("fix_intrinsics") = false,
      "Bundle-adjust a project (needs initial poses and points). Returns (solved_project_json, "
      "summary dict); residuals_px is a NumPy array with 2 values per observation.");
}
