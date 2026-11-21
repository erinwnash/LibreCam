#include "librecam/solve_log.hpp"

#include "librecam/output_guard.hpp"

#include <picosha2.h>

#include <fstream>
#include <sstream>

namespace librecam {

using nlohmann::json;

namespace {

Error fail(const std::string& message) {
  return Error{message};
}

json vec3_json(const Vec3& v) {
  return json::array({v.x(), v.y(), v.z()});
}

json pose_json(const Sophus::SE3d& pose) {
  const Eigen::Quaterniond q = pose.unit_quaternion();
  return json{{"q", {q.w(), q.x(), q.y(), q.z()}}, {"t", vec3_json(pose.translation())}};
}

Result<Sophus::SE3d> pose_from_json(const json& j) {
  const auto q = j.at("q").get<std::vector<double>>();
  const auto t = j.at("t").get<std::vector<double>>();
  if (q.size() != 4 || t.size() != 3) {
    return fail("pose needs q (4) and t (3)");
  }
  // Use the stored unit quaternion as is (no re-normalisation) so the round trip is exact.
  return Sophus::SE3d(Sophus::SO3d(Eigen::Quaterniond(q[0], q[1], q[2], q[3])),
                      Vec3(t[0], t[1], t[2]));
}

json solution_json(const SolveProblem& p) {
  json cams = json::array();
  for (const Sophus::SE3d& c : p.cameras) {
    cams.push_back(pose_json(c));
  }
  json pts = json::array();
  for (const Vec3& x : p.points) {
    pts.push_back(vec3_json(x));
  }
  return json{{"cameras", cams}, {"points", pts}, {"intrinsics", p.intrinsics.values}};
}

const char* gauge_name(GaugeKind k) {
  if (k == GaugeKind::kNone) {
    return "none";
  }
  return k == GaugeKind::kFixFirstCamera ? "fix_first_camera" : "fix_first_camera_and_scale";
}

SolveStatus status_from_name(const std::string& s) {
  if (s == "converged") return SolveStatus::kConverged;
  if (s == "no_convergence") return SolveStatus::kNoConvergence;
  return SolveStatus::kFailed;
}

}  // namespace

std::string sha256_hex(std::string_view data) {
  return picosha2::hash256_hex_string(data.begin(), data.end());
}

json problem_to_json(const SolveProblem& p) {
  json j;
  j["frames"] = p.frames;
  j["track_ids"] = p.track_ids;
  json cams = json::array();
  for (const Sophus::SE3d& c : p.cameras) {
    cams.push_back(pose_json(c));
  }
  j["cameras"] = cams;
  json pts = json::array();
  for (const Vec3& x : p.points) {
    pts.push_back(vec3_json(x));
  }
  j["points"] = pts;
  j["intrinsics"] = p.intrinsics.values;
  json states = json::array();
  for (const ParamBlockState& s : p.intrinsics.states) {
    states.push_back(json{{"state", static_cast<int>(s.state)},
                          {"prior_value", s.prior_value},
                          {"prior_sigma", s.prior_sigma}});
  }
  j["intrinsic_states"] = states;
  json obs = json::array();
  for (const ProblemObservation& o : p.observations) {
    obs.push_back(json::array({o.camera_index, o.point_index, o.uv.x(), o.uv.y(), o.weight}));
  }
  j["observations"] = obs;
  return j;
}

Result<SolveProblem> problem_from_json(const json& j) {
  SolveProblem p;
  try {
    p.frames = j.at("frames").get<std::vector<int>>();
    p.track_ids = j.at("track_ids").get<std::vector<int>>();
    for (const json& c : j.at("cameras")) {
      const auto pose = pose_from_json(c);
      if (!pose.ok()) {
        return Error{pose.error().message};
      }
      p.cameras.push_back(pose.value());
    }
    for (const json& x : j.at("points")) {
      const auto v = x.get<std::vector<double>>();
      if (v.size() != 3) {
        return fail("point needs 3 numbers");
      }
      p.points.push_back(Vec3(v[0], v[1], v[2]));
    }
    p.intrinsics.values = j.at("intrinsics").get<std::vector<double>>();
    for (const json& s : j.at("intrinsic_states")) {
      ParamBlockState st;
      st.state = static_cast<ParamState>(s.at("state").get<int>());
      st.prior_value = s.at("prior_value").get<double>();
      st.prior_sigma = s.at("prior_sigma").get<double>();
      p.intrinsics.states.push_back(st);
    }
    for (const json& o : j.at("observations")) {
      if (!o.is_array() || o.size() != 5) {
        return fail("observation needs [camera, point, u, v, weight]");
      }
      p.observations.push_back(ProblemObservation{o[0].get<int>(), o[1].get<int>(),
                                                  Vec2(o[2].get<double>(), o[3].get<double>()),
                                                  o[4].get<double>()});
    }
  } catch (const json::exception& e) {
    return fail(std::string("solve problem JSON is malformed: ") + e.what());
  }
  p.stats.observation_count = static_cast<int>(p.observations.size());
  p.stats.track_count = static_cast<int>(p.track_ids.size());
  return p;
}

std::string hash_problem(const SolveProblem& problem) {
  return sha256_hex(problem_to_json(problem).dump());
}

json options_to_json(const SolverOptions& o) {
  return json{
      {"loss", loss_config_to_json(o.loss)},         {"gauge", gauge_name(o.gauge.kind)},
      {"max_iterations", o.max_iterations},          {"num_threads", o.num_threads},
      {"function_tolerance", o.function_tolerance},  {"gradient_tolerance", o.gradient_tolerance},
      {"parameter_tolerance", o.parameter_tolerance}};
}

Result<SolverOptions> options_from_json(const json& j) {
  SolverOptions o;
  try {
    const auto loss = loss_config_from_json(j.at("loss"));
    if (!loss.ok()) {
      return Error{loss.error().message};
    }
    o.loss = loss.value();
    const std::string g = j.at("gauge").get<std::string>();
    if (g == "fix_first_camera") {
      o.gauge.kind = GaugeKind::kFixFirstCamera;
    } else if (g == "none") {
      o.gauge.kind = GaugeKind::kNone;
    } else if (g == "fix_first_camera_and_scale") {
      o.gauge.kind = GaugeKind::kFixFirstCameraAndScale;
    } else {
      return fail("unknown gauge \"" + g + "\"");
    }
    o.max_iterations = j.at("max_iterations").get<int>();
    o.num_threads = j.at("num_threads").get<int>();
    o.function_tolerance = j.at("function_tolerance").get<double>();
    o.gradient_tolerance = j.at("gradient_tolerance").get<double>();
    o.parameter_tolerance = j.at("parameter_tolerance").get<double>();
  } catch (const json::exception& e) {
    return fail(std::string("solver options JSON is malformed: ") + e.what());
  }
  return o;
}

Result<json> write_solve_log(const SolveProblem& input, const SolverOptions& options,
                             const SolveOutput& output, const std::filesystem::path& sidecar_dir) {
  const std::string hash = hash_problem(input);
  const std::string sidecar_name = "problem-" + hash.substr(0, 16) + ".json";
  // Through the output guard: the sidecar is new, or the same problem written here before by LibreCam.
  if (const Status written = write_managed_files(sidecar_dir, {ManagedFile{sidecar_name, problem_to_json(input).dump()}});
      !written.ok()) {
    return fail(written.error().message);
  }

  const SolveSummary& s = output.summary;
  json trace = json::array();
  for (const IterationRecord& r : s.trace) {
    trace.push_back(json::array({r.iteration, r.cost, r.gradient_norm, r.step_norm}));
  }
  json log;
  log["log_version"] = "0.1";
  log["librecam_version"] = std::string(version());
  log["options"] = options_to_json(options);
  log["input"] = json{{"hash", hash},
                      {"sidecar", sidecar_name},
                      {"cameras", input.cameras.size()},
                      {"points", input.points.size()},
                      {"observations", input.observations.size()}};
  log["summary"] = json{{"status", to_string(s.status)}, {"message", s.message},
                        {"iterations", s.iterations},    {"initial_cost", s.initial_cost},
                        {"final_cost", s.final_cost},    {"rms_px", s.rms_px}};
  log["trace"] = trace;
  log["output_hash"] = sha256_hex(solution_json(output.problem).dump());
  return log;
}

Result<ReplayResult> replay_solve(const json& log, const std::filesystem::path& sidecar_dir) {
  try {
    const std::string hash = log.at("input").at("hash").get<std::string>();
    const std::string sidecar = log.at("input").at("sidecar").get<std::string>();
    std::ifstream in(sidecar_dir / sidecar, std::ios::binary);
    if (!in) {
      return fail("sidecar file is missing: " + (sidecar_dir / sidecar).string());
    }
    std::ostringstream buf;
    buf << in.rdbuf();
    const json pj = json::parse(buf.str(), nullptr, /*allow_exceptions=*/false);
    if (pj.is_discarded()) {
      return fail("sidecar file is not valid JSON");
    }
    const auto problem = problem_from_json(pj);
    if (!problem.ok()) {
      return Error{problem.error().message};
    }
    if (hash_problem(problem.value()) != hash) {
      return fail("sidecar hash does not match the log (input changed or corrupted)");
    }
    const auto options = options_from_json(log.at("options"));
    if (!options.ok()) {
      return Error{options.error().message};
    }
    const auto solved = solve(problem.value(), options.value());
    if (!solved.ok()) {
      return Error{solved.error().message};
    }
    ReplayResult r;
    r.output = solved.value();
    r.identical_to_log = sha256_hex(solution_json(r.output.problem).dump()) ==
                         log.at("output_hash").get<std::string>();
    return r;
  } catch (const json::exception& e) {
    return fail(std::string("solve log is malformed: ") + e.what());
  }
}

}  // namespace librecam
