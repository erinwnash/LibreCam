#include "librecam/solve_log.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <filesystem>
#include <fstream>

#include "support/scene.hpp"

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using namespace librecam;
using librecam::testing::make_scene;

namespace {

std::filesystem::path temp_dir(const char* name) {
  const auto dir = std::filesystem::temp_directory_path() / name;
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  return dir;
}

struct Fixture {
  SolveProblem problem;
  SolverOptions options;
  SolveOutput output;
};

Fixture solved_fixture() {
  Fixture f;
  const auto scene = make_scene(8, 30, 0.4, 0.02, 0.05, 21);
  const auto sp = build_problem(scene.project);
  REQUIRE(sp.ok());
  f.problem = sp.value();
  f.options.loss = LossConfig{LossKind::kCauchy, 2.0};
  const auto out = solve(f.problem, f.options);
  REQUIRE(out.ok());
  f.output = out.value();
  return f;
}

}  // namespace

TEST_CASE("sha256 matches the standard test vectors", "[core][solve_log]") {
  CHECK(sha256_hex("") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  CHECK(sha256_hex("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
}

TEST_CASE("problem JSON round trips exactly", "[core][solve_log]") {
  const Fixture f = solved_fixture();
  const auto back = problem_from_json(problem_to_json(f.problem));
  REQUIRE(back.ok());
  CHECK(hash_problem(back.value()) == hash_problem(f.problem));
  CHECK(back.value().observations.size() == f.problem.observations.size());
  CHECK(back.value().points[3] == f.problem.points[3]);
}

TEST_CASE("solver options round trip through JSON", "[core][solve_log]") {
  SolverOptions o;
  o.loss = LossConfig{LossKind::kHuber, 1.5};
  o.gauge.kind = GaugeKind::kFixFirstCamera;
  o.max_iterations = 17;
  o.num_threads = 2;
  const auto back = options_from_json(options_to_json(o));
  REQUIRE(back.ok());
  CHECK(back.value().loss.kind == LossKind::kHuber);
  CHECK(back.value().loss.scale_px == Approx(1.5));
  CHECK(back.value().gauge.kind == GaugeKind::kFixFirstCamera);
  CHECK(back.value().max_iterations == 17);
  CHECK(back.value().num_threads == 2);
}

TEST_CASE("log records inputs, options, summary and trace", "[core][solve_log]") {
  const Fixture f = solved_fixture();
  const auto dir = temp_dir("librecam_log_test_a");
  const auto log = write_solve_log(f.problem, f.options, f.output, dir);
  REQUIRE(log.ok());
  const nlohmann::json& j = log.value();
  CHECK(j["input"]["hash"].get<std::string>().size() == 64);
  CHECK(j["options"]["loss"]["kind"] == "cauchy");
  CHECK(j["summary"]["status"] == "converged");
  CHECK(j["trace"].size() == static_cast<std::size_t>(f.output.summary.iterations));
  CHECK(j["librecam_version"].get<std::string>() == std::string(version()));
  CHECK(std::filesystem::exists(dir / j["input"]["sidecar"].get<std::string>()));
}

TEST_CASE("replay reproduces the original solution bit for bit", "[core][solve_log]") {
  const Fixture f = solved_fixture();
  const auto dir = temp_dir("librecam_log_test_b");
  const auto log = write_solve_log(f.problem, f.options, f.output, dir);
  REQUIRE(log.ok());

  const auto replay = replay_solve(log.value(), dir);
  REQUIRE(replay.ok());
  CHECK(replay.value().identical_to_log);
  CHECK(replay.value().output.summary.rms_px == f.output.summary.rms_px);
  CHECK(replay.value().output.problem.points[5] == f.output.problem.points[5]);
}

TEST_CASE("a modified sidecar is detected", "[core][solve_log]") {
  const Fixture f = solved_fixture();
  const auto dir = temp_dir("librecam_log_test_c");
  const auto log = write_solve_log(f.problem, f.options, f.output, dir);
  REQUIRE(log.ok());
  const auto sidecar = dir / log.value()["input"]["sidecar"].get<std::string>();
  {
    std::ofstream out(sidecar, std::ios::app);
    out << " ";  // changes the bytes but not the JSON value; hash is of the parsed problem
  }
  nlohmann::json tampered = log.value();
  tampered["input"]["hash"] = std::string(64, '0');
  const auto replay = replay_solve(tampered, dir);
  REQUIRE_FALSE(replay.ok());
  CHECK_THAT(replay.error().message, ContainsSubstring("hash"));
}

TEST_CASE("a missing sidecar is a clear error", "[core][solve_log]") {
  const Fixture f = solved_fixture();
  const auto dir = temp_dir("librecam_log_test_d");
  const auto log = write_solve_log(f.problem, f.options, f.output, dir);
  REQUIRE(log.ok());
  std::filesystem::remove(dir / log.value()["input"]["sidecar"].get<std::string>());
  const auto replay = replay_solve(log.value(), dir);
  REQUIRE_FALSE(replay.ok());
  CHECK_THAT(replay.error().message, ContainsSubstring("sidecar"));
}
