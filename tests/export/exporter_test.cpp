#include "librecam/export/exporter.hpp"
#include "librecam/output_guard.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

using namespace librecam;  // NOLINT(google-build-using-namespace)
using nlohmann::json;
namespace fs = std::filesystem;

namespace {

struct TempDir {
  fs::path path;
  explicit TempDir(const std::string& name)
      : path(fs::temp_directory_path() / ("librecam_exporter_" + name)) {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
  TempDir(const TempDir&) = delete;
  TempDir& operator=(const TempDir&) = delete;
  ~TempDir() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
};

std::string slurp(const fs::path& p) {
  std::ifstream in(p, std::ios::binary);
  std::ostringstream out;
  out << in.rdbuf();
  return out.str();
}

Project tiny_project() {
  Project p;
  p.camera.image_width = 1920;
  p.camera.image_height = 1080;
  p.camera.fx = 1500.0;
  p.camera.fy = 1500.0;
  p.camera.cx = 960.0;
  p.camera.cy = 540.0;
  return p;
}

ExportInput make_input(const Project& project, Filmback filmback, bool with_lens = true) {
  ExportInput in;
  in.project = &project;
  in.filmback = std::move(filmback);
  if (with_lens) {
    auto made = make_lens_model("brown_conrady", 1);
    REQUIRE(made.ok());
    in.lens = std::shared_ptr<const LensModel>(std::move(made.value()));
    in.lens_params = {-0.1, 0.02, 0.0, 0.0};
    in.lens_estimated = {false, false, true, true};
    in.lens_provenance = Provenance::kMeasured;
  }
  return in;
}

std::unique_ptr<Exporter> text_exporter(const std::string& id = "test.text") {
  return std::make_unique<CallbackExporter>(
      id, "Text", std::vector<std::string>{"txt"},
      [](const ExportInput&, const json& settings) -> Result<ExportResult> {
        ExportResult r;
        r.files.push_back(ExportFile{.name = "out.txt", .bytes = settings.value("body", "hello")});
        return r;
      });
}

bool mentions(const std::vector<std::string>& lines, const std::string& word) {
  return std::ranges::any_of(
      lines, [&](const std::string& l) { return l.find(word) != std::string::npos; });
}

}  // namespace

TEST_CASE("exporter: the report states the lens model and its parameters", "[exporter]") {
  const Project project = tiny_project();
  const ExportReport report =
      make_report(make_input(project, Filmback::known(36.0, 24.0, "database")), "test.text");
  CHECK(report.has_lens);
  CHECK(report.lens_model_id == "brown_conrady");
  CHECK(report.lens_model_version == 1);
  CHECK(report.lens_provenance == Provenance::kMeasured);
  REQUIRE(report.lens_params.size() == 4);
  CHECK(report.lens_params[0].name == "k1");
  CHECK(report.lens_params[0].value == -0.1);
  CHECK_FALSE(report.lens_params[0].estimated);
  CHECK(report.lens_params[2].estimated);

  const json j = report.to_json();
  CHECK(j["lens"]["model"] == "brown_conrady");
  CHECK(j["lens"]["parameters"][0]["name"] == "k1");
  CHECK(j["lens"]["parameters"][2]["estimated"] == true);
  CHECK(j["lens"]["provenance"] == "measured");
  CHECK(j["software"].get<std::string>().starts_with("LibreCam "));
}

TEST_CASE("exporter: the report says whether the sensor size is known, estimated or user's",
          "[exporter]") {
  const Project project = tiny_project();
  const auto state_of = [&](const Filmback& f) {
    return make_report(make_input(project, f), "t").to_json()["sensor"]["state"];
  };
  CHECK(state_of(Filmback::known(36.0, 24.0, "database")) == "known");
  CHECK(state_of(Filmback::estimated(36.0, 24.0, "guessed from the aspect")) == "estimated");
  CHECK(state_of(Filmback::user(36.0, 24.0)) == "user");

  const json sensor =
      make_report(make_input(project, Filmback::user(36.0, 24.0)), "t").to_json()["sensor"];
  CHECK(sensor["width_mm"] == 36.0);
  CHECK(sensor["height_mm"] == 24.0);
}

TEST_CASE("exporter: guesses become warnings", "[exporter]") {
  const Project project = tiny_project();
  const ExportReport guess =
      make_report(make_input(project, Filmback::estimated(36.0, 24.0, "aspect")), "t");
  CHECK(mentions(guess.warnings, "sensor size"));
  CHECK(mentions(guess.warnings, "estimated"));
  CHECK(mentions(guess.warnings, "lens parameter"));  // two parameters flagged estimated

  ExportInput sure = make_input(project, Filmback::known(36.0, 24.0, "database"));
  sure.lens_estimated = {false, false, false, false};
  const ExportReport clean = make_report(sure, "t");
  CHECK(clean.warnings.empty());

  const ExportReport user = make_report(make_input(project, Filmback::user(36.0, 24.0)), "t");
  CHECK_FALSE(mentions(user.warnings, "sensor size"));  // typed in, so not a guess
}

TEST_CASE("exporter: with no lens the report says so", "[exporter]") {
  const Project project = tiny_project();
  const ExportReport report =
      make_report(make_input(project, Filmback::user(36.0, 24.0), /*with_lens=*/false), "t");
  CHECK_FALSE(report.has_lens);
  CHECK(mentions(report.to_lines(), "no lens"));
  CHECK(report.to_json()["lens"].is_null());
}

TEST_CASE("exporter: the report is readable and embeddable as comments", "[exporter]") {
  const Project project = tiny_project();
  ExportReport report =
      make_report(make_input(project, Filmback::estimated(36.0, 24.0, "aspect")), "test.text");
  report.target = "App 5.1";
  report.target_verified = false;
  const std::vector<std::string> lines = report.to_lines();
  CHECK(mentions(lines, "brown_conrady"));
  CHECK(mentions(lines, "estimated"));
  CHECK(mentions(lines, "App 5.1"));
  CHECK(mentions(lines, "unverified"));

  const std::string block = report.as_comment_block("# ");
  CHECK(block.starts_with("# "));
  std::istringstream in(block);
  for (std::string line; std::getline(in, line);) {
    CHECK(line.starts_with("# "));  // every line, so it cannot leak into the data
  }
  CHECK(report.to_json()["target_verified"] == false);
}

TEST_CASE("exporter: the registry holds exporters by id", "[exporter]") {
  ExporterRegistry reg;
  REQUIRE(reg.add(text_exporter("b.second")).ok());
  REQUIRE(reg.add(text_exporter("a.first")).ok());
  CHECK(reg.ids() == std::vector<std::string>{"a.first", "b.second"});
  CHECK(reg.find("a.first") != nullptr);
  CHECK(reg.find("nope") == nullptr);
  CHECK_FALSE(reg.add(text_exporter("a.first")).ok());  // taken
  CHECK_FALSE(reg.add(text_exporter("")).ok());
  CHECK_FALSE(reg.add(nullptr).ok());
}

TEST_CASE("exporter: running writes the files and the report beside them", "[exporter]") {
  const TempDir dir("run");
  ExporterRegistry reg;
  REQUIRE(reg.add(text_exporter()).ok());
  const Project project = tiny_project();
  const auto out = run_export(reg, "test.text", make_input(project, Filmback::user(36.0, 24.0)),
                              json{{"body", "data"}}, dir.path / "nested");
  REQUIRE(out.ok());
  REQUIRE(out.value().files.size() == 2);
  CHECK(slurp(dir.path / "nested" / "out.txt") == "data");
  // The report is a sidecar: it goes in the .data folder, which the export makes.
  const json written = json::parse(slurp(dir.path / "nested" / kDataFolder / kReportFileName));
  CHECK(out.value().files[1] == dir.path / "nested" / kDataFolder / kReportFileName);
  CHECK(written["exporter"] == "test.text");
  CHECK(written["sensor"]["state"] == "user");
  CHECK(written["files"] == json::array({"out.txt"}));
  CHECK(out.value().report.files == std::vector<std::string>{"out.txt"});
  // No temporary files are left behind: the files, the report, and the manifest of what LibreCam wrote here (the
  // output guard replaces a file later only if it is listed there and unchanged).
  int count = 0;
  for (const auto& e : fs::recursive_directory_iterator(dir.path / "nested")) {
    CHECK(e.path().filename().string().rfind(".librecam-", 0) != 0);  // no temporary file
    ++count;
  }
  CHECK(count == 5);  // out.txt and its manifest; .data with the report and its manifest
  const json manifest = json::parse(slurp(dir.path / "nested" / ".librecam_manifest.json"));
  CHECK(manifest["files"].contains("out.txt"));
  const json data_manifest = json::parse(slurp(dir.path / "nested" / kDataFolder / ".librecam_manifest.json"));
  CHECK(data_manifest["files"].contains(kReportFileName));
}

TEST_CASE("exporter: the same export gives the same report", "[exporter]") {
  const TempDir dir("repeat");
  ExporterRegistry reg;
  REQUIRE(reg.add(text_exporter()).ok());
  const Project project = tiny_project();
  const ExportInput in = make_input(project, Filmback::known(36.0, 24.0, "db"));
  REQUIRE(run_export(reg, "test.text", in, json::object(), dir.path / "a").ok());
  REQUIRE(run_export(reg, "test.text", in, json::object(), dir.path / "b").ok());
  CHECK(slurp(dir.path / "a" / kDataFolder / kReportFileName) == slurp(dir.path / "b" / kDataFolder / kReportFileName));
}

TEST_CASE("exporter: the exporter's own report fields are kept", "[exporter]") {
  const TempDir dir("target");
  ExporterRegistry reg;
  REQUIRE(reg.add(std::make_unique<CallbackExporter>(
                      "test.target", "Target", std::vector<std::string>{"txt"},
                      [](const ExportInput&, const json&) -> Result<ExportResult> {
                        ExportResult r;
                        r.files.push_back(ExportFile{.name = "a.txt", .bytes = "x"});
                        r.report.target = "App 5.1";
                        r.report.target_verified = false;
                        r.report.warnings.emplace_back("Syntax for 5.1 is not yet checked.");
                        return r;
                      }))
              .ok());
  const Project project = tiny_project();
  const auto out = run_export(reg, "test.target", make_input(project, Filmback::user(36, 24)),
                              json::object(), dir.path);
  REQUIRE(out.ok());
  const json written = json::parse(slurp(dir.path / kDataFolder / kReportFileName));
  CHECK(written["target"] == "App 5.1");
  CHECK(written["target_verified"] == false);
  CHECK(mentions(out.value().report.warnings, "not yet checked"));
  CHECK(out.value().report.exporter == "test.target");  // the framework's parts are still there
  CHECK(out.value().report.has_lens);
}

TEST_CASE("exporter: failures write nothing", "[exporter]") {
  const TempDir dir("fail");
  ExporterRegistry reg;
  const auto add = [&](const char* id, CallbackExporter::Fn fn) {
    auto exporter =
        std::make_unique<CallbackExporter>(id, "T", std::vector<std::string>{"txt"}, std::move(fn));
    const Status added = reg.add(std::move(exporter));
    REQUIRE(added.ok());
  };
  add("t.error", [](const ExportInput&, const json&) -> Result<ExportResult> {
    return Error{"Nothing to export."};
  });
  add("t.throws", [](const ExportInput&, const json&) -> Result<ExportResult> {
    throw std::runtime_error("plugin failed");
  });
  add("t.throws_other", [](const ExportInput&, const json&) -> Result<ExportResult> {
    throw 7;  // NOLINT(hicpp-exception-baseclass,bugprone-std-exception-baseclass)
  });
  const auto file = [](const char* name) {
    return [name](const ExportInput&, const json&) -> Result<ExportResult> {
      ExportResult r;
      r.files.push_back(ExportFile{.name = name, .bytes = "x"});
      return r;
    };
  };
  add("t.dotdot", file("../escape.txt"));
  add("t.slash", file("sub/dir.txt"));
  add("t.backslash", file("sub\\dir.txt"));
  add("t.empty", file(""));
  add("t.report_name", file(kReportFileName));
  add("t.none",
      [](const ExportInput&, const json&) -> Result<ExportResult> { return ExportResult{}; });
  add("t.dup", [](const ExportInput&, const json&) -> Result<ExportResult> {
    ExportResult r;
    r.files.push_back(ExportFile{.name = "a.txt", .bytes = "1"});
    r.files.push_back(ExportFile{.name = "a.txt", .bytes = "2"});
    return r;
  });

  const Project project = tiny_project();
  const ExportInput in = make_input(project, Filmback::user(36, 24));
  for (const char* id : {"t.error", "t.throws", "t.throws_other", "t.dotdot", "t.slash",
                         "t.backslash", "t.empty", "t.report_name", "t.none", "t.dup"}) {
    INFO(id);
    CHECK_FALSE(run_export(reg, id, in, json::object(), dir.path / id).ok());
    CHECK_FALSE(fs::exists(dir.path / id));  // not even the folder
  }
  CHECK_FALSE(fs::exists(dir.path / "escape.txt"));
  CHECK_FALSE(run_export(reg, "unknown", in, json::object(), dir.path).ok());

  ExportInput no_project = in;
  no_project.project = nullptr;
  CHECK_FALSE(run_export(reg, "t.none", no_project, json::object(), dir.path).ok());
}

TEST_CASE("exporter: a callback exporter reaches the exporter through the registry", "[exporter]") {
  // What the Python binding does: register a callback under an id and run it by that id.
  ExporterRegistry reg;
  int calls = 0;
  REQUIRE(
      reg.add(std::make_unique<CallbackExporter>(
                  "py.sample", "Sample (Python)", std::vector<std::string>{"txt", "json"},
                  [&](const ExportInput& in, const json& settings) -> Result<ExportResult> {
                    ++calls;
                    ExportResult r;
                    r.files.push_back(ExportFile{
                        .name = "n.txt",
                        .bytes = std::to_string(in.project->camera.image_width) + settings.dump()});
                    return r;
                  }))
          .ok());
  const Exporter* e = reg.find("py.sample");
  REQUIRE(e != nullptr);
  CHECK(e->title() == "Sample (Python)");
  CHECK(e->extensions() == std::vector<std::string>{"txt", "json"});
  const TempDir dir("py");
  const Project project = tiny_project();
  REQUIRE(run_export(reg, "py.sample", make_input(project, Filmback::user(36, 24)), json{{"k", 1}},
                     dir.path)
              .ok());
  CHECK(calls == 1);
  CHECK(slurp(dir.path / "n.txt") == "1920{\"k\":1}");
}
