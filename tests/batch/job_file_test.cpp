#include "librecam/batch/job_file.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <fstream>

using librecam::batch::BatchFile;
using librecam::batch::Job;
namespace fs = std::filesystem;
using nlohmann::json;

namespace {

struct Scratch {
  fs::path path;
  Scratch() {
    path = fs::temp_directory_path() / "librecam_batch_test";
    fs::remove_all(path);
    fs::create_directories(path / "shotA");
    fs::create_directories(path / "shotB");
  }
  ~Scratch() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
  [[nodiscard]] std::string plate(const std::string& shot) const {
    return (path / shot / (shot + ".%04d.exr")).generic_string();
  }
};

bool has_argument(const std::vector<std::string>& a, const std::string& flag) {
  return std::find(a.begin(), a.end(), flag) != a.end();
}

std::string after(const std::vector<std::string>& a, const std::string& flag) {
  const auto at = std::find(a.begin(), a.end(), flag);
  return at != a.end() && at + 1 != a.end() ? *(at + 1) : std::string();
}

}  // namespace

TEST_CASE("batch: names come from the plate, and the project is saved in .autotracking beside it", "[batch]") {
  Scratch s;
  CHECK(librecam::batch::derive_name("D:/plates/ww001/ww001.%04d.exr") == "ww001");
  CHECK(librecam::batch::derive_name("D:/plates/ww001/ww001.####.exr") == "ww001");
  CHECK(librecam::batch::derive_name("D:/plates/x/shot_a_0101.dpx") == "shot_a");
  CHECK(librecam::batch::derive_name((s.path / "shotA").generic_string()) == "shotA");  // a folder

  const json doc = {{"jobs", json::array({{{"images", s.plate("shotA")}}})}};
  const auto parsed = librecam::batch::parse_batch(doc, s.path);
  REQUIRE(parsed.ok());
  REQUIRE(parsed.value().jobs.size() == 1);
  const Job& job = parsed.value().jobs[0];
  CHECK(job.name == "shotA");
  CHECK(job.output_path.generic_string() ==
        (s.path / "shotA" / ".autotracking" / "shotA.librecam.json").lexically_normal().generic_string());
  CHECK(job.log_path.filename() == "shotA.log");
  CHECK(job.plate_dir.generic_string() == (s.path / "shotA").generic_string());
}

TEST_CASE("batch: a configuration can direct where projects are saved", "[batch]") {
  Scratch s;
  const fs::path elsewhere = s.path / "projects";
  const json doc = {{"defaults", {{"output_dir", (elsewhere / "{name}").generic_string()}, {"output_name", "{name}_v01.json"}}},
                    {"jobs", json::array({{{"images", s.plate("shotA")}}, {{"images", s.plate("shotB")}, {"name", "second"}}})}};
  const auto parsed = librecam::batch::parse_batch(doc, s.path);
  REQUIRE(parsed.ok());
  CHECK(parsed.value().jobs[0].output_path.generic_string() == (elsewhere / "shotA" / "shotA_v01.json").generic_string());
  CHECK(parsed.value().jobs[1].output_path.generic_string() == (elsewhere / "second" / "second_v01.json").generic_string());

  // A relative folder is taken from the plate's own folder.
  const json relative = {{"defaults", {{"output_dir", "tracking/out"}}}, {"images", s.plate("shotB")}};
  const auto p2 = librecam::batch::parse_batch(relative, s.path);
  REQUIRE(p2.ok());
  CHECK(p2.value().jobs[0].output_path.generic_string() ==
        (s.path / "shotB" / "tracking" / "out" / "shotB.librecam.json").generic_string());
}

TEST_CASE("batch: a job's settings are the defaults with its own on top, and robust is the default", "[batch]") {
  Scratch s;
  const json doc = {
      {"defaults", {{"tracking", {{"target_points", 100}, {"sensitivity", 0.4}}}, {"solve", {{"loss", "cauchy"}}}, {"fit_lens", true}}},
      {"jobs", json::array({{{"images", s.plate("shotA")}, {"first", 5}, {"last", 90}},
                            {{"images", s.plate("shotB")},
                             {"tracking", {{"target_points", 250}, {"moving", false}}},
                             {"solve", {{"enabled", false}}},
                             {"fit_lens", false}}})}};
  const auto parsed = librecam::batch::parse_batch(doc, s.path);
  REQUIRE(parsed.ok());
  const auto a = librecam::batch::job_arguments(parsed.value().jobs[0]);
  CHECK(a.front() == s.plate("shotA"));
  CHECK(after(a, "-o") == parsed.value().jobs[0].output_path.generic_string());
  CHECK(after(a, "--first") == "5");
  CHECK(after(a, "--last") == "90");
  CHECK(after(a, "--target") == "100");  // from the defaults
  CHECK(after(a, "--sensitivity") == "0.4");
  CHECK(after(a, "--loss") == "cauchy");
  CHECK(has_argument(a, "--robust"));
  CHECK_FALSE(has_argument(a, "--no-lens"));
  CHECK(librecam::batch::job_solves(parsed.value().jobs[0]));

  const auto b = librecam::batch::job_arguments(parsed.value().jobs[1]);
  CHECK(after(b, "--target") == "250");  // the job's own value wins
  CHECK(after(b, "--sensitivity") == "0.4");  // the rest of the defaults stay
  CHECK(has_argument(b, "--no-moving"));
  CHECK_FALSE(librecam::batch::job_solves(parsed.value().jobs[1]));
  CHECK_FALSE(has_argument(b, "--loss"));  // tracking only: no solve options
}

TEST_CASE("batch: an XML run file stands for the same document as JSON", "[batch]") {
  Scratch s;
  const std::string xml =
      "<?xml version=\"1.0\"?>\n"
      "<librecam_batch version=\"1\">\n"
      "  <defaults output_dir=\".autotracking\" fit_lens=\"true\">\n"
      "    <tracking target_points=\"150\" sensitivity=\"0.5\" robust=\"true\"/>\n"
      "    <solve loss=\"cauchy\" max_iterations=\"60\"/>\n"
      "  </defaults>\n"
      "  <!-- the first plate -->\n"
      "  <job name=\"0101\" images=\"" + s.plate("shotA") + "\" first=\"1\" last=\"100\">\n"
      "    <tracking vet_px=\"auto\" moving=\"false\"/>\n"
      "    <export id=\"json\"/>\n"
      "  </job>\n"
      "  <job images=\"" + s.plate("shotB") + "\"/>\n"
      "</librecam_batch>\n";
  const auto doc = librecam::batch::xml_to_json(xml);
  REQUIRE(doc.ok());
  CHECK(doc.value()["defaults"]["tracking"]["target_points"] == 150);
  CHECK(doc.value()["defaults"]["tracking"]["sensitivity"] == 0.5);
  CHECK(doc.value()["defaults"]["tracking"]["robust"] == true);
  CHECK(doc.value()["jobs"].size() == 2);
  CHECK(doc.value()["jobs"][0]["name"] == "0101");  // a name that looks like a number stays text
  CHECK(doc.value()["jobs"][0]["tracking"]["vet_px"] == "auto");
  CHECK(doc.value()["jobs"][0]["exports"][0] == "json");

  const auto parsed = librecam::batch::parse_batch(doc.value(), s.path);
  REQUIRE(parsed.ok());
  REQUIRE(parsed.value().jobs.size() == 2);
  const Job& first = parsed.value().jobs[0];
  CHECK(first.name == "0101");
  CHECK(first.exports == std::vector<std::string>{"json"});
  const auto a = librecam::batch::job_arguments(first);
  CHECK(after(a, "--target") == "150");
  CHECK(after(a, "--vet") == "auto");
  CHECK(has_argument(a, "--no-moving"));
  CHECK(after(a, "--max-iterations") == "60");
  CHECK(parsed.value().jobs[1].name == "shotB");

  // A file on disk is told apart by its extension, or by starting with '<'.
  const fs::path file = s.path / "jobs.xml";
  std::ofstream(file) << xml;
  const auto loaded = librecam::batch::load_batch_file(file);
  REQUIRE(loaded.ok());
  CHECK(loaded.value().jobs.size() == 2);
}

TEST_CASE("batch: JSON run files may carry comments, a lone job, and a byte order mark", "[batch]") {
  Scratch s;
  const fs::path file = s.path / "one.json";
  std::ofstream(file, std::ios::binary) << "\xEF\xBB\xBF// one plate\n{ \"images\": \"" << s.plate("shotA")
                                        << "\", /* by hand */ \"tracking\": {\"target_points\": 80} }\n";
  const auto loaded = librecam::batch::load_batch_file(file);
  REQUIRE(loaded.ok());
  REQUIRE(loaded.value().jobs.size() == 1);
  CHECK(after(librecam::batch::job_arguments(loaded.value().jobs[0]), "--target") == "80");
}

TEST_CASE("batch: mistakes are named, typos are warned about", "[batch]") {
  Scratch s;
  const auto rejects = [&](const json& doc, const std::string& expect) {
    const auto parsed = librecam::batch::parse_batch(doc, s.path);
    INFO(doc.dump());
    REQUIRE_FALSE(parsed.ok());
    CHECK(parsed.error().message.find(expect) != std::string::npos);
  };
  rejects(json::object(), "no jobs");
  rejects({{"jobs", json::array({json::object()})}}, "no images");
  rejects({{"jobs", json::array({{{"images", s.plate("shotA")}, {"first", "ten"}}})}}, "\"first\"");
  rejects({{"jobs", json::array({{{"images", s.plate("shotA")}, {"first", 50}, {"last", 10}}})}}, "first is after last");
  rejects({{"jobs", json::array({{{"images", s.plate("shotA")}, {"tracking", {{"robust", "yes"}}}}})}}, "robust");
  // Two jobs may not write the same project.
  rejects({{"jobs", json::array({{{"images", s.plate("shotA")}}, {{"images", s.plate("shotA")}}})}}, "would write");

  const json typo = {{"jobs", json::array({{{"images", s.plate("shotA")}, {"tracking", {{"targt_points", 100}}}, {"frist", 3}}})}};
  const auto parsed = librecam::batch::parse_batch(typo, s.path);
  REQUIRE(parsed.ok());  // not fatal ...
  CHECK(parsed.value().warnings.size() == 2);  // ... but seen
  CHECK(std::any_of(parsed.value().warnings.begin(), parsed.value().warnings.end(),
                    [](const std::string& w) { return w.find("targt_points") != std::string::npos; }));

  CHECK_FALSE(librecam::batch::xml_to_json("<librecam_batch><job images='a'></librecam_batch>").ok());
  CHECK_FALSE(librecam::batch::xml_to_json("<something/>").ok());
  CHECK_FALSE(librecam::batch::xml_to_json("<librecam_batch><surprise/></librecam_batch>").ok());
  CHECK_FALSE(librecam::batch::load_batch_file(s.path / "missing.json").ok());
}

TEST_CASE("batch: disabled jobs are kept, and a disabled job does not claim an output name", "[batch]") {
  Scratch s;
  const json doc = {{"jobs", json::array({{{"images", s.plate("shotA")}, {"enabled", false}}, {{"images", s.plate("shotA")}}})}};
  const auto parsed = librecam::batch::parse_batch(doc, s.path);
  REQUIRE(parsed.ok());
  REQUIRE(parsed.value().jobs.size() == 2);
  CHECK_FALSE(parsed.value().jobs[0].enabled);
  CHECK(parsed.value().jobs[1].enabled);
}

TEST_CASE("batch: a known camera is passed on and held in the solve", "[batch]") {
  Scratch s;
  const json doc = {{"defaults", {{"sensor_width_mm", 36.0}}},
                    {"jobs", json::array({{{"images", s.plate("shotA")}, {"focal_mm", 35.0}},
                                          {{"images", s.plate("shotB")}, {"focal_px", 2100.0}, {"solve", {{"fix_intrinsics", false}}}},
                                          {{"images", s.plate("shotA")}, {"name", "unknown"}}})}};
  const auto parsed = librecam::batch::parse_batch(doc, s.path);
  REQUIRE(parsed.ok());
  const auto a = librecam::batch::job_arguments(parsed.value().jobs[0]);
  CHECK(after(a, "--focal-mm") == "35");
  CHECK(after(a, "--sensor-mm") == "36");
  CHECK(has_argument(a, "--fix-intrinsics"));  // known, so held

  const auto b = librecam::batch::job_arguments(parsed.value().jobs[1]);
  CHECK(after(b, "--focal-px") == "2100");
  CHECK_FALSE(has_argument(b, "--fix-intrinsics"));  // the file says to solve it anyway

  const auto c = librecam::batch::job_arguments(parsed.value().jobs[2]);
  CHECK_FALSE(has_argument(c, "--focal-mm"));
  CHECK_FALSE(has_argument(c, "--fix-intrinsics"));  // nothing known: estimated and solved

  const auto rejects = [&](const json& d, const std::string& expect) {
    const auto p = librecam::batch::parse_batch(d, s.path);
    REQUIRE_FALSE(p.ok());
    CHECK(p.error().message.find(expect) != std::string::npos);
  };
  rejects({{"jobs", json::array({{{"images", s.plate("shotA")}, {"focal_mm", 35.0}}})}}, "sensor_width_mm");
  rejects({{"jobs", json::array({{{"images", s.plate("shotA")}, {"focal_mm", 35.0}, {"sensor_width_mm", 36.0}, {"focal_px", 2000.0}}})}},
          "once");
}
