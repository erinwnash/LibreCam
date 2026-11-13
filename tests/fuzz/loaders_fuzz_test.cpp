// Mutation fuzzing of the file loaders (chunk 13I). A deterministic stand-in for a coverage-guided
// fuzzer: valid documents are damaged thousands of ways (flipped bytes, cut and doubled ranges,
// swapped value types, extreme numbers, deep nesting) and every loader must answer with a result,
// never a crash, a hang or an exception. Run it under the sanitizers (ASan, UBSan) to turn silent
// memory errors into failures. The libFuzzer entry point for open-ended runs is project_fuzz.cpp.

#include "librecam/calib_profile.hpp"
#include "librecam/graph_nodes.hpp"
#include "librecam/lens_profile.hpp"
#include "librecam/prior.hpp"
#include "librecam/project.hpp"
#include "librecam/proxy.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <limits>
#include <random>
#include <string>
#include <string_view>
#include <vector>

using namespace librecam;  // NOLINT(google-build-using-namespace)
using nlohmann::json;

namespace {

constexpr int kDefaultMutations = 800;  // about 4 seconds in a debug build

/// Mutations per loader; LIBRECAM_FUZZ_ITERATIONS raises it for a long run (and a sanitizer build).
int mutations() {
  if (const char* env = std::getenv("LIBRECAM_FUZZ_ITERATIONS")) {  // NOLINT(concurrency-mt-unsafe)
    const long n = std::strtol(env, nullptr, 10);                   // NOLINT(cert-err34-c)
    if (n > 0) {
      return static_cast<int>(std::min<long>(n, 10000000));
    }
  }
  return kDefaultMutations;
}

std::string valid_project() {
  Project p;
  p.camera.image_width = 640;
  p.camera.image_height = 480;
  p.camera.fx = p.camera.fy = 500.0;
  p.camera.cx = 320.0;
  p.camera.cy = 240.0;
  for (int f = 0; f < 4; ++f) {
    p.poses.push_back(FramePose{.frame = f, .camera_from_world = Sophus::SE3d()});
  }
  for (int id = 1; id <= 3; ++id) {
    Track t;
    t.id = id;
    for (int f = 0; f < 4; ++f) {
      t.observations.push_back(Observation{.frame = f, .uv = Vec2(100.0 * id + f, 50.0 * id)});
    }
    p.tracks.push_back(t);
    p.points.push_back(PointEntry{.track_id = id, .position = Vec3(id, 1.0, 5.0)});
  }
  return serialize_project(p);
}

std::string_view valid_lens_profile() {
  return R"({"schema_version":"0.1","model":{"id":"brown_conrady","version":1},
    "parameters":[-0.1,0.02,0.0,0.0],
    "covariance":[[1e-6,0,0,0],[0,1e-6,0,0],[0,0,1e-8,0],[0,0,0,1e-8]],
    "provenance":"measured","priors":{"lens":{"value":[0,0],"covariance":[[1,0],[0,1]],
    "provenance":"estimated","confidence":1.0}}})";
}

std::string valid_calibration_profile() {
  return R"({"schema_version":"0.1","anonymised":true,
    "lens":{"maker":"Acme","model":"Prime","mount":"PL"},
    "setting":{"focal_mm":35.0},"squeeze":1.0,
    "camera":{"filmback_mm":{"width":24.0,"height":12.0}},
    "profile":)" +
         std::string(valid_lens_profile()) + R"(,"notes":"fine"})";
}

std::string_view valid_proxy() {
  return R"({"input_space":"","working_space":"","saturation":1.0,"mix":"luma",
    "weights":[0.2126,0.7152,0.0722],"filter":"band_pass","low_sigma_px":1.0,"high_sigma_px":4.0})";
}

std::string_view valid_priors() {
  return R"({"lens":{"value":[0.1,0.2],"covariance":[[1.0,0.1],[0.1,2.0]],
    "provenance":"measured","confidence":0.5},
    "focal":{"value":[1000.0],"covariance":[[100.0]],"provenance":"estimated"}})";
}

std::string_view valid_graph() {
  return R"({"nodes":[{"id":"r","type":"read","version":1,"params":{"path":"x.exr"}},
    {"id":"s","type":"stabilize","version":1,"params":{"dx":1.0}}],
    "edges":[{"from_node":"r","from_port":"out","to_node":"s","to_port":"in"}]})";
}

const std::vector<std::string>& dictionary() {
  static const std::vector<std::string> d = {
      "null",
      "true",
      "false",
      "[]",
      "{}",
      "0",
      "-0",
      "1e999",
      "-1e999",
      "1e-999",
      "9223372036854775807",
      "-9223372036854775808",
      "1.7976931348623157e308",
      R"("")",
      R"("\u0000")",
      R"("\ud800")",
      "[[[]]]",
      "{\"a\":",
      ",",
      ":",
      "\x01",
      "\xff\xfe",
      "\"x\":1,",
      "NaN",
      "Infinity",
      "[1,2",
      "\"unterminated",
  };
  return d;
}

/// One random damage to the text.
std::string mutate_text(const std::string& text, std::mt19937_64& rng) {
  std::string out = text;
  const auto pos = [&] { return out.empty() ? std::size_t{0} : rng() % out.size(); };
  switch (rng() % 8) {
    case 0:  // flip a byte
      if (!out.empty()) out[pos()] = static_cast<char>(rng());
      break;
    case 1:  // truncate
      out.resize(pos());
      break;
    case 2:  // delete a range
      if (!out.empty()) {
        const std::size_t a = pos();
        out.erase(a, rng() % 40);
      }
      break;
    case 3:  // duplicate a range
      if (!out.empty()) {
        const std::size_t a = pos();
        out.insert(a, out.substr(a, rng() % 60));
      }
      break;
    case 4:  // insert a dictionary token
      out.insert(pos(), dictionary()[rng() % dictionary().size()]);
      break;
    case 5:  // replace a digit run by an extreme
      for (std::size_t i = pos(); i < out.size(); ++i) {
        if (out[i] >= '0' && out[i] <= '9') {
          std::size_t j = i;
          while (j < out.size() &&
                 (std::isdigit(static_cast<unsigned char>(out[j])) != 0 || out[j] == '.'))
            ++j;
          out.replace(i, j - i, dictionary()[rng() % 14]);
          break;
        }
      }
      break;
    case 6:  // deep nesting
      out.insert(pos(), std::string(rng() % 3000 + 10, '['));
      break;
    default:  // swap two bytes
      if (out.size() > 1) std::swap(out[pos()], out[pos()]);
      break;
  }
  return out;
}

/// A structural mutation: a random value anywhere in the document gets another type or extreme.
json mutate_json(json doc, std::mt19937_64& rng) {
  std::vector<json*> nodes;
  std::function<void(json&)> collect = [&](json& j) {
    nodes.push_back(&j);
    if (j.is_object() || j.is_array()) {
      for (auto& child : j) collect(child);
    }
  };
  collect(doc);
  json& target = *nodes[rng() % nodes.size()];
  const std::vector<json> replacements = {
      nullptr,
      true,
      "text",
      -1,
      0,
      3.5,
      1e308,
      -1e308,
      std::numeric_limits<std::int64_t>::max(),
      std::numeric_limits<std::int64_t>::min(),
      json::array(),
      json::object(),
      json::array({1, 2}),
      json::object({{"x", 1}}),
      std::string(100000, 'a'),
  };
  target = replacements[rng() % replacements.size()];
  return doc;
}

struct Loader {
  const char* name;
  std::string seed;
  std::function<void(const std::string&)> load;
};

}  // namespace

TEST_CASE("fuzz: loaders survive damaged documents", "[fuzz]") {
  NodeRegistry registry;
  register_v1_nodes(registry);

  const std::vector<Loader> loaders = {
      {.name = "project",
       .seed = valid_project(),
       .load = [](const std::string& t) { (void)parse_project(t); }},
      {.name = "lens profile",
       .seed = std::string(valid_lens_profile()),
       .load = [](const std::string& t) { (void)parse_lens_profile(t); }},
      {.name = "calibration profile",
       .seed = valid_calibration_profile(),
       .load = [](const std::string& t) { (void)parse_calibration_profile(t); }},
      {.name = "proxy spec",
       .seed = std::string(valid_proxy()),
       .load =
           [](const std::string& t) {
             const json j = json::parse(t, nullptr, false);
             if (!j.is_discarded()) (void)ProxySpec::from_json(j);
           }},
      {.name = "priors",
       .seed = std::string(valid_priors()),
       .load =
           [](const std::string& t) {
             const json j = json::parse(t, nullptr, false);
             if (!j.is_discarded()) (void)priors_from_json(j);
           }},
      {.name = "graph",
       .seed = std::string(valid_graph()),
       .load =
           [&registry](const std::string& t) {
             const json j = json::parse(t, nullptr, false);
             if (!j.is_discarded()) (void)Graph::from_json(registry, j);
           }},
  };

  for (const Loader& loader : loaders) {
    INFO(loader.name);
    // The seed document itself loads: otherwise the mutations test nothing.
    REQUIRE_NOTHROW(loader.load(loader.seed));
    std::mt19937_64 rng(0xC0FFEE);  // NOLINT(bugprone-random-generator-seed): deterministic
    const json doc = json::parse(loader.seed, nullptr, false);
    for (int i = 0; i < mutations(); ++i) {
      std::string damaged = mutate_text(loader.seed, rng);
      if (rng() % 3 == 0) {
        damaged = mutate_text(damaged, rng);  // two hits
      }
      CAPTURE(i);
      REQUIRE_NOTHROW(loader.load(damaged));
      if (!doc.is_discarded()) {
        const std::string structural = mutate_json(doc, rng).dump();
        REQUIRE_NOTHROW(loader.load(structural));
      }
    }
  }
}

TEST_CASE("fuzz: arbitrary bytes and empty input are errors, not crashes", "[fuzz]") {
  std::mt19937_64 rng(42);  // NOLINT(bugprone-random-generator-seed): deterministic
  for (int i = 0; i < 300; ++i) {
    std::string junk(rng() % 200, '\0');
    for (char& c : junk) c = static_cast<char>(rng());
    REQUIRE_NOTHROW((void)parse_project(junk));
    REQUIRE_NOTHROW((void)parse_lens_profile(junk));
    REQUIRE_NOTHROW((void)parse_calibration_profile(junk));
  }
  for (const char* empty : {"", " ", "{}", "[]", "null", "0", "\"x\""}) {
    CHECK_FALSE(parse_project(empty).ok());
    CHECK_FALSE(parse_lens_profile(empty).ok());
    CHECK_FALSE(parse_calibration_profile(empty).ok());
  }
}

TEST_CASE("fuzz: extreme but valid values do not break loading or saving", "[fuzz]") {
  json doc = json::parse(valid_project());
  doc["camera"]["fx"] = 1e300;
  doc["poses"][0]["t"] = json::array({1e300, -1e300, 0});
  const auto loaded = parse_project(doc.dump());
  if (loaded.ok()) {
    REQUIRE_NOTHROW((void)serialize_project(loaded.value()));
  }
  json deep = json::array();
  json* cursor = &deep;
  for (int i = 0; i < 100; ++i) {
    cursor->push_back(json::array());
    cursor = &(*cursor)[0];
  }
  doc["extra_field"] = deep;
  const auto with_deep = parse_project(doc.dump());
  CHECK(with_deep.ok());  // unknown nested fields are kept, not rejected
}
