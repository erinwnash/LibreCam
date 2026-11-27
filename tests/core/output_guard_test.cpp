// The output guard: nothing is written to an input of an open sequence, nothing that exists is replaced unless
// LibreCam made it and it is unchanged, images are tagged, and a refused write leaves everything as it was.

#include "librecam/output_guard.hpp"

#include <OpenImageIO/imageio.h>

#include <algorithm>
#include <atomic>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/interfaces/catch_interfaces_capture.hpp>

using namespace librecam;
namespace fs = std::filesystem;

namespace {

struct Dir {
  fs::path path;
  Dir() {
    // CTest runs each test case in its own process, so a per-process counter alone repeats across test
    // cases running in parallel; the test name keeps their folders apart.
    static std::atomic<int> counter{0};
    const std::string owner = Catch::getResultCapture().getCurrentTestName() + "|" + fs::current_path().string();
    path = fs::temp_directory_path() / ("librecam_guard_" + std::to_string(counter.fetch_add(1)) + "_" +
                                        std::to_string(std::hash<std::string>{}(owner)));
    fs::remove_all(path);
    fs::create_directories(path);
  }
  ~Dir() {
    release_inputs("guard-test");
    std::error_code ec;
    fs::remove_all(path, ec);
  }
};

std::vector<float> ramp(int w, int h, float scale = 1.0F) {
  std::vector<float> px(static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 4U);
  for (std::size_t i = 0; i < px.size(); ++i) {
    px[i] = scale * static_cast<float>((i * 7U) % 255U) / 255.0F;
  }
  return px;
}

// An image some other program wrote: no tag.
void write_plain(const fs::path& path, int w, int h, const std::vector<float>& rgba) {
  auto out = OIIO::ImageOutput::create(path.string());
  REQUIRE(out);
  OIIO::ImageSpec spec(w, h, 4, OIIO::TypeDesc::FLOAT);
  REQUIRE(out->open(path.string(), spec));
  REQUIRE(out->write_image(OIIO::TypeDesc::FLOAT, rgba.data()));
  REQUIRE(out->close());
}

std::string slurp(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}

int leftovers(const fs::path& dir) {
  int n = 0;
  for (const auto& e : fs::directory_iterator(dir)) {
    n += e.path().filename().string().rfind(".librecam-", 0) == 0 ? 1 : 0;
  }
  return n;
}

}  // namespace

TEST_CASE("guard: an input of the open sequence is never written, in any spelling", "[core][guard]") {
  Dir d;
  const fs::path frame = d.path / "plate.0001.exr";
  write_plain(frame, 8, 8, ramp(8, 8));
  const std::string before = slurp(frame);
  protect_inputs("guard-test", {frame});

  CHECK(is_protected_input(frame));
  CHECK(is_protected_input(d.path / "." / "plate.0001.exr"));
  CHECK(is_protected_input(d.path / "sub" / ".." / "plate.0001.exr"));
#ifdef _WIN32
  CHECK(is_protected_input(d.path / "PLATE.0001.EXR"));
#endif
  const auto refused = write_tagged_pixels(frame, 8, 8, ramp(8, 8, 0.5F));
  CHECK_FALSE(refused.ok());
  CHECK(slurp(frame) == before);
  CHECK_FALSE(write_file_guarded(frame, "x", OutputKind::kAppOwned).ok());  // not even an app file
  CHECK_FALSE(write_managed_files(d.path, {ManagedFile{"plate.0001.exr", "x"}}).ok());
  CHECK_FALSE(remove_own_file(frame, OutputKind::kAppOwned).ok());
  CHECK(fs::exists(frame));
  CHECK(slurp(frame) == before);
}

TEST_CASE("guard: no output image goes into the folder of the open sequence", "[core][guard]") {
  Dir d;
  const fs::path frame = d.path / "plate.0001.exr";
  write_plain(frame, 8, 8, ramp(8, 8));
  protect_inputs("guard-test", {frame});
  CHECK(directory_holds_inputs(d.path));
  CHECK_FALSE(write_tagged_pixels(d.path / "other.0001.exr", 8, 8, ramp(8, 8)).ok());
  CHECK_FALSE(fs::exists(d.path / "other.0001.exr"));
  // A folder of its own is fine, and a file that is not an image may sit beside the footage.
  CHECK(write_tagged_pixels(d.path / "out" / "other.0001.exr", 8, 8, ramp(8, 8)).ok());
  CHECK(write_managed_files(d.path, {ManagedFile{"scene.nk", "camera"}}).ok());
}

TEST_CASE("guard: images are tagged, and one of ours can be replaced", "[core][guard]") {
  Dir d;
  const fs::path exr = d.path / "a.exr";
  REQUIRE(write_tagged_pixels(exr, 16, 8, ramp(16, 8)).ok());
  std::string why;
  CHECK(is_librecam_image(exr, &why));
  {
    auto in = OIIO::ImageInput::open(exr.string());
    REQUIRE(in);
    const std::string software = in->spec().get_string_attribute("Software");
    INFO("Software reads back as: [" << software << "]");
    CHECK(software.find("LibreCam") != std::string::npos);
    const std::string tag = in->spec().get_string_attribute("librecam:output");
    INFO("librecam:output reads back as: [" << tag << "]");
    CHECK(tag.find("sha256b32=") != std::string::npos);  // the block fingerprint (0.0.3-r2 on)
    in->close();
  }
  REQUIRE(write_tagged_pixels(exr, 16, 8, ramp(16, 8, 0.5F)).ok());  // our own file: replaced
  CHECK(is_librecam_image(exr));
  CHECK(leftovers(d.path) == 0);

  const fs::path png = d.path / "a.png";
  const auto png_written = write_tagged_pixels(png, 16, 8, ramp(16, 8));
  INFO("png write: " << (png_written.ok() ? std::string("ok") : png_written.error().message));
  REQUIRE(png_written.ok());
  CHECK(is_librecam_image(png, &why));
  CHECK(write_tagged_pixels(png, 16, 8, ramp(16, 8, 0.25F)).ok());
}

TEST_CASE("guard: a lossy (DWAA) EXR is written, recognised as ours, and can be replaced", "[core][guard]") {
  Dir d;
  const fs::path exr = d.path / "cache" / "undistort.000001.exr";
  ImageWriteOptions options;
  options.compression = "dwaa";
  options.float32 = false;
  const auto written = write_tagged_pixels(exr, 64, 48, ramp(64, 48), options);
  REQUIRE(written.ok());
  std::string why;
  CHECK(is_librecam_image(exr, &why));
  INFO(why);
  CHECK(write_tagged_pixels(exr, 64, 48, ramp(64, 48, 0.5F), options).ok());  // a new lens writes over it
  CHECK(is_librecam_image(exr));
}

TEST_CASE("guard: an image that is not ours is never replaced", "[core][guard]") {
  Dir d;
  const fs::path exr = d.path / "production.exr";
  write_plain(exr, 8, 8, ramp(8, 8));
  const std::string before = slurp(exr);
  CHECK_FALSE(is_librecam_image(exr));
  const auto refused = write_tagged_pixels(exr, 8, 8, ramp(8, 8, 0.5F));
  CHECK_FALSE(refused.ok());
  if (!refused.ok()) {
    CHECK(refused.error().message.find("not made by LibreCam") != std::string::npos);
  }
  CHECK(slurp(exr) == before);
  CHECK(leftovers(d.path) == 0);
}

TEST_CASE("guard: a file that kept our tag but was changed is not ours any more", "[core][guard]") {
  Dir d;
  const fs::path exr = d.path / "comp.exr";
  REQUIRE(write_tagged_pixels(exr, 8, 8, ramp(8, 8)).ok());
  // A compositing program re-renders the picture and carries the metadata through.
  OIIO::ImageSpec spec;
  {
    auto in = OIIO::ImageInput::open(exr.string());
    REQUIRE(in);
    spec = in->spec();
    in->close();
  }
  const std::vector<float> graded = ramp(8, 8, 0.1F);
  {
    auto out = OIIO::ImageOutput::create(exr.string());
    REQUIRE(out);
    REQUIRE(out->open(exr.string(), spec));
    REQUIRE(out->write_image(OIIO::TypeDesc::FLOAT, graded.data()));
    REQUIRE(out->close());
  }
  std::string why;
  CHECK_FALSE(is_librecam_image(exr, &why));
  CHECK_FALSE(why.empty());
  const std::string before = slurp(exr);
  CHECK_FALSE(write_tagged_pixels(exr, 8, 8, ramp(8, 8, 0.9F)).ok());
  CHECK(slurp(exr) == before);
}

TEST_CASE("guard: a link or a folder is never the target", "[core][guard]") {
  Dir d;
  const fs::path real = d.path / "real.exr";
  write_plain(real, 8, 8, ramp(8, 8));
  const fs::path link = d.path / "link.exr";
  std::error_code ec;
  fs::create_symlink(real, link, ec);
  if (!ec) {
    CHECK_FALSE(write_tagged_pixels(link, 8, 8, ramp(8, 8)).ok());
    CHECK_FALSE(write_file_guarded(link, "x", OutputKind::kAppOwned).ok());
  }
  fs::create_directories(d.path / "folder.exr");
  CHECK_FALSE(write_tagged_pixels(d.path / "folder.exr", 8, 8, ramp(8, 8)).ok());
}

TEST_CASE("guard: a file is replaced only when it is recognised as ours", "[core][guard]") {
  Dir d;
  const fs::path project = d.path / "shot.json";
  const auto is_project = [](const fs::path& p) { return is_json_with_keys(p, {"schema_version", "camera"}); };
  CHECK(write_file_guarded(project, R"({"schema_version":"1","camera":{}})", OutputKind::kProject, is_project).ok());
  CHECK(write_file_guarded(project, R"({"schema_version":"1","camera":{},"x":1})", OutputKind::kProject, is_project).ok());
  // Somebody's own JSON, or no recogniser at all: left alone.
  const fs::path theirs = d.path / "theirs.json";
  {
    std::ofstream(theirs) << R"({"my":"data"})";
  }
  CHECK_FALSE(write_file_guarded(theirs, "{}", OutputKind::kProject, is_project).ok());
  CHECK_FALSE(write_file_guarded(project, "{}", OutputKind::kProfile).ok());  // existing, nothing to recognise it by
  CHECK(slurp(theirs) == R"({"my":"data"})");
  CHECK(leftovers(d.path) == 0);
}

TEST_CASE("guard: an export replaces what it wrote and nothing else, all or nothing", "[core][guard]") {
  Dir d;
  const std::vector<ManagedFile> first = {{"scene.nk", "v1"}, {"cam.chan", "c1"}};
  REQUIRE(write_managed_files(d.path, first).ok());
  CHECK(slurp(d.path / "scene.nk") == "v1");
  // Again: the files are listed and unchanged, so they are replaced.
  REQUIRE(write_managed_files(d.path, {{"scene.nk", "v2"}, {"cam.chan", "c2"}}).ok());
  CHECK(slurp(d.path / "scene.nk") == "v2");
  CHECK(slurp(d.path / "cam.chan") == "c2");

  // Someone edits the script by hand: the next export refuses, and writes nothing, not even the other file.
  {
    std::ofstream(d.path / "scene.nk") << "edited by an artist";
  }
  const auto refused = write_managed_files(d.path, {{"scene.nk", "v3"}, {"cam.chan", "c3"}});
  CHECK_FALSE(refused.ok());
  CHECK(slurp(d.path / "scene.nk") == "edited by an artist");
  CHECK(slurp(d.path / "cam.chan") == "c2");
  CHECK(leftovers(d.path) == 0);

  // A file the export never wrote, found where it would go.
  Dir e;
  {
    std::ofstream(e.path / "scene.nk") << "somebody's script";
  }
  CHECK_FALSE(write_managed_files(e.path, {{"scene.nk", "ours"}}).ok());
  CHECK(slurp(e.path / "scene.nk") == "somebody's script");
  // A name that is not a plain file name is refused.
  CHECK_FALSE(write_managed_files(e.path, {{"../escape.nk", "x"}}).ok());
  CHECK_FALSE(write_managed_files(e.path, {{"a/b.nk", "x"}}).ok());
}

TEST_CASE("guard: only a file LibreCam made can be removed", "[core][guard]") {
  Dir d;
  const fs::path theirs = d.path / "theirs.exr";
  write_plain(theirs, 8, 8, ramp(8, 8));
  CHECK_FALSE(remove_own_file(theirs, OutputKind::kImage).ok());
  CHECK(fs::exists(theirs));
  const fs::path ours = d.path / "ours.exr";
  REQUIRE(write_tagged_pixels(ours, 8, 8, ramp(8, 8)).ok());
  CHECK(remove_own_file(ours, OutputKind::kImage).ok());
  CHECK_FALSE(fs::exists(ours));
}

TEST_CASE("guard: a refused write leaves no temporary file and an empty request writes nothing", "[core][guard]") {
  Dir d;
  CHECK_FALSE(write_tagged_pixels(d.path / "bad.exr", 0, 0, {}).ok());
  CHECK_FALSE(write_tagged_pixels(d.path / "bad.exr", 4, 4, std::vector<float>(3)).ok());
  CHECK_FALSE(write_tagged_pixels(d.path / "noextension", 4, 4, ramp(4, 4)).ok());
  CHECK_FALSE(fs::exists(d.path / "bad.exr"));
  CHECK(leftovers(d.path) == 0);
}
