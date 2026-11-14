// Evaluation harness for the photometric go/no-go (13D). Hidden: it only runs when asked, with
// files made by tools/bench/photometric_eval.py:
//   LIBRECAM_PHOTO_IMAGES=<plate folder> LIBRECAM_PHOTO_PROJECT=<solved.json> LIBRECAM_PHOTO_OUT=<refined.json>
//   librecam_tests "[.photometric_eval]"
// It refines the poses of a feature solve photometrically and writes the project back with them.
#include "librecam/photometric.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <catch2/catch_test_macros.hpp>
#include <cstdlib>
#include <string>

#include "librecam/image_source.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/project.hpp"

using namespace librecam;

TEST_CASE("photometric_eval: refine the poses of a feature solve", "[.photometric_eval]") {
  const char* images = std::getenv("LIBRECAM_PHOTO_IMAGES");    // NOLINT(concurrency-mt-unsafe)
  const char* project_path = std::getenv("LIBRECAM_PHOTO_PROJECT");  // NOLINT(concurrency-mt-unsafe)
  const char* out_path = std::getenv("LIBRECAM_PHOTO_OUT");     // NOLINT(concurrency-mt-unsafe)
  REQUIRE(images != nullptr);
  REQUIRE(project_path != nullptr);
  REQUIRE(out_path != nullptr);

  auto loaded = load_project(project_path);
  REQUIRE(loaded.ok());
  Project project = loaded.value();
  auto source = open_image_source(images);
  REQUIRE(source.ok());

  std::vector<FramePose> poses = project.poses;
  std::sort(poses.begin(), poses.end(), [](const FramePose& a, const FramePose& b) { return a.frame < b.frame; });
  std::vector<PhotometricFrame> frames;
  for (const FramePose& p : poses) {
    auto image = source.value()->frame(p.frame);
    REQUIRE(image.ok());
    PhotometricFrame f;
    f.image.width = image.value()->width;
    f.image.height = image.value()->height;
    f.image.pixels.resize(static_cast<std::size_t>(f.image.width) * static_cast<std::size_t>(f.image.height));
    for (std::size_t i = 0; i < f.image.pixels.size(); ++i) {
      const float* px = image.value()->rgba.data() + 4 * i;
      f.image.pixels[i] = 0.2126F * px[0] + 0.7152F * px[1] + 0.0722F * px[2];
    }
    f.camera_from_world = p.camera_from_world;
    frames.push_back(std::move(f));
  }
  std::vector<Vec3> points;
  for (const PointEntry& p : project.points) {
    points.push_back(p.position);
  }
  PhotometricOptions options;
  options.reference = 0;
  if (project.lens) {
    auto made = make_lens_model(project.lens->model);
    REQUIRE(made.ok());
    options.lens = std::shared_ptr<const LensModel>(std::move(made.value()));
    options.lens_params = project.lens->params;
  }
  const Intrinsics k{project.camera.fx, project.camera.fy, project.camera.cx, project.camera.cy};
  const auto refined = refine_photometric(frames, points, k, options);
  REQUIRE(refined.ok());
  INFO("points used " << refined.value().points_used << ", intensity RMS " << refined.value().initial_rms
                      << " -> " << refined.value().final_rms);
  for (std::size_t i = 0; i < poses.size(); ++i) {
    for (FramePose& p : project.poses) {
      if (p.frame == poses[i].frame) {
        p.camera_from_world = refined.value().poses[i];
      }
    }
  }
  REQUIRE(save_project(out_path, project).ok());
  WARN("points used " << refined.value().points_used << ", intensity RMS " << refined.value().initial_rms
                      << " -> " << refined.value().final_rms << ", converged " << refined.value().converged);
}
