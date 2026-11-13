#include "view3d/preview.hpp"

#include <OpenImageIO/imageio.h>

#include <algorithm>
#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "lens/brown_conrady.hpp"
#include "librecam/alignment.hpp"
#include "librecam/camera_model.hpp"
#include "librecam/geometry.hpp"
#include "librecam/image_source.hpp"
#include "librecam/lens_model.hpp"
#include "librecam/project.hpp"
#include "view3d/view3d.hpp"

using Catch::Matchers::WithinAbs;
using namespace librecam;  // NOLINT(google-build-using-namespace)

namespace {

struct TempTestDir {
  std::filesystem::path path;

  TempTestDir() {
    static std::atomic<std::uint64_t> counter{0};
    const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
    path = std::filesystem::temp_directory_path() /
           ("librecam_preview_test_" + std::to_string(now) + "_" + std::to_string(++counter));
    std::filesystem::create_directories(path);
  }

  ~TempTestDir() {
    std::error_code ec;
    std::filesystem::remove_all(path, ec);
  }
};

Project make_preview_test_project(int num_frames = 5) {
  Project project;
  project.camera.image_width = 1920;
  project.camera.image_height = 1080;
  project.camera.fx = 1200.0;
  project.camera.fy = 1200.0;
  project.camera.cx = 960.0;
  project.camera.cy = 540.0;

  for (int f = 1; f <= num_frames; ++f) {
    const double angle = static_cast<double>(f - 1) * 0.1;
    const double cam_x = 4.0 * std::sin(angle);
    const double cam_y = 2.0;
    const double cam_z = 4.0 * std::cos(angle);
    const Vec3 eye(cam_x, cam_y, cam_z);

    const Vec3 fwd = (-eye).normalized();
    const Vec3 up_ref = Vec3::UnitY();
    const Vec3 right = (fwd.cross(up_ref)).normalized();
    const Vec3 up = (right.cross(fwd)).normalized();

    Eigen::Matrix3d r_wc;
    r_wc.row(0) = right.transpose();
    r_wc.row(1) = (-up).transpose();
    r_wc.row(2) = fwd.transpose();
    const Vec3 t_wc = -r_wc * eye;

    project.poses.push_back(FramePose{
        .frame = f,
        .camera_from_world = Sophus::SE3d(Sophus::SO3d(r_wc), t_wc),
    });
  }

  return project;
}

}  // namespace

TEST_CASE("preview: Ground grid generation and configuration", "[preview]") {
  Project project = make_preview_test_project();
  PreviewOptions opts;
  opts.grid.extent = 5.0;
  opts.grid.spacing = 1.0;
  opts.grid.y_level = 0.0;

  PreviewRenderer renderer(&project, opts);
  const auto lines = renderer.generate_grid_lines();
  REQUIRE_FALSE(lines.empty());

  // Extent 5.0, spacing 1.0 -> 5 steps each side = 10 non-zero lines per direction = 20 grid lines
  // + 3 primary axes (X, Z, Y) = 23 lines
  CHECK(lines.size() == 23);

  // Check visibility toggle
  opts.grid.visible = false;
  renderer.set_options(opts);
  CHECK(renderer.generate_grid_lines().empty());
}

TEST_CASE("preview: Dummy scene objects generation (locator, plane, box)", "[preview]") {
  Project project = make_preview_test_project();

  std::vector<Dummy> dummies;
  dummies.push_back(Dummy{
      .name = "loc1",
      .kind = "locator",
      .world_from_dummy = Sophus::SE3d(Eigen::Quaterniond::Identity(), Vec3(1.0, 0.0, 1.0)),
      .size = Vec3(0.5, 0.5, 0.5),
  });
  dummies.push_back(Dummy{
      .name = "plane1",
      .kind = "plane",
      .world_from_dummy = Sophus::SE3d(Eigen::Quaterniond::Identity(), Vec3(-1.0, 0.0, 1.0)),
      .size = Vec3(2.0, 0.0, 2.0),
  });
  dummies.push_back(Dummy{
      .name = "box1",
      .kind = "box",
      .world_from_dummy = Sophus::SE3d(Eigen::Quaterniond::Identity(), Vec3(0.0, 1.0, 0.0)),
      .size = Vec3(1.0, 1.0, 1.0),
  });

  set_dummies(project, dummies);

  PreviewRenderer renderer(&project);
  const auto lines = renderer.generate_dummy_lines();
  REQUIRE_FALSE(lines.empty());

  // Locator: 3 lines. Plane: 6 lines (4 edges + 2 diagonals). Box: 12 edges. Total = 21 lines.
  CHECK(lines.size() == 21);
}

TEST_CASE("preview: Requirement 1 - Uses the same lens model for distortion as exports",
          "[preview]") {
  Project project = make_preview_test_project(3);

  SECTION("Resolves identity lens model when unconfigured") {
    PreviewRenderer renderer(&project);
    const auto [lens, params] = renderer.resolve_lens_model();
    REQUIRE(lens != nullptr);
    CHECK(lens->id() == "identity");
    CHECK(params.empty());
  }

  SECTION("Resolves brown_conrady lens model and parameters from project camera extra") {
    project.camera.extra["lens_model"] = "brown_conrady";
    project.camera.extra["lens_params"] = {-0.15, 0.02, 0.0, 0.0};

    PreviewRenderer renderer(&project);
    const auto [lens, params] = renderer.resolve_lens_model();
    REQUIRE(lens != nullptr);
    CHECK(lens->id() == "brown_conrady");
    REQUIRE(params.size() == 4);
    CHECK_THAT(params[0], WithinAbs(-0.15, 1e-6));
    CHECK_THAT(params[1], WithinAbs(0.02, 1e-6));
  }

  SECTION("Resolves lens model with named fields and priors") {
    project.camera.extra["lens_model"] = "division";
    project.camera.extra["k1"] = -0.2;

    PreviewRenderer renderer(&project);
    const auto [lens, params] = renderer.resolve_lens_model();
    REQUIRE(lens != nullptr);
    CHECK(lens->id() == "division");
    REQUIRE(params.size() == 2);
    CHECK_THAT(params[0], WithinAbs(-0.2, 1e-6));
  }

  SECTION("Distortion curves lines faithfully matching LensModel::distort") {
    PreviewOptions opts_undistorted;
    opts_undistorted.grid.visible = true;
    opts_undistorted.grid.extent = 4.0;
    opts_undistorted.grid.spacing = 1.0;
    opts_undistorted.dummies.visible = false;

    PreviewRenderer rend_pinhole(&project, opts_undistorted);
    const auto segments_pinhole = rend_pinhole.project_lines_for_frame(1);
    REQUIRE_FALSE(segments_pinhole.empty());

    // With barrel distortion k1 = -0.25
    PreviewOptions opts_distorted = opts_undistorted;
    opts_distorted.lens_model = std::move(make_brown_conrady_lens_model(2).value());
    opts_distorted.lens_params = {-0.25, 0.0, 0.0, 0.0};

    PreviewRenderer rend_distorted(&project, opts_distorted);
    const auto segments_distorted = rend_distorted.project_lines_for_frame(1);
    REQUIRE_FALSE(segments_distorted.empty());

    // Segment coordinates should differ between undistorted and distorted
    bool any_diff = false;
    for (std::size_t i = 0; i < segments_pinhole.size() && i < segments_distorted.size(); ++i) {
      if ((segments_pinhole[i].p0 - segments_distorted[i].p0).norm() > 1.0) {
        any_diff = true;
        break;
      }
    }
    CHECK(any_diff);

    // Pick an off-center grid segment and verify radial barrel effect:
    // Distorted pixel distance from optical center is smaller than pinhole for outer points
    const Vec2 center(project.camera.cx, project.camera.cy);
    double max_dist_pinhole = 0.0;
    double corresponding_dist_distorted = 0.0;
    for (std::size_t i = 0; i < segments_pinhole.size() && i < segments_distorted.size(); ++i) {
      const double d_p = (segments_pinhole[i].p0 - center).norm();
      if (d_p > max_dist_pinhole) {
        max_dist_pinhole = d_p;
        corresponding_dist_distorted = (segments_distorted[i].p0 - center).norm();
      }
    }
    CHECK(max_dist_pinhole > 200.0);
    CHECK(corresponding_dist_distorted < max_dist_pinhole);
  }
}

TEST_CASE("preview: Frame rendering and plate composition", "[preview]") {
  Project project = make_preview_test_project(2);

  std::vector<Dummy> dummies;
  dummies.push_back(Dummy{
      .name = "box",
      .kind = "box",
      .world_from_dummy = Sophus::SE3d(Eigen::Quaterniond::Identity(), Vec3(0.0, 0.0, 0.0)),
      .size = Vec3(1.0, 1.0, 1.0),
  });
  set_dummies(project, dummies);

  PreviewRenderer renderer(&project);

  SECTION("Render onto fallback background") {
    auto res = renderer.render_frame(1);
    REQUIRE(res.ok());
    const ImageFrame& frame = res.value();
    CHECK(frame.width == 1920);
    CHECK(frame.height == 1080);
    REQUIRE(frame.rgba.size() == 1920 * 1080 * 4);

    // Count non-background pixels to confirm geometry rasterized
    const float bg_r = renderer.options().background_color.r;
    int drawn_pixels = 0;
    for (std::size_t i = 0; i < frame.rgba.size(); i += 4) {
      if (std::abs(frame.rgba[i] - bg_r) > 0.05f) {
        drawn_pixels++;
      }
    }
    CHECK(drawn_pixels > 100);
  }

  SECTION("Render onto user plate with alpha blending") {
    ImageFrame plate;
    plate.width = 1920;
    plate.height = 1080;
    plate.rgba.resize(static_cast<std::size_t>(1920) * 1080 * 4, 0.5f);  // Flat mid-grey plate

    auto res = renderer.render_frame(1, &plate);
    REQUIRE(res.ok());
    const ImageFrame& out = res.value();

    int modified = 0;
    for (std::size_t i = 0; i < out.rgba.size(); i += 4) {
      if (std::abs(out.rgba[i] - 0.5f) > 0.01f) {
        modified++;
      }
    }
    CHECK(modified > 100);
  }
}

TEST_CASE("preview: OpenImageIO image writing", "[preview]") {
  TempTestDir temp_dir;

  ImageFrame frame;
  frame.width = 64;
  frame.height = 48;
  frame.rgba.resize(static_cast<std::size_t>(64) * 48 * 4, 0.8f);

  SECTION("Write PNG image") {
    const auto file_path = temp_dir.path / "test_frame.png";
    Status st = write_preview_image(file_path, frame);
    REQUIRE(st.ok());
    REQUIRE(std::filesystem::exists(file_path));
    CHECK(std::filesystem::file_size(file_path) > 0);

    // Read back with OIIO to verify
    std::unique_ptr<OIIO::ImageInput> in = OIIO::ImageInput::open(file_path.string());
    REQUIRE(in != nullptr);
    const auto& spec = in->spec();
    CHECK(spec.width == 64);
    CHECK(spec.height == 48);
    CHECK(spec.nchannels == 4);
    in->close();
  }

  SECTION("Write EXR float image") {
    const auto file_path = temp_dir.path / "test_frame.exr";
    Status st = write_preview_image(file_path, frame);
    REQUIRE(st.ok());
    REQUIRE(std::filesystem::exists(file_path));

    std::unique_ptr<OIIO::ImageInput> in = OIIO::ImageInput::open(file_path.string());
    REQUIRE(in != nullptr);
    const auto& spec = in->spec();
    CHECK(spec.width == 64);
    CHECK(spec.height == 48);
    CHECK(spec.format == OIIO::TypeDesc::FLOAT);
    in->close();
  }
}

TEST_CASE("preview: Export sequence as image sequence", "[preview]") {
  TempTestDir temp_dir;
  Project project = make_preview_test_project(4);

  std::vector<Dummy> dummies;
  dummies.push_back(Dummy{
      .name = "center_locator",
      .kind = "locator",
      .world_from_dummy = Sophus::SE3d(Eigen::Quaterniond::Identity(), Vec3::Zero()),
      .size = Vec3::Ones(),
  });
  set_dummies(project, dummies);

  PreviewRenderer renderer(&project);

  PreviewExportOptions export_opts;
  export_opts.output_directory = temp_dir.path;
  export_opts.filename_pattern = "shot_preview_%04d.png";
  export_opts.start_frame = 1;
  export_opts.end_frame = 3;

  std::vector<int> progress_frames;
  export_opts.progress_callback = [&](int frame, int current_idx, int total) {
    (void)current_idx;
    (void)total;
    progress_frames.push_back(frame);
    return true;
  };

  auto res = renderer.export_sequence(export_opts);
  REQUIRE(res.ok());
  const auto& export_res = res.value();

  CHECK(export_res.frames_exported == 3);
  CHECK(export_res.exported_files.size() == 3);
  CHECK(progress_frames == std::vector<int>{1, 2, 3});

  // Verify all exported files exist on disk
  for (const auto& f : export_res.exported_files) {
    CHECK(std::filesystem::exists(f));
    CHECK(std::filesystem::file_size(f) > 0);
  }

  CHECK(std::filesystem::exists(temp_dir.path / "shot_preview_0001.png"));
  CHECK(std::filesystem::exists(temp_dir.path / "shot_preview_0002.png"));
  CHECK(std::filesystem::exists(temp_dir.path / "shot_preview_0003.png"));

  SECTION("Early cancellation via callback") {
    export_opts.filename_pattern = "canceled_%04d.png";
    export_opts.progress_callback = [](int frame, int current_idx, int total) {
      (void)current_idx;
      (void)total;
      return frame < 2;  // Abort on frame 2
    };

    auto cancel_res = renderer.export_sequence(export_opts);
    REQUIRE(cancel_res.ok());
    CHECK(cancel_res.value().frames_exported == 1);
  }

  SECTION("Free function export_preview_sequence") {
    PreviewOptions p_opts;
    export_opts.filename_pattern = "free_fn_%04d.png";
    export_opts.explicit_frames = {2, 4};
    export_opts.progress_callback = nullptr;

    auto fn_res = export_preview_sequence(project, p_opts, export_opts);
    REQUIRE(fn_res.ok());
    CHECK(fn_res.value().frames_exported == 2);
    CHECK(std::filesystem::exists(temp_dir.path / "free_fn_0002.png"));
    CHECK(std::filesystem::exists(temp_dir.path / "free_fn_0004.png"));
  }
}
