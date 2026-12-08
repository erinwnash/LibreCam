#include "librecam/export/colmap.hpp"

// Catch2 after the Ceres headers: both define CHECK, and the last include wins.
#include <Eigen/Geometry>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <string>

#include "librecam/lens_model.hpp"

using namespace librecam;  // NOLINT(google-build-using-namespace)
using Catch::Approx;
using nlohmann::json;

namespace {

constexpr int kW = 1920;
constexpr int kH = 1080;

Sophus::SE3d pose(double yaw, const Vec3& position) {
  const Eigen::Quaterniond q(Eigen::AngleAxisd(yaw, Vec3::UnitY()));
  return Sophus::SE3d(q, position).inverse();
}

struct Shot {
  Project project;
  std::shared_ptr<const LensModel> lens;
  std::vector<double> params;
};

/// Five frames looking at a few points; the observations are the exact projections, through the lens when given.
Shot make_shot(bool with_lens) {
  Shot s;
  Project& p = s.project;
  p.camera.image_width = kW;
  p.camera.image_height = kH;
  p.camera.fx = 1500.0;
  p.camera.fy = 1500.0;
  p.camera.cx = 955.0;
  p.camera.cy = 545.0;
  if (with_lens) {
    auto made = make_lens_model("brown_conrady", 1);
    REQUIRE(made.ok());
    s.lens = std::shared_ptr<const LensModel>(std::move(made.value()));
    s.params = {-0.08, 0.01, 0.0, 0.0};
  }
  const std::vector<Vec3> world = {Vec3(0.5, 0.2, 6.0), Vec3(-1.0, -0.4, 9.0), Vec3(0.3, 0.8, 7.5),
                                   Vec3(-0.6, 0.5, 5.5)};
  for (int i = 0; i < 5; ++i) {
    p.poses.push_back(FramePose{.frame = 1001 + i, .camera_from_world = pose(0.02 * i, Vec3(0.1 * i, 0.0, 0.0))});
  }
  for (std::size_t k = 0; k < world.size(); ++k) {
    Track t;
    t.id = 10 + static_cast<int>(k);
    for (const FramePose& fp : p.poses) {
      const Vec3 c = fp.camera_from_world * world[k];
      Vec2 n(c.x() / c.z(), c.y() / c.z());
      if (with_lens) {
        Vec2 d = Vec2::Zero();
        REQUIRE(s.lens->distort(s.params.data(), n, d));
        n = d;
      }
      t.observations.push_back(
          Observation{.frame = fp.frame, .uv = Vec2(p.camera.fx * n.x() + p.camera.cx, p.camera.fy * n.y() + p.camera.cy)});
    }
    p.tracks.push_back(std::move(t));
    p.points.push_back(PointEntry{.track_id = 10 + static_cast<int>(k), .position = world[k]});
  }
  return s;
}

ExportInput input_for(const Shot& s) {
  ExportInput in;
  in.project = &s.project;
  in.filmback = Filmback::user(36.0, 20.25);
  in.lens = s.lens;
  in.lens_params = s.params;
  return in;
}

Result<ExportResult> run(const ExportInput& in, const json& settings = json::object()) {
  ExporterRegistry reg;
  REQUIRE(register_colmap_exporter(reg).ok());
  return reg.find("colmap")->run(in, settings);
}

ColmapModel read_back(const ExportResult& r) {
  REQUIRE(r.files.size() == 3);
  CHECK(r.files[0].name == "cameras.txt");
  CHECK(r.files[1].name == "images.txt");
  CHECK(r.files[2].name == "points3D.txt");
  auto m = read_colmap_text(r.files[0].bytes, r.files[1].bytes, r.files[2].bytes);
  REQUIRE(m.ok());
  return m.value();
}

/// Every 2D point of every image against its 3D point seen through the image's pinhole: the largest difference.
double worst_reprojection(const ColmapModel& m) {
  double worst = 0.0;
  for (const auto& [id, im] : m.images) {
    const ColmapCamera& cam = m.cameras.at(im.camera_id);
    REQUIRE(cam.model == "PINHOLE");
    const Eigen::Quaterniond q(im.qvec[0], im.qvec[1], im.qvec[2], im.qvec[3]);
    for (std::size_t i = 0; i < im.points2d.size(); ++i) {
      const Vec3 c = q * m.points.at(im.point3d_ids[i]).xyz + im.tvec;
      const Eigen::Vector2d uv(cam.params[0] * c.x() / c.z() + cam.params[2],
                               cam.params[1] * c.y() / c.z() + cam.params[3]);
      worst = std::max(worst, (uv - im.points2d[i]).norm());
    }
  }
  return worst;
}

}  // namespace

TEST_CASE("colmap: image names pad the frame to the run of #", "[colmap]") {
  CHECK(colmap_image_name("frame.####.png", 7) == "frame.0007.png");
  CHECK(colmap_image_name("shot_#.jpg", 1234) == "shot_1234.jpg");
  CHECK(colmap_image_name("a##b", -3) == "a-03b");
}

TEST_CASE("colmap: without a lens the plate is a pinhole and the points land on the tracks", "[colmap]") {
  const Shot s = make_shot(false);
  const auto r = run(input_for(s));
  REQUIRE(r.ok());
  const ColmapModel m = read_back(r.value());
  REQUIRE(m.cameras.size() == 1);
  const ColmapCamera& cam = m.cameras.begin()->second;
  CHECK(cam.width == kW);
  CHECK(cam.height == kH);
  CHECK(cam.params[2] == Approx(955.5));  // half a pixel on: COLMAP's pixel centres
  CHECK(cam.params[3] == Approx(545.5));
  CHECK(m.images.size() == 5);
  CHECK(m.images.at(1).name == "frame.1001.png");
  CHECK(m.points.size() == 4);
  CHECK(worst_reprojection(m) < 1e-6);
  for (const auto& [id, pt] : m.points) {
    CHECK(pt.track.size() == 5);
    CHECK(pt.error < 1e-6);
  }
}

TEST_CASE("colmap: with a lens the observations are undistorted for the overscanned pinhole", "[colmap]") {
  const Shot s = make_shot(true);
  ExportInput in = input_for(s);
  in.overscan = Overscan(20, 10, 30, 40);  // uneven margins come from the session, not the settings
  const auto r = run(in);
  REQUIRE(r.ok());
  const ColmapModel m = read_back(r.value());
  const ColmapCamera& cam = m.cameras.begin()->second;
  CHECK(cam.width == kW + 50);
  CHECK(cam.height == kH + 50);
  CHECK(cam.params[2] == Approx(955.5 + 20));
  CHECK(cam.params[3] == Approx(545.5 + 10));
  CHECK(worst_reprojection(m) < 1e-4);
  bool says_undistorted = false;
  for (const std::string& w : r.value().report.warnings) {
    says_undistorted = says_undistorted || w.find("undistorted") != std::string::npos;
  }
  CHECK(says_undistorted);
}

TEST_CASE("colmap: a zoom gives each focal length its own camera", "[colmap]") {
  const Shot s = make_shot(false);
  ExportInput in = input_for(s);
  in.zoom.frames = {1001, 1005};
  in.zoom.focal = {1500.0, 1900.0};
  const auto r = run(in);
  REQUIRE(r.ok());
  const ColmapModel m = read_back(r.value());
  CHECK(m.cameras.size() == 5);
  CHECK(m.cameras.at(m.images.at(5).camera_id).params[0] == Approx(1900.0));
}

TEST_CASE("colmap: settings are checked; the selection and range apply", "[colmap]") {
  const Shot s = make_shot(false);
  CHECK_FALSE(run(input_for(s), json{{"image_pattern", "no_hashes.png"}}).ok());
  CHECK_FALSE(run(input_for(s), json{{"image_pattern", "has space.####.png"}}).ok());
  ExportInput in = input_for(s);
  in.tracker_ids = {11, 12};
  const auto r = run(in, json{{"frames", {1002, 1003}}, {"image_pattern", "img_######.jpg"}});
  REQUIRE(r.ok());
  const ColmapModel m = read_back(r.value());
  CHECK(m.images.size() == 2);
  CHECK(m.images.at(1).name == "img_001002.jpg");
  CHECK(m.points.size() == 2);
  CHECK(m.points.contains(11));
  CHECK(m.points.contains(12));
}

TEST_CASE("colmap: the reader refuses a track that names a missing image", "[colmap]") {
  const std::string cameras = "1 PINHOLE 10 10 5 5 5 5\n";
  const std::string images = "1 1 0 0 0 0 0 0 1 a.png\n1 1 3\n";
  CHECK(read_colmap_text(cameras, images, "3 0 0 1 128 128 128 0 1 0\n").ok());
  CHECK_FALSE(read_colmap_text(cameras, images, "3 0 0 1 128 128 128 0 2 0\n").ok());
  CHECK_FALSE(read_colmap_text(cameras, "1 1 0 0 0 0 0 0 9 a.png\n\n", "").ok());
}
