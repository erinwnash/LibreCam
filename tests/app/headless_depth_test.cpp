// Headless run of the depth-pass features on a real project (hidden: it needs a project file and its footage).
//
//   LIBRECAM_HEADLESS_PROJECT=<project.json>  LIBRECAM_HEADLESS_OUT=<folder for the new files>
//   librecam_tests "[headless_depth]"
//
// The project's own footage is reopened from the sequence it names. No depth model is run here: the depth files are
// made from the project's own solve (each tracked point's depth in its camera, filled between points and scaled by a
// known factor), so the run checks that everything works end to end on real-sized data and that the numbers come back
// as put in. It is NOT independent evidence that a real depth pass agrees with the solve.

#include "session/session.hpp"

#include "librecam/depth_fusion.hpp"
#include "librecam/image_source.hpp"
#include "librecam/output_guard.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

namespace fs = std::filesystem;
using namespace librecam;

constexpr double kTrueScale = 2.5;  // pass value = kTrueScale * solve depth (a known answer to recover)
constexpr int kDownscale = 8;

// Fills the empty cells of a grid from the full ones: average down, then copy up into the holes.
void fill_holes(std::vector<float>& v, std::vector<float>& w, int cw, int ch) {
  if (cw <= 1 && ch <= 1) {
    return;
  }
  const int nw = (cw + 1) / 2;
  const int nh = (ch + 1) / 2;
  std::vector<float> sv(static_cast<std::size_t>(nw) * static_cast<std::size_t>(nh), 0.0F);
  std::vector<float> sw(sv.size(), 0.0F);
  for (int y = 0; y < ch; ++y) {
    for (int x = 0; x < cw; ++x) {
      const std::size_t i = static_cast<std::size_t>(y) * static_cast<std::size_t>(cw) + static_cast<std::size_t>(x);
      const std::size_t j = static_cast<std::size_t>(y / 2) * static_cast<std::size_t>(nw) + static_cast<std::size_t>(x / 2);
      if (w[i] > 0.0F) {
        sv[j] += v[i] * w[i];
        sw[j] += w[i];
      }
    }
  }
  for (std::size_t j = 0; j < sv.size(); ++j) {
    if (sw[j] > 0.0F) {
      sv[j] /= sw[j];
    }
  }
  fill_holes(sv, sw, nw, nh);
  for (int y = 0; y < ch; ++y) {
    for (int x = 0; x < cw; ++x) {
      const std::size_t i = static_cast<std::size_t>(y) * static_cast<std::size_t>(cw) + static_cast<std::size_t>(x);
      if (w[i] <= 0.0F) {
        v[i] = sv[static_cast<std::size_t>(y / 2) * static_cast<std::size_t>(nw) + static_cast<std::size_t>(x / 2)];
        w[i] = 1e-3F;
      }
    }
  }
}

float noise(int frame, int x, int y) {  // deterministic, about +-3 %
  unsigned h = static_cast<unsigned>(frame) * 73856093U ^ static_cast<unsigned>(x) * 19349663U ^ static_cast<unsigned>(y) * 83492791U;
  h ^= h >> 13;
  h *= 0x5bd1e995U;
  h ^= h >> 15;
  return 1.0F + 0.03F * (static_cast<float>(h % 2001U) / 1000.0F - 1.0F);
}

}  // namespace

TEST_CASE("headless depth: the depth-pass features on a real project", "[.][headless_depth]") {
  const char* proj_env = std::getenv("LIBRECAM_HEADLESS_PROJECT");
  const char* out_env = std::getenv("LIBRECAM_HEADLESS_OUT");
  REQUIRE(proj_env != nullptr);
  REQUIRE(out_env != nullptr);
  const fs::path project_path = proj_env;
  const fs::path out = out_env;
  fs::create_directories(out);

  // The footage the project names.
  std::ifstream in(project_path);
  const nlohmann::json doc = nlohmann::json::parse(in);
  const std::string spec = doc.at("provenance").at("sequence").at("spec").get<std::string>();
  std::printf("[headless] project %s\n[headless] footage %s\n", project_path.string().c_str(), spec.c_str());

  Session session;
  REQUIRE(session.load(project_path).ok());
  const auto attached = session.attach_sequence(spec);
  INFO(std::string(attached.ok() ? "" : attached.error().message));
  REQUIRE(attached.ok());
  const Project& project = session.project();
  const int W = project.camera.image_width;
  const int H = project.camera.image_height;
  std::printf("[headless] plate %dx%d, %zu tracks, %zu points, %zu poses, camera %s\n", W, H, project.tracks.size(),
              project.points.size(), project.poses.size(), project.camera.source == ParamSource::kKnown ? "known" : "estimated");
  REQUIRE(!project.poses.empty());
  REQUIRE(!project.points.empty());

  // 1. Run out the depth files (a pass made from the solve; see the header).
  const fs::path depth_dir = out / "depth_z";
  fs::create_directories(depth_dir);
  std::unordered_map<int, Vec3> point;
  for (const auto& p : project.points) {
    point[p.track_id] = p.position;
  }
  const int dw = W / kDownscale;
  const int dh = H / kDownscale;
  int written = 0;
  for (const auto& pose : project.poses) {
    std::vector<float> v(static_cast<std::size_t>(dw) * static_cast<std::size_t>(dh), 0.0F);
    std::vector<float> w(v.size(), 0.0F);
    for (const auto& t : project.tracks) {
      const auto pt = point.find(t.id);
      if (pt == point.end() || !(t.weight > 0.0)) {
        continue;
      }
      for (const auto& o : t.observations) {
        if (o.frame != pose.frame) {
          continue;
        }
        const double z = (pose.camera_from_world * pt->second).z();
        const int cx = static_cast<int>(o.uv.x() / kDownscale);
        const int cy = static_cast<int>(o.uv.y() / kDownscale);
        if (z > 0.0 && cx >= 0 && cy >= 0 && cx < dw && cy < dh) {
          const std::size_t i = static_cast<std::size_t>(cy) * static_cast<std::size_t>(dw) + static_cast<std::size_t>(cx);
          v[i] += static_cast<float>(kTrueScale * z);
          w[i] += 1.0F;
        }
      }
    }
    for (std::size_t i = 0; i < v.size(); ++i) {
      if (w[i] > 0.0F) {
        v[i] /= w[i];
      }
    }
    fill_holes(v, w, dw, dh);
    ImageFrame f;
    f.width = dw;
    f.height = dh;
    f.rgba.assign(v.size() * 4U, 1.0F);
    for (std::size_t i = 0; i < v.size(); ++i) {
      const float d = v[i] * noise(pose.frame, static_cast<int>(i % static_cast<std::size_t>(dw)), static_cast<int>(i / static_cast<std::size_t>(dw)));
      f.rgba[i * 4] = f.rgba[i * 4 + 1] = f.rgba[i * 4 + 2] = d;
    }
    char name[48];
    std::snprintf(name, sizeof(name), "depth.%04d.exr", pose.frame);
    const auto status = write_image(depth_dir / name, f);
    INFO(std::string(status.ok() ? "" : status.error().message));
    REQUIRE(status.ok());
    ++written;
  }
  std::printf("[headless] wrote %d depth frames (%dx%d, = %.2f x solve depth, +-3%% noise) to %s\n", written, dw, dh,
              kTrueScale, depth_dir.string().c_str());

  // 2. Load the pass beside the footage.
  DepthPassSpec dspec;
  dspec.path = depth_dir.string();
  dspec.meaning = DepthMeaning::kZ;
  REQUIRE(session.set_depth_pass(dspec).ok());

  // 3. Alignment: the recovered scale should be the one put in.
  const auto aligned = session.align_depth_pass();
  REQUIRE(aligned.ok());
  const DepthAlignment& a = aligned.value();
  std::printf("[headless] alignment: %d of %zu frames fit, median scale %.4f (put in %.2f), wander %.1f%%, wanders=%d\n",
              a.frames_ok, a.frames.size(), a.median_scale, kTrueScale, a.scale_spread * 100.0, a.scale_wanders ? 1 : 0);
  for (const auto& f : a.findings) {
    std::printf("[headless]   finding: %s\n", f.c_str());
  }
  CHECK(a.frames_ok >= static_cast<int>(a.frames.size()) * 9 / 10);
  CHECK(std::abs(a.median_scale / kTrueScale - 1.0) < 0.05);
  CHECK_FALSE(a.likely_meaning.has_value());

  // 4. Track cues.
  const auto cues = session.depth_track_cues(a);
  REQUIRE(cues.ok());
  std::printf("[headless] cues: %zu tracks judged, %d disagree, %d look like they move\n", cues.value().tracks.size(),
              cues.value().disagreeing, cues.value().moving_like);

  // 5. Scale sources, with a focus distance given for the middle of the first frame.
  FocalPlaneInput fp;
  fp.frame = project.poses.front().frame;
  fp.x0 = W * 0.35;
  fp.x1 = W * 0.65;
  fp.y0 = H * 0.35;
  fp.y1 = H * 0.65;
  fp.focus_distance_m = 3.0;
  fp.tolerance = 0.2;
  session.set_focal_plane(fp);
  const ScaleReport scales = session.scale_report();
  for (const auto& s : scales.sources) {
    if (s.available) {
      std::printf("[headless] scale source %s: %.4g m/unit, +-%.0f%%, %s\n", scale_source_name(s.kind), s.metres_per_unit,
                  s.relative_uncertainty * 100.0, s.measured ? "measured" : "estimated");
    } else {
      std::printf("[headless] scale source %s: not available (%s)\n", scale_source_name(s.kind), s.unavailable_reason.c_str());
    }
  }
  for (const auto& f : scales.findings) {
    std::printf("[headless]   scale finding: %s\n", f.c_str());
  }
  session.clear_focal_plane();

  // 6. Rough scene.
  const auto fused = fuse_depth_pass(project, *session.depth_pass(), a, W, H);
  REQUIRE(fused.ok());
  const GroundEstimate ground = estimate_ground(fused.value(), project);
  std::printf("[headless] rough scene: %zu points from %d frames (%d skipped), voxel %.4g, ground %s\n",
              fused.value().points.size(), fused.value().frames_used, fused.value().frames_skipped, fused.value().voxel,
              ground.found ? "found" : "not found");
  const double metres_per_unit = scales.best >= 0 ? scales.sources[static_cast<std::size_t>(scales.best)].metres_per_unit : 0.0;
  REQUIRE(write_exported(out.string(), {fused_cloud_ply(fused.value(), metres_per_unit, "depth_scene_headless.ply")}).ok());
  CHECK(fused.value().points.size() > 100);

  // 7. A wrongly labelled pass must be caught.
  {
    DepthPassSpec wrong = dspec;
    wrong.meaning = DepthMeaning::kInverse;
    REQUIRE(session.set_depth_pass(wrong).ok());
    const auto bad = session.align_depth_pass();
    REQUIRE(bad.ok());
    const DepthTermCheck check = depth_term_allowed(bad.value());
    std::printf("[headless] mislabelled as inverse: likely meaning %s; cue allowed=%d (%s)\n",
                bad.value().likely_meaning ? depth_meaning_name(*bad.value().likely_meaning) : "none", check.allowed ? 1 : 0,
                check.reason.c_str());
    CHECK_FALSE(check.allowed);
    REQUIRE(session.set_depth_pass(dspec).ok());
  }

  // 8. Save the project as the new version, with the pass linked and the cue still off.
  const fs::path saved = project_path.parent_path() / "test007_headless_v002.json";
  const auto saved_status = session.save(saved);
  INFO(std::string(saved_status.ok() ? "" : saved_status.error().message));
  REQUIRE(saved_status.ok());
  std::printf("[headless] saved %s\n", saved.string().c_str());

  // 9. The depth cue in a second solve (opt-in; refused with a note unless the lens is known and the pass checks out).
  session.set_depth_cue_in_solve(true);
  const auto solved = session.solve();
  REQUIRE(solved.ok());
  std::printf("[headless] solve with the depth cue: rms %.3f px, %d of %d frames\n", solved.value().rms_px,
              solved.value().registered_frames, solved.value().frames);
  for (const auto& n : solved.value().notes) {
    std::printf("[headless]   note: %s\n", n.c_str());
  }
}
