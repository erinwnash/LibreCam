#include "librecam/planar_group.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

using namespace librecam;  // NOLINT(google-build-using-namespace)

namespace {

/// The true plane motion: a slow perspective drift, a turn and a scale, so every homography term moves.
Eigen::Matrix3d truth(int frame) {
  const double t = frame * 0.02;
  const double c = std::cos(0.3 * t);
  const double s = std::sin(0.3 * t);
  Eigen::Matrix3d h;
  h << (1.0 + 0.1 * t) * c, -s, 40.0 * t, s, (1.0 + 0.1 * t) * c, -25.0 * t, 1e-5 * t, -2e-5 * t, 1.0;
  return h;
}

/// A 6 by 5 grid on a plane, each track seen in a window of frames so that none lasts the whole shot.
Project grid_project(int frames, double noise_px, unsigned seed) {
  Project p;
  std::mt19937 rng(seed);
  std::normal_distribution<double> n(0.0, noise_px);
  int id = 1;
  for (int gx = 0; gx < 6; ++gx) {
    for (int gy = 0; gy < 5; ++gy) {
      const Vec2 plane(400.0 + gx * 120.0, 300.0 + gy * 100.0);
      Track t;
      t.id = id++;
      // Staggered lifetimes: each track lives for 40 frames, starting at a different place.
      const int start = ((gx * 5 + gy) * 7) % std::max(1, frames - 40);
      for (int f = 0; f < frames; ++f) {
        const bool alive = (gx + gy) % 3 == 0 || (f >= start && f < start + 40);
        if (!alive) {
          continue;
        }
        const auto uv = apply_homography(truth(f), plane);
        t.observations.push_back(Observation{.frame = f, .uv = *uv + Vec2(n(rng), n(rng))});
      }
      p.tracks.push_back(t);
    }
  }
  return p;
}

std::vector<int> ids(const Project& p) {
  std::vector<int> out;
  for (const Track& t : p.tracks) {
    out.push_back(t.id);
  }
  return out;
}

}  // namespace

TEST_CASE("fit_homography recovers a homography exactly and refuses collinear points", "[planar]") {
  const Eigen::Matrix3d h = truth(30);
  std::vector<Vec2> from{{0, 0}, {100, 0}, {100, 80}, {0, 80}, {50, 40}};
  std::vector<Vec2> to;
  for (const Vec2& p : from) {
    to.push_back(*apply_homography(h, p));
  }
  const auto fit = fit_homography(from, to);
  REQUIRE(fit);
  CHECK((*fit - h / h(2, 2)).norm() < 1e-8);
  const std::vector<Vec2> line{{0, 0}, {1, 1}, {2, 2}, {3, 3}};
  CHECK_FALSE(fit_homography(line, line));
}

TEST_CASE("a planar group is carried through tracks that come and go", "[planar]") {
  const Project p = grid_project(120, 0.3, 7);
  const auto r = solve_planar_group(p, ids(p), PlanarOptions{.reference_frame = 0});
  REQUIRE(r.ok());
  const PlanarReport& rep = r.value();
  CHECK(rep.reference_frame == 0);
  CHECK(rep.frames.size() == 120);
  CHECK(rep.unplaced.empty());
  CHECK(rep.rms_px < 0.6);
  // The plane is carried, not chained: the far end of the shot still lands where the truth puts a corner.
  const Vec2 corner(400.0, 300.0);
  const auto mapped = rep.map_point(corner, 119);
  REQUIRE(mapped);
  CHECK((*mapped - *apply_homography(truth(119), corner)).norm() < 1.0);
}

TEST_CASE("a slipping track is set aside and proposed for a gate", "[planar]") {
  Project p = grid_project(80, 0.2, 11);
  // Track 1 slides off the surface for frames 30..44 (a reflection, a foreground edge).
  for (Observation& o : p.tracks[0].observations) {
    if (o.frame >= 30 && o.frame < 45) {
      o.uv += Vec2(12.0 + (o.frame - 30), -6.0);
    }
  }
  const auto r = solve_planar_group(p, ids(p), PlanarOptions{.reference_frame = 0});
  REQUIRE(r.ok());
  const PlanarReport& rep = r.value();
  bool gated = false;
  for (const PlanarGateProposal& g : rep.gate_proposals) {
    gated = gated || (g.track == p.tracks[0].id && g.first <= 31 && g.last >= 43);
  }
  CHECK(gated);
  CHECK(rep.rms_px < 0.5);
  // The slip did not pull the plane: a frame in the middle of it is still right.
  const Vec2 probe(700.0, 500.0);
  CHECK((*rep.map_point(probe, 37) - *apply_homography(truth(37), probe)).norm() < 0.8);
}

TEST_CASE("prediction fills a short gap and a corner pin follows the plane", "[planar]") {
  Project p = grid_project(60, 0.0, 3);
  // Drop every observation of frames 20..22: those frames are unplaced but interpolated.
  for (Track& t : p.tracks) {
    std::erase_if(t.observations, [](const Observation& o) { return o.frame >= 20 && o.frame <= 22; });
  }
  const auto r = solve_planar_group(p, ids(p), PlanarOptions{.reference_frame = 0});
  REQUIRE(r.ok());
  const PlanarReport& rep = r.value();
  const auto predicted = rep.predict_track(p.tracks[0].id, 21);
  REQUIRE(predicted);
  const Vec2 plane(400.0, 300.0);  // track 1's place on the plane (grid 0,0)
  CHECK((*predicted - *apply_homography(truth(21), plane)).norm() < 1.0);
  CHECK_FALSE(rep.homography_at(200));
  const auto pin = planar_corner_pin(rep, planar_bounds(rep));
  REQUIRE(pin.size() == rep.frames.size());
  CHECK((pin.front().corners[0] - Vec2(400.0, 300.0)).norm() < 1e-6);
}

TEST_CASE("too few tracks is an error, not a guess", "[planar]") {
  Project p = grid_project(10, 0.0, 1);
  p.tracks.resize(3);
  CHECK_FALSE(solve_planar_group(p, ids(p)).ok());
}

TEST_CASE("the corner pin is written as a Nuke CornerPin2D in Nuke's convention", "[planar]") {
  const Project p = grid_project(5, 0.0, 2);
  const auto r = solve_planar_group(p, ids(p), PlanarOptions{.reference_frame = 0});
  REQUIRE(r.ok());
  const std::array<Vec2, 4> corners{Vec2(399.5, 299.5), Vec2(999.5, 299.5), Vec2(999.5, 799.5), Vec2(399.5, 799.5)};
  const std::string nk = nuke_corner_pin(r.value(), corners, 1080, "screen 1", 1001);
  CHECK(nk.starts_with("CornerPin2D {\n"));
  CHECK(nk.find("name CornerPin_screen_1") != std::string::npos);
  // Frame 0 is 1001; the top-left corner at (399.5, 299.5) is (400, 780) with y up.
  CHECK(nk.find("to1 {{curve x1001 400.0000") != std::string::npos);
  CHECK(nk.find("from1 {400.0000 780.0000}") != std::string::npos);
  CHECK(nk.find("reference frame 1001") != std::string::npos);
}
