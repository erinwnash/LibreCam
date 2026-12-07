#pragma once

// Set scans (LIDAR, photogrammetry clouds): read one, thin it, and align the solved world to it, so the world, up and
// scale come from the set (docs/future/lidar-data.md, phase 1). A scan is a read-only input.
//
//  - Readers: PLY point clouds (ASCII and binary, either byte order) and plain text (XYZ, PTS: the first three numbers
//    of each line; a PTS count line is skipped). Our own code: no outside library, nothing to licence.
//  - Coordinates stay in double precision about a local origin, so a georeferenced scan millions of metres from zero
//    keeps its precision. Units and up are given by the person, never guessed; the scan is converted to metres, Z up.
//  - Alignment: three or more marked pairs (a solved point and the same place in the scan) give the similarity in
//    closed form, with each pair's residual so a bad pair shows. Registration then refines it: scaled ICP of the
//    solved points to the scan, the farthest matches trimmed each round so moving objects and points off the scan do
//    not drag it.

#include <Eigen/Core>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/metrics.hpp"
#include "librecam/result.hpp"

namespace librecam {

struct ScanReadOptions {
  std::string units = "m";      ///< Of the file: m, cm, mm, ft, in.
  char up = 'z';                ///< 'z' or 'y': which axis is up in the file. Converted to Z up.
  std::size_t max_points = 50'000'000;  ///< A larger file is refused rather than filling the memory.
};

struct ScanCloud {
  std::filesystem::path source;
  Vec3 origin = Vec3::Zero();  ///< Metres, Z up: every point is origin + offset.
  std::vector<Eigen::Vector3f> offsets;
  [[nodiscard]] Vec3 point(std::size_t i) const {
    return origin + offsets[i].cast<double>();
  }
  [[nodiscard]] std::size_t size() const {
    return offsets.size();
  }
};

[[nodiscard]] Result<ScanCloud> read_scan(const std::filesystem::path& path, const ScanReadOptions& options = {});
/// Parses a scan already in memory; `extension` picks the reader (".ply", ".xyz", ".pts", ".txt").
[[nodiscard]] Result<ScanCloud> parse_scan(const std::string& bytes, const std::string& extension,
                                           const ScanReadOptions& options = {});

/// One point per voxel of `size` metres (the first seen), for the solve and the viewer.
[[nodiscard]] ScanCloud thin_scan(const ScanCloud& cloud, double voxel_m);

/// Nearest-point lookups in a scan, on a voxel hash.
class ScanIndex {
 public:
  ScanIndex(const ScanCloud& cloud, double cell_m);
  /// The nearest scan point within `max_distance_m` of `p` (metres, same frame as the cloud); nothing when none.
  [[nodiscard]] std::optional<Vec3> nearest(const Vec3& p, double max_distance_m) const;

 private:
  struct Key {
    long long x, y, z;
    bool operator==(const Key&) const = default;
  };
  struct Hash {
    std::size_t operator()(const Key& k) const;
  };
  [[nodiscard]] Key key_of(const Vec3& p) const;
  const ScanCloud* cloud_;
  double cell_;
  std::unordered_map<Key, std::vector<std::uint32_t>, Hash> cells_;
};

struct ScanAlignment {
  Similarity scan_from_world;          ///< Takes the solved world to the scan's (metres, Z up).
  std::vector<double> pair_residuals;  ///< Metres, per marked pair (empty after registration only).
  double rms_m = 0.0;                  ///< Over the pairs, or over the matches registration kept.
  int matches = 0;                     ///< Pairs, or matches kept in the last registration round.
  int iterations = 0;
};

/// The similarity from marked pairs: `world[i]` (solved points) to `scan[i]`. Three or more, not all in a line.
[[nodiscard]] Result<ScanAlignment> align_scan_pairs(const std::vector<Vec3>& world, const std::vector<Vec3>& scan);

struct ScanRegistrationOptions {
  int iterations = 40;
  double start_distance_m = 0.5;  ///< Matches farther than this are ignored in the first round...
  double end_distance_m = 0.05;   ///< ...shrinking to this by the last.
  double keep_fraction = 0.8;     ///< The nearest this share of matches is used each round.
  bool scale = true;              ///< Refine the scale too (false: rotation and translation only).
  int min_matches = 6;
};

/// Scaled ICP of the solved points to the scan, from `start`. Errors when too few points find the scan.
[[nodiscard]] Result<ScanAlignment> register_to_scan(const std::vector<Vec3>& world, const ScanCloud& cloud,
                                                     const Similarity& start, const ScanRegistrationOptions& options = {});

/// `s` applied to a point: scale * R * p + t.
[[nodiscard]] inline Vec3 apply_similarity(const Similarity& s, const Vec3& p) {
  return s.scale * (s.rotation * p) + s.translation;
}

}  // namespace librecam
