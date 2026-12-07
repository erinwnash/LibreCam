#include "librecam/scan.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <bit>
#include <cctype>
#include <cmath>
#include <cstring>
#include <fstream>
#include <functional>
#include <limits>
#include <sstream>

#include "librecam/project.hpp"

namespace librecam {

namespace {

/// File axes to metres, Z up.
struct Converter {
  double scale = 1.0;
  bool y_up = false;
  [[nodiscard]] Vec3 operator()(double x, double y, double z) const {
    return y_up ? Vec3(x, -z, y) * scale : Vec3(x, y, z) * scale;
  }
};

class Builder {
 public:
  Builder(ScanCloud& cloud, std::size_t max_points) : cloud_(cloud), max_(max_points) {}
  Status add(const Vec3& p) {
    if (!p.allFinite()) {
      return ok_status();  // a hole in the scan, not a point
    }
    if (cloud_.offsets.empty()) {
      cloud_.origin = p;
    }
    if (cloud_.offsets.size() >= max_) {
      return Error{"the scan has more than " + std::to_string(max_) + " points; thin it first"};
    }
    cloud_.offsets.push_back((p - cloud_.origin).cast<float>());
    return ok_status();
  }

 private:
  ScanCloud& cloud_;
  std::size_t max_;
};

Result<ScanCloud> parse_text(const std::string& bytes, const Converter& to, const ScanReadOptions& options) {
  ScanCloud cloud;
  Builder add(cloud, options.max_points);
  std::istringstream in(bytes);
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#' || line[0] == '/') {
      continue;
    }
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream fields(line);
    double v[3];
    if (!(fields >> v[0] >> v[1] >> v[2])) {
      continue;  // a PTS count line, a header, or another line that is not a point
    }
    if (const Status s = add.add(to(v[0], v[1], v[2])); !s.ok()) {
      return s.error();
    }
  }
  if (cloud.offsets.empty()) {
    return Error{"no points were found in the scan"};
  }
  return cloud;
}

struct PlyProperty {
  std::string type;
  std::string name;
  bool list = false;
};
struct PlyElement {
  std::string name;
  std::size_t count = 0;
  std::vector<PlyProperty> properties;
};

int type_size(const std::string& t) {
  if (t == "char" || t == "uchar" || t == "int8" || t == "uint8") return 1;
  if (t == "short" || t == "ushort" || t == "int16" || t == "uint16") return 2;
  if (t == "int" || t == "uint" || t == "int32" || t == "uint32" || t == "float" || t == "float32") return 4;
  if (t == "double" || t == "float64") return 8;
  return 0;
}

double read_binary(const char* p, const std::string& t, bool swap) {
  unsigned char buf[8];
  const int n = type_size(t);
  std::memcpy(buf, p, static_cast<std::size_t>(n));
  if (swap) {
    std::reverse(buf, buf + n);
  }
  if (t == "char" || t == "int8") { std::int8_t v; std::memcpy(&v, buf, 1); return v; }
  if (t == "uchar" || t == "uint8") { std::uint8_t v; std::memcpy(&v, buf, 1); return v; }
  if (t == "short" || t == "int16") { std::int16_t v; std::memcpy(&v, buf, 2); return v; }
  if (t == "ushort" || t == "uint16") { std::uint16_t v; std::memcpy(&v, buf, 2); return v; }
  if (t == "int" || t == "int32") { std::int32_t v; std::memcpy(&v, buf, 4); return v; }
  if (t == "uint" || t == "uint32") { std::uint32_t v; std::memcpy(&v, buf, 4); return v; }
  if (t == "float" || t == "float32") { float v; std::memcpy(&v, buf, 4); return v; }
  double v;
  std::memcpy(&v, buf, 8);
  return v;
}

Result<ScanCloud> parse_ply(const std::string& bytes, const Converter& to, const ScanReadOptions& options) {
  const std::size_t end = bytes.find("end_header");
  if (!bytes.starts_with("ply") || end == std::string::npos) {
    return Error{"not a PLY file"};
  }
  std::size_t body = bytes.find('\n', end);
  if (body == std::string::npos) {
    return Error{"the PLY header does not end"};
  }
  ++body;
  std::istringstream header(bytes.substr(0, end));
  std::string line;
  std::string format;
  std::vector<PlyElement> elements;
  while (std::getline(header, line)) {
    std::istringstream w(line);
    std::string word;
    w >> word;
    if (word == "format") {
      w >> format;
    } else if (word == "element") {
      PlyElement e;
      w >> e.name >> e.count;
      elements.push_back(e);
    } else if (word == "property" && !elements.empty()) {
      PlyProperty p;
      w >> p.type;
      if (p.type == "list") {
        std::string count_type;
        w >> count_type >> p.type;
        p.list = true;
        p.type = count_type + ":" + p.type;
      }
      w >> p.name;
      elements.back().properties.push_back(p);
    }
  }
  const bool ascii = format == "ascii";
  const bool little = format == "binary_little_endian";
  if (!ascii && !little && format != "binary_big_endian") {
    return Error{"PLY format \"" + format + "\" is not ascii or binary"};
  }
  const bool swap = !ascii && (little != (std::endian::native == std::endian::little));
  ScanCloud cloud;
  Builder add(cloud, options.max_points);
  std::size_t at = body;
  std::istringstream text(ascii ? bytes.substr(body) : std::string());
  for (const PlyElement& e : elements) {
    const bool vertices = e.name == "vertex";
    int ix = -1;
    int iy = -1;
    int iz = -1;
    for (std::size_t i = 0; i < e.properties.size(); ++i) {
      const std::string& n = e.properties[i].name;
      if (n == "x") {
        ix = static_cast<int>(i);
      } else if (n == "y") {
        iy = static_cast<int>(i);
      } else if (n == "z") {
        iz = static_cast<int>(i);
      }
    }
    if (vertices && (ix < 0 || iy < 0 || iz < 0)) {
      return Error{"the PLY vertices have no x, y and z"};
    }
    for (std::size_t row = 0; row < e.count; ++row) {
      double xyz[3] = {0, 0, 0};
      if (ascii) {
        if (!std::getline(text, line)) {
          return Error{"the PLY file ends early"};
        }
        std::istringstream v(line);
        for (std::size_t i = 0; i < e.properties.size(); ++i) {
          if (e.properties[i].list) {
            std::size_t n = 0;
            v >> n;
            for (std::size_t k = 0; k < n; ++k) {
              double skip = 0;
              v >> skip;
            }
            continue;
          }
          double value = 0;
          if (!(v >> value)) {
            return Error{"a PLY " + e.name + " row is short"};
          }
          if (static_cast<int>(i) == ix) xyz[0] = value;
          if (static_cast<int>(i) == iy) xyz[1] = value;
          if (static_cast<int>(i) == iz) xyz[2] = value;
        }
      } else {
        for (std::size_t i = 0; i < e.properties.size(); ++i) {
          const PlyProperty& p = e.properties[i];
          if (p.list) {
            const std::string count_type = p.type.substr(0, p.type.find(':'));
            const std::string item_type = p.type.substr(p.type.find(':') + 1);
            const int cs = type_size(count_type);
            const int is = type_size(item_type);
            if (cs == 0 || is == 0 || at + static_cast<std::size_t>(cs) > bytes.size()) {
              return Error{"the PLY file ends early or has an unknown type"};
            }
            const auto n = static_cast<std::size_t>(read_binary(bytes.data() + at, count_type, swap));
            at += static_cast<std::size_t>(cs) + n * static_cast<std::size_t>(is);
            continue;
          }
          const int size = type_size(p.type);
          if (size == 0 || at + static_cast<std::size_t>(size) > bytes.size()) {
            return Error{"the PLY file ends early or has an unknown type \"" + p.type + "\""};
          }
          const double value = read_binary(bytes.data() + at, p.type, swap);
          at += static_cast<std::size_t>(size);
          if (static_cast<int>(i) == ix) xyz[0] = value;
          if (static_cast<int>(i) == iy) xyz[1] = value;
          if (static_cast<int>(i) == iz) xyz[2] = value;
        }
      }
      if (vertices) {
        if (const Status s = add.add(to(xyz[0], xyz[1], xyz[2])); !s.ok()) {
          return s.error();
        }
      }
    }
    if (vertices) {
      break;  // the points are read; what follows (faces) is not needed
    }
  }
  if (cloud.offsets.empty()) {
    return Error{"the PLY file has no vertices"};
  }
  return cloud;
}

}  // namespace

Result<ScanCloud> parse_scan(const std::string& bytes, const std::string& extension, const ScanReadOptions& options) {
  const double metres = meters_per_unit(options.units);
  if (!(metres > 0.0)) {
    return Error{"scan units \"" + options.units + "\" are not m, cm, mm, ft or in"};
  }
  if (options.up != 'z' && options.up != 'y') {
    return Error{"the scan's up axis must be y or z"};
  }
  const Converter to{.scale = metres, .y_up = options.up == 'y'};
  std::string ext = extension;
  std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (ext == ".ply") {
    return parse_ply(bytes, to, options);
  }
  if (ext == ".xyz" || ext == ".pts" || ext == ".txt" || ext == ".csv") {
    return parse_text(bytes, to, options);
  }
  return Error{"scans are read from PLY, XYZ, PTS or TXT files (E57 and LAS are not read yet)"};
}

Result<ScanCloud> read_scan(const std::filesystem::path& path, const ScanReadOptions& options) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return Error{"cannot open the scan " + path.string()};
  }
  std::ostringstream s;
  s << in.rdbuf();
  auto cloud = parse_scan(s.str(), path.extension().string(), options);
  if (cloud.ok()) {
    cloud.value().source = path;
  }
  return cloud;
}

ScanCloud thin_scan(const ScanCloud& cloud, double voxel_m) {
  if (!(voxel_m > 0.0)) {
    return cloud;
  }
  ScanCloud out;
  out.source = cloud.source;
  out.origin = cloud.origin;
  struct KeyHash {
    std::size_t operator()(const std::array<long long, 3>& k) const {
      return std::hash<long long>()(k[0] * 73856093LL ^ k[1] * 19349663LL ^ k[2] * 83492791LL);
    }
  };
  std::unordered_map<std::array<long long, 3>, bool, KeyHash> taken;
  for (const Eigen::Vector3f& o : cloud.offsets) {
    const std::array<long long, 3> k = {static_cast<long long>(std::floor(o.x() / voxel_m)),
                                        static_cast<long long>(std::floor(o.y() / voxel_m)),
                                        static_cast<long long>(std::floor(o.z() / voxel_m))};
    if (taken.emplace(k, true).second) {
      out.offsets.push_back(o);
    }
  }
  return out;
}

std::size_t ScanIndex::Hash::operator()(const Key& k) const {
  return std::hash<long long>()(k.x * 73856093LL ^ k.y * 19349663LL ^ k.z * 83492791LL);
}

ScanIndex::Key ScanIndex::key_of(const Vec3& p) const {
  const Vec3 o = (p - cloud_->origin) / cell_;
  return Key{static_cast<long long>(std::floor(o.x())), static_cast<long long>(std::floor(o.y())),
             static_cast<long long>(std::floor(o.z()))};
}

ScanIndex::ScanIndex(const ScanCloud& cloud, double cell_m) : cloud_(&cloud), cell_(cell_m > 0.0 ? cell_m : 0.1) {
  for (std::size_t i = 0; i < cloud.offsets.size(); ++i) {
    cells_[key_of(cloud.point(i))].push_back(static_cast<std::uint32_t>(i));
  }
}

std::optional<Vec3> ScanIndex::nearest(const Vec3& p, double max_distance_m) const {
  const Key c = key_of(p);
  const auto reach = static_cast<long long>(std::ceil(max_distance_m / cell_));
  double best = max_distance_m * max_distance_m;
  std::optional<Vec3> out;
  for (long long dx = -reach; dx <= reach; ++dx) {
    for (long long dy = -reach; dy <= reach; ++dy) {
      for (long long dz = -reach; dz <= reach; ++dz) {
        const auto it = cells_.find(Key{c.x + dx, c.y + dy, c.z + dz});
        if (it == cells_.end()) {
          continue;
        }
        for (const std::uint32_t i : it->second) {
          const Vec3 q = cloud_->point(i);
          const double d = (q - p).squaredNorm();
          if (d <= best) {
            best = d;
            out = q;
          }
        }
      }
    }
  }
  return out;
}

Result<ScanAlignment> align_scan_pairs(const std::vector<Vec3>& world, const std::vector<Vec3>& scan) {
  if (world.size() != scan.size() || world.size() < 3) {
    return Error{"aligning to a scan needs three or more pairs"};
  }
  // Three or more in a line leave a turn about that line free.
  Vec3 mean = Vec3::Zero();
  for (const Vec3& p : world) {
    mean += p;
  }
  mean /= static_cast<double>(world.size());
  Eigen::Matrix3d spread = Eigen::Matrix3d::Zero();
  for (const Vec3& p : world) {
    spread += (p - mean) * (p - mean).transpose();
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(spread);
  if (eig.eigenvalues()(1) < 1e-9 * std::max(1e-12, eig.eigenvalues()(2))) {
    return Error{"the marked points are in a line: mark one off it"};
  }
  auto s = align_similarity(world, scan);
  if (!s.ok()) {
    return s.error();
  }
  ScanAlignment out;
  out.scan_from_world = s.value();
  double sum = 0.0;
  for (std::size_t i = 0; i < world.size(); ++i) {
    const double r = (apply_similarity(out.scan_from_world, world[i]) - scan[i]).norm();
    out.pair_residuals.push_back(r);
    sum += r * r;
  }
  out.rms_m = std::sqrt(sum / static_cast<double>(world.size()));
  out.matches = static_cast<int>(world.size());
  return out;
}

Result<ScanAlignment> register_to_scan(const std::vector<Vec3>& world, const ScanCloud& cloud, const Similarity& start,
                                       const ScanRegistrationOptions& options) {
  if (cloud.size() == 0) {
    return Error{"the scan is empty"};
  }
  if (static_cast<int>(world.size()) < options.min_matches) {
    return Error{"registration needs at least " + std::to_string(options.min_matches) + " solved points"};
  }
  const ScanIndex index(cloud, std::max(options.end_distance_m, 0.25 * options.start_distance_m));
  ScanAlignment out;
  out.scan_from_world = start;
  const int rounds = std::max(1, options.iterations);
  for (int it = 0; it < rounds; ++it) {
    // The match distance shrinks geometrically from the start to the end value.
    const double t = rounds > 1 ? static_cast<double>(it) / (rounds - 1) : 1.0;
    const double reach = options.start_distance_m * std::pow(options.end_distance_m / options.start_distance_m, t);
    std::vector<std::pair<double, std::pair<Vec3, Vec3>>> matches;
    for (const Vec3& p : world) {
      const Vec3 q = apply_similarity(out.scan_from_world, p);
      if (const auto n = index.nearest(q, reach)) {
        matches.push_back({(*n - q).norm(), {p, *n}});
      }
    }
    if (static_cast<int>(matches.size()) < options.min_matches) {
      return Error{"only " + std::to_string(matches.size()) + " solved points are within " + std::to_string(reach) +
                   " m of the scan: align with marked pairs first"};
    }
    std::ranges::sort(matches, {}, [](const auto& m) { return m.first; });
    const auto keep = std::max<std::size_t>(static_cast<std::size_t>(options.min_matches),
                                            static_cast<std::size_t>(options.keep_fraction * matches.size()));
    matches.resize(std::min(keep, matches.size()));
    std::vector<Vec3> src;
    std::vector<Vec3> dst;
    for (const auto& m : matches) {
      src.push_back(m.second.first);
      dst.push_back(m.second.second);
    }
    auto s = align_similarity(src, dst);
    if (!s.ok()) {
      return s.error();
    }
    Similarity next = s.value();
    if (!options.scale) {
      // Keep the scale of the start: refit rotation and translation about the centroids.
      next.scale = out.scan_from_world.scale;
      Vec3 cs = Vec3::Zero();
      Vec3 cd = Vec3::Zero();
      for (std::size_t i = 0; i < src.size(); ++i) {
        cs += src[i];
        cd += dst[i];
      }
      cs /= static_cast<double>(src.size());
      cd /= static_cast<double>(src.size());
      next.translation = cd - next.scale * (next.rotation * cs);
    }
    const double moved = (next.translation - out.scan_from_world.translation).norm() +
                         std::abs(next.scale - out.scan_from_world.scale) +
                         (next.rotation - out.scan_from_world.rotation).norm();
    out.scan_from_world = next;
    out.iterations = it + 1;
    double sum = 0.0;
    for (std::size_t i = 0; i < src.size(); ++i) {
      sum += (apply_similarity(next, src[i]) - dst[i]).squaredNorm();
    }
    out.rms_m = std::sqrt(sum / static_cast<double>(src.size()));
    out.matches = static_cast<int>(src.size());
    if (moved < 1e-9 && t >= 1.0) {
      break;
    }
  }
  return out;
}

}  // namespace librecam
