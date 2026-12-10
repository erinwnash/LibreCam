// The mocap motion as a UsdSkel skeleton in .usda text: the joints by path, their bind and rest transforms from the
// first frame, and a SkelAnimation with each joint's local place and turn per plate frame.

#include <cctype>
#include <cmath>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "librecam/mocap_align.hpp"

namespace librecam {

namespace {

/// A USD prim name: letters, digits and underscores, not starting with a digit.
std::string identifier(const std::string& name) {
  std::string out;
  for (const char c : name) {
    out += std::isalnum(static_cast<unsigned char>(c)) != 0 ? c : '_';
  }
  if (out.empty() || std::isdigit(static_cast<unsigned char>(out.front())) != 0) {
    out.insert(out.begin(), '_');
  }
  return out;
}

struct Local {
  Vec3 t = Vec3::Zero();
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
};

/// USD matrices act on row vectors: the basis vectors are the rows, the translation the last row.
void write_matrix(std::ostream& out, const Local& m) {
  const Eigen::Matrix3d r = m.q.toRotationMatrix();
  out << "( ";
  for (int c = 0; c < 3; ++c) {
    out << "(" << r(0, c) << ", " << r(1, c) << ", " << r(2, c) << ", 0), ";
  }
  out << "(" << m.t.x() << ", " << m.t.y() << ", " << m.t.z() << ", 1) )";
}

}  // namespace

Result<std::string> motion_usda(const MocapClip& clip, const MocapMotion& motion, double plate_fps,
                                const Eigen::Matrix3d& out_from_world, double out_scale, const std::string& up,
                                double meters_per_unit) {
  if (motion.frames.empty()) {
    return Error{"mocap: the clip has no frames to write"};
  }
  if (!(plate_fps > 0.0) || !(out_scale > 0.0) || !(meters_per_unit > 0.0) || (up != "Y" && up != "Z")) {
    return Error{"mocap: the frame rate, scale, units and up axis must be valid"};
  }
  const std::size_t n = clip.joints.size();
  // Joint paths, unique among siblings.
  std::vector<std::string> paths(n);
  std::set<std::string> used;
  for (std::size_t j = 0; j < n; ++j) {
    const int p = clip.joints[j].parent;
    const std::string base = (p >= 0 ? paths[static_cast<std::size_t>(p)] + "/" : std::string()) +
                             identifier(clip.joints[j].name);
    std::string path = base;
    for (int i = 2; !used.insert(path).second; ++i) {
      path = base + "_" + std::to_string(i);
    }
    paths[j] = std::move(path);
  }
  // Per frame: world places and turns in the output axes, then each joint relative to its parent. A joint missing on
  // a frame keeps its last place under its parent.
  std::vector<std::vector<Local>> locals;
  std::vector<std::vector<Local>> worlds;
  std::vector<Local> last(n);
  for (const auto& [frame, pose] : motion.frames) {
    std::vector<Local> world(n);
    std::vector<Local> local(n);
    const bool turns = pose.rotations.size() == n;
    for (std::size_t j = 0; j < n; ++j) {
      const int p = clip.joints[j].parent;
      const Local* parent = p >= 0 ? &world[static_cast<std::size_t>(p)] : nullptr;
      world[j].q = turns ? Eigen::Quaterniond(Eigen::Matrix3d(out_from_world * pose.rotations[j])).normalized()
                         : Eigen::Quaterniond::Identity();
      if (j < pose.positions.size() && pose.positions[j].allFinite()) {
        world[j].t = out_scale * (out_from_world * pose.positions[j]);
        local[j].t = parent != nullptr ? Vec3(parent->q.conjugate() * (world[j].t - parent->t)) : world[j].t;
      } else {
        local[j].t = last[j].t;
        world[j].t = parent != nullptr ? Vec3(parent->t + parent->q * local[j].t) : local[j].t;
      }
      local[j].q = parent != nullptr ? (parent->q.conjugate() * world[j].q).normalized() : world[j].q;
      // The same turn written with the same sign from frame to frame, so blending does not go the long way.
      if (!locals.empty() && local[j].q.dot(last[j].q) < 0.0) {
        local[j].q.coeffs() = -local[j].q.coeffs();
      }
      last[j] = local[j];
    }
    locals.push_back(std::move(local));
    worlds.push_back(std::move(world));
  }

  std::ostringstream out;
  out.precision(9);
  const int first = motion.frames.begin()->first;
  const int end = motion.frames.rbegin()->first;
  out << "#usda 1.0\n(\n    defaultPrim = \"Mocap\"\n    upAxis = \"" << up << "\"\n    metersPerUnit = "
      << meters_per_unit << "\n    startTimeCode = " << first << "\n    endTimeCode = " << end
      << "\n    timeCodesPerSecond = " << plate_fps << "\n    framesPerSecond = " << plate_fps << "\n)\n\n";
  const auto tokens = [&] {
    out << "[";
    for (std::size_t j = 0; j < n; ++j) {
      out << (j ? ", " : "") << "\"" << paths[j] << "\"";
    }
    out << "]";
  };
  const auto matrices = [&](const std::vector<Local>& m) {
    out << "[";
    for (std::size_t j = 0; j < n; ++j) {
      out << (j ? ", " : "");
      write_matrix(out, m[j]);
    }
    out << "]";
  };
  out << "def SkelRoot \"Mocap\"\n{\n    def Skeleton \"Skeleton\" (\n        prepend apiSchemas = "
         "[\"SkelBindingAPI\"]\n    )\n    {\n        uniform token[] joints = ";
  tokens();
  out << "\n        uniform matrix4d[] bindTransforms = ";
  matrices(worlds.front());
  out << "\n        uniform matrix4d[] restTransforms = ";
  matrices(locals.front());
  out << "\n        rel skel:animationSource = </Mocap/Animation>\n    }\n\n    def SkelAnimation \"Animation\""
         "\n    {\n        uniform token[] joints = ";
  tokens();
  const auto samples = [&](const char* name, const auto& value) {
    out << "\n        " << name << ".timeSamples = {";
    std::size_t i = 0;
    for (const auto& [frame, pose] : motion.frames) {
      out << "\n            " << frame << ": [";
      for (std::size_t j = 0; j < n; ++j) {
        out << (j ? ", " : "");
        value(locals[i][j]);
      }
      out << "],";
      ++i;
    }
    out << "\n        }";
  };
  samples("float3[] translations", [&](const Local& l) {
    out << "(" << l.t.x() << ", " << l.t.y() << ", " << l.t.z() << ")";
  });
  samples("quatf[] rotations", [&](const Local& l) {
    out << "(" << l.q.w() << ", " << l.q.x() << ", " << l.q.y() << ", " << l.q.z() << ")";
  });
  out << "\n        half3[] scales = [";
  for (std::size_t j = 0; j < n; ++j) {
    out << (j ? ", " : "") << "(1, 1, 1)";
  }
  out << "]\n    }\n}\n";
  return out.str();
}

}  // namespace librecam
