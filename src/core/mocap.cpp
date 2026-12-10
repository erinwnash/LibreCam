#include "librecam/mocap.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <numbers>
#include <sstream>

namespace librecam {

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr int kMaxJoints = 4096;
constexpr int kMaxFrames = 2'000'000;

/// Whitespace tokens of a BVH file, with the line each starts on (for messages).
struct Tokens {
  std::vector<std::string_view> items;
  std::vector<int> lines;
  std::size_t at = 0;

  explicit Tokens(std::string_view text) {
    int line = 1;
    std::size_t i = 0;
    while (i < text.size()) {
      const char c = text[i];
      if (std::isspace(static_cast<unsigned char>(c)) != 0) {
        line += c == '\n' ? 1 : 0;
        ++i;
        continue;
      }
      std::size_t j = i;
      while (j < text.size() && std::isspace(static_cast<unsigned char>(text[j])) == 0) {
        ++j;
      }
      items.push_back(text.substr(i, j - i));
      lines.push_back(line);
      i = j;
    }
  }
  [[nodiscard]] bool done() const { return at >= items.size(); }
  [[nodiscard]] std::string_view peek() const { return done() ? std::string_view() : items[at]; }
  std::string_view next() { return done() ? std::string_view() : items[at++]; }
  [[nodiscard]] std::string where() const {
    return "line " + std::to_string(done() ? (lines.empty() ? 0 : lines.back()) : lines[at]);
  }
};

bool equals_ci(std::string_view a, std::string_view b) {
  return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(), [](char x, char y) {
           return std::tolower(static_cast<unsigned char>(x)) == std::tolower(static_cast<unsigned char>(y));
         });
}

std::optional<double> to_number(std::string_view s) {
  double v = 0.0;
  const auto [p, ec] = std::from_chars(s.data(), s.data() + s.size(), v);
  if (ec != std::errc() || p != s.data() + s.size() || !std::isfinite(v)) {
    return std::nullopt;
  }
  return v;
}

std::optional<BvhChannel> to_channel(std::string_view s) {
  static const std::pair<const char*, BvhChannel> kNames[] = {
      {"Xposition", BvhChannel::kXposition}, {"Yposition", BvhChannel::kYposition},
      {"Zposition", BvhChannel::kZposition}, {"Xrotation", BvhChannel::kXrotation},
      {"Yrotation", BvhChannel::kYrotation}, {"Zrotation", BvhChannel::kZrotation}};
  for (const auto& [name, channel] : kNames) {
    if (equals_ci(s, name)) {
      return channel;
    }
  }
  return std::nullopt;
}

const char* channel_name(BvhChannel c) {
  switch (c) {
    case BvhChannel::kXposition:
      return "Xposition";
    case BvhChannel::kYposition:
      return "Yposition";
    case BvhChannel::kZposition:
      return "Zposition";
    case BvhChannel::kXrotation:
      return "Xrotation";
    case BvhChannel::kYrotation:
      return "Yrotation";
    case BvhChannel::kZrotation:
      return "Zrotation";
  }
  return "";
}

int rotation_axis(BvhChannel c) {
  switch (c) {
    case BvhChannel::kXrotation:
      return 0;
    case BvhChannel::kYrotation:
      return 1;
    case BvhChannel::kZrotation:
      return 2;
    default:
      return -1;
  }
}

int position_axis(BvhChannel c) {
  switch (c) {
    case BvhChannel::kXposition:
      return 0;
    case BvhChannel::kYposition:
      return 1;
    case BvhChannel::kZposition:
      return 2;
    default:
      return -1;
  }
}

Eigen::Matrix3d axis_rotation(int axis, double radians) {
  return Eigen::AngleAxisd(radians, Vec3::Unit(axis)).toRotationMatrix();
}

Result<Vec3> read_vec3(Tokens& t) {
  Vec3 v;
  for (int i = 0; i < 3; ++i) {
    const auto n = to_number(t.next());
    if (!n) {
      return Error{"BVH: a number was expected at " + t.where()};
    }
    v[i] = *n;
  }
  return v;
}

/// One joint's block, after its name: { OFFSET ... CHANNELS ... children }.
Status read_joint(Tokens& t, MocapClip& clip, int parent, std::string name, bool end_site, int depth) {
  if (depth > 512 || static_cast<int>(clip.joints.size()) >= kMaxJoints) {
    return Error{"BVH: the hierarchy is too deep or too large"};
  }
  if (t.next() != "{") {
    return Error{"BVH: \"{\" was expected at " + t.where()};
  }
  MocapJoint joint;
  joint.name = std::move(name);
  joint.parent = parent;
  joint.end_site = end_site;
  if (!equals_ci(t.next(), "OFFSET")) {
    return Error{"BVH: OFFSET was expected at " + t.where()};
  }
  auto offset = read_vec3(t);
  if (!offset.ok()) {
    return offset.error();
  }
  joint.offset = offset.value();
  if (!end_site && equals_ci(t.peek(), "CHANNELS")) {
    t.next();
    const auto n = to_number(t.next());
    if (!n || *n < 0 || *n > 6 || std::floor(*n) != *n) {
      return Error{"BVH: a channel count from 0 to 6 was expected at " + t.where()};
    }
    joint.first_channel = clip.channel_count;
    for (int i = 0; i < static_cast<int>(*n); ++i) {
      const auto c = to_channel(t.next());
      if (!c) {
        return Error{"BVH: an unknown channel at " + t.where()};
      }
      joint.channels.push_back(*c);
    }
    clip.channel_count += static_cast<int>(joint.channels.size());
  }
  const int index = static_cast<int>(clip.joints.size());
  clip.joints.push_back(std::move(joint));
  while (!t.done() && t.peek() != "}") {
    const std::string_view word = t.next();
    if (equals_ci(word, "JOINT")) {
      std::string child(t.next());
      if (const Status s = read_joint(t, clip, index, std::move(child), false, depth + 1); !s.ok()) {
        return s;
      }
    } else if (equals_ci(word, "End")) {
      if (!equals_ci(t.next(), "Site")) {
        return Error{"BVH: \"End Site\" was expected at " + t.where()};
      }
      const std::string tip = clip.joints[static_cast<std::size_t>(index)].name + "_end";
      if (const Status s = read_joint(t, clip, index, tip, true, depth + 1); !s.ok()) {
        return s;
      }
    } else {
      return Error{"BVH: unexpected \"" + std::string(word) + "\" at " + t.where()};
    }
  }
  if (t.next() != "}") {
    return Error{"BVH: \"}\" was expected at " + t.where()};
  }
  return ok_status();
}

}  // namespace

int MocapClip::joint_index(std::string_view name) const {
  for (std::size_t i = 0; i < joints.size(); ++i) {
    if (joints[i].name == name) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

Eigen::Matrix3d bvh_rotation(const std::vector<BvhChannel>& channels, const std::vector<double>& degrees) {
  Eigen::Matrix3d r = Eigen::Matrix3d::Identity();
  std::size_t k = 0;
  for (const BvhChannel c : channels) {
    const int axis = rotation_axis(c);
    if (axis < 0) {
      continue;
    }
    const double d = k < degrees.size() ? degrees[k] : 0.0;
    ++k;
    r = r * axis_rotation(axis, d * kDeg);
  }
  return r;
}

std::vector<double> bvh_angles(const std::vector<BvhChannel>& channels, const Eigen::Matrix3d& r,
                               const std::vector<double>& near) {
  std::vector<int> axes;
  for (const BvhChannel c : channels) {
    if (const int a = rotation_axis(c); a >= 0) {
      axes.push_back(a);
    }
  }
  std::vector<double> out(axes.size(), 0.0);
  if (axes.size() == 1) {
    // A single axis: the angle about it (any other turn is lost).
    const int a = axes[0];
    const int b = (a + 1) % 3;
    const int c = (a + 2) % 3;
    out[0] = std::atan2(r(c, b), r(b, b)) / kDeg;
  } else if (axes.size() == 3 && axes[0] != axes[1] && axes[1] != axes[2] && axes[0] != axes[2]) {
    // R = Ri(a) Rj(b) Rk(c), Tait-Bryan angles; e = +1 for a cyclic order of the axes.
    const int i = axes[0];
    const int j = axes[1];
    const int k = axes[2];
    const double e = ((j - i + 3) % 3 == 1) ? 1.0 : -1.0;
    const double b = std::asin(std::clamp(e * r(i, k), -1.0, 1.0));
    double a = 0.0;
    double c = 0.0;
    if (std::abs(std::cos(b)) > 1e-9) {
      a = std::atan2(-e * r(j, k), r(k, k));
      c = std::atan2(-e * r(i, j), r(i, i));
    } else {
      a = std::atan2(e * r(k, j), r(j, j));  // gimbal lock: the whole turn on the first axis
    }
    out = {a / kDeg, b / kDeg, c / kDeg};
  } else if (!axes.empty()) {
    // Two axes or a repeated one: Eigen's decomposition of the axes given (an approximation for two axes).
    const Eigen::Vector3d angles = r.eulerAngles(axes[0], axes[axes.size() > 1 ? 1 : 0], axes.back());
    for (std::size_t n = 0; n < axes.size() && n < 3; ++n) {
      out[n] = angles[static_cast<Eigen::Index>(n)] / kDeg;
    }
  }
  // Unwrap towards `near`.
  for (std::size_t n = 0; n < out.size() && n < near.size(); ++n) {
    out[n] += 360.0 * std::round((near[n] - out[n]) / 360.0);
  }
  return out;
}

std::vector<Sophus::SE3d> bvh_joint_frames(const MocapClip& clip, const std::vector<double>& values) {
  std::vector<Sophus::SE3d> frames(clip.joints.size());
  for (std::size_t n = 0; n < clip.joints.size(); ++n) {
    const MocapJoint& j = clip.joints[n];
    Vec3 position = j.offset;
    std::vector<BvhChannel> rot_channels;
    std::vector<double> rot_values;
    for (std::size_t c = 0; c < j.channels.size(); ++c) {
      const std::size_t at = static_cast<std::size_t>(j.first_channel) + c;
      const double v = at < values.size() ? values[at] : 0.0;
      if (const int axis = position_axis(j.channels[c]); axis >= 0) {
        position[axis] += v;
      } else {
        rot_channels.push_back(j.channels[c]);
        rot_values.push_back(v);
      }
    }
    const Sophus::SE3d local(Sophus::SO3d::fitToSO3(bvh_rotation(rot_channels, rot_values)), position);
    frames[n] = j.parent < 0 ? local : frames[static_cast<std::size_t>(j.parent)] * local;
  }
  return frames;
}

std::vector<Vec3> bvh_positions(const MocapClip& clip, const std::vector<double>& values) {
  const std::vector<Sophus::SE3d> frames = bvh_joint_frames(clip, values);
  std::vector<Vec3> out;
  out.reserve(frames.size());
  for (const Sophus::SE3d& f : frames) {
    out.push_back(f.translation());
  }
  return out;
}

Result<MocapClip> parse_bvh(std::string_view text) {
  Tokens t(text);
  MocapClip clip;
  clip.format = "bvh";
  if (!equals_ci(t.next(), "HIERARCHY")) {
    return Error{"BVH: the file does not start with HIERARCHY"};
  }
  while (equals_ci(t.peek(), "ROOT")) {
    t.next();
    std::string name(t.next());
    if (const Status s = read_joint(t, clip, -1, std::move(name), false, 0); !s.ok()) {
      return s.error();
    }
  }
  if (clip.joints.empty()) {
    return Error{"BVH: no ROOT joint"};
  }
  if (!equals_ci(t.next(), "MOTION")) {
    return Error{"BVH: MOTION was expected at " + t.where()};
  }
  if (!equals_ci(t.next(), "Frames:")) {
    return Error{"BVH: \"Frames:\" was expected at " + t.where()};
  }
  const auto frames = to_number(t.next());
  if (!frames || *frames < 0 || *frames > kMaxFrames || std::floor(*frames) != *frames) {
    return Error{"BVH: a frame count was expected at " + t.where()};
  }
  if (!equals_ci(t.next(), "Frame") || !equals_ci(t.next(), "Time:")) {
    return Error{"BVH: \"Frame Time:\" was expected at " + t.where()};
  }
  const auto frame_time = to_number(t.next());
  if (!frame_time || !(*frame_time > 0.0)) {
    return Error{"BVH: a positive frame time was expected at " + t.where()};
  }
  clip.fps = 1.0 / *frame_time;
  const auto count = static_cast<std::size_t>(*frames);
  const std::size_t remaining = t.items.size() - t.at;
  if (remaining < count * static_cast<std::size_t>(clip.channel_count)) {
    return Error{"BVH: the file ends before its " + std::to_string(count) + " frames"};
  }
  clip.motion.reserve(count);
  clip.positions.reserve(count);
  for (std::size_t f = 0; f < count; ++f) {
    std::vector<double> values(static_cast<std::size_t>(clip.channel_count));
    for (double& v : values) {
      const auto n = to_number(t.next());
      if (!n) {
        return Error{"BVH: a number was expected at " + t.where()};
      }
      v = *n;
    }
    clip.positions.push_back(bvh_positions(clip, values));
    clip.motion.push_back(std::move(values));
  }
  return clip;
}

Result<MocapClip> parse_mocap_json(std::string_view text) {
  const nlohmann::json j = nlohmann::json::parse(text, nullptr, false);
  if (j.is_discarded() || !j.is_object()) {
    return Error{"mocap JSON: the file is not a JSON object"};
  }
  try {
    if (j.value("format", std::string()) != "librecam-mocap") {
      return Error{"mocap JSON: \"format\" must be \"librecam-mocap\""};
    }
    if (j.value("version", 0) != 1) {
      return Error{"mocap JSON: only version 1 is read"};
    }
    MocapClip clip;
    clip.format = "json";
    clip.fps = j.value("fps", 0.0);
    if (!(clip.fps >= 0.0) || !std::isfinite(clip.fps)) {
      return Error{"mocap JSON: \"fps\" must be a positive number"};
    }
    clip.units = j.value("units", std::string());
    clip.space = j.value("space", std::string());
    clip.focal_px = j.value("focal_px", 0.0);
    clip.image_width = j.value("image_width", 0);
    clip.name = j.value("name", std::string());
    const auto& joints = j.at("joints");
    if (!joints.is_array() || joints.empty() || joints.size() > static_cast<std::size_t>(kMaxJoints)) {
      return Error{"mocap JSON: \"joints\" must list the joints"};
    }
    for (std::size_t n = 0; n < joints.size(); ++n) {
      MocapJoint joint;
      joint.name = joints[n].value("name", "joint" + std::to_string(n));
      joint.parent = joints[n].value("parent", -1);
      if (joint.parent < -1 || joint.parent >= static_cast<int>(n)) {
        return Error{"mocap JSON: joint \"" + joint.name + "\" must come after its parent"};
      }
      clip.joints.push_back(std::move(joint));
    }
    const auto& frames = j.at("frames");
    if (!frames.is_array() || frames.size() > static_cast<std::size_t>(kMaxFrames)) {
      return Error{"mocap JSON: \"frames\" must be a list"};
    }
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (const auto& f : frames) {
      if (!f.is_array() || f.size() != clip.joints.size()) {
        return Error{"mocap JSON: every frame must give one entry per joint"};
      }
      std::vector<Vec3> positions;
      positions.reserve(f.size());
      for (const auto& p : f) {
        if (p.is_null()) {
          positions.emplace_back(nan, nan, nan);
          continue;
        }
        if (!p.is_array() || p.size() != 3) {
          return Error{"mocap JSON: a position is three numbers or null"};
        }
        const Vec3 v(p[0].get<double>(), p[1].get<double>(), p[2].get<double>());
        if (!v.allFinite()) {
          return Error{"mocap JSON: a position is not finite"};
        }
        positions.push_back(v);
      }
      clip.positions.push_back(std::move(positions));
    }
    return clip;
  } catch (const nlohmann::json::exception& e) {
    return Error{std::string("mocap JSON: ") + e.what()};
  }
}

MocapSummary describe_mocap_clip(const MocapClip& clip) {
  MocapSummary out;
  const auto named = [&](std::initializer_list<const char*> words) {
    std::vector<int> found;
    for (std::size_t i = 0; i < clip.joints.size(); ++i) {
      std::string n = clip.joints[i].name;
      std::ranges::transform(n, n.begin(), [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
      for (const char* w : words) {
        if (n.find(w) != std::string::npos) {
          found.push_back(static_cast<int>(i));
          break;
        }
      }
    }
    return found;
  };
  const std::vector<int> heads = named({"head"});
  const std::vector<int> feet = named({"foot", "ankle", "toe", "heel"});
  const int frames = clip.frame_count();
  const int step = std::max(1, frames / 50);
  Vec3 head_up = Vec3::Zero();
  std::array<std::vector<double>, 3> extent;
  for (int f = 0; f < frames; f += step) {
    const auto& p = clip.positions[static_cast<std::size_t>(f)];
    Vec3 lo = Vec3::Constant(1e300);
    Vec3 hi = Vec3::Constant(-1e300);
    for (const Vec3& x : p) {
      if (x.allFinite()) {
        lo = lo.cwiseMin(x);
        hi = hi.cwiseMax(x);
      }
    }
    if (lo.x() > hi.x()) {
      continue;
    }
    for (int a = 0; a < 3; ++a) {
      extent[static_cast<std::size_t>(a)].push_back(hi[a] - lo[a]);
    }
    const auto mean = [&](const std::vector<int>& joints) -> std::optional<Vec3> {
      Vec3 sum = Vec3::Zero();
      int n = 0;
      for (const int j : joints) {
        if (p[static_cast<std::size_t>(j)].allFinite()) {
          sum += p[static_cast<std::size_t>(j)];
          ++n;
        }
      }
      return n > 0 ? std::optional<Vec3>(sum / n) : std::nullopt;
    };
    const auto h = mean(heads);
    const auto ft = mean(feet);
    if (h && ft && (*h - *ft).norm() > 1e-9) {
      head_up += (*h - *ft).normalized();
    }
  }
  std::array<double, 3> median = {0.0, 0.0, 0.0};
  for (std::size_t a = 0; a < 3; ++a) {
    if (!extent[a].empty()) {
      std::ranges::nth_element(extent[a], extent[a].begin() + static_cast<std::ptrdiff_t>(extent[a].size() / 2));
      median[a] = extent[a][extent[a].size() / 2];
    }
  }
  int axis = 0;
  double sign = 1.0;
  if (head_up.norm() > 1e-9) {
    out.up_from_names = true;
    head_up.cwiseAbs().maxCoeff(&axis);
    sign = head_up[axis] < 0.0 ? -1.0 : 1.0;
  } else {
    axis = static_cast<int>(std::ranges::max_element(median) - median.begin());
  }
  out.up = std::string(sign > 0.0 ? "+" : "-") + "xyz"[axis];
  const double size = *std::ranges::max_element(median);
  if (clip.units == "m" || clip.units == "cm" || clip.units == "mm") {
    out.units_stated = true;
    out.units_scale = clip.units == "m" ? 1.0 : clip.units == "cm" ? 0.01 : 0.001;
  } else {
    // Capture files come in metres, decimetres, inches, centimetres, millimetres and in one widely used library's own
    // unit of 1/0.45 inch. Take the one that makes the body nearest to a person's size. A skeleton file is measured in
    // its rest pose, so a sitting or fallen actor does not skew it.
    double body = size;
    if (clip.has_motion()) {
      const std::vector<Vec3> rest = bvh_positions(clip, std::vector<double>(static_cast<std::size_t>(clip.channel_count), 0.0));
      Vec3 lo = Vec3::Constant(1e300);
      Vec3 hi = Vec3::Constant(-1e300);
      for (const Vec3& x : rest) {
        if (x.allFinite()) {
          lo = lo.cwiseMin(x);
          hi = hi.cwiseMax(x);
        }
      }
      if (lo.x() <= hi.x() && (hi - lo).maxCoeff() > 0.0) {
        body = (hi - lo).maxCoeff();
      }
    }
    if (body > 0.0) {
      double best = 1e300;
      for (const double unit : {1.0, 0.1, 0.0254 / 0.45, 0.0254, 0.01, 0.001}) {
        const double off = std::abs(std::log(body * unit / 1.7));
        if (off < best) {
          best = off;
          out.units_scale = unit;
        }
      }
    }
  }
  out.height_m = median[static_cast<std::size_t>(axis)] * out.units_scale;
  Vec3 last = Vec3::Constant(std::nan(""));
  for (int f = 0; f < frames; ++f) {
    if (clip.positions[static_cast<std::size_t>(f)].empty()) {
      continue;
    }
    const Vec3& root = clip.positions[static_cast<std::size_t>(f)].front();
    if (!root.allFinite()) {
      continue;
    }
    if (last.allFinite()) {
      out.travel_m += (root - last).norm() * out.units_scale;
    }
    last = root;
  }
  out.seconds = clip.fps > 0.0 ? frames / clip.fps : 0.0;
  return out;
}

void fit_clip_to_focal(MocapClip& clip, double plate_fx, int plate_width) {
  if (clip.space != "camera" || !(clip.focal_px > 0.0) || clip.image_width <= 0 || !(plate_fx > 0.0) ||
      plate_width <= 0) {
    return;
  }
  const double ratio = plate_fx / (clip.focal_px * plate_width / clip.image_width);
  for (auto& frame : clip.positions) {
    double depth = 0.0;
    int n = 0;
    for (const Vec3& p : frame) {
      if (p.allFinite()) {
        depth += p.z();
        ++n;
      }
    }
    if (n == 0) {
      continue;
    }
    const double move = (ratio - 1.0) * depth / n;
    for (Vec3& p : frame) {
      p.z() += move;
    }
  }
}

Result<MocapKeypoints> parse_mocap_keypoints(std::string_view text) {
  try {
    const nlohmann::json j = nlohmann::json::parse(text);
    if (!j.is_object() || j.value("format", std::string()) != "librecam-keypoints" || j.value("version", 0) != 1) {
      return Error{"keypoints: not a librecam-keypoints file of version 1"};
    }
    MocapKeypoints k;
    k.fps = j.value("fps", 0.0);
    k.image_width = j.at("image_width").get<int>();
    k.image_height = j.at("image_height").get<int>();
    k.joints = j.at("joints").get<std::vector<std::string>>();
    if (k.image_width <= 0 || k.image_height <= 0 || k.joints.empty() ||
        k.joints.size() > static_cast<std::size_t>(kMaxJoints)) {
      return Error{"keypoints: the image size and joints must be given"};
    }
    const nlohmann::json& frames = j.at("frames");
    if (!frames.is_array() || frames.size() > static_cast<std::size_t>(kMaxFrames)) {
      return Error{"keypoints: \"frames\" must be a list"};
    }
    for (const nlohmann::json& f : frames) {
      if (!f.is_array() || f.size() != k.joints.size()) {
        return Error{"keypoints: every frame needs one entry per joint"};
      }
      auto& row = k.frames.emplace_back();
      for (const nlohmann::json& p : f) {
        if (p.is_null()) {
          row.emplace_back(std::nullopt);
          continue;
        }
        const std::array<double, 3> v = {p.at(0).get<double>(), p.at(1).get<double>(),
                                         p.size() > 2 ? p.at(2).get<double>() : 1.0};
        if (std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2])) {
          row.emplace_back(v);
        } else {
          row.emplace_back(std::nullopt);
        }
      }
    }
    return k;
  } catch (const nlohmann::json::exception& e) {
    return Error{std::string("keypoints: ") + e.what()};
  }
}

Result<MocapKeypoints> read_mocap_keypoints(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return Error{"cannot read " + path.string()};
  }
  std::ostringstream ss;
  ss << in.rdbuf();
  return parse_mocap_keypoints(ss.str());
}

Result<MocapClip> read_mocap_file(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return Error{"cannot read " + path.string()};
  }
  std::ostringstream ss;
  ss << in.rdbuf();
  const std::string text = ss.str();
  std::string ext = path.extension().string();
  std::ranges::transform(ext, ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  Result<MocapClip> clip = Error{"mocap: only .bvh and .json files are read"};
  if (ext == ".bvh") {
    clip = parse_bvh(text);
  } else if (ext == ".json") {
    clip = parse_mocap_json(text);
  }
  if (clip.ok() && clip.value().name.empty()) {
    clip.value().name = path.stem().string();
  }
  return clip;
}

std::string write_bvh(const MocapClip& clip, const std::vector<std::vector<double>>& motion, double frame_time) {
  std::ostringstream out;
  out.setf(std::ios::fixed);
  out.precision(6);
  out << "HIERARCHY\n";
  std::vector<std::vector<int>> children(clip.joints.size());
  for (std::size_t n = 0; n < clip.joints.size(); ++n) {
    if (clip.joints[n].parent >= 0) {
      children[static_cast<std::size_t>(clip.joints[n].parent)].push_back(static_cast<int>(n));
    }
  }
  const auto write_joint = [&](const auto& self, int n, int depth) -> void {
    const MocapJoint& j = clip.joints[static_cast<std::size_t>(n)];
    const std::string pad(static_cast<std::size_t>(2 * depth), ' ');
    if (j.end_site) {
      out << pad << "End Site\n";
    } else {
      out << pad << (j.parent < 0 ? "ROOT " : "JOINT ") << j.name << "\n";
    }
    out << pad << "{\n";
    out << pad << "  OFFSET " << j.offset.x() << " " << j.offset.y() << " " << j.offset.z() << "\n";
    if (!j.end_site) {
      out << pad << "  CHANNELS " << j.channels.size();
      for (const BvhChannel c : j.channels) {
        out << " " << channel_name(c);
      }
      out << "\n";
    }
    for (const int c : children[static_cast<std::size_t>(n)]) {
      self(self, c, depth + 1);
    }
    out << pad << "}\n";
  };
  for (std::size_t n = 0; n < clip.joints.size(); ++n) {
    if (clip.joints[n].parent < 0) {
      write_joint(write_joint, static_cast<int>(n), 0);
    }
  }
  out << "MOTION\nFrames: " << motion.size() << "\n";
  out.precision(8);
  out << "Frame Time: " << frame_time << "\n";
  out.precision(6);
  for (const auto& row : motion) {
    for (std::size_t c = 0; c < row.size(); ++c) {
      out << (c == 0 ? "" : " ") << row[c];
    }
    out << "\n";
  }
  return out.str();
}

}  // namespace librecam
