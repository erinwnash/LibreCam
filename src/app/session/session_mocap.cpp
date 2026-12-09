// Markerless mocap in the session (mocap.hpp, mocap_align.hpp): the clip's file is named in the project and read on
// demand (only read, never written); the bindings of trackers to joints and the alignment are kept in the project's
// extra field "mocap". Kept apart from session.cpp, which is at the object-file limit of one compiler.

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <set>
#include <string>

#include "librecam/output_guard.hpp"
#include "session/session.hpp"

namespace librecam {

namespace {

/// The rotation taking unit vector `from` to +Z (as the exports level the world; session.cpp has the same).
Eigen::Matrix3d level_to_z(const Vec3& from) {
  const Vec3 axis = from.cross(Vec3::UnitZ());
  if (axis.norm() < 1e-12) {
    return from.dot(Vec3::UnitZ()) > 0.0
               ? Eigen::Matrix3d(Eigen::Matrix3d::Identity())
               : Eigen::Matrix3d(Eigen::AngleAxisd(std::numbers::pi, Vec3::UnitX()).toRotationMatrix());
  }
  return Eigen::AngleAxisd(std::atan2(axis.norm(), from.dot(Vec3::UnitZ())), axis.normalized()).toRotationMatrix();
}

/// Clip units to scene units from what the clip says (true), or else from its size (false: a body is one to two
/// metres tall, so a clip tens of units across is in centimetres).
std::pair<double, bool> clip_units(const MocapClip& clip) {
  if (clip.units == "m") {
    return {1.0, true};
  }
  if (clip.units == "cm") {
    return {0.01, true};
  }
  if (clip.units == "mm") {
    return {0.001, true};
  }
  double size = 0.0;
  for (int f = 0; f < clip.frame_count(); f += std::max(1, clip.frame_count() / 10)) {
    Vec3 lo = Vec3::Constant(1e300);
    Vec3 hi = Vec3::Constant(-1e300);
    for (const Vec3& p : clip.positions[static_cast<std::size_t>(f)]) {
      if (p.allFinite()) {
        lo = lo.cwiseMin(p);
        hi = hi.cwiseMax(p);
      }
    }
    if (lo.x() < 1e299) {
      size = std::max(size, (hi - lo).maxCoeff());
    }
  }
  return {size > 400.0 ? 0.001 : size > 20.0 ? 0.01 : 1.0, false};
}

std::string plain_name(const std::string& name) {
  std::string out;
  for (const char ch : name) {
    const bool plain = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') || ch == '.' ||
                       ch == '-' || ch == '_';
    out += plain ? ch : '_';
  }
  while (!out.empty() && out.front() == '.') {
    out.erase(out.begin());
  }
  return out.empty() ? std::string("shot") : out;
}

nlohmann::json bindings_json(const MocapClip& clip, const std::vector<MocapBinding>& bindings) {
  nlohmann::json list = nlohmann::json::array();
  for (const MocapBinding& b : bindings) {
    list.push_back({{"track", b.track}, {"joint", b.joint}, {"name", clip.joints[static_cast<std::size_t>(b.joint)].name}});
  }
  return list;
}

}  // namespace

Status Session::load_mocap(const std::filesystem::path& file) {
  auto clip = read_mocap_file(file);
  if (!clip.ok()) {
    return clip.error();
  }
  if (clip.value().frame_count() == 0) {
    return Error{"the clip has no frames"};
  }
  mocap_clip_ = std::move(clip.value());
  mocap_clip_file_ = file.string();
  // A new clip: its joints are not the old one's, so bindings and alignment start again.
  project_.extra["mocap"] = {{"file", mocap_clip_file_}};
  edited_ = true;
  return ok_status();
}

std::optional<std::filesystem::path> Session::mocap_file() const {
  const auto m = project_.extra.find("mocap");
  if (m == project_.extra.end() || !m->is_object() || !m->contains("file") || !m->at("file").is_string()) {
    return std::nullopt;
  }
  return std::filesystem::path(m->at("file").get<std::string>());
}

const MocapClip* Session::mocap_clip() const {
  const auto file = mocap_file();
  if (!file) {
    return nullptr;
  }
  if (!mocap_clip_ || mocap_clip_file_ != file->string()) {
    auto clip = read_mocap_file(*file);
    if (!clip.ok()) {
      return nullptr;
    }
    mocap_clip_ = std::move(clip.value());
    mocap_clip_file_ = file->string();
  }
  return &*mocap_clip_;
}

std::vector<MocapBinding> Session::mocap_bindings() const {
  std::vector<MocapBinding> out;
  const auto m = project_.extra.find("mocap");
  if (m == project_.extra.end() || !m->is_object() || !m->contains("bindings") || !m->at("bindings").is_array()) {
    return out;
  }
  const MocapClip* clip = mocap_clip();
  for (const auto& b : m->at("bindings")) {
    if (b.is_object() && b.contains("track") && b.contains("joint") && b["track"].is_number_integer() &&
        b["joint"].is_number_integer()) {
      const int joint = b["joint"].get<int>();
      if (clip != nullptr && joint >= 0 && joint < static_cast<int>(clip->joints.size())) {
        out.push_back(MocapBinding{b["track"].get<int>(), joint});
      }
    }
  }
  return out;
}

Status Session::bind_mocap(const std::vector<int>& trackers, int joint) {
  const MocapClip* clip = mocap_clip();
  if (clip == nullptr) {
    return Error{"load a mocap clip first"};
  }
  if (joint >= static_cast<int>(clip->joints.size())) {
    return Error{"the clip has no joint " + std::to_string(joint)};
  }
  std::set<int> known;
  for (const Tracker& t : project_.trackers) {
    known.insert(t.id);
  }
  for (const int id : trackers) {
    if (!known.contains(id)) {
      return Error{"no point " + std::to_string(id)};
    }
  }
  std::vector<MocapBinding> bindings = mocap_bindings();
  std::erase_if(bindings,
                [&](const MocapBinding& b) { return std::ranges::find(trackers, b.track) != trackers.end(); });
  if (joint >= 0) {
    for (const int id : trackers) {
      bindings.push_back(MocapBinding{id, joint});
    }
  }
  project_.extra["mocap"]["bindings"] = bindings_json(*clip, bindings);
  edited_ = true;
  return ok_status();
}

Result<MocapAlignment> Session::align_mocap(const MocapAlignOptions& options) {
  const MocapClip* clip = mocap_clip();
  if (clip == nullptr) {
    return Error{"load a mocap clip first"};
  }
  auto aligned = librecam::align_mocap(project_, *clip, mocap_bindings(), options);
  if (!aligned.ok()) {
    return aligned.error();
  }
  project_.extra["mocap"]["alignment"] = mocap_alignment_to_json(aligned.value());
  edited_ = true;
  return aligned;
}

Result<MocapAlignment> Session::quick_align_mocap(const MocapQuickOptions& options) {
  const MocapClip* clip = mocap_clip();
  if (clip == nullptr) {
    return Error{"load a mocap clip first"};
  }
  if (project_.poses.empty()) {
    return Error{"solve the camera first"};
  }
  double units = options.units_scale;
  bool units_known = true;
  if (!(units > 0.0)) {
    const auto guessed = clip_units(*clip);
    units = guessed.first;
    units_known = guessed.second;
  }
  const double plate_fps = fps();
  const double rate = plate_fps > 0.0 && clip->fps > 0.0 ? plate_fps / clip->fps : 1.0;
  int first_solved = project_.poses.front().frame;
  for (const FramePose& p : project_.poses) {
    first_solved = std::min(first_solved, p.frame);
  }
  const double guess = static_cast<double>(first_solved);
  std::vector<MocapBinding> bindings = mocap_bindings();

  std::string space = options.space == "auto" ? clip->space : options.space;
  if (space != "world" && space != "camera") {
    space = bindings.size() >= 2 ? "either" : "camera";
  }
  if (space == "world" && bindings.size() < 2) {
    return Error{"a world clip needs two or more points bound to its joints by hand (Bind Selected Points to a Joint)"};
  }

  // A camera clip with no bindings: the convention and offset that put the most trackers on the clip's joints.
  if (bindings.empty()) {
    std::size_t best = 0;
    for (const char* convention : {"opengl", "opencv"}) {
      for (int d = -options.search_frames; d <= options.search_frames; ++d) {
        const MocapAlignment start = mocap_initial_alignment(MocapSpace::kCamera, convention, units, rate, guess + d);
        auto found = propose_mocap_bindings(project_, *clip, start, {}, options.bind_px);
        if (found.size() > best) {
          best = found.size();
          bindings = std::move(found);
        }
      }
    }
    if (bindings.size() < 3) {
      return Error{"no points follow the clip's joints where the clip puts them: bind two or more by hand, or check "
                   "the clip's units and frame rate"};
    }
  }

  const auto run = [&](MocapSpace s, const std::vector<MocapBinding>& b, double offset, int search,
                       bool drift) -> Result<MocapAlignment> {
    MocapAlignOptions o;
    o.space = s;
    o.rate = rate;
    o.offset = offset;
    o.search_frames = search;
    o.units_scale = units;
    o.correct_drift = drift;
    return librecam::align_mocap(project_, *clip, b, o);
  };
  std::vector<MocapSpace> spaces;
  if (space == "world" || space == "either") {
    spaces.push_back(MocapSpace::kWorld);
  }
  if (space == "camera" || space == "either") {
    spaces.push_back(MocapSpace::kCamera);
  }
  std::optional<MocapAlignment> best;
  for (const MocapSpace s : spaces) {
    auto first = run(s, bindings, guess, options.search_frames, false);
    if (!first.ok()) {
      continue;
    }
    // More trackers that follow joints, now that the clip is in place; then the final fit.
    std::set<int> bound;
    for (const MocapBinding& b : bindings) {
      bound.insert(b.track);
    }
    std::vector<MocapBinding> more = bindings;
    for (const MocapBinding& b : propose_mocap_bindings(project_, *clip, first.value(), bound, options.bind_px)) {
      more.push_back(b);
    }
    auto final_fit = run(s, more, first.value().offset, 1, options.correct_drift);
    MocapAlignment a = final_fit.ok() ? final_fit.value() : first.value();
    if (!best || a.rms_px < best->rms_px) {
      best = std::move(a);
    }
  }
  if (!best) {
    return Error{"the clip could not be aligned to the bound points: check the bindings, the frame rate and units"};
  }
  if (!units_known) {
    best->notes.push_back("the clip's units were guessed from its size (" + std::to_string(units) +
                          " scene units per clip unit)");
  }
  project_.extra["mocap"]["bindings"] = bindings_json(*clip, best->bindings);
  project_.extra["mocap"]["alignment"] = mocap_alignment_to_json(*best);
  edited_ = true;
  return *best;
}

std::optional<MocapAlignment> Session::mocap_alignment() const {
  const auto m = project_.extra.find("mocap");
  if (m == project_.extra.end() || !m->is_object() || !m->contains("alignment")) {
    return std::nullopt;
  }
  auto a = mocap_alignment_from_json(m->at("alignment"));
  if (!a.ok()) {
    return std::nullopt;
  }
  return std::move(a.value());
}

Result<std::vector<std::string>> Session::export_mocap(const std::filesystem::path& folder, const std::string& name,
                                                       bool z_up, double scale) {
  const MocapClip* clip = mocap_clip();
  if (clip == nullptr) {
    return Error{"load a mocap clip first"};
  }
  const auto alignment = mocap_alignment();
  if (!alignment) {
    return Error{"align the clip first"};
  }
  if (!(scale > 0.0) || !std::isfinite(scale)) {
    return Error{"the scale must be a positive number"};
  }
  std::map<int, Sophus::SE3d> cams;
  for (const FramePose& p : project_.poses) {
    cams[p.frame] = p.camera_from_world;
  }
  if (cams.empty()) {
    return Error{"solve the camera first"};
  }
  const int first = cams.begin()->first;
  const int last = cams.rbegin()->first;
  // The exports' world: the scene's up made +Z, then (for the Y-up packages) a quarter turn about X.
  Eigen::Matrix3d out_from_world = level_to_z(up_direction());
  if (!z_up) {
    out_from_world = Eigen::AngleAxisd(-0.5 * std::numbers::pi, Vec3::UnitX()).toRotationMatrix() * out_from_world;
  }
  const std::string stem = plain_name(name);
  const double plate_fps = fps() > 0.0 ? fps() : 24.0;
  std::vector<ManagedFile> files;
  if (clip->has_motion()) {
    auto bvh = aligned_bvh(*clip, *alignment, cams, first, last, plate_fps, out_from_world, scale);
    if (!bvh.ok()) {
      return bvh.error();
    }
    files.push_back(ManagedFile{stem + "_mocap.bvh", std::move(bvh.value()), false});
  }
  nlohmann::json joints = aligned_joints_json(*clip, *alignment, cams, first, last, out_from_world, scale);
  joints["up_axis"] = z_up ? "z" : "y";
  joints["fps"] = plate_fps;
  files.push_back(ManagedFile{stem + "_mocap_joints.json", joints.dump(1), false});
  if (const Status written = write_managed_files(folder, files); !written.ok()) {
    return written.error();
  }
  std::vector<std::string> names;
  for (const ManagedFile& f : files) {
    names.push_back(f.name);
  }
  return names;
}

void Session::clear_mocap() {
  project_.extra.erase("mocap");
  mocap_clip_.reset();
  mocap_clip_file_.clear();
  edited_ = true;
}

}  // namespace librecam
