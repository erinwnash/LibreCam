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

Project Session::pinhole_project() const {
  Project out = project_;
  if (out.lens.has_value()) {
    for (Track& t : out.tracks) {
      for (Observation& o : t.observations) {
        o.uv = undistort_point(o.uv);
      }
    }
  }
  return out;
}

std::optional<Vec2> Session::plate_point(int frame, const Vec3& world, bool undistorted) const {
  for (const FramePose& p : project_.poses) {
    if (p.frame == frame) {
      return undistorted ? librecam::project(Pose{p.camera_from_world}, intrinsics_at(frame), world)
                         : project_through_lens(p.camera_from_world, world);
    }
  }
  return std::nullopt;
}

Eigen::Matrix3d Session::export_axes(bool z_up) const {
  // The scene's up made +Z, then (for the Y-up packages) a quarter turn about X.
  Eigen::Matrix3d out = level_to_z(up_direction());
  if (!z_up) {
    out = Eigen::AngleAxisd(-0.5 * std::numbers::pi, Vec3::UnitX()).toRotationMatrix() * out;
  }
  return out;
}

Status Session::load_mocap(const std::filesystem::path& file) {
  auto clip = read_mocap_file(file);
  if (!clip.ok()) {
    return clip.error();
  }
  if (clip.value().frame_count() == 0) {
    return Error{"the clip has no frames"};
  }
  mocap_clip_.reset();
  // A new clip: its joints are not the old one's, so bindings and alignment start again.
  project_.extra["mocap"] = {{"file", file.string()}};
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
  // Read again when the file or the solved focal length (which a camera clip's distance follows) changes.
  const std::string key = file->string() + "|" + std::to_string(project_.camera.fx);
  if (!mocap_clip_ || mocap_clip_file_ != key) {
    auto clip = read_mocap_file(*file);
    if (!clip.ok()) {
      return nullptr;
    }
    mocap_clip_ = std::move(clip.value());
    mocap_clip_file_ = key;
    fit_clip_to_focal(*mocap_clip_, project_.camera.fx, project_.camera.image_width);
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
  for (const Track& t : project_.tracks) {  // a loaded file may hold tracks with no tracker of their own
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
  clear_mocap_refinement();
  edited_ = true;
  return ok_status();
}

Result<MocapAlignment> Session::align_mocap(const MocapAlignOptions& options) {
  const MocapClip* clip = mocap_clip();
  if (clip == nullptr) {
    return Error{"load a mocap clip first"};
  }
  auto aligned = librecam::align_mocap(pinhole_project(), *clip, mocap_bindings(), options);
  if (!aligned.ok()) {
    return aligned.error();
  }
  project_.extra["mocap"]["alignment"] = mocap_alignment_to_json(aligned.value());
  clear_mocap_refinement();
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
    const MocapSummary summary = describe_mocap_clip(*clip);
    units = summary.units_scale;
    units_known = summary.units_stated;
  }
  const double plate_fps = fps();
  const double rate = plate_fps > 0.0 && clip->fps > 0.0 ? plate_fps / clip->fps : 1.0;
  int first_solved = project_.poses.front().frame;
  for (const FramePose& p : project_.poses) {
    first_solved = std::min(first_solved, p.frame);
  }
  const double guess = static_cast<double>(first_solved);
  std::vector<MocapBinding> bindings = mocap_bindings();
  const Project ideal = pinhole_project();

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
        auto found = propose_mocap_bindings(ideal, *clip, start, {}, options.bind_px);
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
    return librecam::align_mocap(ideal, *clip, b, o);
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
    for (const MocapBinding& b : propose_mocap_bindings(ideal, *clip, first.value(), bound, options.bind_px)) {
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
  clear_mocap_refinement();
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
  const Eigen::Matrix3d out_from_world = export_axes(z_up);
  const std::string stem = plain_name(name);
  const double plate_fps = fps() > 0.0 ? fps() : 24.0;
  const MocapMotion motion = mocap_motion();
  std::vector<ManagedFile> files;
  if (clip->has_motion()) {
    auto bvh = motion_bvh(*clip, motion, plate_fps, out_from_world, scale);
    if (!bvh.ok()) {
      return bvh.error();
    }
    files.push_back(ManagedFile{stem + "_mocap.bvh", std::move(bvh.value()), false});
  }
  nlohmann::json joints = motion_joints_json(*clip, motion, out_from_world, scale);
  joints["up_axis"] = z_up ? "z" : "y";
  joints["fps"] = plate_fps;
  files.push_back(ManagedFile{stem + "_mocap_joints.json", joints.dump(1), false});
  auto usd = motion_usda(*clip, motion, plate_fps, out_from_world, scale, z_up ? "Z" : "Y",
                         meters_per_unit(project_units(project_)));
  if (!usd.ok()) {
    return usd.error();
  }
  files.push_back(ManagedFile{stem + "_mocap.usda", std::move(usd.value()), false});
  if (const Status written = write_managed_files(folder, files); !written.ok()) {
    return written.error();
  }
  std::vector<std::string> names;
  for (const ManagedFile& f : files) {
    names.push_back(f.name);
  }
  return names;
}

std::string Session::camera_signature() const {
  std::string sig = std::to_string(project_.poses.size()) + ":" + std::to_string(project_.camera.fx);
  double sum = 0.0;
  for (const FramePose& p : project_.poses) {
    const Vec3 t = p.camera_from_world.translation();
    const Eigen::Quaterniond q = p.camera_from_world.unit_quaternion();
    sum += (1.0 + p.frame % 97) * (t.x() + 3.0 * t.y() + 7.0 * t.z() + 11.0 * q.x() + 13.0 * q.y() + 17.0 * q.z());
  }
  return sig + ":" + std::to_string(sum);
}

Result<MocapRefinement> Session::refine_mocap(MocapRefineOptions options) {
  const MocapClip* clip = mocap_clip();
  if (clip == nullptr) {
    return Error{"load a mocap clip first"};
  }
  auto alignment = mocap_alignment();
  if (!alignment) {
    return Error{"align the clip first"};
  }
  alignment->bindings = mocap_bindings();
  options.up = up_direction();
  options.fps = fps() > 0.0 ? fps() : 24.0;
  auto refined = librecam::refine_mocap(pinhole_project(), *clip, *alignment, options);
  if (!refined.ok()) {
    return refined.error();
  }
  nlohmann::json kept = mocap_motion_to_json(refined.value().motion);
  kept["rms_before_px"] = refined.value().rms_before_px;
  kept["rms_px"] = refined.value().rms_px;
  kept["notes"] = refined.value().notes;
  kept["camera"] = camera_signature();
  project_.extra["mocap"]["refined"] = std::move(kept);
  edited_ = true;
  return refined;
}

bool Session::mocap_refined() const {
  const auto m = project_.extra.find("mocap");
  if (m == project_.extra.end() || !m->is_object() || !m->contains("refined")) {
    return false;
  }
  const nlohmann::json& kept = m->at("refined");
  return kept.is_object() && kept.value("camera", std::string()) == camera_signature();
}

void Session::clear_mocap_refinement() {
  const auto m = project_.extra.find("mocap");
  if (m != project_.extra.end() && m->is_object() && m->contains("refined")) {
    m->erase("refined");
    edited_ = true;
  }
}

std::optional<MocapPose> Session::mocap_pose(int frame) const {
  const MocapClip* clip = mocap_clip();
  const auto alignment = mocap_alignment();
  if (clip == nullptr || !alignment) {
    return std::nullopt;
  }
  if (mocap_refined()) {
    auto pose = mocap_pose_from_json(project_.extra.at("mocap").at("refined"), frame);
    if (!pose || pose->positions.size() != clip->joints.size()) {
      return std::nullopt;
    }
    return pose;
  }
  std::map<int, Sophus::SE3d> cams;
  for (const FramePose& p : project_.poses) {
    if (p.frame == frame) {
      cams[p.frame] = p.camera_from_world;
    }
  }
  if (cams.empty()) {
    return std::nullopt;
  }
  MocapMotion m = aligned_motion(*clip, *alignment, cams, frame, frame);
  const auto at = m.frames.find(frame);
  if (at == m.frames.end()) {
    return std::nullopt;
  }
  return std::move(at->second);
}

MocapMotion Session::mocap_motion() const {
  const MocapClip* clip = mocap_clip();
  const auto alignment = mocap_alignment();
  if (clip == nullptr || !alignment || project_.poses.empty()) {
    return {};
  }
  if (mocap_refined()) {
    return mocap_motion_from_json(project_.extra.at("mocap").at("refined"));
  }
  std::map<int, Sophus::SE3d> cams;
  for (const FramePose& p : project_.poses) {
    cams[p.frame] = p.camera_from_world;
  }
  return aligned_motion(*clip, *alignment, cams, cams.begin()->first, cams.rbegin()->first);
}

std::set<int> Session::nonrigid_groups() const {
  std::set<int> out;
  const auto it = project_.extra.find("nonrigid_groups");
  if (it != project_.extra.end() && it->is_array()) {
    for (const auto& v : *it) {
      if (v.is_number_integer()) {
        out.insert(v.get<int>());
      }
    }
  }
  return out;
}

Result<std::vector<int>> Session::import_mocap_keypoints(const std::filesystem::path& file,
                                                         const MocapKeypointOptions& options) {
  const MocapClip* clip = mocap_clip();
  if (clip == nullptr) {
    return Error{"load a mocap clip first"};
  }
  auto read = read_mocap_keypoints(file);
  if (!read.ok()) {
    return read.error();
  }
  const MocapKeypoints& k = read.value();
  const int plate_w = project_.camera.image_width;
  const int plate_h = project_.camera.image_height;
  if (plate_w <= 0 || plate_h <= 0) {
    return Error{"open the plate first: its size is not known"};
  }
  std::vector<std::pair<std::size_t, int>> matched;  // keypoint column, clip joint
  for (std::size_t j = 0; j < k.joints.size(); ++j) {
    if (const int joint = clip->joint_index(k.joints[j]); joint >= 0) {
      matched.emplace_back(j, joint);
    }
  }
  if (matched.empty()) {
    return Error{"none of the file's joint names is a joint of the clip"};
  }
  double offset = 0.0;
  if (options.offset) {
    offset = *options.offset;
  } else if (const auto a = mocap_alignment()) {
    offset = a->offset;
  } else if (source_) {
    offset = source_->first_frame();
  } else if (!project_.poses.empty()) {
    offset = project_.poses.front().frame;
  }
  const double rate = fps() > 0.0 && k.fps > 0.0 ? fps() / k.fps : 1.0;
  const int count = static_cast<int>(k.frames.size());
  const int first = static_cast<int>(std::ceil(offset - 1e-9));
  const int last = static_cast<int>(std::floor(offset + rate * (count - 1) + 1e-9));
  const double sx = static_cast<double>(plate_w) / k.image_width;
  const double sy = static_cast<double>(plate_h) / k.image_height;
  std::vector<std::pair<Tracker, int>> made;  // tracker, joint
  for (const auto& [column, joint] : matched) {
    Tracker t;
    t.name = k.joints[column] + " (mocap)";
    int samples = 0;
    for (int f = first; f <= last; ++f) {
      const int i = std::clamp(static_cast<int>(std::lround((f - offset) / rate)), 0, count - 1);
      const auto& p = k.frames[static_cast<std::size_t>(i)][column];
      if (!p || (*p)[2] < options.min_confidence || (source_ && !source_->has_frame(f))) {
        continue;
      }
      const Vec2 uv((*p)[0] * sx, (*p)[1] * sy);
      if (uv.x() < 0.0 || uv.y() < 0.0 || uv.x() >= plate_w || uv.y() >= plate_h) {
        continue;
      }
      if (samples == 0) {
        t.set_start(f, uv);
      } else {
        t.set_tracked(f, uv);
      }
      ++samples;
    }
    if (samples >= options.min_samples) {
      made.emplace_back(std::move(t), joint);
    }
  }
  if (made.empty()) {
    return Error{"no joint is seen on enough frames of the shot (" + std::to_string(options.min_samples) +
                 " or more at confidence " + std::to_string(options.min_confidence) + "): check the offset"};
  }
  auto group = add_point_group("mocap points");
  if (!group.ok()) {
    return group.error();
  }
  std::set<int> loose = nonrigid_groups();
  loose.insert(group.value());
  project_.extra["nonrigid_groups"] = loose;
  nlohmann::json proposals = project_.extra.value("ml_proposals", nlohmann::json::object());
  if (!proposals.is_object()) {
    proposals = nlohmann::json::object();
  }
  std::vector<int> ids;
  std::vector<MocapBinding> bindings = mocap_bindings();
  for (auto& [tracker, joint] : made) {
    tracker.id = next_track_id();
    tracker.point_group = group.value();
    tracker.pattern = default_pattern_;
    tracker.search = default_search_;
    remember(tracker.id);  // undo takes each away again
    ids.push_back(tracker.id);
    bindings.push_back(MocapBinding{tracker.id, joint});
    proposals[std::to_string(tracker.id)] = "mocap keypoints";
    project_.trackers.push_back(std::move(tracker));
    refresh_track(project_.trackers.back());
  }
  project_.extra["ml_proposals"] = std::move(proposals);
  project_.extra["mocap"]["bindings"] = bindings_json(*clip, bindings);
  clear_mocap_refinement();
  edited_ = true;
  return ids;
}

void Session::clear_mocap() {
  project_.extra.erase("mocap");
  mocap_clip_.reset();
  mocap_clip_file_.clear();
  edited_ = true;
}

}  // namespace librecam
