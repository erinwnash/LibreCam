#include "camera/rig_panel.hpp"

#include <algorithm>
#include <cmath>
#include <set>

namespace librecam {

namespace {

constexpr double kMaxSyncFrames = 1000.0;

nlohmann::json pose_json(const Sophus::SE3d& p) {
  const Eigen::Quaterniond q = p.unit_quaternion();
  return {{"q", {q.w(), q.x(), q.y(), q.z()}},
          {"t", {p.translation().x(), p.translation().y(), p.translation().z()}}};
}

Result<Sophus::SE3d> pose_from(const nlohmann::json& j) {
  if (!j.is_object() || !j.contains("q") || !j.contains("t") || !j["q"].is_array() ||
      j["q"].size() != 4 || !j["t"].is_array() || j["t"].size() != 3) {
    return Error{"A camera pose needs q [4] and t [3]."};
  }
  const auto q = j["q"].get<std::vector<double>>();
  const auto t = j["t"].get<std::vector<double>>();
  Eigen::Quaterniond quat(q[0], q[1], q[2], q[3]);
  if (quat.norm() < 1e-9) {
    return Error{"A camera pose has a zero rotation."};
  }
  quat.normalize();
  return Sophus::SE3d(quat, Vec3(t[0], t[1], t[2]));
}

}  // namespace

int RigPanelModel::index_of(const std::string& name) const {
  for (std::size_t i = 0; i < cameras_.size(); ++i) {
    if (cameras_[i].name == name) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

Status RigPanelModel::add_camera(const std::string& name) {
  const auto first = name.find_first_not_of(" \t");
  if (first == std::string::npos) {
    return Error{"A camera needs a name."};
  }
  if (index_of(name) >= 0) {
    return Error{"The rig already has a camera named '" + name + "'."};
  }
  RigCameraInfo cam;
  cam.name = name;
  cam.lens_group = next_group_++;
  cameras_.push_back(std::move(cam));
  return ok_status();
}

Status RigPanelModel::set_reference(int index) {
  if (!valid(index)) {
    return Error{"There is no camera " + std::to_string(index) + "."};
  }
  if (index == reference_) {
    return ok_status();
  }
  // The rig frame moves to the new reference: every camera's transform and offset are re-expressed.
  const Sophus::SE3d new_from_old = cameras_[static_cast<std::size_t>(index)].camera_from_rig;
  const double new_offset = cameras_[static_cast<std::size_t>(index)].sync_offset;
  for (RigCameraInfo& c : cameras_) {
    c.camera_from_rig = c.camera_from_rig * new_from_old.inverse();
    c.sync_offset -= new_offset;
  }
  RigCameraInfo& ref = cameras_[static_cast<std::size_t>(index)];
  ref.camera_from_rig = Sophus::SE3d();
  ref.sync_offset = 0.0;
  ref.solve_sync = false;
  ref.fix_relative = false;
  reference_ = index;
  return ok_status();
}

Status RigPanelModel::remove_camera(int index) {
  if (!valid(index)) {
    return Error{"There is no camera " + std::to_string(index) + "."};
  }
  if (cameras_.size() == 1) {
    return Error{"The last camera cannot be removed."};
  }
  const bool was_reference = index == reference_;
  cameras_.erase(cameras_.begin() + index);
  if (was_reference) {
    reference_ = 0;
    const Sophus::SE3d fix = cameras_[0].camera_from_rig;  // re-express against the new first
    const double offset = cameras_[0].sync_offset;
    for (RigCameraInfo& c : cameras_) {
      c.camera_from_rig = c.camera_from_rig * fix.inverse();
      c.sync_offset -= offset;
    }
    cameras_[0].camera_from_rig = Sophus::SE3d();
    cameras_[0].sync_offset = 0.0;
    cameras_[0].solve_sync = false;
    cameras_[0].fix_relative = false;
  } else if (index < reference_) {
    --reference_;
  }
  // Links and selections follow the cameras that remain.
  for (Link& link : links_) {
    Link moved;
    for (const auto& [camera, tracker] : link) {
      if (camera == index) {
        continue;
      }
      moved[camera > index ? camera - 1 : camera] = tracker;
    }
    link = std::move(moved);
  }
  std::erase_if(links_, [](const Link& l) { return l.size() < 2; });
  selection_.clear();
  return ok_status();
}

int RigPanelModel::lens_group(int camera) const {
  return valid(camera) ? cameras_[static_cast<std::size_t>(camera)].lens_group : -1;
}

Status RigPanelModel::share_lens(int camera, int with_camera) {
  if (!valid(camera) || !valid(with_camera)) {
    return Error{"There is no such camera."};
  }
  if (camera == with_camera) {
    return Error{"A camera already shares its lens with itself."};
  }
  cameras_[static_cast<std::size_t>(camera)].lens_group = lens_group(with_camera);
  return ok_status();
}

Status RigPanelModel::unshare_lens(int camera) {
  if (!valid(camera)) {
    return Error{"There is no such camera."};
  }
  cameras_[static_cast<std::size_t>(camera)].lens_group = next_group_++;
  return ok_status();
}

Status RigPanelModel::set_sync_offset(int camera, double frames) {
  if (!valid(camera)) {
    return Error{"There is no such camera."};
  }
  if (camera == reference_) {
    return Error{"The reference camera defines rig time; its offset is 0."};
  }
  if (!std::isfinite(frames) || std::abs(frames) > kMaxSyncFrames) {
    return Error{"The sync offset must be a number of frames, not huge."};
  }
  cameras_[static_cast<std::size_t>(camera)].sync_offset = frames;
  return ok_status();
}

Status RigPanelModel::set_solve_sync(int camera, bool solve) {
  if (!valid(camera)) {
    return Error{"There is no such camera."};
  }
  if (camera == reference_) {
    return Error{"The reference camera's offset is fixed at 0."};
  }
  cameras_[static_cast<std::size_t>(camera)].solve_sync = solve;
  return ok_status();
}

Status RigPanelModel::set_relative_pose(int camera, const Sophus::SE3d& camera_from_rig,
                                        bool fixed) {
  if (!valid(camera)) {
    return Error{"There is no such camera."};
  }
  if (camera == reference_) {
    return Error{"The reference camera is the rig's origin; its transform is the identity."};
  }
  RigCameraInfo& c = cameras_[static_cast<std::size_t>(camera)];
  c.camera_from_rig = camera_from_rig;
  c.fix_relative = fixed;
  return ok_status();
}

int RigPanelModel::frame_for(int camera) const {
  if (!valid(camera)) {
    return -1;
  }
  return static_cast<int>(
      std::lround(rig_time_ - cameras_[static_cast<std::size_t>(camera)].sync_offset));
}

Status RigPanelModel::seek_camera_frame(int camera, int frame) {
  if (!valid(camera)) {
    return Error{"There is no such camera."};
  }
  rig_time_ =
      static_cast<int>(std::lround(frame + cameras_[static_cast<std::size_t>(camera)].sync_offset));
  return ok_status();
}

int RigPanelModel::find_link(int camera, int tracker) const {
  for (std::size_t i = 0; i < links_.size(); ++i) {
    const auto it = links_[i].find(camera);
    if (it != links_[i].end() && it->second == tracker) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

Status RigPanelModel::link_trackers(int camera_a, int tracker_a, int camera_b, int tracker_b) {
  if (!valid(camera_a) || !valid(camera_b)) {
    return Error{"There is no such camera."};
  }
  if (camera_a == camera_b) {
    return Error{"Two trackers of the same camera cannot be the same point."};
  }
  const int ga = find_link(camera_a, tracker_a);
  const int gb = find_link(camera_b, tracker_b);
  if (ga >= 0 && ga == gb) {
    return ok_status();
  }
  if (ga < 0 && gb < 0) {
    links_.push_back(Link{{camera_a, tracker_a}, {camera_b, tracker_b}});
    return ok_status();
  }
  if (ga >= 0 && gb >= 0) {  // merge two groups when no camera has two trackers
    Link merged = links_[static_cast<std::size_t>(ga)];
    for (const auto& [camera, tracker] : links_[static_cast<std::size_t>(gb)]) {
      if (merged.contains(camera)) {
        return Error{"Those two points already have different trackers in camera " +
                     std::to_string(camera) + "."};
      }
      merged[camera] = tracker;
    }
    links_[static_cast<std::size_t>(ga)] = std::move(merged);
    links_.erase(links_.begin() + gb);
    return ok_status();
  }
  Link& group = links_[static_cast<std::size_t>(ga >= 0 ? ga : gb)];
  const int other_camera = ga >= 0 ? camera_b : camera_a;
  const int other_tracker = ga >= 0 ? tracker_b : tracker_a;
  if (group.contains(other_camera)) {
    return Error{"That point already has tracker " + std::to_string(group[other_camera]) +
                 " in camera " + std::to_string(other_camera) + "."};
  }
  group[other_camera] = other_tracker;
  return ok_status();
}

Status RigPanelModel::unlink_tracker(int camera, int tracker) {
  const int g = find_link(camera, tracker);
  if (g < 0) {
    return Error{"That tracker is not linked."};
  }
  links_[static_cast<std::size_t>(g)].erase(camera);
  if (links_[static_cast<std::size_t>(g)].size() < 2) {
    links_.erase(links_.begin() + g);
  }
  return ok_status();
}

std::optional<int> RigPanelModel::linked_tracker(int camera, int tracker, int in_camera) const {
  const int g = find_link(camera, tracker);
  if (g < 0) {
    return std::nullopt;
  }
  const Link& link = links_[static_cast<std::size_t>(g)];
  const auto it = link.find(in_camera);
  return it == link.end() ? std::nullopt : std::optional<int>(it->second);
}

void RigPanelModel::select_tracker(int camera, int tracker, bool additive) {
  if (!valid(camera)) {
    return;
  }
  if (!additive) {
    selection_.clear();
  }
  const auto add = [&](int cam, int trk) {
    std::vector<int>& v = selection_[cam];
    if (!std::ranges::binary_search(v, trk)) {
      v.insert(std::ranges::upper_bound(v, trk), trk);
    }
  };
  add(camera, tracker);
  if (const int g = find_link(camera, tracker); g >= 0) {
    for (const auto& [cam, trk] : links_[static_cast<std::size_t>(g)]) {
      add(cam, trk);
    }
  }
}

void RigPanelModel::clear_selection() {
  selection_.clear();
}

std::vector<int> RigPanelModel::selected(int camera) const {
  const auto it = selection_.find(camera);
  return it == selection_.end() ? std::vector<int>() : it->second;
}

void RigPanelModel::set_image_size(int width, int height) {
  if (width > 0 && height > 0) {
    image_width_ = width;
    image_height_ = height;
  }
}

std::vector<RigTile> RigPanelModel::layout(double area_width, double area_height,
                                           double gap) const {
  std::vector<RigTile> tiles;
  const auto n = static_cast<double>(cameras_.size());
  if (cameras_.empty() || !(area_width > 0.0) || !(area_height > 0.0)) {
    return tiles;
  }
  gap = std::max(gap, 0.0);
  const double aspect = static_cast<double>(image_width_) / image_height_;
  const double tile_width = std::min((area_width - gap * (n - 1.0)) / n, area_height * aspect);
  if (!(tile_width > 0.0)) {
    return tiles;
  }
  const double tile_height = tile_width / aspect;
  const double used = n * tile_width + gap * (n - 1.0);
  const double x0 = (area_width - used) / 2.0;
  const double y0 = (area_height - tile_height) / 2.0;
  for (std::size_t i = 0; i < cameras_.size(); ++i) {
    tiles.push_back(RigTile{.camera = static_cast<int>(i),
                            .x = x0 + static_cast<double>(i) * (tile_width + gap),
                            .y = y0,
                            .width = tile_width,
                            .height = tile_height});
  }
  return tiles;
}

RigProblem RigPanelModel::problem_skeleton(const Intrinsics& starting_intrinsics) const {
  RigProblem p;
  std::vector<int> groups;  // distinct lens groups in order of first use
  for (const RigCameraInfo& c : cameras_) {
    auto it = std::ranges::find(groups, c.lens_group);
    if (it == groups.end()) {
      groups.push_back(c.lens_group);
      it = groups.end() - 1;
    }
    p.cameras.push_back(RigCameraSpec{.name = c.name,
                                      .camera_from_rig = c.camera_from_rig,
                                      .fix_relative = c.fix_relative,
                                      .lens = static_cast<int>(it - groups.begin()),
                                      .sync_offset = c.sync_offset,
                                      .solve_sync = c.solve_sync});
  }
  p.lenses.assign(groups.size(), RigLens{.intrinsics = starting_intrinsics, .solve = false});
  return p;
}

nlohmann::json RigPanelModel::to_json() const {
  nlohmann::json cams = nlohmann::json::array();
  for (const RigCameraInfo& c : cameras_) {
    cams.push_back({{"name", c.name},
                    {"sync_offset", c.sync_offset},
                    {"solve_sync", c.solve_sync},
                    {"fix_relative", c.fix_relative},
                    {"lens_group", c.lens_group},
                    {"camera_from_rig", pose_json(c.camera_from_rig)}});
  }
  nlohmann::json links = nlohmann::json::array();
  for (const Link& link : links_) {
    nlohmann::json group = nlohmann::json::array();
    for (const auto& [camera, tracker] : link) {
      group.push_back({{"camera", camera}, {"tracker", tracker}});
    }
    links.push_back(std::move(group));
  }
  return {{"cameras", cams},
          {"reference", reference_},
          {"links", links},
          {"image_size", {image_width_, image_height_}}};
}

Result<RigPanelModel> RigPanelModel::from_json(const nlohmann::json& j) {
  if (!j.is_object() || !j.contains("cameras") || !j["cameras"].is_array() ||
      !j.contains("reference") || !j["reference"].is_number_integer()) {
    return Error{"A rig needs cameras and a reference."};
  }
  RigPanelModel m;
  std::set<std::string> names;
  for (const nlohmann::json& c : j["cameras"]) {
    if (!c.is_object() || !c.contains("name") || !c["name"].is_string() ||
        !names.insert(c["name"].get<std::string>()).second) {
      return Error{"Every camera needs a unique name."};
    }
    auto pose = pose_from(c.value("camera_from_rig", nlohmann::json::object()));
    if (!pose.ok()) {
      return Error{pose.error().message};
    }
    RigCameraInfo info;
    info.name = c["name"].get<std::string>();
    info.sync_offset = c.value("sync_offset", 0.0);
    info.solve_sync = c.value("solve_sync", false);
    info.fix_relative = c.value("fix_relative", false);
    info.lens_group = c.value("lens_group", m.next_group_);
    info.camera_from_rig = pose.value();
    if (!std::isfinite(info.sync_offset)) {
      return Error{"A sync offset is not a number."};
    }
    m.next_group_ = std::max(m.next_group_, info.lens_group + 1);
    m.cameras_.push_back(std::move(info));
  }
  const int ref = j["reference"].get<int>();
  if (!m.valid(ref)) {
    return Error{"The reference camera does not exist."};
  }
  m.reference_ = ref;
  if (m.cameras_[static_cast<std::size_t>(ref)].sync_offset != 0.0) {
    return Error{"The reference camera's sync offset must be 0."};
  }
  if (j.contains("links") && j["links"].is_array()) {
    for (const nlohmann::json& group : j["links"]) {
      Link link;
      for (const nlohmann::json& e : group) {
        if (!e.contains("camera") || !e.contains("tracker") || !m.valid(e["camera"].get<int>())) {
          return Error{"A tracker link names a camera that does not exist."};
        }
        link[e["camera"].get<int>()] = e["tracker"].get<int>();
      }
      if (link.size() >= 2) {
        m.links_.push_back(std::move(link));
      }
    }
  }
  if (j.contains("image_size") && j["image_size"].is_array() && j["image_size"].size() == 2) {
    m.set_image_size(j["image_size"][0].get<int>(), j["image_size"][1].get<int>());
  }
  return m;
}

}  // namespace librecam
