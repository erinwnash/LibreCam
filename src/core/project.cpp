#include "librecam/project.hpp"

#include "librecam/json_guard.hpp"
#include "librecam/output_guard.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <initializer_list>
#include <sstream>
#include <system_error>

namespace librecam {

using nlohmann::json;

double camera_pixel_aspect(const CameraDef& camera) {
  if (!camera.extra.is_object()) {
    return 1.0;
  }
  const auto it = camera.extra.find("pixel_aspect");
  if (it == camera.extra.end() || !it->is_number()) {
    return 1.0;
  }
  const double v = it->get<double>();
  return std::isfinite(v) && v >= 0.25 && v <= 4.0 ? v : 1.0;
}

void set_camera_pixel_aspect(CameraDef& camera, double aspect) {
  if (!(std::isfinite(aspect) && aspect >= 0.25 && aspect <= 4.0)) {
    return;
  }
  if (!camera.extra.is_object()) {
    camera.extra = nlohmann::json::object();
  }
  if (std::abs(aspect - 1.0) < 1e-9) {
    camera.extra.erase("pixel_aspect");
  } else {
    camera.extra["pixel_aspect"] = aspect;
  }
}

const char* to_string(ParamSource s) {
  switch (s) {
    case ParamSource::kKnown:
      return "known";
    case ParamSource::kEstimated:
      return "estimated";
    case ParamSource::kSolved:
      return "solved";
  }
  return "estimated";
}

namespace {

Error fail(const std::string& message) {
  return Error{message};
}

bool parse_source(const std::string& text, ParamSource& out) {
  for (const ParamSource s : {ParamSource::kKnown, ParamSource::kEstimated, ParamSource::kSolved}) {
    if (text == to_string(s)) {
      out = s;
      return true;
    }
  }
  return false;
}

// Collect every key of obj that is not in `known`.
json take_unknown(const json& obj, std::initializer_list<const char*> known) {
  json extra = json::object();
  for (auto it = obj.begin(); it != obj.end(); ++it) {
    bool is_known = false;
    for (const char* k : known) {
      if (it.key() == k) {
        is_known = true;
        break;
      }
    }
    if (!is_known) {
      extra[it.key()] = it.value();
    }
  }
  return extra;
}

}  // namespace

Result<Project> parse_project(std::string_view json_text) {
  if (!json_depth_ok(json_text)) {
    return fail("project file is nested too deeply to be a project");
  }
  json j = json::parse(json_text.begin(), json_text.end(), nullptr, /*allow_exceptions=*/false);
  if (j.is_discarded() || !j.is_object()) {
    return fail("project file is not valid JSON");
  }
  if (!j.contains("schema_version") || !j["schema_version"].is_string()) {
    return fail("project file has no schema_version");
  }
  const std::string version = j["schema_version"].get<std::string>();
  int major = -1;
  const char* const version_end = version.c_str() + version.size();
  const std::errc major_ec = std::from_chars(version.c_str(), version_end, major).ec;
  if (major_ec != std::errc() || major < 0) {
    return fail("project schema_version \"" + version + "\" is not of the form MAJOR.MINOR");
  }
  if (major < kProjectSchemaOldestMajor || major > kProjectSchemaMajor) {
    return fail("unsupported project schema_version " + version + " (this build reads " +
                std::to_string(kProjectSchemaOldestMajor) + ".x to " +
                std::to_string(kProjectSchemaMajor) + ".x)");
  }
  if (!j.contains("camera") || !j["camera"].is_object()) {
    return fail("project file has no camera object");
  }

  Project p;
  try {
    const json& cam = j["camera"];
    p.camera.image_width = cam.at("image_width").get<int>();
    p.camera.image_height = cam.at("image_height").get<int>();
    p.camera.fx = cam.at("fx").get<double>();
    p.camera.fy = cam.at("fy").get<double>();
    p.camera.cx = cam.at("cx").get<double>();
    p.camera.cy = cam.at("cy").get<double>();
    const std::string src = cam.at("source").get<std::string>();
    if (!parse_source(src, p.camera.source)) {
      return fail("camera source \"" + src + "\" must be known, estimated or solved");
    }
    p.camera.extra =
        take_unknown(cam, {"image_width", "image_height", "fx", "fy", "cx", "cy", "source"});

    for (const json& jp : j.value("poses", json::array())) {
      const auto q = jp.at("q").get<std::vector<double>>();
      const auto t = jp.at("t").get<std::vector<double>>();
      if (q.size() != 4 || t.size() != 3) {
        return fail("pose needs q=[w,x,y,z] and t=[x,y,z]");
      }
      // Normalise by the largest component first: the norm of components near the double limit
      // overflows, and a non-unit or non-finite quaternion aborts inside Sophus.
      const double scale =
          std::max({std::abs(q[0]), std::abs(q[1]), std::abs(q[2]), std::abs(q[3])});
      if (!(scale > 0.0) || !std::isfinite(scale) || !std::isfinite(t[0]) || !std::isfinite(t[1]) ||
          !std::isfinite(t[2])) {
        return fail("pose rotation must be finite and not zero, and the translation finite");
      }
      const Eigen::Quaterniond quat(q[0] / scale, q[1] / scale, q[2] / scale, q[3] / scale);
      p.poses.push_back(FramePose{jp.at("frame").get<int>(),
                                  Sophus::SE3d(quat.normalized(), Vec3(t[0], t[1], t[2]))});
    }
    for (const json& jt : j.value("tracks", json::array())) {
      Track tr;
      tr.id = jt.at("id").get<int>();
      tr.weight = jt.value("weight", 1.0);
      if (!(tr.weight >= 0.0) || !std::isfinite(tr.weight)) {
        return fail("track weight must be a finite number, 0 or more");
      }
      for (const json& o : jt.at("obs")) {
        if (!o.is_array() || (o.size() != 3 && o.size() != 4)) {
          return fail("track observation must be [frame, u, v] or [frame, u, v, sigma]");
        }
        tr.observations.push_back(Observation{o[0].get<int>(), Vec2(o[1].get<double>(), o[2].get<double>()),
                                              o.size() == 4 ? o[3].get<double>() : 0.0});
      }
      p.tracks.push_back(std::move(tr));
    }
    for (const json& jq : j.value("points", json::array())) {
      const auto xyz = jq.at("xyz").get<std::vector<double>>();
      if (xyz.size() != 3) {
        return fail("point xyz must have 3 numbers");
      }
      p.points.push_back(PointEntry{jq.at("track").get<int>(), Vec3(xyz[0], xyz[1], xyz[2])});
    }
    p.provenance = j.value("provenance", json::object());
    if (j.contains("priors")) {
      Result<PriorMap> priors = priors_from_json(j["priors"]);
      if (!priors.ok()) {
        return fail("project " + priors.error().message);
      }
      p.priors = std::move(priors.value());
    }
    // Schema v0 has no trackers: a v0 file migrates to a project without any.
    for (const json& jt : j.value("trackers", json::array())) {
      Result<Tracker> tracker = Tracker::from_json(jt);
      if (!tracker.ok()) {
        return fail("project " + tracker.error().message);
      }
      p.trackers.push_back(std::move(tracker.value()));
    }
    if (j.contains("proxy")) {
      Result<ProxySpec> proxy = ProxySpec::from_json(j["proxy"]);
      if (!proxy.ok()) {
        return fail("project " + proxy.error().message);
      }
      p.proxy = std::move(proxy.value());
    }
    if (j.contains("lens")) {
      const json& jl = j["lens"];
      if (!jl.is_object() || !jl.contains("model") || !jl["model"].is_string() ||
          !jl.contains("params") || !jl["params"].is_array()) {
        return fail("project lens needs a model string and a params array");
      }
      ProjectLens lens;
      lens.model = jl["model"].get<std::string>();
      const json& version = jl.value("version", json(1));
      if (!version.is_number_integer()) {
        return fail("project lens version must be an integer");
      }
      lens.version = version.get<int>();
      for (const json& v : jl["params"]) {
        if (!v.is_number() || !std::isfinite(v.get<double>())) {
          return fail("project lens params must be finite numbers");
        }
        lens.params.push_back(v.get<double>());
      }
      if (!parse_source(jl.value("source", std::string("estimated")), lens.source)) {
        return fail("project lens source must be known, estimated or solved");
      }
      p.lens = std::move(lens);
    }
    p.extra = take_unknown(j, {"schema_version", "camera", "poses", "tracks", "trackers", "points",
                               "provenance", "priors", "proxy", "lens"});
  } catch (const json::exception& e) {
    return fail(std::string("project file is malformed: ") + e.what());
  }
  return p;
}

std::string serialize_project(const Project& p) {
  json j = p.extra.is_object() ? p.extra : json::object();
  j["schema_version"] =
      std::to_string(kProjectSchemaMajor) + "." + std::to_string(kProjectSchemaMinor);

  json cam = p.camera.extra.is_object() ? p.camera.extra : json::object();
  cam["image_width"] = p.camera.image_width;
  cam["image_height"] = p.camera.image_height;
  cam["fx"] = p.camera.fx;
  cam["fy"] = p.camera.fy;
  cam["cx"] = p.camera.cx;
  cam["cy"] = p.camera.cy;
  cam["source"] = to_string(p.camera.source);
  j["camera"] = cam;

  json poses = json::array();
  for (const FramePose& fp : p.poses) {
    const Eigen::Quaterniond q = fp.camera_from_world.unit_quaternion();
    const Vec3& t = fp.camera_from_world.translation();
    poses.push_back(
        {{"frame", fp.frame}, {"q", {q.w(), q.x(), q.y(), q.z()}}, {"t", {t.x(), t.y(), t.z()}}});
  }
  j["poses"] = poses;

  json tracks = json::array();
  for (const Track& tr : p.tracks) {
    json obs = json::array();
    for (const Observation& o : tr.observations) {
      if (o.sigma_px > 0.0) {
        obs.push_back({o.frame, o.uv.x(), o.uv.y(), o.sigma_px});
      } else {
        obs.push_back({o.frame, o.uv.x(), o.uv.y()});
      }
    }
    json jt = {{"id", tr.id}, {"obs", obs}};
    if (tr.weight != 1.0) {
      jt["weight"] = tr.weight;
    }
    tracks.push_back(std::move(jt));
  }
  j["tracks"] = tracks;

  json trackers = json::array();
  for (const Tracker& tracker : p.trackers) {
    trackers.push_back(tracker.to_json());
  }
  j["trackers"] = trackers;

  json points = json::array();
  for (const PointEntry& pt : p.points) {
    points.push_back(
        {{"track", pt.track_id}, {"xyz", {pt.position.x(), pt.position.y(), pt.position.z()}}});
  }
  j["points"] = points;
  j["provenance"] = p.provenance;
  if (!p.priors.empty()) {
    j["priors"] = priors_to_json(p.priors);
  }
  if (p.proxy) {
    j["proxy"] = p.proxy->to_json();
  }
  if (p.lens) {
    j["lens"] = {{"model", p.lens->model},
                 {"version", p.lens->version},
                 {"params", p.lens->params},
                 {"source", to_string(p.lens->source)}};
  }
  return j.dump(2);
}

Track to_track(const Tracker& tracker) {
  Track track;
  track.id = tracker.id;
  for (const auto& [frame, sample] : tracker.samples()) {
    if (tracker.usable(frame)) {
      const auto sigma = tracker.sigma_px.find(frame);
      // Only a position a run measured has an uncertainty; a key put by hand does not.
      track.observations.push_back(Observation{
          frame, sample.position,
          sample.state == TrackerState::kTracked && sigma != tracker.sigma_px.end() ? sigma->second : 0.0});
    }
  }
  return track;
}

Result<Project> load_project(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return fail("cannot open project file: " + path.string());
  }
  std::ostringstream buf;
  buf << in.rdbuf();
  return parse_project(buf.str());
}

Status save_project(const std::filesystem::path& path, const Project& project) {
  // Through the output guard: never over an input of an open sequence, and an existing file is replaced only if it
  // is itself a LibreCam project (a file of anyone else's with this name is left alone).
  const Status written = write_file_guarded(
      path, serialize_project(project), OutputKind::kProject,
      [](const std::filesystem::path& existing) { return is_json_with_keys(existing, {"schema_version", "camera"}); });
  if (!written.ok()) {
    return fail(written.error().message);
  }
  return ok_status();
}

}  // namespace librecam
