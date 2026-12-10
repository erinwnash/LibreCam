// Python bindings for the application Session: everything the window does to a shot (open,
// track, solve, edit tracks, move the world, export, save) is a method here, so a shot can be
// processed from a script with no window. The Session is the same object the GUI drives, so the
// two cannot drift apart. Failed Results become Python exceptions; long steps release the GIL.

#include <algorithm>
#include <cstdint>

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <array>
#include <set>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "librecam/pipeline.hpp"
#include "librecam/project.hpp"
#include "librecam/track/autotrack.hpp"
#include "session/session.hpp"

namespace nb = nanobind;

namespace {

template <typename R>
auto take(R&& result) {
  if (!result.ok()) {
    throw std::runtime_error(result.error().message);
  }
  return std::move(result.value());
}

void check(const librecam::Status& status) {
  if (!status.ok()) {
    throw std::runtime_error(status.error().message);
  }
}

// n x 3 array that owns its values.
nb::object rows_to_numpy(std::vector<double>&& values) {
  auto* owner = new std::vector<double>(std::move(values));
  nb::capsule capsule(owner, [](void* p) noexcept { delete static_cast<std::vector<double>*>(p); });
  const std::size_t shape[2] = {owner->size() / 3, 3};
  return nb::cast(nb::ndarray<nb::numpy, double, nb::ndim<2>>(owner->data(), 2, shape, capsule));
}

nb::dict report_dict(const librecam::SolveReport& r) {
  nb::dict d;
  d["frames"] = r.frames;
  d["registered_frames"] = r.registered_frames;
  d["points"] = r.points;
  d["rms_px"] = r.rms_px;
  d["lens"] = r.lens;
  d["lens_profile_deviation"] = r.lens_profile_deviation;
  d["notes"] = r.notes;
  return d;
}

librecam::FrameRange range_of(int first, int last) {
  librecam::FrameRange r;
  r.first = first;
  r.last = last;
  return r;
}

}  // namespace

void bind_session(nb::module_& m) {
  using librecam::Session;
  nb::class_<Session>(m, "Session", "A shot: sequence, trackers, solve, world and exports.")
      .def(nb::init<>())
      .def(
          "open",
          [](Session& s, const std::string& spec, std::optional<std::pair<int, int>> frames) {
            check(s.open_sequence(std::filesystem::path(spec), frames));
          },
          nb::arg("spec"), nb::arg("frames") = nb::none(),
          "Open a sequence (a folder, a pattern or one file of it), optionally only frames (first, last).")
      .def(
          "load", [](Session& s, const std::string& path) { check(s.load(std::filesystem::path(path))); },
          nb::arg("path"), "Load a saved project.")
      .def(
          "save",
          [](const Session& s, const std::string& path) { check(s.save(std::filesystem::path(path))); },
          nb::arg("path"), "Save the project.")
      .def_prop_ro("first_frame", [](const Session& s) { return s.first_frame(); })
      .def_prop_ro("last_frame", [](const Session& s) { return s.last_frame(); })
      .def(
          "track",
          [](Session& s, int target_points, unsigned seed) {
            const auto& cam = s.project().camera;
            const librecam::track::AutotrackSettings settings =
                librecam::track::autotrack_settings_for(cam.image_width, cam.image_height, target_points);
            librecam::Result<librecam::TrackSummary> out = librecam::Error{"not run"};
            {
              nb::gil_scoped_release release;
              out = s.track(settings, seed, [](const std::string&, double) {});
            }
            const librecam::TrackSummary summary = take(std::move(out));
            nb::dict d;
            d["tracks"] = summary.tracks;
            d["discarded_short"] = summary.discarded_short;
            d["rejected"] = summary.rejected;
            d["moving"] = summary.moving;
            return d;
          },
          nb::arg("target_points") = 60, nb::arg("seed") = 1u,
          "Auto-track the whole sequence, keeping about target_points features alive.")
      .def(
          "solve",
          [](Session& s, bool self_calibrate, bool fit_lens, bool variable_focal, double rolling_shutter,
             bool use_survey) {
            librecam::PipelineOptions options;
            options.self_calibrate = self_calibrate;
            options.variable_focal = variable_focal;
            options.rolling_shutter_readout = rolling_shutter;
            s.set_survey_in_solve(use_survey);
            librecam::Result<librecam::SolveReport> out = librecam::Error{"not run"};
            {
              nb::gil_scoped_release release;
              out = s.solve(options, fit_lens);
            }
            return report_dict(take(std::move(out)));
          },
          nb::arg("self_calibrate") = true, nb::arg("fit_lens") = true, nb::arg("variable_focal") = false,
          nb::arg("rolling_shutter") = 0.0, nb::arg("use_survey") = true,
          "Solve the camera and points from the tracks. Returns the solve report as a dict.")
      .def(
          "tracks",
          [](const Session& s) {
            nb::list rows;
            for (const librecam::TrackRow& r : s.track_rows()) {
              nb::dict d;
              d["id"] = r.id;
              d["name"] = r.name;
              d["length"] = r.length;
              d["solved"] = r.solved;
              d["manual"] = r.manual;
              d["bad"] = r.bad;
              d["rms_px"] = r.rms_px;
              d["weight"] = r.weight;
              d["first_frame"] = r.first_frame;
              d["last_frame"] = r.last_frame;
              rows.append(d);
            }
            return rows;
          },
          "One dict per track: id, name, length, solved, manual, bad, rms_px, weight, first and last frame.")
      .def(
          "add_tracker",
          [](Session& s, int frame, double x, double y) { return take(s.add_tracker(frame, x, y)); },
          nb::arg("frame"), nb::arg("x"), nb::arg("y"), "Place a manual tracker; returns its id.")
      .def(
          "remove_tracker", [](Session& s, int id) { check(s.remove_tracker(id)); }, nb::arg("id"))
      .def(
          "set_tracker_position",
          [](Session& s, int id, int frame, double x, double y) {
            check(s.set_tracker_position(id, frame, librecam::Vec2(x, y)));
          },
          nb::arg("id"), nb::arg("frame"), nb::arg("x"), nb::arg("y"),
          "Move a tracker on a frame and make that frame a key.")
      .def(
          "set_track_weight", [](Session& s, int id, double w) { check(s.set_track_weight(id, w)); },
          nb::arg("id"), nb::arg("weight"), "0 leaves a track out of the solve (a passive point).")
      .def(
          "set_key_boxes",
          [](Session& s, int id, int frame, double pattern_half_w, double pattern_half_h, double search_half_w,
             double search_half_h) {
            check(s.set_key_boxes(id, frame, librecam::TrackerRegion{pattern_half_w, pattern_half_h},
                                  librecam::TrackerRegion{search_half_w, search_half_h}));
          },
          nb::arg("id"), nb::arg("frame"), nb::arg("pattern_half_w"), nb::arg("pattern_half_h"),
          nb::arg("search_half_w"), nb::arg("search_half_h"),
          "Give the key on a frame its own pattern and search boxes (half sizes in pixels).")
      .def(
          "track_from",
          [](Session& s, int id, int frame, bool forward) {
            const auto r = take(s.track_from(id, frame, forward));
            nb::dict out;
            out["tracked"] = r.tracked;
            out["next_key"] = r.next_key;
            out["reached_key"] = r.reached_key;
            out["closure_px"] = r.closure_px;
            out["enabled_again"] = r.enabled_again;
            return out;
          },
          nb::arg("id"), nb::arg("frame"), nb::arg("forward") = true,
          "Track from a frame to the next key in that direction (or the end of the shot); the keys are not changed.")
      .def(
          "set_pattern_offset",
          [](Session& s, int id, int frame, double dx, double dy) { check(s.set_pattern_offset(id, frame, dx, dy)); },
          nb::arg("id"), nb::arg("frame"), nb::arg("dx"), nb::arg("dy"),
          "Match the pattern dx, dy away from the point on a frame (it becomes a key); the point stays.")
      .def(
          "clear_pattern_offset", [](Session& s, int id, int frame) { check(s.clear_pattern_offset(id, frame)); },
          nb::arg("id"), nb::arg("frame"), "Put the pattern back on the point; a fresh pattern is taken there.")
      .def(
          "add_proxy",
          [](Session& s, const std::string& kind, int track_id, std::array<double, 3> size, const std::string& asset) {
            return take(s.add_proxy(kind, track_id, librecam::Vec3(size[0], size[1], size[2]), asset));
          },
          nb::arg("kind"), nb::arg("track_id") = -1, nb::arg("size") = std::array<double, 3>{1, 1, 1},
          nb::arg("asset") = std::string(),
          "Add a 'box', 'cone' (point down), 'plane', 'locator' or 'mesh' standing on a solved point (the origin "
          "when track_id is negative); returns its name.")
      .def(
          "import_proxy",
          [](Session& s, const std::string& path, int track_id) { return take(s.import_proxy(path, track_id)); },
          nb::arg("path"), nb::arg("track_id") = -1, "Add the geometry of an OBJ, FBX or Alembic file as a proxy.")
      .def(
          "scale_proxy", [](Session& s, const std::string& name, double factor) { check(s.scale_proxy(name, factor)); },
          nb::arg("name"), nb::arg("factor"), "Scale a proxy about its base.")
      .def(
          "remove_proxy", [](Session& s, const std::string& name) { check(s.remove_dummy(name)); }, nb::arg("name"))
      .def(
          "proxies",
          [](const Session& s) {
            nb::list out;
            for (const librecam::Dummy& d : s.dummies()) {
              nb::dict e;
              e["name"] = d.name;
              e["kind"] = d.kind;
              const librecam::Vec3 t = d.world_from_dummy.translation();
              e["position"] = std::array<double, 3>{t.x(), t.y(), t.z()};
              e["size"] = std::array<double, 3>{d.size.x(), d.size.y(), d.size.z()};
              e["asset"] = d.asset;
              out.append(e);
            }
            return out;
          },
          "The proxy geometry in the world.")
      .def("flip_up", [](Session& s) { check(s.flip_up()); },
           "Reverse which way is up; proxies turn over about their base. The solve does not move.")
      .def("up_from_cameras", [](Session& s) { check(s.up_from_cameras()); },
           "Turn the world so the way the cameras are held is +Z, and make Z up.")
      .def(
          "rotate_world",
          [](Session& s, std::array<double, 3> degrees) {
            check(s.rotate_world(librecam::Vec3(degrees[0], degrees[1], degrees[2])));
          },
          nb::arg("degrees"), "Rotate the world about the origin (X, then Y, then Z, degrees).")
      .def(
          "up",
          [](const Session& s) {
            const librecam::Vec3 u = s.up_direction();
            return std::array<double, 3>{u.x(), u.y(), u.z()};
          },
          "Which way is up in the world, a unit vector (+Z once a solve has been made).")
      .def(
          "copy_boxes_to_all_keys", [](Session& s, int id, int frame) { check(s.copy_boxes_to_all_keys(id, frame)); },
          nb::arg("id"), nb::arg("frame"), "Give every key the boxes in force on a frame.")
      .def(
          "merge_tracks", [](Session& s, const std::vector<int>& ids) { return take(s.merge_tracks(ids)); },
          nb::arg("ids"))
      .def(
          "split_track",
          [](Session& s, int id, int first, int last) { return take(s.split_track(id, range_of(first, last))); },
          nb::arg("id"), nb::arg("first"), nb::arg("last"))
      .def(
          "swap_tracks", [](Session& s, int a, int b) { check(s.swap_tracks(a, b)); }, nb::arg("a"),
          nb::arg("b"))
      .def(
          "shift_tracks",
          [](Session& s, const std::vector<int>& ids, int delta) { check(s.shift_tracks(ids, delta)); },
          nb::arg("ids"), nb::arg("delta"))
      .def(
          "fill_tracks",
          [](Session& s, const std::vector<int>& ids, int first, int last) {
            return take(s.fill_tracks(ids, range_of(first, last)));
          },
          nb::arg("ids"), nb::arg("first"), nb::arg("last"))
      .def(
          "clear_track_curve", [](Session& s, int id) { check(s.clear_track_curve(id)); }, nb::arg("id"))
      .def("undo", [](Session& s) { return s.undo_edit(); }, "Undo the last edit step; False if none.")
      .def("redo", [](Session& s) { return s.redo_edit(); }, "Redo; False if none.")
      .def(
          "transform_world",
          [](Session& s, std::array<double, 3> translate, std::array<double, 3> rotate_degrees, double scale) {
            const auto move = Session::world_transform(
                librecam::Vec3(translate[0], translate[1], translate[2]),
                librecam::Vec3(rotate_degrees[0], rotate_degrees[1], rotate_degrees[2]), scale);
            check(s.transform_world(move));
          },
          nb::arg("translate") = std::array<double, 3>{0, 0, 0},
          nb::arg("rotate_degrees") = std::array<double, 3>{0, 0, 0}, nb::arg("scale") = 1.0,
          "Move, turn (degrees) and scale the camera and all points together.")
      .def(
          "set_survey_points",
          [](Session& s, const std::string& json_text) {
            s.set_survey_points(nlohmann::json::parse(json_text));
          },
          nb::arg("json"), "A JSON list of {track_id, position: [x, y, z], sigma}; used by the next solve.")
      .def("survey_points", [](const Session& s) { return s.survey_points().dump(); })
      .def(
          "scene",
          [](const Session& s) {
            const librecam::SceneData scene = s.scene();
            std::vector<double> centres;
            std::vector<double> points;
            std::vector<int> frames;
            for (const auto& c : scene.cameras) {
              centres.insert(centres.end(), {c.centre.x(), c.centre.y(), c.centre.z()});
              frames.push_back(c.frame);
            }
            for (const librecam::Vec3& p : scene.points) {
              points.insert(points.end(), {p.x(), p.y(), p.z()});
            }
            nb::dict d;
            d["frames"] = frames;
            d["camera_centres"] = rows_to_numpy(std::move(centres));
            d["points"] = rows_to_numpy(std::move(points));
            d["point_tracks"] = scene.point_track;
            return d;
          },
          "The solved scene: frames, camera_centres (N x 3), points (M x 3) and the track of each point.")
      .def(
          "health",
          [](const Session& s) {
            nb::dict d;
            if (const auto& h = s.health()) {
              d["mode"] = librecam::to_string(h->mode);
              d["rms_px"] = h->rms_px;
              d["frames"] = h->frames;
              d["registered_frames"] = h->registered_frames;
              d["points"] = h->points;
              d["notes"] = h->notes;
              std::vector<int> ids;
              for (const auto& v : h->bad_tracks) {
                ids.push_back(v.track_id);
              }
              d["bad_tracks"] = ids;
            }
            return d;
          },
          "The last solve's health report (empty before a solve).")
      .def(
          "project_json",
          [](const Session& s) { return librecam::serialize_project(s.project()); },
          "The project as JSON.")
      .def_static("exporters", []() { return Session::exporter_ids(); }, "Exporter ids.")
      .def(
          "export",
          [](const Session& s, const std::string& exporter_id, const std::string& directory,
             const std::string& settings_json) {
            const auto written = take(s.export_to(exporter_id, std::filesystem::path(directory),
                                                  nlohmann::json::parse(settings_json)));
            std::vector<std::string> paths;
            for (const auto& p : written) {
              paths.push_back(p.string());
            }
            return paths;
          },
          nb::arg("exporter_id"), nb::arg("directory"), nb::arg("settings_json") = "{}",
          "Write the shot with an exporter (see exporters()). Returns the files written.")
      .def(
          "pipeline_settings",
          [](const Session& s) { return librecam::pipeline_settings_to_json(s.pipeline_settings()).dump(); },
          "The project's pipeline settings as JSON: save_folder, export_folder, name_template, fields, source.")
      .def(
          "set_pipeline_settings",
          [](Session& s, const std::string& settings_json) {
            check(s.set_pipeline_settings(take(librecam::pipeline_settings_from_json(nlohmann::json::parse(settings_json)))));
          },
          nb::arg("settings_json"),
          "Set the project's pipeline settings from JSON (\"{}\" removes them). A name template whose fields have no "
          "value is refused.")
      .def(
          "pipeline_export_name",
          [](const Session& s) { return take(librecam::pipeline_export_name(s.pipeline_settings())); },
          "The export name the pipeline settings give (empty with no template).")
      .def(
          "set_object_known_point",
          [](Session& s, int track, std::optional<std::array<double, 3>> position) {
            std::optional<librecam::Vec3> p;
            if (position) {
              p = librecam::Vec3((*position)[0], (*position)[1], (*position)[2]);
            }
            check(s.set_object_known_point(track, p));
          },
          nb::arg("track"), nb::arg("position").none(),
          "Set (or with None clear) a point's known position in its object's own frame (a survey, CAD or scan of a "
          "hard surface).")
      .def(
          "zoom_curve",
          [](const Session& s) {
            const librecam::ZoomCurve z = s.zoom_curve();
            return std::make_pair(z.frames, z.focal);
          },
          "The focal length per frame (frames, focal in pixels) of the last zoom solve; empty lists for a fixed lens.")
      .def(
          "objects",
          [](const Session& s) {
            nb::list out;
            for (const librecam::ObjectSolution& o : s.object_solutions()) {
              nb::dict d;
              d["name"] = o.name;
              d["rms_px"] = o.rms_px;
              d["scale_known"] = o.scale_known;
              d["refined"] = o.refined;
              d["refine_note"] = o.refine_note;
              std::vector<int> frames;
              for (const auto& m : o.motion) {
                frames.push_back(m.frame);
              }
              d["frames"] = frames;
              d["placed_by_pnp"] = o.rigid.placed_by_pnp;
              d["unplaced"] = o.rigid.unplaced;
              d["used_known_geometry"] = o.rigid.used_known_geometry;
              nb::list gates;
              for (const auto& g : o.rigid.gate_proposals) {
                nb::dict gd;
                gd["track"] = g.track;
                gd["first"] = g.first;
                gd["last"] = g.last;
                gd["worst_px"] = g.worst_px;
                gates.append(gd);
              }
              d["gate_proposals"] = gates;
              out.append(d);
            }
            return out;
          },
          "The object groups solved as rigid hard surfaces: name, rms_px, frames, what the refinement placed and "
          "proposed.")
      .def(
          "solve_deforming_group",
          [](Session& s, int group, int modes, double smoothness, const std::vector<int>& rigid_tracks) {
            librecam::DeformOptions o;
            o.modes = modes;
            o.coefficient_smoothness = smoothness;
            o.rigid_tracks = std::set<int>(rigid_tracks.begin(), rigid_tracks.end());
            return librecam::deform_solution_to_json(take(s.solve_deforming_group(group, o))).dump();
          },
          nb::arg("group"), nb::arg("modes") = 3, nb::arg("smoothness") = 2.0,
          nb::arg("rigid_tracks") = std::vector<int>{},
          "Solve object group `group` as a deforming object (face tracking): its rigid motion plus `modes` shared "
          "modes of deformation. Known points and `rigid_tracks` do not deform. Returns the result as JSON "
          "(modes, rms_px, depth_estimated, points: [{track, rest, modes}], frames: [{frame, coefficients, "
          "world_from_object}]) and keeps it with the project.")
      .def(
          "deforming_group",
          [](const Session& s, int group) -> std::optional<std::string> {
            const auto d = s.deforming_group(group);
            if (!d) {
              return std::nullopt;
            }
            return librecam::deform_solution_to_json(*d).dump();
          },
          nb::arg("group"), "The kept deformation of a group as JSON, or None.")
      .def(
          "deforming_positions",
          [](const Session& s, int group, int frame) {
            const auto d = s.deforming_group(group);
            if (!d) {
              throw std::runtime_error("group " + std::to_string(group) + " has no deformation");
            }
            nb::dict out;
            for (const auto& [track, rest] : d->rest) {
              if (const auto x = d->world_position(track, frame)) {
                out[nb::int_(track)] = std::array<double, 3>{x->x(), x->y(), x->z()};
              }
            }
            return out;
          },
          nb::arg("group"), nb::arg("frame"),
          "Every point of a deforming group in the world on `frame`: {track: [x, y, z]}.")
      .def(
          "clear_deforming_group", [](Session& s, int group) { check(s.clear_deforming_group(group)); },
          nb::arg("group"), "Remove a group's kept deformation.")
      .def(
          "rotomation_setup",
          [](const Session& s) -> std::optional<std::string> {
            const auto r = s.rotomation_setup();
            if (!r) {
              return std::nullopt;
            }
            return librecam::roto_setup_to_json(*r).dump();
          },
          "The rig, its bindings and keys as JSON ({name, joints: [{name, parent, offset, free, min, max, rest}], "
          "bindings: [{track, joint, local, solve_local}], keys: [{frame, joint, angles} | {frame, root}]}), or None.")
      .def(
          "set_rotomation_setup",
          [](Session& s, const std::optional<std::string>& setup_json) {
            if (!setup_json || setup_json->empty()) {
              check(s.set_rotomation_setup(std::nullopt));
              return;
            }
            check(s.set_rotomation_setup(take(librecam::roto_setup_from_json(nlohmann::json::parse(*setup_json)))));
          },
          nb::arg("setup_json").none(), "Set the rig (JSON as rotomation_setup() gives it); None removes it.")
      .def(
          "set_rotomation_key",
          [](Session& s, int frame, int joint, const std::optional<std::array<double, 3>>& angles_deg) {
            std::optional<librecam::Vec3> a;
            if (angles_deg) {
              a = librecam::Vec3((*angles_deg)[0], (*angles_deg)[1], (*angles_deg)[2]);
            }
            check(s.set_rotomation_key(frame, joint, a));
          },
          nb::arg("frame"), nb::arg("joint"), nb::arg("angles_deg").none(),
          "Key a joint's angles (degrees, X Y Z) on a frame; None removes the key.")
      .def(
          "solve_rig",
          [](Session& s, int first, int last, double smoothness) {
            librecam::RotoOptions o;
            o.smoothness = smoothness;
            return librecam::roto_solution_to_json(take(s.solve_rig(first, last, o))).dump();
          },
          nb::arg("first") = 0, nb::arg("last") = -1, nb::arg("smoothness") = 20.0,
          "Fit the rig to its bound trackers over the frames (last below first: every solved frame). Returns the fit "
          "as JSON (rms_px, frames: [{frame, root, angles, rms_px, unmeasured?}], tracks, notes) and keeps it.")
      .def(
          "rotomation_solution",
          [](const Session& s) -> std::optional<std::string> {
            const auto r = s.rotomation_solution();
            if (!r) {
              return std::nullopt;
            }
            return r->dump();
          },
          "The last rig fit as JSON, or None.")
      .def(
          "load_mocap", [](Session& s, const std::string& file) { check(s.load_mocap(std::filesystem::path(file))); },
          nb::arg("file"), "Load a mocap clip (.bvh, or LibreCam mocap .json). The file is only read.")
      .def(
          "mocap_clip_info",
          [](const Session& s) -> std::optional<nb::dict> {
            const librecam::MocapClip* c = s.mocap_clip();
            if (c == nullptr) {
              return std::nullopt;
            }
            nb::dict d;
            d["name"] = c->name;
            d["format"] = c->format;
            d["fps"] = c->fps;
            d["units"] = c->units;
            d["space"] = c->space;
            d["frames"] = c->frame_count();
            std::vector<std::string> names;
            std::vector<int> parents;
            for (const auto& j : c->joints) {
              names.push_back(j.name);
              parents.push_back(j.parent);
            }
            d["joints"] = names;
            d["parents"] = parents;
            const librecam::MocapSummary m = librecam::describe_mocap_clip(*c);
            d["up"] = m.up;
            d["units_scale"] = m.units_scale;
            d["units_stated"] = m.units_stated;
            d["height_m"] = m.height_m;
            d["travel_m"] = m.travel_m;
            d["seconds"] = m.seconds;
            return d;
          },
          "The loaded clip: name, format, fps, units, space, frames, joints (names), parents; or None.")
      .def(
          "bind_mocap",
          [](Session& s, const std::vector<int>& trackers, int joint) { check(s.bind_mocap(trackers, joint)); },
          nb::arg("trackers"), nb::arg("joint"), "Bind trackers to a joint of the clip (by index; -1 unbinds them).")
      .def(
          "mocap_bindings",
          [](const Session& s) {
            std::vector<std::pair<int, int>> out;
            for (const auto& b : s.mocap_bindings()) {
              out.emplace_back(b.track, b.joint);
            }
            return out;
          },
          "The bindings as (tracker, joint) pairs.")
      .def(
          "align_mocap",
          [](Session& s, const std::string& space, double offset, double rate, int search_frames, double units_scale,
             bool solve_scale, bool correct_drift) {
            librecam::MocapAlignOptions o;
            if (space != "world" && space != "camera") {
              throw std::runtime_error("space is \"world\" or \"camera\"");
            }
            o.space = space == "world" ? librecam::MocapSpace::kWorld : librecam::MocapSpace::kCamera;
            o.offset = offset;
            o.rate = rate;
            o.search_frames = search_frames;
            o.units_scale = units_scale;
            o.solve_scale = solve_scale;
            o.correct_drift = correct_drift;
            return librecam::mocap_alignment_to_json(take(s.align_mocap(o))).dump();
          },
          nb::arg("space") = "camera", nb::arg("offset") = 0.0, nb::arg("rate") = 1.0, nb::arg("search_frames") = 0,
          nb::arg("units_scale") = 1.0, nb::arg("solve_scale") = true, nb::arg("correct_drift") = false,
          "Align the clip to its bound trackers through the solved camera. `offset`: the plate frame of the clip's "
          "first frame (a guess, searched `search_frames` either way); `rate`: plate frames per clip frame. Returns the "
          "alignment as JSON and keeps it.")
      .def(
          "quick_align_mocap",
          [](Session& s, const std::string& space, double units_scale, int search_frames, bool correct_drift,
             double bind_px) {
            Session::MocapQuickOptions o;
            o.space = space;
            o.units_scale = units_scale;
            o.search_frames = search_frames;
            o.correct_drift = correct_drift;
            o.bind_px = bind_px;
            return librecam::mocap_alignment_to_json(take(s.quick_align_mocap(o))).dump();
          },
          nb::arg("space") = "auto", nb::arg("units_scale") = 0.0, nb::arg("search_frames") = 24,
          nb::arg("correct_drift") = true, nb::arg("bind_px") = 25.0,
          "Bind trackers to joints where the clip puts them, align, bind more, align again. Returns the alignment as "
          "JSON and keeps it (and the bindings found).")
      .def(
          "rig_from_clip", [](Session& s, int key_stride) { check(s.rig_from_clip(key_stride)); },
          nb::arg("key_stride") = 12, "Make the rotomation rig from the placed BVH clip, keyed every key_stride frames.")
      .def(
          "drag_rig_joint",
          [](Session& s, int frame, int joint, double x, double y) {
            check(s.drag_rig_joint(frame, joint, librecam::Vec2(x, y), false));
          },
          nb::arg("frame"), nb::arg("joint"), nb::arg("x"), nb::arg("y"),
          "Turn the joint above `joint` so that it comes under the plate pixel (x, y), keyed on the frame.")
      .def(
          "export_rig",
          [](const Session& s, const std::string& folder, const std::string& name, bool z_up, double scale) {
            return take(s.export_rig(folder, name, z_up, scale));
          },
          nb::arg("folder"), nb::arg("name"), nb::arg("z_up") = false, nb::arg("scale") = 1.0,
          "Write the posed rig as BVH and a USD skeleton. Returns the file names.")
      .def(
          "export_deforming_points",
          [](const Session& s, int group, const std::string& folder, const std::string& name, bool z_up, double scale) {
            return take(s.export_deforming_points(group, folder, name, z_up, scale));
          },
          nb::arg("group"), nb::arg("folder"), nb::arg("name"), nb::arg("z_up") = false, nb::arg("scale") = 1.0,
          "Write a deforming group's points as a USD point cache. Returns the file names.")
      .def(
          "scan_check",
          [](const Session& s, double reach_m) {
            const librecam::ScanCheck c = take(s.scan_check(reach_m));
            nb::dict d;
            d["matched"] = c.distance.size();
            d["unmatched"] = c.unmatched;
            d["median_m"] = c.median;
            d["p90_m"] = c.p90;
            return d;
          },
          nb::arg("reach_m") = 0.5, "How far the solved points are from the aligned set scan.")
      .def(
          "solve_with_scan",
          [](Session& s, double sigma_m, bool solve_focal) {
            librecam::ScanSolveOptions o;
            o.sigma = sigma_m;
            o.solve_focal = solve_focal;
            const librecam::ScanSolve r = take(s.solve_with_scan(o));
            nb::dict d;
            d["matches"] = r.matches;
            d["rms_px"] = r.rms_px;
            d["focal_px"] = r.focal_px;
            d["median_m"] = r.after.median;
            return d;
          },
          nb::arg("sigma_m") = 0.02, nb::arg("solve_focal") = true,
          "Re-solve the camera with the points near the set scan held to it (undo_world takes it back).")
      .def(
          "frame_rgb",
          [](const Session& s, int frame) {
            const auto image = take(s.frame_view(frame, false));
            const std::size_t pixels = static_cast<std::size_t>(image->width) * static_cast<std::size_t>(image->height);
            auto* data = new std::vector<std::uint8_t>(pixels * 3);
            for (std::size_t i = 0; i < pixels; ++i) {
              for (std::size_t c = 0; c < 3; ++c) {
                const float v = image->rgba[i * 4 + c];
                (*data)[i * 3 + c] = static_cast<std::uint8_t>(std::clamp(v, 0.0F, 1.0F) * 255.0F + 0.5F);
              }
            }
            nb::capsule owner(data, [](void* p) noexcept { delete static_cast<std::vector<std::uint8_t>*>(p); });
            const std::size_t shape[3] = {static_cast<std::size_t>(image->height),
                                          static_cast<std::size_t>(image->width), 3};
            return nb::cast(nb::ndarray<nb::numpy, std::uint8_t, nb::ndim<3>>(data->data(), 3, shape, owner));
          },
          nb::arg("frame"), "The plate frame as an 8-bit (height, width, 3) array, values clipped to 0..1.")
      .def(
          "set_known_focal", [](Session& s, double focal_px) { s.set_known_focal(focal_px); }, nb::arg("focal_px"),
          "Give the focal length in pixels (0: let the solve find it).")
      .def(
          "set_fps", [](Session& s, double fps) { check(s.set_fps(fps)); }, nb::arg("fps"), "The shot's frame rate.")
      .def(
          "set_squeeze",
          [](Session& s, double squeeze, const std::string& source) { s.set_squeeze(squeeze, source); },
          nb::arg("squeeze"), nb::arg("source") = "given", "The anamorphic squeeze (1: spherical).")
      .def(
          "focal_report",
          [](const Session& s) -> std::optional<nb::dict> {
            const auto r = s.focal_report();
            if (!r) {
              return std::nullopt;
            }
            nb::dict d;
            d["focal_px"] = r->focal_px;
            d["low_px"] = r->low_px;
            d["high_px"] = r->high_px;
            d["bounded_low"] = r->bounded_low;
            d["bounded_high"] = r->bounded_high;
            d["measured"] = r->measured;
            return d;
          },
          "How well the last solve measured the focal length (95 % interval), or None.")
      .def(
          "refine_mocap",
          [](Session& s, bool repair, bool lock_feet) {
            librecam::MocapRefineOptions o;
            o.repair = repair;
            o.lock_feet = lock_feet;
            const librecam::MocapRefinement r = take(s.refine_mocap(o));
            nlohmann::json contacts = nlohmann::json::array();
            for (const auto& c : r.contacts) {
              contacts.push_back({{"joint", c.joint}, {"first", c.first}, {"last", c.last}});
            }
            return nlohmann::json{{"rms_before_px", r.rms_before_px}, {"rms_px", r.rms_px},
                                  {"bridged", r.bridged},             {"spikes", r.spikes},
                                  {"swaps", r.swaps},                 {"contacts", contacts},
                                  {"notes", r.notes}}
                .dump();
          },
          nb::arg("repair") = true, nb::arg("lock_feet") = true,
          "Correct the aligned clip against its bound points, joint by joint, and keep the result. Returns a report "
          "as JSON.")
      .def("mocap_refined", &Session::mocap_refined, "Whether a refined motion is kept.")
      .def("clear_mocap_refinement", &Session::clear_mocap_refinement, "Go back to the aligned clip.")
      .def(
          "import_mocap_keypoints",
          [](Session& s, const std::string& file, std::optional<double> offset, double min_confidence) {
            Session::MocapKeypointOptions o;
            o.offset = offset;
            o.min_confidence = min_confidence;
            return take(s.import_mocap_keypoints(file, o));
          },
          nb::arg("file"), nb::arg("offset") = nb::none(), nb::arg("min_confidence") = 0.5,
          "Take 2D joints (librecam-keypoints JSON) in as points bound to the clip's joints. Returns their ids.")
      .def(
          "mocap_alignment",
          [](const Session& s) -> std::optional<std::string> {
            const auto a = s.mocap_alignment();
            if (!a) {
              return std::nullopt;
            }
            return librecam::mocap_alignment_to_json(*a).dump();
          },
          "The kept alignment as JSON, or None.")
      .def(
          "mocap_joint_position",
          [](const Session& s, int joint, int frame) -> std::optional<std::array<double, 3>> {
            const auto pose = s.mocap_pose(frame);
            if (!pose || joint < 0 || joint >= static_cast<int>(pose->positions.size())) {
              return std::nullopt;
            }
            const librecam::Vec3& x = pose->positions[static_cast<std::size_t>(joint)];
            if (!x.allFinite()) {
              return std::nullopt;
            }
            const auto* w = &x;
            return std::array<double, 3>{w->x(), w->y(), w->z()};
          },
          nb::arg("joint"), nb::arg("frame"), "Where a joint of the aligned clip is in the solved world on a frame.")
      .def(
          "export_mocap",
          [](Session& s, const std::string& folder, const std::string& name, bool z_up, double scale) {
            return take(s.export_mocap(std::filesystem::path(folder), name, z_up, scale));
          },
          nb::arg("folder"), nb::arg("name"), nb::arg("z_up") = false, nb::arg("scale") = 1.0,
          "Write the aligned clip into an export folder (BVH for a BVH clip, and the joints as JSON). Returns the "
          "file names.")
      .def("clear_mocap", &Session::clear_mocap, "Forget the mocap clip, its bindings and its alignment.")
      .def(
          "load_scan",
          [](Session& s, const std::string& file, const std::string& units, const std::string& up, double voxel_m) {
            librecam::ScanReadOptions o;
            o.units = units;
            o.up = up.empty() ? 'z' : up[0];
            check(s.load_scan(std::filesystem::path(file), o, voxel_m));
          },
          nb::arg("file"), nb::arg("units") = "m", nb::arg("up") = "z", nb::arg("voxel_m") = 0.02,
          "Load a set scan (PLY, XYZ, PTS, TXT), thinned to one point per voxel. Read-only.")
      .def("clear_scan", &Session::clear_scan, "Forget the set scan.")
      .def(
          "align_to_scan",
          [](Session& s, const std::vector<std::pair<int, std::array<double, 3>>>& pairs, bool refine) {
            std::vector<std::pair<int, librecam::Vec3>> in;
            for (const auto& [id, p] : pairs) {
              in.emplace_back(id, librecam::Vec3(p[0], p[1], p[2]));
            }
            auto r = s.align_to_scan(in, refine);
            if (!r.ok()) {
              throw std::runtime_error(r.error().message);
            }
            nb::dict d;
            d["scale"] = r.value().scan_from_world.scale;
            d["rms_m"] = r.value().rms_m;
            d["matches"] = r.value().matches;
            d["iterations"] = r.value().iterations;
            d["pair_residuals"] = r.value().pair_residuals;
            return d;
          },
          nb::arg("pairs"), nb::arg("refine") = true,
          "Align the solved world to the scan: pairs of (tracker id, (x, y, z) in the scan, metres), three or more, "
          "or none to refine an earlier alignment. Undoable with the world undo.")
      .def("planar_groups", &Session::planar_groups, "The object groups marked planar (flat surfaces solved in 2D).")
      .def(
          "set_group_planar", [](Session& s, int group, bool planar) { check(s.set_group_planar(group, planar)); },
          nb::arg("group"), nb::arg("planar"), "Mark an object group as one flat surface (or not).")
      .def(
          "roto_masks",
          [](const Session& s) {
            const std::vector<librecam::RotoShape> masks = s.roto_masks();
            return librecam::roto_to_json(masks).dump();
          },
          "The roto masks as JSON: [{id, name, enabled, inverted, grow_px, life?, points: [{keys: [[frame, [x, y], "
          "[in_x, in_y], [out_x, out_y]], ...]}]}]. Handles are offsets from their point.")
      .def(
          "add_roto_mask",
          [](Session& s, const std::vector<std::pair<double, double>>& points, int frame, const std::string& name) {
            std::vector<librecam::RotoVertex> vertices;
            for (const auto& [x, y] : points) {
              vertices.push_back(librecam::RotoVertex{librecam::Vec2(x, y)});
            }
            return take(s.add_roto_mask(vertices, frame, name));
          },
          nb::arg("points"), nb::arg("frame"), nb::arg("name") = "",
          "A new roto mask with corner points at (x, y) plate pixels, keyed on `frame`; returns its id.")
      .def(
          "update_roto_mask",
          [](Session& s, const std::string& mask_json) {
            const auto read = librecam::roto_from_json(nlohmann::json::array({nlohmann::json::parse(mask_json)}));
            if (!read.ok()) {
              throw std::runtime_error(read.error().message);
            }
            check(s.update_roto_mask(read.value().front()));
          },
          nb::arg("mask_json"), "Replace a mask (one object as roto_masks() lists them, matched by id).")
      .def(
          "remove_roto_mask", [](Session& s, int id) { check(s.remove_roto_mask(id)); }, nb::arg("id"),
          "Delete a roto mask.")
      .def(
          "track_roto_mask",
          [](Session& s, int id, int from_frame, int to_frame) {
            const librecam::track::RotoTrackRun r = take(s.track_roto_mask(id, from_frame, to_frame));
            nb::dict d;
            d["frames_tracked"] = r.frames_tracked;
            d["last_frame"] = r.last_frame;
            d["stop_reason"] = r.stop_reason;
            return d;
          },
          nb::arg("id"), nb::arg("from_frame"), nb::arg("to_frame"),
          "Track a mask to the object under it, keying every point on each frame reached.")
      .def(
          "roto_covers", [](const Session& s, int frame, double x, double y) {
            return s.roto_covers_point(frame, librecam::Vec2(x, y));
          },
          nb::arg("frame"), nb::arg("x"), nb::arg("y"), "Whether a switched-on mask covers (x, y) on `frame`.")
      .def(
          "apply_roto_masks", [](Session& s) { return take(s.apply_roto_masks()); },
          "Switch off the frames of every point that a mask covers; returns how many frames.")
      .def(
          "planes",
          [](const Session& s) {
            nb::list out;
            for (const Session::PlanarSolution& p : s.planar_solutions()) {
              nb::dict d;
              d["group"] = p.group;
              d["name"] = p.name;
              d["reference_frame"] = p.report.reference_frame;
              d["rms_px"] = p.report.rms_px;
              std::vector<int> frames;
              for (const auto& f : p.report.frames) {
                frames.push_back(f.frame);
              }
              d["frames"] = frames;
              d["unplaced"] = p.report.unplaced;
              d["outliers"] = p.report.outliers.size();
              nb::list gates;
              for (const auto& g : p.report.gate_proposals) {
                nb::dict gd;
                gd["track"] = g.track;
                gd["first"] = g.first;
                gd["last"] = g.last;
                gd["worst_px"] = g.worst_px;
                gates.append(gd);
              }
              d["gate_proposals"] = gates;
              out.append(d);
            }
            return out;
          },
          "The planar groups solved from their trackers: frames placed, rms_px, outliers, gate proposals.")
      .def(
          "export_corner_pin",
          [](const Session& s, int group, const std::string& directory, const std::string& settings_json) {
            return take(s.export_corner_pin(group, std::filesystem::path(directory),
                                            nlohmann::json::parse(settings_json)))
                .string();
          },
          nb::arg("group"), nb::arg("directory"), nb::arg("settings_json") = "{}",
          "Write a planar group's corner pin as a Nuke CornerPin2D script; returns its path.");
}
