#include "librecam/export/lens_export.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <system_error>
#include <thread>

#include "librecam/lens_profile.hpp"
#include "librecam/output_guard.hpp"
#include "librecam/stmap.hpp"

namespace librecam {

namespace {

namespace fs = std::filesystem;

struct Settings {
  bool undistort = true;
  bool redistort = true;
  OverscanSpec overscan;  ///< resolved against the plate size in run()
  bool has_range = false;
  int first = 0;
  int last = 0;
};

Result<Settings> parse_settings(const nlohmann::json& s) {
  Settings out;
  if (!s.is_object() && !s.is_null()) {
    return Error{"The export settings must be an object."};
  }
  if (!s.is_object()) {
    return out;
  }
  if (s.contains("kind")) {
    const std::string kind = s["kind"].is_string() ? s["kind"].get<std::string>() : "";
    if (kind != "undistort" && kind != "redistort" && kind != "both") {
      return Error{R"(The kind must be "undistort", "redistort" or "both".)"};
    }
    out.undistort = kind != "redistort";
    out.redistort = kind != "undistort";
  }
  if (s.contains("overscan")) {
    const nlohmann::json& o = s["overscan"];
    if (o.is_number_integer()) {
      if (o.get<int>() < 0) {
        return Error{"The overscan must be a whole number of pixels, 0 or more."};
      }
      out.overscan = OverscanSpec{.mode = OverscanMode::kPixels, .amount = static_cast<double>(o.get<int>())};
    } else if (o.is_object()) {
      const std::string mode = o.value("mode", std::string("pixels"));
      if (mode == "pixels" || mode == "percent") {
        if (!o.contains("amount") || !o["amount"].is_number()) {
          return Error{"The overscan needs an amount (pixels or percent)."};
        }
        out.overscan.mode = mode == "pixels" ? OverscanMode::kPixels : OverscanMode::kPercent;
        out.overscan.amount = o["amount"].get<double>();
      } else if (mode == "size") {
        if (!o.contains("width") || !o.contains("height") || !o["width"].is_number_integer() ||
            !o["height"].is_number_integer()) {
          return Error{"The overscan size needs a whole width and height."};
        }
        out.overscan.mode = OverscanMode::kSize;
        out.overscan.width = o["width"].get<int>();
        out.overscan.height = o["height"].get<int>();
      } else {
        return Error{R"(The overscan mode must be "pixels", "percent" or "size".)"};
      }
    } else {
      return Error{"The overscan must be a whole number of pixels, 0 or more."};
    }
  }
  if (s.contains("frames")) {
    const nlohmann::json& f = s["frames"];
    if (!f.is_array() || f.size() != 2 || !f[0].is_number_integer() || !f[1].is_number_integer() ||
        f[0].get<int>() > f[1].get<int>()) {
      return Error{"The frame range must be [first, last], two whole numbers in order."};
    }
    out.has_range = true;
    out.first = f[0].get<int>();
    out.last = f[1].get<int>();
  }
  return out;
}

struct FrameLens {
  int frame = 0;
  std::vector<double> params;
  Intrinsics k;
};

std::string frame_name(const std::string& stem, int frame) {
  std::array<char, 16> digits{};
  std::snprintf(digits.data(), digits.size(), "%04d", frame);
  return stem + "." + digits.data() + ".exr";
}

/// The map as EXR bytes. The image library writes files, so go through a private temporary one.
Result<std::string> stmap_bytes(const StmapRequest& request) {
  static std::atomic<unsigned> counter{0};
  const fs::path path =
      fs::temp_directory_path() /
      ("librecam_stmap_" + std::to_string(counter.fetch_add(1)) + "_" +
       std::to_string(std::hash<std::thread::id>{}(std::this_thread::get_id())) + ".exr");
  const Status written = write_stmap(request, path.string());
  std::string bytes;
  if (written.ok()) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream buffer;
    buffer << in.rdbuf();
    bytes = buffer.str();
  }
  // The temporary map is ours (written just now, tagged): removed through the guard, which only ever removes
  // a file it can show LibreCam made.
  (void)remove_own_file(path, OutputKind::kImage);
  if (!written.ok()) {
    return Error{written.error().message};
  }
  if (bytes.empty()) {
    return Error{"The STMap could not be read back from its temporary file."};
  }
  return bytes;
}

}  // namespace

Result<ExportResult> LensExporter::run(const ExportInput& input,
                                       const nlohmann::json& settings) const {
  auto s = parse_settings(settings);
  if (!s.ok()) {
    return Error{s.error().message};
  }
  if (!input.lens) {
    return Error{"There is no lens model to export: the camera is an ideal pinhole."};
  }
  const Project& project = *input.project;
  const auto n = static_cast<std::size_t>(input.lens->parameter_count());
  if (input.lens_params.size() != n) {
    return Error{"The lens parameters do not match the lens model."};
  }
  if (!input.lens_estimated.empty() && input.lens_estimated.size() != n) {
    return Error{"The estimated flags do not match the lens model."};
  }
  for (const auto& [frame, params] : input.lens_params_by_frame) {
    if (params.size() != n) {
      return Error{"The lens parameters of frame " + std::to_string(frame) +
                   " do not match the lens model."};
    }
  }
  const bool animated = !input.lens_params_by_frame.empty() || !input.zoom.frames.empty();

  std::vector<FrameLens> frames;
  const Intrinsics base{.fx = project.camera.fx,
                        .fy = project.camera.fy,
                        .cx = project.camera.cx,
                        .cy = project.camera.cy};
  if (animated) {
    std::set<int> solved;
    for (const FramePose& p : project.poses) {
      solved.insert(p.frame);
    }
    if (solved.empty()) {
      return Error{"The project has no solved frames to make per-frame maps for."};
    }
    for (const int f : solved) {
      if (s.value().has_range && (f < s.value().first || f > s.value().last)) {
        continue;
      }
      FrameLens fl;
      fl.frame = f;
      const auto own = input.lens_params_by_frame.find(f);
      fl.params = own != input.lens_params_by_frame.end() ? own->second : input.lens_params;
      fl.k = base;
      if (!input.zoom.frames.empty()) {
        const double focal = input.zoom.at(f);
        fl.k.fy = focal * (base.fx > 0.0 ? base.fy / base.fx : 1.0);
        fl.k.fx = focal;
      }
      frames.push_back(std::move(fl));
    }
    if (frames.empty()) {
      return Error{"No solved frame lies in the chosen frame range."};
    }
  } else {
    frames.push_back(FrameLens{.frame = project.poses.empty() ? 0 : project.poses.front().frame,
                               .params = input.lens_params,
                               .k = base});
  }

  // Overscan is the undistort map's: the straight image grows. The redistort map stays the plate's size and
  // reads that overscanned image, so a render made at the overscanned size goes back onto the plate.
  const auto margins = resolve_overscan(s.value().overscan, project.camera.image_width, project.camera.image_height);
  if (!margins.ok()) {
    return margins.error();
  }
  const Overscan& o = margins.value();
  ExportResult result;
  if (s.value().undistort) {
    // The straight image must hold every pixel of the plate, or what the undistort drops cannot come back in the
    // redistort. Said out loud when the overscan asked for is less than the lens needs on any frame.
    Overscan need;
    bool measured = true;
    for (const FrameLens& fl : frames) {
      const auto n_fl = overscan_for_plate(*input.lens, fl.params, fl.k, project.camera.image_width,
                                           project.camera.image_height);
      if (!n_fl.ok()) {
        measured = false;
        break;
      }
      need = Overscan(std::max(need.left, n_fl.value().left), std::max(need.top, n_fl.value().top),
                      std::max(need.right, n_fl.value().right), std::max(need.bottom, n_fl.value().bottom));
    }
    if (!measured) {
      result.report.warnings.push_back(
          "The plate's edge could not all be taken through the lens, so whether the overscan keeps every plate pixel "
          "is not known.");
    } else if (o.left < need.left || o.top < need.top || o.right < need.right || o.bottom < need.bottom) {
      result.report.warnings.push_back(
          "The overscan (left " + std::to_string(o.left) + ", top " + std::to_string(o.top) + ", right " +
          std::to_string(o.right) + ", bottom " + std::to_string(o.bottom) +
          ") is less than the lens needs to keep every plate pixel (left " + std::to_string(need.left) + ", top " +
          std::to_string(need.top) + ", right " + std::to_string(need.right) + ", bottom " +
          std::to_string(need.bottom) + "): the undistorted plate loses its edges, and a redistort cannot bring them "
          "back.");
    }
  }
  const auto add_map = [&](StmapKind kind, const std::string& stem) -> Status {
    for (const FrameLens& fl : frames) {
      StmapRequest rq;
      rq.model = input.lens.get();
      rq.params = fl.params;
      rq.estimated = input.lens_estimated;
      rq.kind = kind;
      rq.width = project.camera.image_width;
      rq.height = project.camera.image_height;
      rq.source_intrinsics = fl.k;
      rq.source_width = project.camera.image_width;
      rq.source_height = project.camera.image_height;
      if (kind == StmapKind::kUndistort) {
        rq.overscan = o;
        rq.output_intrinsics = fl.k;
        rq.output_width = project.camera.image_width;
        rq.output_height = project.camera.image_height;
      } else {
        rq.output_intrinsics = overscanned(fl.k, o);
        rq.output_width = project.camera.image_width + o.left + o.right;
        rq.output_height = project.camera.image_height + o.top + o.bottom;
      }
      auto bytes = stmap_bytes(rq);
      if (!bytes.ok()) {
        return Error{bytes.error().message};
      }
      result.files.push_back(
          ExportFile{.name = animated ? frame_name(stem, fl.frame) : stem + ".exr",
                     .bytes = std::move(bytes.value())});
    }
    return ok_status();
  };
  if (s.value().undistort) {
    if (const Status st = add_map(StmapKind::kUndistort, export_file_name(input, "stmap_undistort", "_undistort")); !st.ok()) {
      return Error{st.error().message};
    }
  }
  if (s.value().redistort) {
    if (const Status st = add_map(StmapKind::kRedistort, export_file_name(input, "stmap_redistort", "_redistort")); !st.ok()) {
      return Error{st.error().message};
    }
  }

  // Parameters for the OFX plugin.
  nlohmann::json frame_list = nlohmann::json::array();
  for (const FrameLens& fl : frames) {
    nlohmann::json params = nlohmann::json::object();
    for (std::size_t i = 0; i < n; ++i) {
      params[std::string(input.lens->parameter_meta(static_cast<int>(i)).name)] = fl.params[i];
    }
    frame_list.push_back({{"frame", fl.frame},
                          {"fx", fl.k.fx},
                          {"fy", fl.k.fy},
                          {"cx", fl.k.cx},
                          {"cy", fl.k.cy},
                          {"parameters", params}});
  }
  nlohmann::json estimated = nlohmann::json::object();
  for (std::size_t i = 0; i < n; ++i) {
    estimated[std::string(input.lens->parameter_meta(static_cast<int>(i)).name)] =
        input.lens_estimated.empty() || input.lens_estimated[i];
  }
  const nlohmann::json ofx = {
      {"format", "librecam.ofx_params"},
      {"version", 1},
      {"lens_model", {{"id", std::string(input.lens->id())}, {"version", input.lens->version()}}},
      {"width", project.camera.image_width},
      {"height", project.camera.image_height},
      {"animated", animated},
      {"frames", frame_list},
      {"estimated", estimated}};
  result.files.push_back(ExportFile{.name = export_file_name(input, "lens.ofx.json", "_lens.ofx.json"), .bytes = ofx.dump(2) + "\n"});

  // The lens profile, with the per-frame values for an animated lens.
  LensProfile profile = make_lens_profile(input.lens, input.lens_provenance);
  profile.parameters = frames.front().params;
  if (animated) {
    nlohmann::json frame_ids = nlohmann::json::array();
    nlohmann::json values = nlohmann::json::array();
    for (const FrameLens& fl : frames) {
      frame_ids.push_back(fl.frame);
      values.push_back(fl.params);
    }
    profile.extra["animated"] = {{"frames", frame_ids}, {"parameters", values}};
  }
  result.files.push_back(
      ExportFile{.name = export_file_name(input, "lens_profile.json", "_lens_profile.json"), .bytes = serialize_lens_profile(profile) + "\n", .sidecar = true});

  if (animated) {
    result.report.warnings.push_back(
        "The lens changes over the shot: " + std::to_string(frames.size()) +
        " per-frame map(s) per kind were written.");
  }
  return result;
}

Status register_lens_exporter(ExporterRegistry& registry) {
  return registry.add(std::make_unique<LensExporter>());
}

}  // namespace librecam
