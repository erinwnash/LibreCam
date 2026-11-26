#include "librecam/export/setup_sheet.hpp"

#include <algorithm>
#include <cstdio>
#include <string_view>

#include "librecam/output_guard.hpp"
#include "librecam/version.hpp"

namespace librecam {

namespace detail {
const std::map<std::string, std::string>& setup_templates();  // generated from setup_templates/*.md
}  // namespace detail

namespace {

/// A number with at most `decimals` places, trailing zeros dropped.
std::string num(double v, int decimals) {
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.*f", decimals, v);
  std::string s = buf;
  if (s.find('.') != std::string::npos) {
    while (s.back() == '0') {
      s.pop_back();
    }
    if (s.back() == '.') {
      s.pop_back();
    }
  }
  return s == "-0" ? "0" : s;
}

std::string camera_extension(const std::string& exporter_id) {
  if (exporter_id == "usd") {
    return ".usda";
  }
  if (exporter_id == "alembic") {
    return ".abc";
  }
  if (exporter_id == "maya") {
    return ".mel";
  }
  if (exporter_id == "nuke" || exporter_id == "nuke15") {
    return ".nk";
  }
  return ".py";  // houdini, blender
}

std::string first_with(const std::vector<std::string>& files, const std::string& extension) {
  for (const std::string& f : files) {
    if (f.size() > extension.size() && f.ends_with(extension)) {
      return f;
    }
  }
  return {};
}

const std::string& part(const std::string& name) {
  static const std::string kNone;
  const auto& all = detail::setup_templates();
  const auto it = all.find(name);
  return it == all.end() ? kNone : it->second;
}

}  // namespace

bool has_setup_sheet(const std::string& exporter_id) {
  return exporter_id == "usd" || exporter_id == "alembic" || exporter_id == "maya" || exporter_id == "houdini" ||
         exporter_id == "blender" || exporter_id == "nuke" || exporter_id == "nuke15";
}

std::string fill_template(std::string text, const std::map<std::string, std::string>& values,
                          const std::map<std::string, bool>& flags) {
  for (const auto& [flag, on] : flags) {
    const std::string keep_open = "{{#" + flag + "}}";
    const std::string drop_open = "{{^" + flag + "}}";
    const std::string close = "{{/" + flag + "}}";
    for (;;) {
      const std::size_t a = text.find(keep_open);
      const std::size_t b = text.find(drop_open);
      const std::size_t open = std::min(a, b);
      if (open == std::string::npos) {
        break;
      }
      const bool wanted = open == a ? on : !on;
      const std::size_t body = open + keep_open.size();
      const std::size_t end = text.find(close, body);
      if (end == std::string::npos) {
        text.erase(open, keep_open.size());  // an unclosed block: keep its text, lose the marker
        continue;
      }
      const std::string inner = wanted ? text.substr(body, end - body) : std::string();
      text.replace(open, end + close.size() - open, inner);
    }
  }
  for (const auto& [key, value] : values) {
    const std::string marker = "{{" + key + "}}";
    for (std::size_t at = text.find(marker); at != std::string::npos; at = text.find(marker, at + value.size())) {
      text.replace(at, marker.size(), value);
    }
  }
  return text;
}

ExportFile setup_sheet(const ExportInput& input, const std::string& exporter_id, const nlohmann::json& settings,
                       const std::vector<std::string>& files) {
  const Project& p = *input.project;
  const CameraDef& c = p.camera;
  const int w = c.image_width;
  const int h = c.image_height;
  const bool lens = input.lens != nullptr;
  const Overscan o = lens ? input.overscan : Overscan{};
  const int ow = w + o.left + o.right;
  const int oh = h + o.top + o.bottom;
  const double fbw = input.filmback.width_mm();
  const double fbh = input.filmback.height_mm();

  int first = 0;
  int last = 0;
  if (!p.poses.empty()) {
    first = p.poses.front().frame;
    last = p.poses.front().frame;
    for (const FramePose& pose : p.poses) {
      first = std::min(first, pose.frame);
      last = std::max(last, pose.frame);
    }
  }
  if (settings.is_object() && settings.contains("frames") && settings["frames"].is_array() &&
      settings["frames"].size() == 2 && settings["frames"][0].is_number_integer() &&
      settings["frames"][1].is_number_integer()) {
    first = std::max(first, settings["frames"][0].get<int>());
    last = std::min(last, settings["frames"][1].get<int>());
  }
  const std::string fps = settings.is_object() && settings.contains("fps") && settings["fps"].is_number()
                              ? num(settings["fps"].get<double>(), 3)
                              : std::string("the plate's");

  const auto in_folder = [&](const std::string& name) {
    return input.directory.empty() || name.empty() ? name : input.directory + "/" + name;
  };
  const std::string ext = camera_extension(exporter_id);
  const std::string camera_file = first_with(files, ext);
  const std::string overscan_file = first_with(input.overscan_camera_files, ext);
  std::string check_file;
  for (const std::string& f : files) {
    if (f.ends_with("_check.json") || (f.starts_with("check_") && f.ends_with(".json"))) {
      check_file = export_relative_path(f, true);  // in the .data folder
    }
  }
  const bool animated = !input.lens_params_by_frame.empty() || !input.zoom.frames.empty();
  const std::string map_ext = animated ? ".####.exr" : ".exr";

  std::string lens_line = "none (pinhole)";
  if (lens) {
    lens_line = std::string(input.lens->id()) + ", " +
                (input.lens_provenance == Provenance::kMeasured ? "measured" : "estimated by the solve");
  }

  const std::map<std::string, std::string> values = {
      {"title", input.file_stem.empty() ? std::string("LibreCam export") : input.file_stem},
      {"target", exporter_id == "nuke15" ? std::string("nuke") : exporter_id == "nuke" ? "nuke (legacy)" : exporter_id},
      {"version", std::string(version())},
      {"W", std::to_string(w)},
      {"H", std::to_string(h)},
      {"W1", std::to_string(w - 1)},
      {"H1", std::to_string(h - 1)},
      {"l", std::to_string(o.left)},
      {"t", std::to_string(o.top)},
      {"r", std::to_string(o.right)},
      {"b", std::to_string(o.bottom)},
      {"OW", std::to_string(ow)},
      {"OH", std::to_string(oh)},
      {"dw_x0", std::to_string(-o.left)},
      {"dw_y0", std::to_string(-o.top)},
      {"dw_x1", std::to_string(w - 1 + o.right)},
      {"dw_y1", std::to_string(h - 1 + o.bottom)},
      // USD NDC: 0 to 1 over the display window, y up from the bottom edge.
      {"ndc", num(-static_cast<double>(o.left) / w, 6) + " " + num(-static_cast<double>(o.bottom) / h, 6) + " " +
                  num(1.0 + static_cast<double>(o.right) / w, 6) + " " + num(1.0 + static_cast<double>(o.top) / h, 6)},
      // Nuke boxes are x, y, right, top with y up from the bottom edge.
      {"nuke_box", std::to_string(-o.left) + " " + std::to_string(-o.bottom) + " " + std::to_string(w + o.right) + " " +
                       std::to_string(h + o.top)},
      {"mantra_x", std::to_string(std::max(o.left, o.right))},
      {"mantra_y", std::to_string(std::max(o.top, o.bottom))},
      {"focal", num(w > 0 ? c.fx * fbw / w : 0.0, 4)},
      {"fbw", num(fbw, 4)},
      {"fbh", num(fbh, 4)},
      {"ofbw", num(w > 0 ? fbw * ow / w : 0.0, 4)},
      {"ofbh", num(h > 0 ? fbh * oh / h : 0.0, 4)},
      {"fb_state", to_string(input.filmback.state())},
      {"first", std::to_string(first)},
      {"last", std::to_string(last)},
      {"fps", fps},
      {"lens", lens_line},
      {"camera_file", camera_file},
      {"camera_path", in_folder(camera_file)},
      {"overscan_file", overscan_file},
      {"overscan_path", in_folder(overscan_file)},
      {"undistort", export_file_name(input, "stmap_undistort", "_undistort") + map_ext},
      {"redistort", export_file_name(input, "stmap_redistort", "_redistort") + map_ext},
      {"check_file", check_file},
      {"check_path", in_folder(check_file)},
      {"nuke_kind", exporter_id == "nuke15" ? "Nuke 15 and later, the new 3D system" : "the classic 3D system"},
  };
  const std::map<std::string, bool> flags = {
      {"lens", lens}, {"overscan", !overscan_file.empty()}, {"check", !check_file.empty()}};

  const std::string target = exporter_id == "nuke15" ? std::string("nuke") : exporter_id;
  std::string text = fill_template(part("_values") + "\n" + part(target) + "\n" + part("_comp"), values, flags);
  // Blank lines left by dropped blocks: never more than one in a row; no carriage returns.
  std::string tidy;
  tidy.reserve(text.size());
  int newlines = 0;
  for (const char ch : text) {
    if (ch == '\r') {
      continue;
    }
    newlines = ch == '\n' ? newlines + 1 : 0;
    if (newlines <= 2) {
      tidy += ch;
    }
  }
  return ExportFile{.name = export_file_name(input, "setup_" + exporter_id + ".md", "_" + exporter_id + "_setup.md"),
                    .bytes = std::move(tidy)};
}

}  // namespace librecam
