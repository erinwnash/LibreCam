#include "librecam/track_export.hpp"

#include <algorithm>
#include <fstream>

#include "librecam/output_guard.hpp"
#include <locale>
#include <map>
#include <set>
#include <sstream>

namespace librecam {

namespace {

using nlohmann::json;

struct Row {
  int track = 0;
  std::string name;
  int frame = 0;
  double x = 0.0;
  double y = 0.0;
  std::string state;
  std::optional<double> quality;
};

struct TrackRows {
  int id = 0;
  std::string name;
  std::vector<Row> rows;
};

Error fail(const std::string& message) {
  return Error{message};
}

std::string number(double v) {
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out.setf(std::ios::fixed);
  out.precision(6);
  out << v;
  return out.str();
}

std::string csv_field(const std::string& text, char separator) {
  if (text.find_first_of(std::string("\"\n\r") + separator) == std::string::npos) {
    return text;
  }
  std::string quoted = "\"";
  for (const char c : text) {
    quoted += c == '"' ? "\"\"" : std::string(1, c);
  }
  return quoted + "\"";
}

Vec2 convert(const Vec2& p, ExportCoordinates c, int height) {
  switch (c) {
    case ExportCoordinates::kInternal:
      return p;
    case ExportCoordinates::kTopLeftCorner:
      return {p.x() + 0.5, p.y() + 0.5};
    case ExportCoordinates::kBottomLeftCorner:
      return {p.x() + 0.5, static_cast<double>(height) - (p.y() + 0.5)};
  }
  return p;
}

std::string convention_text(ExportCoordinates c) {
  switch (c) {
    case ExportCoordinates::kInternal:
      return "origin top-left, centre of the top-left pixel is (0, 0)";
    case ExportCoordinates::kTopLeftCorner:
      return "origin top-left corner of the image, y down";
    case ExportCoordinates::kBottomLeftCorner:
      return "origin bottom-left corner of the image, y up";
  }
  return {};
}

Status check_ids(const std::vector<int>& ids, const std::set<int>& known, const char* what) {
  for (const int id : ids) {
    if (!known.contains(id)) {
      return fail(std::string("cannot export ") + what + " " + std::to_string(id) +
                  ": the project has no such tracker");
    }
  }
  return ok_status();
}

// The selected tracks' rows, in id order.
Result<std::vector<TrackRows>> collect(const Project& project, const ExportOptions& options) {
  std::set<int> wanted(options.ids.begin(), options.ids.end());
  std::set<int> known;
  std::vector<TrackRows> out;
  const auto in_range = [&](int frame) {
    return !options.frames || (frame >= options.frames->first && frame <= options.frames->last);
  };
  const auto selected = [&](int id) { return wanted.empty() || wanted.contains(id); };
  if (!project.trackers.empty()) {
    std::vector<const Tracker*> ordered;
    for (const Tracker& t : project.trackers) {
      known.insert(t.id);
      ordered.push_back(&t);
    }
    std::sort(ordered.begin(), ordered.end(),
              [](const Tracker* a, const Tracker* b) { return a->id < b->id; });
    for (const Tracker* t : ordered) {
      if (!selected(t->id)) {
        continue;
      }
      TrackRows track{.id = t->id,
                      .name = t->name.empty() ? "track" + std::to_string(t->id) : t->name};
      for (const auto& [frame, sample] : t->samples()) {
        const bool invalid = sample.state == TrackerState::kInvalid;
        if (!in_range(frame) || (invalid && !options.include_invalid) ||
            (!t->is_enabled(frame) && !options.include_disabled)) {
          continue;
        }
        Row row{.track = t->id,
                .name = track.name,
                .frame = frame,
                .x = sample.position.x(),
                .y = sample.position.y(),
                .state = to_string(sample.state)};
        if (const auto q = t->quality.find(frame); q != t->quality.end()) {
          row.quality = q->second;
        }
        track.rows.push_back(std::move(row));
      }
      out.push_back(std::move(track));
    }
  } else {
    std::vector<const Track*> ordered;
    for (const Track& t : project.tracks) {
      known.insert(t.id);
      ordered.push_back(&t);
    }
    std::sort(ordered.begin(), ordered.end(),
              [](const Track* a, const Track* b) { return a->id < b->id; });
    for (const Track* t : ordered) {
      if (!selected(t->id)) {
        continue;
      }
      TrackRows track{.id = t->id, .name = "track" + std::to_string(t->id)};
      for (const Observation& o : t->observations) {
        if (in_range(o.frame)) {
          track.rows.push_back(Row{.track = t->id,
                                   .name = track.name,
                                   .frame = o.frame,
                                   .x = o.uv.x(),
                                   .y = o.uv.y(),
                                   .state = "tracked"});
        }
      }
      out.push_back(std::move(track));
    }
  }
  if (const Status s = check_ids(options.ids, known, "tracker"); !s.ok()) {
    return s.error();
  }
  for (TrackRows& track : out) {
    std::sort(track.rows.begin(), track.rows.end(),
              [](const Row& a, const Row& b) { return a.frame < b.frame; });
    for (Row& row : track.rows) {
      const Vec2 p = convert({row.x, row.y}, options.coordinates, project.camera.image_height);
      row.x = p.x();
      row.y = p.y();
    }
  }
  return out;
}

std::string header(const Project& project, const ExportOptions& options, const char* what,
                   std::size_t count) {
  std::ostringstream out;
  out << "# librecam " << what << " export\n"
      << "# coordinates: " << convention_text(options.coordinates) << "\n"
      << "# image: " << project.camera.image_width << " x " << project.camera.image_height << "\n"
      << "# count: " << count << "\n";
  return out.str();
}

std::string delimited(const std::vector<TrackRows>& tracks, const Project& project,
                      const ExportOptions& options, char separator) {
  std::ostringstream out;
  out << header(project, options, "track", tracks.size());
  const std::string s(1, separator);
  out << "track" << s << "name" << s << "frame" << s << "x" << s << "y" << s << "state" << s
      << "quality\n";
  for (const TrackRows& track : tracks) {
    for (const Row& r : track.rows) {
      out << r.track << s << csv_field(r.name, separator) << s << r.frame << s << number(r.x) << s
          << number(r.y) << s << r.state << s << (r.quality ? number(*r.quality) : "") << "\n";
    }
  }
  return out.str();
}

std::string wide(const std::vector<TrackRows>& tracks, const Project& project,
                 const ExportOptions& options) {
  std::set<int> frames;
  std::vector<std::map<int, const Row*>> by_frame(tracks.size());
  for (std::size_t i = 0; i < tracks.size(); ++i) {
    for (const Row& r : tracks[i].rows) {
      frames.insert(r.frame);
      by_frame[i][r.frame] = &r;
    }
  }
  std::ostringstream out;
  out << header(project, options, "track", tracks.size()) << "frame";
  for (const TrackRows& t : tracks) {
    out << "," << t.id << "_x," << t.id << "_y";
  }
  out << "\n";
  for (const int frame : frames) {
    out << frame;
    for (const auto& rows : by_frame) {
      const auto it = rows.find(frame);
      out << "," << (it != rows.end() ? number(it->second->x) : "") << ","
          << (it != rows.end() ? number(it->second->y) : "");
    }
    out << "\n";
  }
  return out.str();
}

std::string ascii_block(const TrackRows& track) {
  std::ostringstream out;
  for (const Row& r : track.rows) {
    out << r.frame << " " << number(r.x) << " " << number(r.y) << "\n";
  }
  return out.str();
}

std::string safe_name(const std::string& text) {
  std::string out;
  for (const char c : text) {
    const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                    c == '_' || c == '-';
    out += ok ? c : '_';
  }
  return out.empty() ? "track" : out;
}

}  // namespace

const char* to_string(ExportCoordinates c) {
  switch (c) {
    case ExportCoordinates::kInternal:
      return "internal";
    case ExportCoordinates::kTopLeftCorner:
      return "top_left_corner";
    case ExportCoordinates::kBottomLeftCorner:
      return "bottom_left_corner";
  }
  return "internal";
}

const char* to_string(TrackFormat f) {
  switch (f) {
    case TrackFormat::kCsv:
      return "csv";
    case TrackFormat::kCsvWide:
      return "csv_wide";
    case TrackFormat::kTsv:
      return "tsv";
    case TrackFormat::kJson:
      return "json";
    case TrackFormat::kAscii:
      return "ascii";
    case TrackFormat::kCompositor:
      return "compositor";
  }
  return "csv";
}

const char* to_string(PointFormat f) {
  switch (f) {
    case PointFormat::kCsv:
      return "csv";
    case PointFormat::kJson:
      return "json";
    case PointFormat::kPly:
      return "ply";
    case PointFormat::kXyz:
      return "xyz";
    case PointFormat::kObj:
      return "obj";
  }
  return "csv";
}

std::string extension_of(TrackFormat f) {
  switch (f) {
    case TrackFormat::kCsv:
    case TrackFormat::kCsvWide:
      return ".csv";
    case TrackFormat::kTsv:
      return ".tsv";
    case TrackFormat::kJson:
      return ".json";
    case TrackFormat::kAscii:
    case TrackFormat::kCompositor:
      return ".txt";
  }
  return ".txt";
}

std::string extension_of(PointFormat f) {
  return std::string(".") + to_string(f);
}

Result<std::vector<ExportedFile>> export_tracks(const Project& project, TrackFormat format,
                                                const ExportOptions& options) {
  auto collected = collect(project, options);
  if (!collected.ok()) {
    return collected.error();
  }
  const std::vector<TrackRows>& tracks = collected.value();
  std::vector<ExportedFile> files;
  const std::string ext = extension_of(format);
  switch (format) {
    case TrackFormat::kCsv:
      files.push_back({"tracks" + ext, delimited(tracks, project, options, ',')});
      break;
    case TrackFormat::kTsv:
      files.push_back({"tracks" + ext, delimited(tracks, project, options, '\t')});
      break;
    case TrackFormat::kCsvWide:
      files.push_back({"tracks_wide" + ext, wide(tracks, project, options)});
      break;
    case TrackFormat::kJson: {
      json j = {{"coordinates", to_string(options.coordinates)},
                {"image",
                 {{"width", project.camera.image_width}, {"height", project.camera.image_height}}},
                {"tracks", json::array()}};
      for (const TrackRows& t : tracks) {
        json samples = json::array();
        for (const Row& r : t.rows) {
          json s = {{"frame", r.frame}, {"x", r.x}, {"y", r.y}, {"state", r.state}};
          if (r.quality) {
            s["quality"] = *r.quality;
          }
          samples.push_back(s);
        }
        j["tracks"].push_back({{"id", t.id}, {"name", t.name}, {"samples", samples}});
      }
      files.push_back({"tracks" + ext, j.dump(2) + "\n"});
      break;
    }
    case TrackFormat::kAscii:
      for (const TrackRows& t : tracks) {
        files.push_back({"track_" + std::to_string(t.id) + "_" + safe_name(t.name) + ext,
                         "# librecam track " + std::to_string(t.id) + " (" + t.name + ")\n# " +
                             convention_text(options.coordinates) + "\n# frame x y\n" +
                             ascii_block(t)});
      }
      break;
    case TrackFormat::kCompositor: {
      // Compositors measure from the bottom-left corner, so that is the convention here whatever
      // was asked for.
      ExportOptions bottom_left = options;
      bottom_left.coordinates = ExportCoordinates::kBottomLeftCorner;
      auto converted = collect(project, bottom_left);
      if (!converted.ok()) {
        return converted.error();
      }
      std::ostringstream out;
      out << header(project, bottom_left, "compositor track", converted.value().size());
      for (const TrackRows& t : converted.value()) {
        out << "# track " << t.name << "\n# frame x y\n" << ascii_block(t) << "\n";
      }
      files.push_back({"tracks_compositor" + ext, out.str()});
      break;
    }
  }
  return files;
}

Result<ExportedFile> export_points(const Project& project, PointFormat format,
                                   const ExportOptions& options) {
  std::set<int> known;
  std::map<int, std::string> names;
  for (const Tracker& t : project.trackers) {
    known.insert(t.id);
    names[t.id] = t.name.empty() ? "track" + std::to_string(t.id) : t.name;
  }
  for (const Track& t : project.tracks) {
    known.insert(t.id);
    names.try_emplace(t.id, "track" + std::to_string(t.id));
  }
  if (const Status s = check_ids(options.ids, known, "point of tracker"); !s.ok()) {
    return s.error();
  }
  const std::set<int> wanted(options.ids.begin(), options.ids.end());
  std::vector<const PointEntry*> points;
  for (const PointEntry& p : project.points) {
    if (wanted.empty() || wanted.contains(p.track_id)) {
      points.push_back(&p);
    }
  }
  std::sort(points.begin(), points.end(),
            [](const PointEntry* a, const PointEntry* b) { return a->track_id < b->track_id; });
  for (const int id : options.ids) {
    if (std::none_of(points.begin(), points.end(),
                     [id](const PointEntry* p) { return p->track_id == id; })) {
      return fail("cannot export point of tracker " + std::to_string(id) +
                  ": it has not been solved");
    }
  }
  const auto name_of = [&](int id) {
    const auto it = names.find(id);
    return it != names.end() ? it->second : "track" + std::to_string(id);
  };
  std::ostringstream out;
  const std::string ext = extension_of(format);
  switch (format) {
    case PointFormat::kCsv:
      out << "# librecam point export\n# world coordinates of the solved scene\n# count: "
          << points.size() << "\ntrack,name,x,y,z\n";
      for (const PointEntry* p : points) {
        out << p->track_id << "," << csv_field(name_of(p->track_id), ',') << ","
            << number(p->position.x()) << "," << number(p->position.y()) << ","
            << number(p->position.z()) << "\n";
      }
      break;
    case PointFormat::kJson: {
      json j = {{"coordinates", "world"}, {"points", json::array()}};
      for (const PointEntry* p : points) {
        j["points"].push_back({{"track", p->track_id},
                               {"name", name_of(p->track_id)},
                               {"xyz", {p->position.x(), p->position.y(), p->position.z()}}});
      }
      out << j.dump(2) << "\n";
      break;
    }
    case PointFormat::kPly:
      out << "ply\nformat ascii 1.0\ncomment librecam point export\nelement vertex "
          << points.size()
          << "\nproperty float x\nproperty float y\nproperty float z\nend_header\n";
      for (const PointEntry* p : points) {
        out << number(p->position.x()) << " " << number(p->position.y()) << " "
            << number(p->position.z()) << "\n";
      }
      break;
    case PointFormat::kXyz:
      for (const PointEntry* p : points) {
        out << number(p->position.x()) << " " << number(p->position.y()) << " "
            << number(p->position.z()) << "\n";
      }
      break;
    case PointFormat::kObj:
      out << "# librecam point export\n";
      for (const PointEntry* p : points) {
        out << "v " << number(p->position.x()) << " " << number(p->position.y()) << " "
            << number(p->position.z()) << "\n";
      }
      break;
  }
  return ExportedFile{"points" + ext, out.str()};
}

Status write_exported(const std::filesystem::path& directory,
                      const std::vector<ExportedFile>& files) {
  std::vector<ManagedFile> managed;
  for (const ExportedFile& file : files) {
    const std::filesystem::path name(file.name);
    if (name.empty() || name != name.filename() || file.name == "." || file.name == "..") {
      return fail("export file name \"" + file.name + "\" is not a plain file name");
    }
    managed.push_back(ManagedFile{file.name, file.text});
  }
  // Through the output guard: each file is new, or one LibreCam wrote here and nobody has changed; all are checked
  // before any is written.
  const Status written = write_managed_files(directory, managed);
  if (!written.ok()) {
    return fail(written.error().message);
  }
  return ok_status();
}

}  // namespace librecam
