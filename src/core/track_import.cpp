#include "librecam/track_import.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <map>
#include <optional>
#include <sstream>

#include <nlohmann/json.hpp>

namespace librecam {

namespace {

using nlohmann::json;

std::string trim(std::string_view s) {
  std::size_t a = 0;
  std::size_t b = s.size();
  while (a < b && std::isspace(static_cast<unsigned char>(s[a])) != 0) {
    ++a;
  }
  while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1])) != 0) {
    --b;
  }
  return std::string(s.substr(a, b - a));
}

std::string lower(std::string s) {
  for (char& c : s) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return s;
}

std::optional<double> to_number(const std::string& text) {
  const std::string t = trim(text);
  if (t.empty()) {
    return std::nullopt;
  }
  double v = 0.0;
  const auto [end, ec] = std::from_chars(t.data(), t.data() + t.size(), v);
  if (ec != std::errc() || end != t.data() + t.size()) {
    return std::nullopt;
  }
  return v;
}

std::optional<int> to_int(const std::string& text) {
  const auto v = to_number(text);
  if (!v || *v != static_cast<double>(static_cast<int>(*v))) {
    return std::nullopt;
  }
  return static_cast<int>(*v);
}

/// One line of a delimited file, honouring double quotes ("" is a quote inside a field).
std::vector<std::string> split(const std::string& line, char separator) {
  std::vector<std::string> out(1);
  bool quoted = false;
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (quoted) {
      if (c == '"' && i + 1 < line.size() && line[i + 1] == '"') {
        out.back() += '"';
        ++i;
      } else if (c == '"') {
        quoted = false;
      } else {
        out.back() += c;
      }
    } else if (c == '"') {
      quoted = true;
    } else if (c == separator) {
      out.emplace_back();
    } else {
      out.back() += c;
    }
  }
  return out;
}

/// The convention a file states (in a comment or a field), if any.
std::optional<ExportCoordinates> stated_convention(std::string_view text) {
  const std::string t = lower(std::string(text.substr(0, std::min<std::size_t>(text.size(), 4096))));
  if (t.find("bottom-left corner") != std::string::npos || t.find("bottom_left_corner") != std::string::npos) {
    return ExportCoordinates::kBottomLeftCorner;
  }
  if (t.find("top-left corner of the image") != std::string::npos || t.find("top_left_corner") != std::string::npos) {
    return ExportCoordinates::kTopLeftCorner;
  }
  if (t.find("centre of the top-left pixel") != std::string::npos || t.find("\"internal\"") != std::string::npos) {
    return ExportCoordinates::kInternal;
  }
  return std::nullopt;
}

Vec2 to_internal(const Vec2& p, ExportCoordinates c, int height) {
  switch (c) {
    case ExportCoordinates::kInternal:
      return p;
    case ExportCoordinates::kTopLeftCorner:
      return {p.x() - 0.5, p.y() - 0.5};
    case ExportCoordinates::kBottomLeftCorner:
      return {p.x() - 0.5, static_cast<double>(height) - p.y() - 0.5};
  }
  return p;
}

Result<std::vector<ImportedTrack>> from_json(std::string_view text) {
  json j;
  try {
    j = json::parse(text);
  } catch (const json::exception& e) {
    return Error{std::string("not a track file: ") + e.what()};
  }
  if (!j.is_object() || !j.contains("tracks") || !j["tracks"].is_array()) {
    return Error{"not a track file: a JSON file needs a \"tracks\" list"};
  }
  std::vector<ImportedTrack> out;
  for (const json& t : j["tracks"]) {
    if (!t.is_object() || !t.contains("samples") || !t["samples"].is_array()) {
      continue;
    }
    ImportedTrack track;
    track.name = t.value("name", std::string());
    for (const json& s : t["samples"]) {
      if (s.is_object() && s.contains("frame") && s["frame"].is_number_integer() && s.contains("x") &&
          s["x"].is_number() && s.contains("y") && s["y"].is_number()) {
        track.positions.emplace_back(s["frame"].get<int>(), Vec2(s["x"].get<double>(), s["y"].get<double>()));
      }
    }
    if (!track.positions.empty()) {
      out.push_back(std::move(track));
    }
  }
  return out;
}

}  // namespace

Result<std::vector<ImportedTrack>> import_tracks(std::string_view text, ExportCoordinates assumed, int image_height) {
  const ExportCoordinates convention = stated_convention(text).value_or(assumed);
  std::vector<ImportedTrack> tracks;
  const std::string start = trim(text.substr(0, std::min<std::size_t>(text.size(), 64)));
  if (!start.empty() && start.front() == '{') {
    auto read = from_json(text);
    if (!read.ok()) {
      return read.error();
    }
    tracks = std::move(read).value();
  } else {
    std::vector<std::string> lines;
    std::vector<std::string> comments;  ///< The comment just before each data line (track names).
    {
      std::istringstream in{std::string(text)};
      std::string line;
      std::string comment;
      while (std::getline(in, line)) {
        const std::string t = trim(line);
        if (t.empty()) {
          continue;
        }
        if (t.front() == '#') {
          comment = t;
          lines.push_back({});  // marks where a comment stood
          comments.push_back(comment);
          continue;
        }
        lines.push_back(t);
        comments.emplace_back();
      }
    }
    // The first data line decides the layout.
    std::size_t first = 0;
    while (first < lines.size() && lines[first].empty()) {
      ++first;
    }
    if (first == lines.size()) {
      return Error{"not a track file: it holds no rows"};
    }
    const std::string& head = lines[first];
    const char separator = head.find('\t') != std::string::npos   ? '\t'
                           : head.find(',') != std::string::npos  ? ','
                           : head.find(';') != std::string::npos  ? ';'
                                                                  : ' ';
    if (separator == ' ') {
      // "frame x y" blocks; a "# track <name>" (or "# librecam track N (<name>)") comment starts a track.
      ImportedTrack current;
      const auto close = [&] {
        if (!current.positions.empty()) {
          tracks.push_back(std::move(current));
        }
        current = ImportedTrack{};
      };
      for (std::size_t i = 0; i < lines.size(); ++i) {
        if (lines[i].empty()) {
          const std::string& c = comments[i];
          const std::string lc = lower(c);
          if (const auto at = lc.find("# track "); at == 0) {
            close();
            current.name = trim(c.substr(8));
          } else if (const auto lt = lc.find("librecam track "); lt != std::string::npos) {
            close();
            const auto open = c.find('(');
            const auto shut = c.rfind(')');
            if (open != std::string::npos && shut != std::string::npos && shut > open) {
              current.name = c.substr(open + 1, shut - open - 1);
            }
          }
          continue;
        }
        std::istringstream row(lines[i]);
        std::string f;
        std::string x;
        std::string y;
        row >> f >> x >> y;
        const auto frame = to_int(f);
        const auto px = to_number(x);
        const auto py = to_number(y);
        if (!frame || !px || !py) {
          return Error{"not a track file: \"" + lines[i] + "\" is not \"frame x y\""};
        }
        current.positions.emplace_back(*frame, Vec2(*px, *py));
      }
      close();
    } else {
      std::vector<std::string> header = split(head, separator);
      for (std::string& h : header) {
        h = lower(trim(h));
      }
      const auto column = [&](const char* name) -> int {
        const auto it = std::find(header.begin(), header.end(), name);
        return it == header.end() ? -1 : static_cast<int>(it - header.begin());
      };
      const int c_track = column("track");
      const int c_name = column("name");
      const int c_frame = column("frame");
      const int c_x = column("x");
      const int c_y = column("y");
      if (c_frame < 0) {
        return Error{"not a track file: the header names no frame column"};
      }
      if (c_track >= 0 && c_x >= 0 && c_y >= 0) {
        std::map<std::string, ImportedTrack> by_track;
        std::vector<std::string> order;
        for (std::size_t i = first + 1; i < lines.size(); ++i) {
          if (lines[i].empty()) {
            continue;
          }
          const std::vector<std::string> cells = split(lines[i], separator);
          const auto cell = [&](int c) { return c >= 0 && c < static_cast<int>(cells.size()) ? cells[c] : std::string(); };
          const std::string key = trim(cell(c_track));
          const auto frame = to_int(cell(c_frame));
          const auto px = to_number(cell(c_x));
          const auto py = to_number(cell(c_y));
          if (key.empty() || !frame || !px || !py) {
            continue;
          }
          if (!by_track.contains(key)) {
            order.push_back(key);
            by_track[key].name = c_name >= 0 ? cell(c_name) : std::string();
          }
          by_track[key].positions.emplace_back(*frame, Vec2(*px, *py));
        }
        for (const std::string& key : order) {
          tracks.push_back(std::move(by_track[key]));
        }
      } else {
        // Wide: frame, then <id>_x and <id>_y columns.
        std::map<std::string, std::pair<int, int>> pairs;  // id -> (x column, y column)
        std::vector<std::string> order;
        for (std::size_t c = 0; c < header.size(); ++c) {
          const std::string& h = header[c];
          if (h.size() > 2 && (h.ends_with("_x") || h.ends_with("_y"))) {
            const std::string id = h.substr(0, h.size() - 2);
            if (!pairs.contains(id)) {
              pairs[id] = {-1, -1};
              order.push_back(id);
            }
            (h.back() == 'x' ? pairs[id].first : pairs[id].second) = static_cast<int>(c);
          }
        }
        if (order.empty()) {
          return Error{"not a track file: the header needs track, frame, x and y columns, or <id>_x and <id>_y"};
        }
        std::map<std::string, ImportedTrack> by_track;
        for (std::size_t i = first + 1; i < lines.size(); ++i) {
          if (lines[i].empty()) {
            continue;
          }
          const std::vector<std::string> cells = split(lines[i], separator);
          const auto cell = [&](int c) { return c >= 0 && c < static_cast<int>(cells.size()) ? cells[c] : std::string(); };
          const auto frame = to_int(cell(c_frame));
          if (!frame) {
            continue;
          }
          for (const std::string& id : order) {
            const auto px = to_number(cell(pairs[id].first));
            const auto py = to_number(cell(pairs[id].second));
            if (px && py) {
              by_track[id].positions.emplace_back(*frame, Vec2(*px, *py));
            }
          }
        }
        for (const std::string& id : order) {
          if (!by_track[id].positions.empty()) {
            by_track[id].name = "track " + id;
            tracks.push_back(std::move(by_track[id]));
          }
        }
      }
    }
  }
  if (tracks.empty()) {
    return Error{"not a track file: no positions were found in it"};
  }
  for (ImportedTrack& t : tracks) {
    for (auto& [frame, p] : t.positions) {
      p = to_internal(p, convention, image_height);
    }
    std::sort(t.positions.begin(), t.positions.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
  }
  return tracks;
}

}  // namespace librecam
