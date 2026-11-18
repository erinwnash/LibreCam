// Reading 2D tracks from text: the formats LibreCam exports (see track_export.hpp) and the plain
// layouts other tools write.

#pragma once

#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/result.hpp"
#include "librecam/track_export.hpp"

namespace librecam {

struct ImportedTrack {
  std::string name;  ///< From the file; empty when it gives none.
  std::vector<std::pair<int, Vec2>> positions;  ///< frame, position in the project's convention; by frame.
};

/// Reads tracks from `text`:
///   - JSON as LibreCam writes it ({"coordinates", "tracks": [{"name", "samples": [{frame, x, y}]}]});
///   - delimited rows (comma, tab or semicolon) with a header naming at least `track`, `frame`, `x`
///     and `y` columns (`name` optional), one row per track and frame;
///   - a wide table: a `frame` column then `<id>_x`, `<id>_y` pairs;
///   - "frame x y" lines; a `# track <name>` comment starts the next track.
/// Positions are turned into the project's convention (centre of the top-left pixel is 0, 0) from the
/// convention the file states, or `assumed` when it states none; `image_height` is needed for a
/// bottom-left origin. Lost or empty cells are skipped. An error when nothing in the text is a track.
[[nodiscard]] Result<std::vector<ImportedTrack>> import_tracks(std::string_view text, ExportCoordinates assumed,
                                                               int image_height);

}  // namespace librecam
