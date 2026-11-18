#pragma once

// Window actions built on app models whose headers cannot share a translation unit with the plate
// view (two different Point2 types): the preview writer and the camera details. Qt-light on purpose.

#include <QString>
#include <atomic>
#include <filesystem>

#include "session/session.hpp"

namespace LibreCam {

struct PreviewChoices {
  bool grid = true;
  double grid_extent = 10.0;
  double grid_spacing = 1.0;
  bool points = false;
  int first = 0;
  int last = 0;
};

/// Draws the proxies (and the ground grid, and the solved points if asked) through the solved camera
/// and lens over every frame first..last and writes them as preview.NNNN.png into `directory`.
/// Returns the frames written; stops at `cancel`.
[[nodiscard]] librecam::Result<int> write_preview_frames(const librecam::Session& session,
                                                        const std::filesystem::path& directory,
                                                        const PreviewChoices& choices,
                                                        const librecam::Session::Progress& progress,
                                                        const std::atomic<bool>* cancel);

/// The camera as the solve has it, as an HTML table: image, focal, pixel aspect, angles, film
/// aspect, lens centre, filmback, lens model and terms, with where each value came from.
[[nodiscard]] QString camera_details_html(const librecam::Session& session);

}  // namespace LibreCam
