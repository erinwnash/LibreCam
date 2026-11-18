#pragma once

// Window actions built on app models whose headers cannot share a translation unit with the plate
// view (two different Point2 types): the preview writer and the camera details. Qt-light on purpose.

#include <QString>
#include <atomic>
#include <filesystem>
#include <string>
#include <vector>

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

struct StabiliseChoices {
  double position = 0.5;  ///< Path filter strengths: how much of the camera's motion is smoothed away.
  double rotation = 0.5;
  std::vector<int> points;  ///< Points to hold steady; empty picks them automatically.
  int first = 0;
  int last = 0;
};

/// Writes first..last of the plate stabilised: each frame moved and rolled so the stabilising points
/// follow the smoothed camera path instead of the solved one (the graph's stabilize node), named like
/// the plate's own files. `note` tells how many points were used and whether it over-smooths.
[[nodiscard]] librecam::Result<int> write_stabilised_frames(const librecam::Session& session,
                                                           const std::filesystem::path& directory,
                                                           const StabiliseChoices& choices,
                                                           const librecam::Session::Progress& progress,
                                                           const std::atomic<bool>* cancel, std::string* note);

/// The camera as the solve has it, as an HTML table: image, focal, pixel aspect, angles, film
/// aspect, lens centre, filmback, lens model and terms, with where each value came from.
[[nodiscard]] QString camera_details_html(const librecam::Session& session);

}  // namespace LibreCam
