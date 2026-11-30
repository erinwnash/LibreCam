#pragma once

// "Track with RoMaV2": runs tools/romav2/librecam_romav2.py in the user's own Python (argv only, no
// shell) and streams the tracking frames to it over stdin; the tracks come back on stdout. Nothing is
// written to disk. RoMaV2 itself is not shipped: the user installs it (docs/user/romav2.md).

#include <QString>
#include <string>

#include "session/session.hpp"

namespace LibreCam {

struct RomaV2Options {
  QString python;  ///< The interpreter that can `import romav2`.
  QString script;  ///< librecam_romav2.py
  std::string setting = "precise";  ///< turbo | fast | base | precise
  int target = 300;
  double min_distance_px = 12.0;
  int min_track_length = 5;
};

/// The bridge script: the one set in the settings (romav2/script), else next to the program, else in
/// the source tree of a developer build. Empty when none is found.
[[nodiscard]] QString findRomaV2Script();
/// The Python to run it with: romav2/python, else the script console's python/executable, else "python".
[[nodiscard]] QString romaV2Python();

/// A dense matcher for Session::track_dense that runs the bridge with these options.
[[nodiscard]] librecam::Session::DenseMatcher romaV2Matcher(RomaV2Options options);

}  // namespace LibreCam
