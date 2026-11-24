#pragma once

// Local probes: checks that need the plate's pixels, run on the user's own machine against their own project, whose
// results are only numbers. A report can carry the results; the pixels never leave. See docs/report/probes.md.
//
// "retrack": at each flagged frame, the step onto it is tracked again with a set of variants (the default settings,
// an exhaustive scan, translation only, a larger and a smaller pattern, a larger search, following motion), and what
// each found is recorded next to what the track holds. It shows which setting would have kept the track right.

#include <atomic>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "librecam/project.hpp"
#include "librecam/report/report.hpp"

namespace librecam::report {

inline constexpr int kRetrackProbeVersion = 1;

/// The variants the retrack probe tries, by name.
[[nodiscard]] std::vector<std::string> retrack_variants();

struct ProbeOptions {
  int max_frames = 60;  ///< Flagged frames probed, most telling first.
  FlagOptions flags;
  const std::atomic<bool>* cancel = nullptr;
};

/// Runs the retrack probe. `frames` must read the tracking image of any frame of the shot. The result is
/// {"probe": "retrack", "version": 1, "variants": [...], "frames": [{tracker, frame, reasons, held: [x, y],
/// results: [{variant, found, validated, score, dx, dy}]}]}, dx and dy being where the variant put the frame relative
/// to what the track holds.
[[nodiscard]] nlohmann::json run_retrack_probe(const Project& project, const FrameSource& frames,
                                               const std::map<int, std::map<int, double>>& errors = {},
                                               const ProbeOptions& options = {});

}  // namespace librecam::report
