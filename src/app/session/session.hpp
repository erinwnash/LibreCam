#pragma once

// The plate session: one image sequence and the project built on it. Open a sequence, track it,
// solve it from the tracks alone, and read the markers of a frame back for the viewer. Qt-free, so
// the desktop window and the tests drive the same code. Long calls (track, solve) block the caller:
// the window runs them through the job system, never on the UI thread.

#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "librecam/image_source.hpp"
#include "librecam/pipeline.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/track/autotrack.hpp"

namespace librecam {

struct Marker {
  int track_id = 0;
  double x = 0.0;
  double y = 0.0;
  bool solved = false;  ///< The track has a solved 3D point.
};

struct TrackSummary {
  int tracks = 0;
  int discarded_short = 0;
};

struct SolveReport {
  int frames = 0;
  int registered_frames = 0;
  int points = 0;
  double rms_px = 0.0;
  std::vector<std::string> notes;
};

class Session {
 public:
  using Progress = std::function<void(const std::string& stage, double fraction)>;

  Session();
  ~Session();
  Session(const Session&) = delete;
  Session& operator=(const Session&) = delete;

  /// A directory, a pattern or one file of a sequence. A fresh project replaces the current one.
  [[nodiscard]] Status open_sequence(const std::filesystem::path& spec);
  [[nodiscard]] bool has_sequence() const noexcept;
  [[nodiscard]] int first_frame() const;
  [[nodiscard]] int last_frame() const;
  [[nodiscard]] Result<std::shared_ptr<const ImageFrame>> frame(int frame) const;

  [[nodiscard]] const Project& project() const noexcept {
    return project_;
  }

  /// Autotrack the whole sequence. Trackers already in the project are kept and tracked again;
  /// new ones are added after them.
  [[nodiscard]] Result<TrackSummary> track(const track::AutotrackSettings& settings, unsigned seed,
                                           const Progress& progress);
  /// Solve camera and points from the tracks alone. Bad tracks are reported, never removed.
  [[nodiscard]] Result<SolveReport> solve(const PipelineOptions& options = {});

  /// A manual tracker starting at (x, y) on `frame`; the next track() follows it through the
  /// sequence. Returns its id, or an error outside the frame or without a sequence.
  [[nodiscard]] Result<int> add_tracker(int frame, double x, double y);

  /// Where each track sits on `frame`, for the viewer.
  [[nodiscard]] std::vector<Marker> markers_at(int frame) const;

  [[nodiscard]] Status save(const std::filesystem::path& path) const;
  /// Loads a project file. The sequence is opened separately.
  [[nodiscard]] Status load(const std::filesystem::path& path);

 private:
  std::unique_ptr<ImageSource> source_;
  Project project_;
};

}  // namespace librecam
