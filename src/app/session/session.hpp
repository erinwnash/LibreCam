#pragma once

// The plate session: one image sequence and the project built on it. Open a sequence, track it,
// solve it from the tracks alone, and read the markers of a frame back for the viewer. Qt-free, so
// the desktop window and the tests drive the same code. Long calls (track, solve) block the caller:
// the window runs them through the job system, never on the UI thread.

#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "librecam/image_source.hpp"
#include "librecam/lens_stage.hpp"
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

/// One line of the track list.
struct TrackRow {
  int id = 0;
  int length = 0;        ///< Observations.
  bool solved = false;   ///< Has a solved 3D point.
  bool manual = false;   ///< Placed by hand.
  bool bad = false;      ///< Judged bad by the last solve. Reported only; never removed for you.
  double rms_px = 0.0;   ///< Residual RMS from the last solve; 0 when it was not judged bad.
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
  std::string lens = "none";  ///< "none", the fitted model's candidate name, or "profile".
  /// With a lens profile: how far the shot moved it from the profile, in allowed sigmas (under 1
  /// the shot agrees; well over 1 the profile is stale for this shot). Otherwise 0.
  double lens_profile_deviation = 0.0;
  double rms_px_profile_as_given = 0.0;  ///< Fit RMS with the profile held fixed; 0 when none.
};

/// The solved scene for the 3D view, in world coordinates.
struct SceneData {
  struct Camera {
    int frame = 0;
    Vec3 centre = Vec3::Zero();
    Vec3 forward = Vec3::UnitZ();  ///< Unit viewing direction.
    Vec3 up = Vec3::UnitY();
  };
  std::vector<Camera> cameras;  ///< In frame order.
  std::vector<Vec3> points;
  std::vector<bool> point_bad;  ///< Parallel to `points`.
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
  /// With `fit_lens` the distortion is estimated after the initial solve and kept only when it
  /// earns its place (see lens_stage.hpp); it is stored on the project as an estimate.
  [[nodiscard]] Result<SolveReport> solve(const PipelineOptions& options = {},
                                          bool fit_lens = true);

  /// A measured lens (from a grid). It is the starting point and soft prior of the next solve, not
  /// the answer: a lens re-mounted since the grid was shot sits a little differently, so the shot is
  /// allowed to move it and the report says by how much. Replaces the lens fit.
  void set_lens_profile(std::optional<ProjectLens> profile);
  [[nodiscard]] const std::optional<ProjectLens>& lens_profile() const noexcept {
    return profile_;
  }

  /// The frame as the camera saw it, or with the project's lens removed. Without a lens the two
  /// are the same image.
  [[nodiscard]] Result<std::shared_ptr<const ImageFrame>> frame_view(int frame,
                                                                     bool undistorted) const;
  /// Pixel position of a point of the plate in the undistorted image; the input when no lens.
  [[nodiscard]] Vec2 undistort_point(const Vec2& uv) const;

  /// The same frames and markers through the lens again: for matching a render to the plate.
  [[nodiscard]] Result<ImageFrame> redistort(const ImageFrame& render) const;

  [[nodiscard]] SceneData scene() const;

  /// Run a registered exporter ("json", "csv", "chan", and the DCC ones) into `directory`. The
  /// lens goes out with its provenance, so a fitted or profile-derived lens is never presented as
  /// measured on this shot.
  [[nodiscard]] Result<std::vector<std::filesystem::path>> export_to(
      const std::string& exporter_id, const std::filesystem::path& directory) const;
  [[nodiscard]] static std::vector<std::string> exporter_ids();

  /// A manual tracker starting at (x, y) on `frame`; the next track() follows it through the
  /// sequence. Returns its id, or an error outside the frame or without a sequence.
  [[nodiscard]] Result<int> add_tracker(int frame, double x, double y);

  /// Delete a tracker and everything solved from it. The rest of the solve is left as it was, so
  /// solve again to use the smaller set.
  [[nodiscard]] Status remove_tracker(int id);

  /// The health report of the last solve; empty before one and after the tracks change.
  [[nodiscard]] const std::optional<HealthReport>& health() const noexcept {
    return health_;
  }
  /// One row per track, in id order.
  [[nodiscard]] std::vector<TrackRow> track_rows() const;

  /// Where each track sits on `frame`, for the viewer.
  /// With `undistorted` the positions are those in the undistorted image.
  [[nodiscard]] std::vector<Marker> markers_at(int frame, bool undistorted = false) const;

  [[nodiscard]] Status save(const std::filesystem::path& path) const;
  /// Loads a project file. The sequence is opened separately.
  [[nodiscard]] Status load(const std::filesystem::path& path);

 private:
  [[nodiscard]] std::vector<Marker> markers_at_distorted(int frame) const;

  std::unique_ptr<ImageSource> source_;
  Project project_;
  std::optional<HealthReport> health_;
  std::optional<ProjectLens> profile_;
};

}  // namespace librecam
