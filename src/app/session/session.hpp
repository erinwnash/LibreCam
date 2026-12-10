#pragma once

// The plate session: one image sequence and the project built on it. Open a sequence, track it,
// solve it from the tracks alone, and read the markers of a frame back for the viewer. Qt-free, so
// the desktop window and the tests drive the same code. Long calls (track, solve) block the caller:
// the window runs them through the job system, never on the UI thread.

#include <atomic>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <chrono>
#include <condition_variable>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "librecam/alignment.hpp"
#include "librecam/depth_align.hpp"
#include "librecam/export/exporter.hpp"
#include "librecam/depth_term.hpp"
#include "librecam/depth_pass.hpp"
#include "librecam/scale_sources.hpp"
#include "librecam/distortion_adjust.hpp"
#include "librecam/proxy_mesh.hpp"
#include "librecam/image_source.hpp"
#include "librecam/lens_stage.hpp"
#include "librecam/lens_warp.hpp"
#include "librecam/output_guard.hpp"
#include "librecam/articulated.hpp"
#include "librecam/deform_object.hpp"
#include "librecam/mocap_align.hpp"
#include "librecam/mocap_refine.hpp"
#include "librecam/scan_solve.hpp"
#include "librecam/depth_fusion.hpp"
#include "librecam/object_group.hpp"
#include "librecam/pipeline.hpp"
#include "librecam/pipeline_settings.hpp"
#include "librecam/ml_plugin.hpp"
#include "librecam/planar_group.hpp"
#include "librecam/roto.hpp"
#include "librecam/scan.hpp"
#include "librecam/proxy.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "librecam/stmap.hpp"
#include "librecam/track_export.hpp"
#include "librecam/untrackable.hpp"
#include "librecam/track/autotrack.hpp"
#include "librecam/track/dense_tracks.hpp"
#include "librecam/track/driver.hpp"
#include "librecam/track/roto_track.hpp"

namespace librecam {

struct Marker {
  int track_id = 0;
  double x = 0.0;
  double y = 0.0;
  bool solved = false;  ///< The track has a solved 3D point.
  /// The tracker has lost the feature here (an edit left the frame to be tracked again); the
  /// position is only where it was last expected. Can still be picked and given a key.
  bool lost = false;
  /// The point is switched off here: the whole track (weight 0) or this frame of it. It is still
  /// drawn, dimmed, and can be picked and switched back on.
  bool off = false;
  /// Where the solve puts the point on this frame (its 3D point through the camera and the lens), when
  /// the point and the frame are solved. The gap to (x, y) is the point's error here.
  bool projected = false;
  double px = 0.0;
  double py = 0.0;
};

/// One line of the track list: the track as an object, with what is known about it.
struct TrackRow {
  int id = 0;
  std::string name;
  int length = 0;        ///< Observations a solve may use.
  bool solved = false;   ///< Has a solved 3D point.
  bool manual = false;   ///< Placed by hand.
  bool bad = false;      ///< Judged bad by the last solve. Reported only; never removed for you.
  /// Fit error at the last solve: RMS over the track of the distance in pixels between where the
  /// track was seen and where the solve puts it. -1 when the track has no 3D point (no fit at all)
  /// or nothing is solved.
  double rms_px = -1.0;
  double max_px = -1.0;   ///< Largest single residual; -1 as above.
  double jump_px = -1.0;  ///< Largest change of residual between successive frames; -1 as above.
  double weight = 1.0;    ///< How hard the fit leans on it; 0 leaves it out of the solve.
  int first_frame = -1;   ///< First and last frame with a usable observation; -1 when none.
  int last_frame = -1;
  std::vector<FrameRange> ranges;  ///< Unbroken runs of usable frames.
  std::vector<int> key_frames;     ///< Frames the user decided (keys, start, end).
  int tracked = 0;                 ///< Frames matched by the tracker.
  int interpolated = 0;
  int invalid = 0;                 ///< Frames the tracker lost and nobody has fixed.
  int outdated = 0;                ///< Frames made stale by a key edit; track again to refresh them.
  int disabled = 0;                ///< Frames switched off.
  double mean_quality = -1.0;      ///< Mean of the scored frames' quality; -1 when none is scored.
  bool has_tracker = false;        ///< Editable (has anchors); false for a bare imported track.
  TrackerMode mode = TrackerMode::kPattern;
  double pattern_half = 0.0;       ///< Half sizes of the pattern and search boxes, pixels.
  double search_half = 0.0;
  /// Why the track is switched off: "vetting" (its forward and backward tracking disagreed),
  /// "moving" (it moves by itself), "user"; empty when nothing switched it off.
  std::string off_reason;
};

/// Which points the track list and the viewer show.
enum class PointFilter { kAll, kActive, kSwitchedOff, kRejected, kMoving, kBad, kByHand };

/// Whether a row passes a filter. Active: on and not judged bad. Switched off: weight 0, or some
/// frames off. Rejected: switched off by the check of the track against itself; moving: by the
/// moving-object check.
[[nodiscard]] bool matches_filter(const TrackRow& row, PointFilter filter);

/// What `Session::grab` did.
struct GrabReport {
  Vec2 position = Vec2::Zero();  ///< Where the key was placed.
  Vec2 moved_from = Vec2::Zero();
  bool snapped = false;  ///< A spot or corner was found and the position moved onto it.
  double score = 0.0;    ///< How well the feature fits its mode (0 to 1), when snapped.
  TrackerMode mode = TrackerMode::kPattern;
};

/// What a tracker's own settings can be changed to.
struct TrackerSettings {
  std::string name;
  TrackerMode mode = TrackerMode::kPattern;
  double pattern_half = 8.0;
  double search_half = 32.0;
};

struct TrackSummary {
  int tracks = 0;
  int discarded_short = 0;
  int extended_back = 0;  ///< Frames the backward pass added to features that began late.
  int rejected = 0;       ///< Features the vetting did not trust; they are kept, switched off.
  int discarded_trial = 0;    ///< Candidates that did not hold up in the short trial.
  int on_other_picture = 0;   ///< Features followed on a band-pass or edge picture instead of the main one.
  int moving = 0;             ///< Tracks on things that move by themselves, switched off (kept).
  bool cancelled = false;     ///< Stopped part-way: the tracks finished so far are kept, the checks were skipped.
};

/// How tracking behaves.
struct TrackingOptions {
  /// A feature hidden for a while (something crosses it) is looked for on the far side and picked up
  /// again where it reappears. The hidden frames get no result: nothing is interpolated.
  bool reacquire = true;
  /// Auto-track runs forward, then each feature that began along the way is followed back to the
  /// start of the shot.
  bool backward_pass = false;
  /// Each new feature is tracked both ways and compared with itself; one whose directions disagree
  /// is switched off (kept, never deleted).
  bool vet = false;
  /// Matching that shrugs off flicker, grain and a partly covered pattern (Huber-weighted fit).
  bool robust = false;
  /// Blur the pattern along the motion on frames where the feature moves fast.
  bool blur_aware = false;
  /// Each new feature is tried on a band-pass and an edge picture as well as the main one, and followed
  /// on the one it holds best on. Slow, and it holds three copies of the shot in memory.
  bool best_picture = false;
  /// After auto-tracking, tracks on things that move by themselves (people, cars) are switched off
  /// (kept, never deleted), judged by how far they leave the geometry of the static scene.
  bool moving_check = true;
  /// When a point takes a new pattern: 0 while the first frame's pattern still agrees (the default; in
  /// practice nearly every frame), 1 never (always the first frame's), 2 every `update_period` frames,
  /// 3 where the match weakens (score under `regrab_below`).
  int pattern_update = 0;
  int update_period = 10;
  double regrab_below = 0.9;
};

/// What `deactivate_moving_tracks` found and switched off.
struct MovingReport {
  int whole = 0;             ///< Tracks switched off entirely (weight 0).
  int partial = 0;           ///< Tracks with only a stretch of frames switched off.
  int frames_disabled = 0;
  int pairs_used = 0;
  std::string note;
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

/// A kept solve: what it was and what it achieved, with the solved camera and points so it can be
/// compared with, or gone back to.
/// The frame rate a frame's file carries ("FramesPerSecond", "framesPerSecond", "dpx:FramesPerSecond"; a number, a
/// fraction such as "24000/1001", or a number as text), or nothing when it has none that makes sense.
[[nodiscard]] std::optional<double> frame_rate_from_metadata(const nlohmann::json& metadata);

struct SolveVersion {
  std::string label;  ///< e.g. "general, incremental, lens radial1"
  std::string time;   ///< when it was made, HH:MM:SS
  int frames = 0;
  int registered_frames = 0;
  int points = 0;
  double rms_px = 0.0;
  std::string lens = "none";
  std::vector<FramePose> poses;
  std::vector<PointEntry> solved_points;
  std::optional<ProjectLens> project_lens;
  CameraDef camera;
  std::optional<HealthReport> health;
};

/// The rough set a depth pass gives (depth_fusion.hpp), and the camera it was made with.
struct DepthScene {
  FusedCloud cloud;
  GroundEstimate ground;
  std::string camera;  ///< Session::camera_signature() when built.
};

/// How well the last solve measured the focal length (focal_confidence.hpp): the focal lengths that fit the tracks.
struct FocalReport {
  double focal_px = 0.0;
  double low_px = 0.0;
  double high_px = 0.0;
  bool bounded_low = true;
  bool bounded_high = true;
  bool measured = true;  ///< False: the shot does not pin it down.
};

/// The solved scene for the 3D view, in world coordinates.
struct SceneData {
  /// An object group solved as a rigid body: its points in its own frame, and where that frame is in the
  /// world on each frame it was placed.
  struct Object {
    std::string name;
    std::vector<std::pair<int, Sophus::SE3d>> motion;  ///< (frame, world_from_object), frame order.
    std::vector<Vec3> points;
    bool scale_known = false;
  };
  std::vector<Object> objects;
  struct Camera {
    int frame = 0;
    Vec3 centre = Vec3::Zero();
    Vec3 forward = Vec3::UnitZ();  ///< Unit viewing direction.
    Vec3 up = Vec3::UnitY();
  };
  std::vector<Camera> cameras;  ///< In frame order.
  std::vector<Vec3> points;
  std::vector<bool> point_bad;  ///< Parallel to `points`.
  std::vector<int> point_track;  ///< The track each point was solved from, parallel to `points`.
  std::vector<Dummy> dummies;    ///< Proxy geometry placed in the world.
  /// Fitted things that move: the mocap skeleton, the rotomation rig, deforming points (no bones).
  struct Skeleton {
    std::string name;
    std::vector<std::pair<int, int>> bones;
    std::map<int, std::vector<Vec3>> frames;
  };
  std::vector<Skeleton> skeletons;
  std::vector<Vec3> cloud;  ///< The aligned set scan, else the depth pass's rough set.
  /// The geometry of the "mesh" proxies, by the file it was read from (see Dummy::asset); a file that could
  /// not be read has no entry.
  std::map<std::string, std::shared_ptr<const ProxyMesh>> meshes;
  /// Which way is up in the picture: +Y once the world has been aligned to a ground plane, else the cameras'
  /// own up (the average of the image-up directions).
  Vec3 up = Vec3::UnitZ();
};

class Session {
 public:
  using Progress = std::function<void(const std::string& stage, double fraction)>;

  Session();
  ~Session();
  Session(const Session&) = delete;
  Session& operator=(const Session&) = delete;

  /// A directory, a pattern or one file of a sequence. A fresh project replaces the current one.
  /// `frame_range` keeps only frames first..last of the run (a slate or handles left out); nothing
  /// keeps the whole run.
  [[nodiscard]] Status open_sequence(const std::filesystem::path& spec,
                                     std::optional<std::pair<int, int>> frame_range = std::nullopt);
  /// Opens a run for the project that is already loaded, keeping it (trackers, tracks, solve). The
  /// frames must be the size the project was made on. An error leaves everything as it was.
  [[nodiscard]] Status attach_sequence(const std::filesystem::path& spec,
                                       std::optional<std::pair<int, int>> frame_range = std::nullopt);
  /// What the plate's pixel values are encoded as; saved with the project so it opens the same way.
  void set_input_space(std::string name) {
    input_space_ = std::move(name);
  }
  [[nodiscard]] const std::string& input_space() const noexcept {
    return input_space_;
  }
  /// First and last frame number of the whole run `spec` names, with no range applied (what a load
  /// dialog offers to choose from).
  [[nodiscard]] static Result<std::pair<int, int>> probe_range(const std::filesystem::path& spec);
  /// Opens the same run again with another range, keeping the project (trackers, tracks, solve).
  /// Growing the range makes frames available; run `extend_trackers` to carry the tracks into them.
  /// Frames the files do not have are not added. An error leaves everything as it was.
  [[nodiscard]] Status set_frame_range(int first, int last);
  /// What the sequence was opened from; empty without one.
  [[nodiscard]] const std::filesystem::path& sequence_spec() const noexcept {
    return spec_;
  }
  /// Carries every tracker into frames its results do not reach (see `track::extend_tracker`):
  /// backwards from where it starts and forwards from where it ends. Tracks are rebuilt, and an
  /// earlier solve is kept but marked out of date, so solve again. Returns the frames added.
  [[nodiscard]] Result<int> extend_trackers(const Progress& progress = {},
                                            const std::atomic<bool>* cancel = nullptr);
  /// Extends the working solve to the frames the tracks now reach, with the earlier camera as the
  /// guide: new frames are registered against the points already solved and the result is aligned
  /// back onto the earlier cameras, so what was solved stays where it was (the report says how
  /// much it moved anyway). Needs an earlier solve; tracks and lens are as they are. An error, or a
  /// cancel, leaves the session as it was.
  [[nodiscard]] Result<SolveReport> extend_solve(const std::atomic<bool>* cancel = nullptr);
  [[nodiscard]] bool has_sequence() const noexcept;
  [[nodiscard]] int first_frame() const;
  [[nodiscard]] int last_frame() const;
  /// The file a frame was read from; empty without a sequence or for a frame it lacks.
  [[nodiscard]] std::filesystem::path frame_path(int frame) const;
  [[nodiscard]] Result<std::shared_ptr<const ImageFrame>> frame(int frame) const;

  [[nodiscard]] const Project& project() const noexcept {
    return project_;
  }

  /// Autotrack the whole sequence. Trackers already in the project are kept and tracked again;
  /// new ones are added after them.
  /// `cancel`, when set to true from another thread, stops it at the next frame: the result is a
  /// cancelled error (see is_cancelled) and the session is as it was.
  /// The picture the tracker looks at: a colour mix (luma, one channel, chroma...), a saturation, a
  /// band-pass or edge filter, even a colour space conversion. The default is plain Rec. 709 luma.
  /// It applies to everything read from now on (track, retrack, grab, the auto-track preview); the
  /// frames already read are dropped. A spec the maker refuses is an error and changes nothing.
  [[nodiscard]] Status set_tracking_image(const ProxySpec& spec);
  [[nodiscard]] const ProxySpec& tracking_image() const noexcept {
    return proxy_spec_;
  }
  /// Which picture of the selector a spec is: 0 luma, 1 red, 2 green, 3 blue, 4 band-pass, 5 edges,
  /// 6 linear-light luminance, 7 desaturated. `adjusted` is set when it is not the plain default (a
  /// different picture, or levels moved), i.e. when "track on this image" is on.
  [[nodiscard]] static int picture_kind(const ProxySpec& spec, bool* adjusted = nullptr);
  /// Tracking works only on frames first..last (a work range); nothing, or a backwards range, means
  /// the whole sequence. Nothing starts before it and nothing runs past it.
  void set_track_range(std::optional<FrameRange> range);
  /// Lets go of every frame the tracker has read (they are read again when next needed). Only when the
  /// user asks; refused while a job runs.
  [[nodiscard]] Status clear_tracking_cache();
  /// Frames the tracker has read and holds, ready to be tracked from memory.
  [[nodiscard]] int tracking_cache_frames() const;
  /// How much memory the frames the tracker has read may use (each is one 32-bit float per pixel).
  /// Frames stay read between tracks and steps while they fit.
  void set_tracking_cache_budget(std::uint64_t bytes) {
    gray_budget_floats_ = static_cast<std::size_t>(bytes / sizeof(float));
  }
  [[nodiscard]] std::optional<FrameRange> track_range() const noexcept {
    return track_range_;
  }
  /// Deletes the key a tracker has on `frame`. The start and end frames are not keys and a frame
  /// without a key is an error. Undoable.
  [[nodiscard]] Status remove_tracker_key(int id, int frame);
  /// Deletes the user keys a tracker has on these frames (frames without one are skipped) as one
  /// undoable step. Returns how many keys were deleted.
  [[nodiscard]] Result<int> remove_tracker_keys(int id, const std::vector<int>& frames);
  /// Switches the listed frames of a tracker off or on for the solve, as one undoable step.
  [[nodiscard]] Status set_frames_enabled_at(int id, const std::vector<int>& frames, bool enabled);
  /// Limits the next auto-track to the inside of `outline` (plate pixels, at least three points: a
  /// marquee or lasso), drawn on `frame` (-1: the first frame). Features are then started only on
  /// that frame and only inside the outline, and each is followed both ways through the sequence.
  /// An empty outline, or fewer than three points, clears it. Trackers already placed are kept.
  void set_autotrack_region(std::vector<Vec2> outline, int frame = -1);
  /// Adds another region to the one set: auto-track works inside any of them, the first drawn taking a feature
  /// that lies in more than one. Needs a region to be set already.
  void add_autotrack_region(std::vector<Vec2> outline);
  /// The regions after the first, in the order they were added.
  [[nodiscard]] const std::vector<std::vector<Vec2>>& autotrack_more_regions() const noexcept {
    return region_more_;
  }
  /// Takes these spots out of what auto-track starts (and of the preview), for the current region.
  void block_autotrack_points(const std::vector<Vec2>& spots) {
    region_blocked_.insert(region_blocked_.end(), spots.begin(), spots.end());
  }
  [[nodiscard]] int autotrack_region_frame() const noexcept {
    return region_frame_;
  }
  [[nodiscard]] const std::vector<Vec2>& autotrack_region() const noexcept {
    return region_outline_;
  }
  [[nodiscard]] Result<TrackSummary> track(const track::AutotrackSettings& settings, unsigned seed,
                                           const Progress& progress,
                                           const std::atomic<bool>* cancel = nullptr);
  /// An external dense matcher (RoMaV2): given the grey frames indexed by frame number (only
  /// `first`..`last` are read), it returns tracks in plate pixels.
  using DenseMatcher = std::function<Result<std::vector<track::DenseTrack>>(
      std::span<const track::GrayImage> frames, int first, int last, const Progress& progress,
      const std::atomic<bool>* cancel)>;
  /// Auto-track the whole work range with a dense matcher instead of the built-in tracker. The trackers
  /// already in the project are kept as they are; the matcher's tracks are added after them, cut to the
  /// work range and the plate, in the first region's point group. A track under `min_track_length`
  /// frames is dropped. Cancelling (or a matcher error) leaves the session as it was.
  [[nodiscard]] Result<TrackSummary> track_dense(const DenseMatcher& matcher, int min_track_length,
                                                 const Progress& progress,
                                                 const std::atomic<bool>* cancel = nullptr);
  /// Solve camera and points from the tracks alone. Bad tracks are reported, never removed.
  /// With `fit_lens` the distortion is estimated after the initial solve and kept only when it
  /// earns its place (see lens_stage.hpp); it is stored on the project as an estimate. Setting
  /// `options.cancel` stops it with a cancelled error and leaves the session as it was.
  [[nodiscard]] Result<SolveReport> solve(const PipelineOptions& options = {},
                                          bool fit_lens = true);

  /// A position a tracker has just found, for watching a run as it happens (the tracker is not
  /// changed until the run ends). Safe to read from the interface thread while a worker tracks.
  struct LiveMark {
    int id = 0;
    int frame = 0;
    Vec2 position = Vec2::Zero();
    double score = 1.0;             ///< Match score of that frame (1 perfect); lower is a worse match.
    double forward_backward = -1.0; ///< Pixels the way back disagrees; -1 when not measured.
  };
  /// The positions a run has found so far for one tracker, oldest first (the last ones only).
  struct LiveTrail {
    int id = 0;
    std::vector<std::pair<int, Vec2>> points;  ///< frame, position
    std::vector<double> scores;                ///< match score of each point
  };
  [[nodiscard]] std::vector<LiveMark> live_marks() const;
  [[nodiscard]] std::vector<LiveTrail> live_trails() const;
  void clear_live_marks();

  void set_tracking_options(const TrackingOptions& options) {
    tracking_options_ = options;
  }
  [[nodiscard]] const TrackingOptions& tracking_options() const noexcept {
    return tracking_options_;
  }
  /// Before a solve: finds tracks that sit on things moving by themselves (they disagree with the
  /// geometry the rest of the tracks share) and switches them off: the whole track (weight 0), or
  /// just the stretch of frames where it moves. Nothing is deleted, and a track you switch back on
  /// is not judged again. Needs a sequence and tracks; the note says why nothing was found.
  [[nodiscard]] Result<MovingReport> deactivate_moving_tracks(const std::atomic<bool>* cancel = nullptr);
  /// An occluding matte: an image sequence (white where something moves in front of the scene, in
  /// the plate's frame numbers; a shorter one holds its ends). Auto-track starts nothing under it
  /// and a feature that goes behind it has no result there. An empty path removes it.
  [[nodiscard]] Status set_exclusion_matte(const std::filesystem::path& spec);
  [[nodiscard]] bool has_exclusion_matte() const noexcept {
    return !matte_.empty();
  }
  /// Switches off, in every existing track, the frames the matte covers. Returns how many frames.
  [[nodiscard]] Result<int> apply_exclusion_matte();

  /// Every solve (and extension) that succeeded is kept, oldest first, up to twenty.
  [[nodiscard]] const std::vector<SolveVersion>& solve_versions() const noexcept {
    return versions_;
  }
  /// Puts the camera, points and lens of a kept solve back as the current solution. The tracks are
  /// not touched. Marks the solve as out of date with the tracks, since they may have changed.
  [[nodiscard]] Status restore_solve_version(int index);
  /// The camera's focal length is known (pixels): the solve starts from it and, held, keeps it.
  void set_known_focal(double focal_px);
  /// The focal length is only roughly known (pixels): the solve starts from it and is free to move it.
  void set_approximate_focal(double focal_px);

  /// What the user entered about the camera body and lens: the sensor's size and the lens focal length,
  /// in millimetres (0 = not given). Kept with the project. The exports use the sensor size as given
  /// instead of guessing one from the image shape; `approximate` records that the focal length is a
  /// starting value, not a measurement.
  struct CameraEntry {
    double sensor_width_mm = 0.0;
    double sensor_height_mm = 0.0;
    double focal_mm = 0.0;
    bool approximate = false;
  };
  void set_camera_entry(const CameraEntry& entry);
  [[nodiscard]] CameraEntry camera_entry() const;
  /// Put the lens centre back in the middle of the image (Refine in 0.0.1 could walk it off). False when it was
  /// already there or there is no image. The solve is out of date afterwards.
  bool reset_lens_centre();

  /// The squeeze of the plate (anamorphic, or the pixel aspect of non-square video): fy / fx of the camera, 1 for square
  /// pixels. It is part of the camera from the moment the plate is opened, because the solve, the lens fit and the
  /// exports all depend on it. `source` says where it came from: "default" (nothing known: square), "metadata" (the
  /// plate's own PixelAspectRatio), "user", or "detected" (found in the tracks at a solve). Only a user value or the
  /// plate's metadata is treated as given; the others are guesses and stay flagged.
  struct SqueezeEntry {
    double value = 1.0;
    std::string source = "default";
    double confidence = 0.0;
  };
  [[nodiscard]] SqueezeEntry squeeze() const;
  /// Sets the squeeze (0.25 to 4). The vertical focal length is kept and the horizontal one follows; a solve made
  /// before is out of date.
  void set_squeeze(double value, const std::string& source, double confidence = 1.0);

  /// A depth pass the user brought, matched to plate frames by number (and an offset). The user says what its
  /// numbers mean (see DepthPassSpec). The setup is kept in the project; the files are read-only inputs while the pass
  /// is open. Nothing is made from it yet but the picture of it: everything derived later is an estimate.
  [[nodiscard]] Status set_depth_pass(const DepthPassSpec& spec);
  void clear_depth_pass();
  [[nodiscard]] const DepthPass* depth_pass() const {
    return depth_.get();
  }
  /// The setup kept in the project, also when its files could not be opened (a moved folder).
  [[nodiscard]] std::optional<DepthPassSpec> depth_pass_spec() const;
  /// Why a saved pass could not be reopened by `load` (empty when it was, or there is none).
  [[nodiscard]] const std::string& depth_pass_problem() const {
    return depth_problem_;
  }
  [[nodiscard]] Result<std::shared_ptr<const DepthMap>> depth_frame(int plate_frame) const;
  /// How the open depth pass agrees with the solved points, frame by frame (a scale per frame, the scale over the
  /// shot, jumps, and a likely mislabel). An estimate; changes nothing. An error when there is no pass or no solve yet.
  [[nodiscard]] Result<DepthAlignment> align_depth_pass() const;
  /// Per-track cues from the aligned pass: tracks the pass disagrees with, and tracks whose depth drifts against the
  /// static scene (a moving-object hint). Cues only; nothing in the solve or the tracks is changed.
  [[nodiscard]] Result<DepthTrackCues> depth_track_cues(const DepthAlignment& alignment) const;

  /// The focus distance and in-focus region the user gave, kept with the project (plate pixels). Nothing in the solve
  /// uses it; it feeds the scale report only.
  /// Opt in: the next solve also uses the depth pass as a weak cue (a log-depth term, see depth_term.hpp). Measured to
  /// help only when the lens is known and the tracks are weak, and to hurt when the pass is mislabelled, so the solve
  /// refuses it (and says why in its notes) unless the focal length is known, a solution exists to align the pass to,
  /// and the alignment check passes. Kept with the project.
  void set_depth_cue_in_solve(bool on);
  [[nodiscard]] bool depth_cue_in_solve() const;

  void set_focal_plane(const FocalPlaneInput& input);
  void clear_focal_plane();
  [[nodiscard]] std::optional<FocalPlaneInput> focal_plane() const;
  /// Every source of the world's scale next to the others (survey distances, the focus distance, the depth pass, the
  /// inferred priors), the best one named, and where they disagree. A report: the world is not rescaled.
  [[nodiscard]] ScaleReport scale_report() const;

  /// Where the lens distortion starts and how each term is treated (the Distortion page's settings, kept
  /// with the project). `start` is one rough value per lens term (model order; missing = neutral), `states`
  /// one of 0 fixed, 1 fine adjust, 2 unknown per term (empty: the first radial term unknown, the rest
  /// fixed). Every solve's lens step uses this, so what is set here feeds back into the solve.
  struct DistortionSetup {
    std::string model = "auto";  ///< "auto": brown_conrady for a spherical plate, anamorphic for a squeezed one
    std::vector<double> start;
    std::vector<int> states;
  };
  void set_distortion_setup(const DistortionSetup& setup);
  [[nodiscard]] DistortionSetup distortion_setup() const;
  /// Adjusts the distortion from the tracks of the current solution (see adjust_distortion), keeps the
  /// result as the current solution and as a version. `progress` hears every attempt; `cancel` keeps the best
  /// so far.
  /// `thorough`: the slow adjustment (adjust_distortion_thorough), the whole shot and every higher term.
  [[nodiscard]] Result<DistortionAdjustResult> fit_distortion(
      const std::function<void(const DistortionAttempt&)>& progress, const std::atomic<bool>* cancel,
      bool thorough = false);
  /// Checks whatever lens the project carries against its tracks (from any source), without changing it.
  [[nodiscard]] Result<DistortionCheck> distortion_check(const std::atomic<bool>* cancel = nullptr,
                                                         const Progress& progress = {}) const;
  /// Makes `lens` the project's lens (a lens file loaded on the Distortion page). The solve is then out of date.
  [[nodiscard]] Status use_lens(const ProjectLens& lens);
  /// The last adjustment made on this session (not saved with the project).
  [[nodiscard]] const std::optional<DistortionAdjustResult>& last_distortion() const noexcept {
    return distortion_last_;
  }

  /// A measured lens (from a grid). It is the starting point and soft prior of the next solve, not
  /// the answer: a lens re-mounted since the grid was shot sits a little differently, so the shot is
  /// allowed to move it and the report says by how much. Replaces the lens fit.
  /// `sigma` is how well the calibration pinned each parameter (see ProfileRefineOptions); empty
  /// when unknown.
  void set_lens_profile(std::optional<ProjectLens> profile, std::vector<double> sigma = {});
  /// Sets one term of the project's lens by hand (a solved value unlocked on the Distortion page). The lens keeps its
  /// model and the rest of its values; the solve is marked as edited. An error without a lens or out of range.
  [[nodiscard]] Status set_lens_parameter(int index, double value);
  [[nodiscard]] const std::optional<ProjectLens>& lens_profile() const noexcept {
    return profile_;
  }

  /// The frame as the camera saw it, or with the project's lens removed. Without a lens the two
  /// are the same image.
  [[nodiscard]] Result<std::shared_ptr<const ImageFrame>> frame_view(int frame,
                                                                     bool undistorted) const;
  /// Pixel position of a point of the plate in the undistorted image; the input when no lens.
  [[nodiscard]] Vec2 undistort_point(const Vec2& uv) const;
  /// Where a pixel of the undistorted plate lies on the plate as shot (pixel-index units). False with no lens or
  /// where the lens cannot say.
  [[nodiscard]] bool distorted_pixel(double x, double y, double& source_x, double& source_y) const;
  /// The same as distorted_pixel, made once for many calls (the lens model is built once): empty with no lens.
  [[nodiscard]] std::function<bool(double, double, double&, double&)> pixel_distortion() const;
  /// What the disk cache holds against the lens as it is now: frames on disk, and whether they were made with this
  /// lens (judged from the first frame on disk; frames are always made with one lens at a time).
  struct UndistortDiskState {
    int frames = 0;
    bool current = true;  ///< False: made with an earlier distortion solve (or another camera or plate)
    bool this_plate = false;  ///< The frames on disk were made from this project's plate
  };
  [[nodiscard]] UndistortDiskState undistort_disk_state() const;
  /// The undistorted frame for showing only: read back from the disk cache when it holds the frame (half float,
  /// often lossy DWAA), else made and written there. Never for tracking, solving, measuring or exporting: those
  /// read the plate (frame, frame_view), which never touch the cache. The cache holds the plate plus the project's
  /// overscan (undistort_overscan); `with_overscan` false gives the plate's own frame of it (the plate's size).
  [[nodiscard]] Result<std::shared_ptr<const ImageFrame>> undistorted_for_display(int frame,
                                                                                  bool with_overscan = false) const;

  // ----- Overscan of the undistorted plate -----
  /// The project's overscan for the undistorted plate, set on the Distortion page: pixels on every side, a share of
  /// the plate or the final size. Unset is automatic: the least that keeps every plate pixel (plate_overscan). Kept
  /// in the project file ("overscan"). The disk cache, the undistorted plate and the STMaps all use it (Export can
  /// override it for one export).
  [[nodiscard]] std::optional<OverscanSpec> overscan_spec() const;
  void set_overscan_spec(std::optional<OverscanSpec> spec);
  /// The project's overscan resolved against the plate: margins on each side (none without a plate, or automatic
  /// without a lens).
  [[nodiscard]] Overscan undistort_overscan() const;

  // ----- Undistorted plate cache on disk -----
  /// Undistorted frames written once and read back (EXR, half float; DWAA by default, small and quick to read),
  /// so playback through the camera does not undistort every frame again. A frame made with another lens, camera
  /// or plate is written over. Off when unset.
  struct UndistortDiskCache {
    std::filesystem::path folder;
    std::string compression = "dwaa";  ///< EXR compression: dwaa, dwab, zip, piz...
  };
  void set_undistort_disk_cache(std::optional<UndistortDiskCache> cache);
  [[nodiscard]] const std::optional<UndistortDiskCache>& undistort_disk_cache() const noexcept {
    return disk_cache_;
  }
  /// Names the lens, the camera and the plate the undistorted frames are made from (empty with no lens).
  [[nodiscard]] std::string undistort_key() const;
  /// The lens, camera, overscan and plate the key is made from, readable (written into each cached frame as
  /// LibreCam/lens).
  [[nodiscard]] std::string undistort_lens_text() const;
  /// The disk cache's file for a frame (empty when the cache is off).
  [[nodiscard]] std::filesystem::path undistort_cache_file(int frame) const;
  /// Whether the disk cache holds this frame for the lens as it is now.
  [[nodiscard]] bool undistort_cached(int frame) const;
  /// The disk cache's frame for the lens and overscan as they are now (the plate plus the overscan), read only:
  /// null when it is not there or was made otherwise. Never writes, so a background reader can use it.
  [[nodiscard]] std::shared_ptr<const ImageFrame> undistort_cache_read(int frame) const;
  /// Writes every frame of the sequence that the disk cache does not hold for this lens. Returns how many it wrote.
  [[nodiscard]] Result<int> fill_undistort_disk_cache(const Progress& progress, const std::atomic<bool>* cancel);
  /// What a background fill of the disk cache writes, taken from the project when it starts: the fill then never
  /// reads the project, so the user can go on working (and change the lens: the frames written are then out of date).
  struct UndistortCachePlan {
    int first = 0;
    int last = -1;
    std::string key;
    std::filesystem::path folder;
    std::shared_ptr<const LensModel> model;  ///< Owns warp.model
    LensWarp warp;
    /// The focal length per frame on a zoom (warp.source's focal length is then the frame's); empty: fixed.
    ZoomCurve zoom;
    ImageWriteOptions options;
  };
  [[nodiscard]] Result<UndistortCachePlan> undistort_cache_plan() const;
  /// Writes the plan's frames that are not on disk for its lens, a few at once; `on_frame(frame, done, total)` after
  /// each (from a worker thread). Safe to run on a thread of its own while the session is used: it reads only the
  /// plate. Opening another sequence, changing the frame range or the disk cache stops it first (and waits).
  [[nodiscard]] Result<int> fill_undistort_disk_cache(const UndistortCachePlan& plan,
                                                      const std::function<void(int, int, int)>& on_frame,
                                                      const std::atomic<bool>* cancel) const;
  /// Whether the distortion has been adjusted from the tracks in this project (kept with it).
  [[nodiscard]] bool distortion_adjusted() const;

  /// Untrackable sections, kept with the project: stretches of frames the user marked as impossible to track. Their
  /// observations take no part in the solve, Refine, the distortion adjustments or the error figures; the camera is
  /// solved on the frames either side and filled in across each section from the motion on both sides (see
  /// untrackable.hpp). Sorted, never overlapping.
  [[nodiscard]] std::vector<FrameSpan> untrackable_sections() const;
  /// Marks frames `first` to `last` untrackable (joined with any section they overlap or touch). Solve again to use it.
  Status add_untrackable_section(int first, int last);
  /// Removes the section that holds `frame`; false when none does.
  bool remove_untrackable_section_at(int frame);
  /// Removes every section; how many there were.
  int clear_untrackable_sections();
  /// Whether the camera on this frame was filled in (the frame is in an untrackable section and has a pose).
  [[nodiscard]] bool camera_interpolated(int frame) const;
  /// Removes the disk cache's frames (only files LibreCam wrote there). Returns how many; the bytes they took.
  int clear_undistort_disk_cache(std::uint64_t* bytes = nullptr);
  /// Frames and bytes in the disk cache folder now.
  [[nodiscard]] std::pair<int, std::uint64_t> undistort_disk_usage() const;
  /// The least overscan that keeps every plate pixel in the undistorted image, for the project's lens (see
  /// overscan_for_plate). Nothing without a lens, or when the plate's edge cannot all be undistorted.
  [[nodiscard]] std::optional<Overscan> plate_overscan() const;

  /// The same frames and markers through the lens again: for matching a render to the plate.
  [[nodiscard]] Result<ImageFrame> redistort(const ImageFrame& render, const Overscan& overscan = {}) const;

  /// Writes every frame of the plate with the lens removed as float EXR into `directory`, named
  /// like the plate's own files. For rendering CG against an ideal camera. The straight image is the plate
  /// plus `overscan` on each side. Returns the frames written. Needs a lens (solved or loaded); stops at
  /// `cancel`, leaving what was written.
  [[nodiscard]] Result<int> write_undistorted_plate(const std::filesystem::path& directory,
                                                    const Progress& progress = {},
                                                    const std::atomic<bool>* cancel = nullptr,
                                                    const Overscan& overscan = {}) const;
  /// Reads a sequence rendered on the undistorted plate (the plate's size plus `overscan`, the same overscan
  /// the undistorted plate was written with; a render at the plate's own size is taken as having none), puts
  /// the lens back and writes the result, always at the plate's size, into `directory`, so it lays over the
  /// original footage. Refuses to write into the folder it reads from.
  [[nodiscard]] Result<int> write_redistorted(const std::filesystem::path& render_spec,
                                              const std::filesystem::path& directory,
                                              const Progress& progress = {},
                                              const std::atomic<bool>* cancel = nullptr,
                                              const Overscan& overscan = {}) const;

  [[nodiscard]] SceneData scene() const;

  /// Run a registered exporter ("json", "csv", "chan", and the DCC ones) into `directory`. The
  /// lens goes out with its provenance, so a fitted or profile-derived lens is never presented as
  /// measured on this shot.
  /// `settings` are the exporter's own options ("fps", "scale", "rotation_order", "frames": [first,
  /// last], "convention"); exporters ignore the ones they do not use. The ground and the proxies go to the exporters
  /// that write geometry (USD, Alembic) unless "geometry" is false ("ground": false leaves out the ground only;
  /// "ground_scale" and "ground_lines" size it as the Ground menu does).
  [[nodiscard]] Result<std::vector<std::filesystem::path>> export_to(
      const std::string& exporter_id, const std::filesystem::path& directory,
      const nlohmann::json& settings = nlohmann::json::object()) const;
  [[nodiscard]] static std::vector<std::string> exporter_ids();
  /// The ground (unless `ground` is false) and every proxy as export_to hands them to the exporters, placed in the
  /// world turned by `level` (the turn export_to gives the camera and points). The ground is the 3D view's grid:
  /// `ground_scale` times its usual size, `ground_lines` cells from the middle to an edge (0: automatic).
  [[nodiscard]] std::vector<ExportGeometry> export_geometry(const Eigen::Matrix3d& level, bool ground = true,
                                                            double ground_scale = 1.0, int ground_lines = 0) const;

  /// A manual tracker starting at (x, y) on `frame`; the next track() follows it through the
  /// sequence. Returns its id, or an error outside the frame or without a sequence.
  [[nodiscard]] Result<int> add_tracker(int frame, double x, double y);
  /// Points added from now on get the pattern and search boxes this tracker has on `frame` (sizes only; an
  /// offset is a property of the point it was set on). Not saved with the project.
  [[nodiscard]] Status use_boxes_for_new_points(int tracker_id, int frame);

  /// Moves the tracker to `position` on `frame` and makes that frame a key the tracker will not
  /// overwrite. The frames between it and the keys on either side are left to be tracked again
  /// (`retrack`); until then they are not used. A bare imported track gets a tracker made from it.
  /// Frames before the first one extend the tracker back to there. Not an edit of `frame` outside
  /// the sequence.
  [[nodiscard]] Status set_tracker_position(int id, int frame, const Vec2& position);
  /// Removes a user key (not a start or end): the frame goes back to being tracked.
  [[nodiscard]] Status clear_tracker_key(int id, int frame);
  /// Undoes the last edit step of the trackers (a position, key, setting, merge, split, delete...).
  /// False when there is none.
  bool undo_edit();
  [[nodiscard]] bool can_undo() const noexcept {
    return !undo_.empty();
  }
  /// The number of the newest edit step made so far (it only grows), and of the step an undo would take back
  /// (0 when there is none). The window orders its parameter-box undo against these.
  [[nodiscard]] int edit_step_counter() const noexcept {
    return step_counter_;
  }
  [[nodiscard]] int undo_top_step() const noexcept {
    return undo_.empty() ? 0 : undo_.back().step;
  }
  /// Puts back the last step undone. Any new edit forgets what could be redone.
  bool redo_edit();
  [[nodiscard]] bool can_redo() const noexcept {
    return !redo_.empty();
  }
  /// Edits made between these two calls (they nest) undo and redo as one step: for an action the
  /// window applies to several points at once.
  void begin_edit_group();
  void end_edit_group();

  // ----- Whole-curve edits (see librecam/track_edit.hpp). Each is one undoable step. -----

  /// Joins the curves of `ids` into the first of them; the others are deleted. On frames more than
  /// one covers, keys beat results and the earlier point wins a tie. Returns the kept id.
  [[nodiscard]] Result<int> merge_tracks(const std::vector<int>& ids);
  /// Moves frames `range` of a point into a new point with the same settings. Returns its id.
  [[nodiscard]] Result<int> split_track(int id, FrameRange range);
  /// Exchanges the curves of two points; each keeps its name and settings.
  [[nodiscard]] Status swap_tracks(int a, int b);
  /// Moves the curves of `ids` by `delta` frames; positions that land outside the sequence are dropped.
  [[nodiscard]] Status shift_tracks(const std::vector<int>& ids, int delta);
  /// Replaces the frames of `range` that lie between keys of each point with a smooth curve through
  /// the keys (filled in). Returns how many frames were filled.
  [[nodiscard]] Result<int> fill_tracks(const std::vector<int>& ids, FrameRange range);
  /// Removes every position of a point but keeps the point, its name and settings.
  [[nodiscard]] Status clear_track_curve(int id);
  /// Reads 2D tracks from a file (see librecam/track_import.hpp) and adds each as a new point: its
  /// first and last positions are its start and end, the others tracked results it can be tracked
  /// again from. Positions outside the sequence are dropped. One undoable step; returns the new ids.
  [[nodiscard]] Result<std::vector<int>> import_tracks(const std::filesystem::path& file,
                                                       ExportCoordinates assumed);
  /// Tracks the tracker again between its keys. Returns how many frames got a result. Honours
  /// `cancel` like `track`.
  /// `direction` limits it to the frames after the anchors, before them, or both. Only frames inside
  /// the work range (when one is set) are read, so nothing runs past it.
  /// With a solved camera: every point's position on every frame is predicted from its 3D point, the
  /// camera and the lens, and frames the tracker lost or tracked badly are looked for there, from the
  /// nearest frame it tracked well. Returns how many frames were recovered. Keys set by hand and
  /// frames already tracked well are left alone; the solve is out of date afterwards.
  [[nodiscard]] Result<int> retrack_with_camera(const Progress& progress, const std::atomic<bool>* cancel);
  [[nodiscard]] Result<int> retrack(int id, const Progress& progress = {},
                                    const std::atomic<bool>* cancel = nullptr,
                                    track::TrackDirection direction = track::TrackDirection::kBoth);
  /// Follows the tracker one frame from `frame` (its position there is the start), forward or back,
  /// and keeps the result. Returns the new frame's position; an error when it was not found (the
  /// match was too weak) or the tracker has no position on `frame`. Undoable. Meant for stepping by
  /// hand: it reads only the two frames involved.
  [[nodiscard]] Result<Vec2> step_tracker(int id, int frame, bool forward);

  /// What tracking from the playhead did.
  struct SpanReport {
    int tracked = 0;           ///< Frames given a position.
    int next_key = -1;         ///< The key tracked towards (left as it is), or -1.
    bool reached_key = false;
    double closure_px = -1.0;  ///< How far from that key the track arrived.
    int enabled_again = 0;     ///< Frames that had been switched off and validated, so are on again.
  };
  /// Tracks `id` from its position on `frame` forward (or back) to the next key in that direction, or the
  /// end of the shot, and no further: the keys on both sides, and everything beyond them, are as they were.
  /// The key ahead is used to check where the track arrives, not changed. Frames that track are on in the
  /// solve again (a switched-off stretch that validates turns itself back on); frames that do not stay
  /// off. Undoable. Meant to run as the window's job (it reads the grey frames that job owns).
  [[nodiscard]] Result<SpanReport> track_from(int id, int frame, bool forward, const Progress& progress = {},
                                              const std::atomic<bool>* cancel = nullptr);
  /// What `fill_dead_frames` did over the points it was given.
  struct FillSummary {
    int filled = 0;  ///< Dead frames matched again from both sides and kept.
    int left = 0;    ///< Dead frames looked at whose two sides did not agree: still dead.
    int points = 0;  ///< Points that had any dead frame to look at.
  };
  /// Mends the frames of `ids` left dead between good frames (see track::fill_dead_frames): each is matched again
  /// from the frame before and the frame after, and kept only where both agree. One undoable step. Meant to run as the
  /// window's job.
  [[nodiscard]] Result<FillSummary> fill_dead_frames(const std::vector<int>& ids);
  /// Refine: one more bundle adjustment that starts from the cameras and points already solved (no new
  /// initialisation, so it is quick and the world, its alignment and its up stay where they are). Uses the
  /// tracks as they are now, minus those at weight 0 and any that have no solved point yet. Undo restores
  /// the earlier solution through the solve versions.
  /// A quick look after edits, without a solve: the cameras stay as they are, every solved point is
  /// triangulated again from its tracks as they are now, and the error of each track is measured anew.
  /// Returns how many points moved by more than a thousandth of a pixel's worth of the scene. The solve
  /// is still marked out of date; Solve or Refine makes it real.
  [[nodiscard]] Result<int> reestimate();
  /// `camera` says what Refine may change about the camera, as the Solve panel does for a solve: by default the
  /// pixel aspect and the lens centre are held as entered (a focal length the user gave is always held).
  [[nodiscard]] Result<SolveReport> refine(const std::atomic<bool>* cancel = nullptr, const CameraStates& camera = {},
                                           const Progress& progress = {}, bool hold_fixed_lens_terms = false);
  // ----- The world: where the solved camera and points sit, and proxy geometry in it -----

  /// x' = scale * R * x + t, with R from rotations about X, Y, then Z (degrees, applied in that order).
  [[nodiscard]] static Similarity world_transform(const Vec3& translate, const Vec3& rotate_degrees, double scale);
  /// Moves the camera, the points and the proxy geometry together by `move`. The picture is unchanged:
  /// every point still lands where it was seen. Undoable (`undo_world`). Needs a solve.
  [[nodiscard]] Status transform_world(const Similarity& move);
  /// A scan of the set (scan.hpp): read, thinned to one point per `voxel_m`, and kept with the project (its file, units
  /// and up; the file is read again when needed). Read-only: nothing is ever written to it.
  [[nodiscard]] Status load_scan(const std::filesystem::path& file, const ScanReadOptions& options = {},
                                 double voxel_m = 0.02);
  void clear_scan();
  /// The scan as loaded (thinned), read again from its file after a project is opened; null when there is none.
  [[nodiscard]] const ScanCloud* scan() const;
  /// Aligns the solved world to the scan, so the world, up and scale are the set's (metres, Z up, about the scan's
  /// own origin, which is kept with the project for the report). `pairs`: a solved point's tracker id and the same
  /// place in the scan (absolute metres, as scan() gives them); three or more, or none to refine an alignment made
  /// before. With `refine`, scaled registration of every solved point to the scan follows. Undoable with the world
  /// undo. A pairs-only alignment is estimated; a registered one is measured, its rms the uncertainty.
  [[nodiscard]] Result<ScanAlignment> align_to_scan(const std::vector<std::pair<int, Vec3>>& pairs, bool refine);
  /// Aligns the world to the ground, origin, axis and scale a spec names (three or more ground points
  /// make z = 0), and makes +Z, the side the cameras are on, up. Undoable. An error leaves everything as it was.
  [[nodiscard]] Status align_world(const AlignmentSpec& spec);
  /// Finds the ground in the solved points (the largest flat set with every camera on one side; see
  /// librecam::find_ground) and aligns the world to it as align_world does. Returns what was found. Undoable.
  /// `cameras_one_side` false: the camera may pass through the ground (a plane the cameras cross is a candidate).
  [[nodiscard]] Result<GroundGuess> find_ground(bool cameras_one_side = true);
  /// Puts an edited camera path in place of the solved one, frame by frame (frames not given keep
  /// their pose). Points and lens stay. Undoable with undo_world; solving again replaces it.
  [[nodiscard]] Status set_camera_poses(const std::vector<FramePose>& poses);
  /// One point sets the ground: the world moves so that the point is the origin (0, 0, 0). Undoable.
  [[nodiscard]] Status set_origin_at_point(int track_id);
  [[nodiscard]] bool undo_world();
  /// Undoes every world change since the solve (moves, turns, scale, alignments, flips, camera path edits):
  /// the world as the solve left it, with Z up. Returns how many steps were undone (0 when none).
  int reset_world();
  [[nodiscard]] bool can_undo_world() const noexcept {
    return !world_undo_.empty();
  }

  /// Surveyed (measured) world positions of points, kept with the project as a list of
  /// {track_id, position: [x, y, z], sigma, label}. Calc > World fits the world to them.
  void set_survey_points(nlohmann::json list);
  /// Whether Solve takes the survey points into the fit (default) or leaves them to Fit World.
  void set_survey_in_solve(bool on) { survey_in_solve_ = on; }
  [[nodiscard]] bool survey_in_solve() const { return survey_in_solve_; }
  [[nodiscard]] nlohmann::json survey_points() const;
  /// Measured facts about the scene besides survey points, kept with the project and used by every solve:
  /// {"distances": [{a, b, distance, sigma}], "planes": [{tracks, normal, offset, sigma}],
  ///  "axes": [{a, b, direction, sigma_degrees}], "coplanar": [{tracks, sigma_relative}]}. An empty object clears them.
  void set_constraints(nlohmann::json constraints);
  [[nodiscard]] nlohmann::json constraints() const;
  /// Marks these points as lying on one plane whose place is not known (a wall, the floor, a table top). Solve and
  /// Refine find that plane and pull the points towards it; it needs no survey and moves nothing else. Four or more
  /// different points; an error otherwise.
  [[nodiscard]] Status add_coplanar_group(const std::vector<int>& tracks);
  /// The coplanar groups, each a list of track ids, in the order they were added.
  [[nodiscard]] std::vector<std::vector<int>> coplanar_groups() const;
  /// Removes group `index` (as listed by coplanar_groups); false when there is none.
  bool remove_coplanar_group(int index);
  /// Replaces group `index`'s points (four or more, as when it was marked).
  Status set_coplanar_group(int index, const std::vector<int>& tracks);
  /// Takes the tracks out of every group that holds them; a group left with fewer than four points is removed (three
  /// points always lie on a plane). Returns how many groups changed; `removed`, when given, how many of them went.
  int remove_from_coplanar_groups(const std::vector<int>& tracks, int* removed = nullptr);
  /// The coplanar groups as constraints for a solve (points not in it are left out when it runs).
  [[nodiscard]] std::vector<CoplanarConstraint> coplanar_constraints() const;

  /// Proxy geometry ("locator", "plane" or "box") in the world, kept with the project.
  [[nodiscard]] std::vector<Dummy> dummies() const;
  /// Drops a proxy of `kind` of `size` on the solved 3D point of a track. Named after its kind.
  [[nodiscard]] Status add_dummy_at_point(const std::string& kind, int track_id, const Vec3& size);
  /// Adds proxy geometry on a solved point (or on the origin when `track_id` is negative), standing on it:
  /// a box or cone has its lowest face (a cone, its point) on the point, a mesh its base, a plane or locator
  /// the point itself. Up is +Y. `asset` is the file of a "mesh". The name is chosen and returned.
  [[nodiscard]] Result<std::string> add_proxy(const std::string& kind, int track_id, const Vec3& size,
                                              const std::string& asset = {});
  /// Scales a proxy by `factor` about its base, so it keeps standing where it stood.
  [[nodiscard]] Status scale_proxy(const std::string& name, double factor);
  /// Where a proxy stands: the point its base (a box, cone, cylinder or sphere: its lowest face) rests on, or the
  /// origin of a plane, locator or mesh.
  [[nodiscard]] std::optional<Vec3> proxy_base(const std::string& name) const;
  /// Moves a proxy so its base is at `base` (it keeps its turn and size).
  [[nodiscard]] Status move_proxy(const std::string& name, const Vec3& base);
  /// A proxy's turn as rotations about world X, then Y, then Z, in degrees (R = Rz * Ry * Rx).
  [[nodiscard]] std::optional<Vec3> proxy_rotation_degrees(const std::string& name) const;
  /// Turns a proxy to these rotations (X, then Y, then Z, degrees) about its base, so it keeps standing where it is.
  [[nodiscard]] Status set_proxy_rotation(const std::string& name, const Vec3& degrees);
  /// A copy of a proxy, beside the original (a little along its own X), named after its kind. Returns the name.
  [[nodiscard]] Result<std::string> duplicate_proxy(const std::string& name);
  /// A size that suits the shot for new proxy geometry: about 5 % of the typical distance from the camera to the
  /// solved points (1 when nothing is solved). The units are those of the solve, which are arbitrary unless the
  /// scale was set.
  [[nodiscard]] double suggested_proxy_size() const;
  /// Which way is up in the solved world: +Y once the world has been aligned to a ground, else the way the
  /// cameras are held (the average image-up direction). New proxies stand along it.
  [[nodiscard]] Vec3 up_direction() const;
  /// The angle in degrees between the chosen up and the way the cameras are held (their average image-up). Over 90
  /// the world is upside down for the camera: exports would show it upside down (unless the shot really is). Empty
  /// when nothing is solved.
  [[nodiscard]] std::optional<double> up_against_cameras_degrees() const;
  /// Chooses which way is up, saved with the project and carried along by world moves.
  void store_up(const Vec3& up);
  /// The solved point nearest the middle of the picture on `frame`, in front of the camera: where a new proxy
  /// goes when no point is picked. -1 when the frame has no camera or nothing is in front of it.
  [[nodiscard]] int point_in_view(int frame) const;
  /// Adds the geometry of an OBJ, FBX or Alembic file as a proxy standing on a solved point (the origin when
  /// `track_id` is negative), scaled to suit the scene (a tenth of how far the points spread); the size can be
  /// changed afterwards with scale_proxy. The file is read here and again whenever the scene is drawn.
  [[nodiscard]] Result<std::string> import_proxy(const std::filesystem::path& file, int track_id);
  /// Relabels only: the world is not turned, so exports (which follow the chosen up) show the camera upside down
  /// unless the shot was. The app uses make_up(-up_direction()) to turn the world over instead.
  /// Reverses which way is up (saved with the project, and kept through world moves): proxies standing on their
  /// points turn over about their base to stand the other way, the ground and the 3D view follow. The solve
  /// itself is not moved. Undoable with the world undo.
  [[nodiscard]] Status flip_up();
  /// Makes +Y the way the cameras are held: the world is turned by the smallest rotation that takes the
  /// average image-up direction of the cameras to +Y, and up is then +Y. Undoable with the world undo.
  [[nodiscard]] Status up_from_cameras();
  /// Makes `direction` (in the world as it is now) up: the world turns about the origin by the smallest rotation
  /// taking it to +Z, cameras, points and proxies together, so what is written out is the right way up too (Flip
  /// up only relabels). -Z turns the world over. Undoable with the world undo.
  [[nodiscard]] Status make_up(const Vec3& direction);
  /// Scene units: one world unit is one of these ("m" by default; see librecam::kSceneUnits).
  [[nodiscard]] std::string units() const {
    return project_units(project_);
  }
  /// Chooses the scene units. With `convert` (the default) the world is scaled so real sizes stay as they are
  /// (2 m becomes 200 cm); without, only the name changes. Unknown units are refused.
  [[nodiscard]] Status set_units(const std::string& unit, bool convert = true);
  /// Sizes a proxy on each of its own axes (world units), about its base: it keeps standing where it stood.
  [[nodiscard]] Status set_proxy_size(const std::string& name, const Vec3& size);
  /// Rotates the world about the origin by these angles in degrees (about X, then Y, then Z): to level or
  /// turn the ground. Undoable with the world undo.
  [[nodiscard]] Status rotate_world(const Vec3& degrees_xyz);
  [[nodiscard]] Status remove_dummy(const std::string& name);
  /// The edges of the proxy geometry as the solved camera sees it on `frame`, through the lens (or with
  /// the lens removed when `undistorted`): plate-pixel line segments, curved edges split into short
  /// pieces. Empty when the frame is not solved.
  [[nodiscard]] std::vector<std::pair<Vec2, Vec2>> proxy_lines_at(int frame, bool undistorted) const;

  /// How well each solved point is pinned: a first-order covariance of its 3D position given the
  /// solved cameras (the rays it was triangulated from), scaled by its own error at the solve (at
  /// least a tenth of a pixel). The camera's own uncertainty is not included. World units squared.
  struct PointCovariance {
    int track_id = 0;
    Vec3 position = Vec3::Zero();
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  };
  [[nodiscard]] std::vector<PointCovariance> point_covariances() const;
  /// The same, carried into the picture of `frame`: the outline of each point's `sigmas`-sigma
  /// ellipse around where the solve puts it, as plate-pixel segments.
  [[nodiscard]] std::vector<std::pair<Vec2, Vec2>> uncertainty_lines_at(int frame, bool undistorted,
                                                                        double sigmas = 2.0) const;

  // ----- Errors: how far each point lands from where it was seen, per frame -----

  struct TrackError {
    int id = 0;
    std::vector<std::pair<int, double>> by_frame;  ///< frame, reprojection error in pixels
  };
  /// Every solved point's error on every frame it is seen on, through the camera and the lens.
  [[nodiscard]] std::vector<TrackError> track_errors() const;
  /// A limit that can change along the shot: straight lines between (frame, pixels) points, flat
  /// beyond the first and last.
  using ErrorCurve = std::vector<std::pair<double, double>>;
  [[nodiscard]] static double error_limit(const ErrorCurve& curve, double frame);
  /// The points that go over the limit on some frame.
  [[nodiscard]] std::vector<int> tracks_over_error(const ErrorCurve& curve) const;
  struct TrimReport {
    int tracks = 0;  ///< Points that lost frames.
    int frames = 0;  ///< Frames switched off in all.
  };
  /// Switches off, in the solve, every frame of `ids` (all points when empty) whose error is over the
  /// limit; solve again to use it. One undoable step, however many points and frames it takes out.
  [[nodiscard]] TrimReport trim_by_error(const ErrorCurve& curve, const std::vector<int>& ids = {});

  /// Drops every key and result of the tracker after (`forward`) or before `frame`; the frame becomes
  /// a key to carry on from. The tracker must have a position on the frame. Undoable.
  [[nodiscard]] Status clear_tracker_range(int id, int frame, bool forward);
  /// Ends the tracker on `frame` (`on`), or removes its end so it can run on. Undoable.
  [[nodiscard]] Status set_tracker_end(int id, int frame, bool on);
  /// Starts the tracker on `frame` (`on`), or removes its start so it can run back. Undoable.
  [[nodiscard]] Status set_tracker_start(int id, int frame, bool on);
  /// What the tracker sees on `frame` (the tracking image), for showing it. Reads the frame if needed.
  [[nodiscard]] Result<track::GrayImage> tracking_gray(int frame);
  /// What the tracker sees of one frame, made without touching the tracking cache, so it may be
  /// called from the display's background reader while nothing changes the tracking image.
  [[nodiscard]] Result<track::GrayImage> tracking_view(int frame) const;
  /// Where a track sits on each frame from `first` to `last` that has a position, in plate pixels
  /// (undistorted when asked and a lens exists). For drawing motion paths.
  [[nodiscard]] std::vector<std::pair<int, Vec2>> track_path(int id, int first, int last,
                                                             bool undistorted) const;
  [[nodiscard]] Status set_track_weight(int id, double weight);
  /// "Do not track this point": a frozen point keeps its keys and samples exactly as they are, and
  /// tracking (track, retrack, track from here) leaves it out. Saved with the project; not undoable
  /// state of the point itself, only a flag.
  [[nodiscard]] Status set_track_frozen(int id, bool frozen);
  [[nodiscard]] bool track_frozen(int id) const;
  /// The shot's frame rate (frames a second; 24 until set). Kept with the project; playback and the
  /// exporters use it.
  [[nodiscard]] Status set_fps(double fps);

  // ----- Point groups: the camera's own scene (group 0) and object groups (rigid bodies that move) -----
  struct PointGroup {
    int id = 0;
    std::string name;
    int scale_a = 0;  ///< Two of its points whose distance is known (0: none).
    int scale_b = 0;
    double scale_distance = 0.0;
  };
  /// The object groups made so far (group 0, the camera's scene, is not listed). Saved with the project.
  [[nodiscard]] std::vector<PointGroup> point_groups() const;
  [[nodiscard]] Result<int> add_point_group(const std::string& name);
  /// Deletes the group; its points go back to the camera's scene.
  [[nodiscard]] Status remove_point_group(int id);
  /// Moves these points into the group (0: the camera's scene). One undo step.
  [[nodiscard]] Status assign_point_group(const std::vector<int>& tracker_ids, int group);
  /// A known size for an object: the distance between two of its points, in world units.
  [[nodiscard]] Status set_group_scale(int group, int track_a, int track_b, double distance);
  /// Known positions of object points in their object's own frame (a survey, a CAD or scan of the part), by tracker
  /// id. They fix the object's scale and frame, are held while it is refined, and place a hard surface whose tracks
  /// alone cannot be solved (four or more seen on a frame). Saved with the project.
  [[nodiscard]] std::map<int, Vec3> object_known_points() const;
  /// The focal length per frame from the last solve with a changing focal length (a zoom, or focus breathing), kept
  /// with the project; empty for a fixed focal length. Exports and the undistorted plate use it.
  [[nodiscard]] ZoomCurve zoom_curve() const;
  /// Where the shot's files go and what they are called, set by a pipeline plugin or by hand (pipeline_settings.hpp).
  [[nodiscard]] PipelineSettings pipeline_settings() const;
  /// Sets them (empty settings remove them). A template that cannot be filled in is refused, naming the field.
  [[nodiscard]] Status set_pipeline_settings(const PipelineSettings& settings);
  /// The camera's intrinsics on `frame`: the project's, with the focal length of the zoom curve when there is one.
  [[nodiscard]] Intrinsics intrinsics_at(int frame) const;
  /// Sets (or, with nothing, clears) a point's known position in its object's frame.
  [[nodiscard]] Status set_object_known_point(int track, const std::optional<Vec3>& position);
  /// Points that auto-track creates inside region `region` (0 is the first outline, 1.. the further ones) go
  /// to this group. Kept with the project.
  [[nodiscard]] Status set_region_group(std::size_t region, int group);
  [[nodiscard]] int region_group(std::size_t region) const;
  /// The object groups solved as moving rigid bodies against the solved camera. They are solved with the
  /// camera (Solve) and again, from the same tracks, if the world moves. Empty when there are none or the
  /// camera is not solved; `object_note()` says why an object could not be placed.
  [[nodiscard]] const std::vector<ObjectSolution>& object_solutions() const;
  [[nodiscard]] std::string object_note() const;
  /// Deforming objects (deform_object.hpp; face tracking): object group `group` solved as its rigid motion (the
  /// group's solved object) plus `options.modes` modes of deformation. Its known points (a landmarks plugin's rigid
  /// template, a survey) are taken as rigid along with `options.rigid_tracks`. The result is kept with the project
  /// until solved again or cleared; it does not follow later edits of the tracks by itself.
  [[nodiscard]] Result<DeformSolution> solve_deforming_group(int group, const DeformOptions& options = {});
  [[nodiscard]] std::optional<DeformSolution> deforming_group(int group) const;
  [[nodiscard]] Status clear_deforming_group(int group);
  /// Rotomation (articulated.hpp): the rig, the trackers bound to its joints and the animator's keys, kept with the
  /// project. Setting nothing removes it (and its solution).
  [[nodiscard]] std::optional<RotoSetup> rotomation_setup() const;
  [[nodiscard]] Status set_rotomation_setup(const std::optional<RotoSetup>& setup);
  /// Sets (or, with nothing, removes) a key: a joint's angles in degrees on a frame.
  [[nodiscard]] Status set_rotomation_key(int frame, int joint, const std::optional<Vec3>& angles_deg);
  /// Fits the rig over the frames (`last` below `first`: every solved frame) and keeps the result with the project.
  [[nodiscard]] Result<RotoSolution> solve_rig(int first = 0, int last = -1, const RotoOptions& options = {});
  /// The last fit, as JSON (roto_solution_to_json), or nothing.
  [[nodiscard]] std::optional<nlohmann::json> rotomation_solution() const;

  /// Markerless mocap (mocap.hpp, mocap_align.hpp): a clip from outside (BVH or LibreCam mocap JSON) put onto the
  /// tracks through the solved camera. The project keeps the file's path (read again when the project is opened; the
  /// file is only read), the bindings of trackers to joints and the alignment.
  [[nodiscard]] Status load_mocap(const std::filesystem::path& file);
  /// The loaded clip, or nothing (no clip, or its file can no longer be read).
  [[nodiscard]] const MocapClip* mocap_clip() const;
  [[nodiscard]] std::optional<std::filesystem::path> mocap_file() const;
  [[nodiscard]] std::vector<MocapBinding> mocap_bindings() const;
  /// Binds trackers to a joint (a joint below 0 unbinds them). Any alignment is kept until aligned again.
  [[nodiscard]] Status bind_mocap(const std::vector<int>& trackers, int joint);
  [[nodiscard]] Result<MocapAlignment> align_mocap(const MocapAlignOptions& options);
  struct MocapQuickOptions {
    std::string space = "auto";  ///< "world", "camera", or "auto" (the clip's own word, else camera).
    double units_scale = 0.0;    ///< Clip units to scene units; 0: from the clip's units, else its size (estimated).
    int search_frames = 24;      ///< Whole-frame offsets tried either side of the guess.
    bool correct_drift = true;
    double bind_px = 25.0;  ///< How near a tracker must stay to a joint to be bound to it.
  };
  /// Align with as little as possible: bind trackers by where the clip puts its joints (a camera clip needs none by
  /// hand; a world clip needs two or more), align, bind what else follows a joint, align again. The bindings found
  /// are kept.
  [[nodiscard]] Result<MocapAlignment> quick_align_mocap(const MocapQuickOptions& options);
  [[nodiscard]] std::optional<MocapAlignment> mocap_alignment() const;
  /// Writes the aligned clip into `folder` (an export folder): `<name>_mocap.bvh` for a BVH clip and
  /// `<name>_mocap_joints.json` and `<name>_mocap.usda` (a skeleton) for any, both in the exports' Y-up world (or Z up with `z_up`), scaled by `scale`,
  /// one frame per plate frame. Returns the file names written.
  [[nodiscard]] Result<std::vector<std::string>> export_mocap(const std::filesystem::path& folder,
                                                              const std::string& name, bool z_up = false,
                                                              double scale = 1.0);
  void clear_mocap();
  /// Corrects the aligned clip against its bound points, joint by joint (mocap_refine.hpp), and keeps the corrected
  /// motion with the project until the bindings or the alignment change. The scene's up and the frame rate are filled
  /// in from the session.
  [[nodiscard]] Result<MocapRefinement> refine_mocap(MocapRefineOptions options = {});
  [[nodiscard]] bool mocap_refined() const;
  void clear_mocap_refinement();
  /// Changes when the solved camera does: what was fitted in world coordinates is then out of date.
  [[nodiscard]] std::string camera_signature() const;
  /// Moves the mocap, rotomation and deforming fits through a move of the world (called by transform_world, whose
  /// undo covers them). `refinement_current`: the mocap refinement matched the camera before the move.
  void move_fits(const Similarity& move, bool refinement_current);
  /// The depth pass fused into a rough set, the lens taken out; kept (not saved) until the camera changes.
  [[nodiscard]] Result<DepthScene> build_depth_scene(const FusionOptions& options = {});
  [[nodiscard]] const DepthScene* depth_scene() const;
  /// One frame of the depth pass as a surface.
  [[nodiscard]] Result<DepthMesh> depth_mesh(int frame, const FusionOptions& options = {}) const;
  /// Scales the world so that one scene unit is the length the project's units say, given how many metres one unit
  /// is now (from a scale source). One undo step (undo_world); what was applied is kept with the project.
  [[nodiscard]] Status apply_scale(double metres_per_unit, const std::string& source, bool measured);
  [[nodiscard]] FusionOptions through_lens(FusionOptions options) const;
  /// Run after a solve; adds a note when the shot does not measure the focal length.
  void measure_focal(std::vector<std::string>& notes);
  /// The last solve's focal interval, while it still belongs to the project's focal length; nothing when the focal
  /// length was given.
  [[nodiscard]] std::optional<FocalReport> focal_report() const;
  /// The rig on `frame`: as fitted, else where its keys put it (nothing when they do not place the root).
  [[nodiscard]] std::optional<RigPose> rig_pose(int frame) const;
  /// Makes the rotomation rig from the loaded BVH clip as placed (refined when it is), keyed every `key_stride`
  /// frames, its bound points carried over (rig_export.hpp). Replaces the rig.
  [[nodiscard]] Status rig_from_clip(int key_stride = 12);
  /// Posing on the plate: turns the joint above `joint` so that `joint` comes under `uv`, and keys it on `frame`.
  [[nodiscard]] Status drag_rig_joint(int frame, int joint, const Vec2& uv, bool undistorted);
  /// `<name>_rig.bvh` and `<name>_rig.usda` in the camera exports' axes.
  [[nodiscard]] Result<std::vector<std::string>> export_rig(const std::filesystem::path& folder,
                                                            const std::string& name, bool z_up = false,
                                                            double scale = 1.0) const;
  /// `<name>_points.usda`: a deforming group's points per frame, as a USD point cache.
  [[nodiscard]] Result<std::vector<std::string>> export_deforming_points(int group, const std::filesystem::path& folder,
                                                                         const std::string& name, bool z_up = false,
                                                                         double scale = 1.0) const;
  /// The world turned into the exports' axes: Y up, or Z up.
  [[nodiscard]] Eigen::Matrix3d export_axes(bool z_up) const;
  /// The set scan in world coordinates, once the world is aligned to it.
  [[nodiscard]] std::optional<ScanCloud> scan_in_world() const;
  [[nodiscard]] std::vector<Vec3> scan_points(std::size_t at_most) const;
  /// How far the solved points are from the scan (QC).
  [[nodiscard]] Result<ScanCheck> scan_check(double reach_m = 0.5) const;
  /// Re-solves the camera with the points near the scan held to it. One undo step (undo_world).
  [[nodiscard]] Result<ScanSolve> solve_with_scan(const ScanSolveOptions& options = {});
  /// The clip in the solved world on one frame, or over every solved frame: refined when it has been, else aligned.
  [[nodiscard]] std::optional<MocapPose> mocap_pose(int frame) const;
  [[nodiscard]] MocapMotion mocap_motion() const;
  /// 2D joints a capture model saw on the same video (librecam-keypoints JSON) taken in as points already bound to
  /// the clip's joints (matched by name): their own group, never part of the camera solve, listed as proposals.
  struct MocapKeypointOptions {
    std::optional<double> offset;  ///< Plate frame of the file's first frame; else the alignment's, else the first.
    double min_confidence = 0.5;
    int min_samples = 5;
  };
  [[nodiscard]] Result<std::vector<int>> import_mocap_keypoints(const std::filesystem::path& file,
                                                                const MocapKeypointOptions& options);
  /// Groups whose points are on a body that is not rigid: never solved as a moving object.
  [[nodiscard]] std::set<int> nonrigid_groups() const;
  /// The project with its tracks as an ideal pinhole camera would have seen them (the solved lens taken out), for
  /// the fits that work in camera space (mocap, rotomation, deforming objects). The project itself keeps the plate's.
  [[nodiscard]] Project pinhole_project() const;
  /// Where a world point shows on `frame`'s plate (through the lens), or in the undistorted view; nothing when the
  /// frame is not solved or the point is behind the camera.
  [[nodiscard]] std::optional<Vec2> plate_point(int frame, const Vec3& world, bool undistorted) const;
  /// Object groups marked planar: their points lie on one flat surface (a screen, a sign, a wall) and are solved as a
  /// plane in 2D (planar_group.hpp), with no camera solve needed. Kept with the project.
  /// What an ML landmarks plugin (ml_plugin.hpp) found, taken in as a proposal: a new object group named
  /// `group_name`, a tracker per landmark (estimated: listed in ml_proposals(), never in the camera's scene), and the
  /// plugin's template as known points of the object, so the hard-surface solve places it (head tracking).
  struct LandmarkImport {
    int group = 0;
    std::vector<int> trackers;
    int known_points = 0;
  };
  [[nodiscard]] Result<LandmarkImport> import_landmarks(const MlPlugin& plugin, const LandmarkResult& result,
                                                        const std::string& group_name,
                                                        const LandmarkTrackerOptions& options = {});
  /// Trackers made from ML proposals, with the plugin id that made each.
  [[nodiscard]] std::map<int, std::string> ml_proposals() const;
  [[nodiscard]] std::vector<int> planar_groups() const;
  [[nodiscard]] Status set_group_planar(int group, bool planar);
  struct PlanarSolution {
    int group = 0;
    std::string name;
    PlanarReport report;
  };
  /// The planar groups solved from their trackers as they are now; solved again when a tracker changes.
  [[nodiscard]] const std::vector<PlanarSolution>& planar_solutions() const;
  /// Why a planar group could not be solved (one line per group); empty when all were.
  [[nodiscard]] std::string planar_note() const;
  /// Writes the group's corner pin (the bounds of its points, carried by the plane) as a Nuke CornerPin2D script,
  /// "<group>_cornerpin.nk", into `directory`, through the export folder's manifest. Settings: "frame_offset".
  [[nodiscard]] Result<std::filesystem::path> export_corner_pin(int group, const std::filesystem::path& directory,
                                                                const nlohmann::json& settings = nlohmann::json::object()) const;

  // ----- Roto masks (see librecam/roto.hpp): bezier shapes whose points are ignored. Each edit is one undoable
  // step; they are saved with the project. -----
  /// The masks, in the order they were made. Masks the project holds but cannot read are left out.
  [[nodiscard]] std::vector<RotoShape> roto_masks() const;
  /// One mask; unset when there is none with that id.
  [[nodiscard]] std::optional<RotoShape> roto_mask(int id) const;
  /// A new mask through `vertices` (at least three), keyed on `frame`. Returns its id.
  [[nodiscard]] Result<int> add_roto_mask(const std::vector<RotoVertex>& vertices, int frame,
                                          const std::string& name = {});
  /// Replaces the mask with the same id (its points, keys and settings).
  [[nodiscard]] Status update_roto_mask(const RotoShape& shape);
  [[nodiscard]] Status remove_roto_mask(int id);
  /// Tracks mask `id` from frame `from` towards `to` (either way) to the object under it, keying every point on
  /// every frame it reaches. One undoable step. Stops early, with the reason, when the object is lost.
  [[nodiscard]] Result<track::RotoTrackRun> track_roto_mask(int id, int from, int to, const Progress& progress = {},
                                                            const std::atomic<bool>* cancel = nullptr,
                                                            const track::RotoTrackOptions& options = {});
  /// Whether any switched-on mask covers `uv` on `frame`.
  [[nodiscard]] bool roto_covers_point(int frame, const Vec2& uv) const;
  /// Switches off, in every existing track, the frames a mask covers (one undoable step). Returns how many frames.
  [[nodiscard]] Result<int> apply_roto_masks();
  [[nodiscard]] double fps() const;
  /// A colour of the user's choosing for one point's marker ("#rrggbb"; empty goes back to the shared
  /// marker colours). Saved with the project. It colours only the drawing, never the solve.
  [[nodiscard]] Status set_track_colour(int id, const std::string& hex);
  [[nodiscard]] std::map<int, std::string> track_colours() const;
  /// Why a track is switched off ("vetting", "moving", "user"); empty when it is on. It is kept in
  /// the project file, so a track the command line switched off still says why.
  [[nodiscard]] std::string off_reason(int id) const;
  /// Switches a track back on for good, as the user's decision: its weight back (1 unless given),
  /// every frame on, the reason forgotten, and the checks do not judge it again.
  [[nodiscard]] Status accept_track(int id, double weight = 1.0);
  /// A deactivation or reactivation key: from `frame` to the end of the sequence the point is off
  /// (`active` false) or on in the solve. A later key says otherwise from there on, so a
  /// deactivation at one frame and a reactivation at a later one switches it off in between.
  [[nodiscard]] Status set_active_from(int id, int frame, bool active);
  [[nodiscard]] Status set_tracker_settings(int id, const TrackerSettings& settings);
  /// Sets the pattern and search boxes of a tracker to any rectangles (half sizes, pixels): the
  /// pattern at least 2 px each way and strictly inside the search box. Undoable.
  [[nodiscard]] Status set_tracker_regions(int id, const TrackerRegion& pattern,
                                           const TrackerRegion& search);
  /// Gives the key (or start/end) on `frame` its own boxes, used from there until the next key that
  /// has some. Same limits as set_tracker_regions. Undoable.
  [[nodiscard]] Status set_key_boxes(int id, int frame, const TrackerRegion& pattern,
                                     const TrackerRegion& search);
  /// Moves the pattern box away from the point on `frame` (which becomes a key if it is not one): the
  /// pattern is taken and matched `dx`, `dy` from the point, which stays where it is. Tracking from
  /// here on follows the pattern. Undoable.
  [[nodiscard]] Status set_pattern_offset(int id, int frame, double dx, double dy);
  /// Puts the pattern back on the point on `frame`: the frame becomes a key at the tracked
  /// position, so the next track takes a fresh pattern there. Undoable.
  [[nodiscard]] Status clear_pattern_offset(int id, int frame);
  /// Gives every key of the tracker the boxes in force on `frame`. Undoable.
  [[nodiscard]] Status copy_boxes_to_all_keys(int id, int frame);
  /// Changes only how the tracker finds its feature (pattern, marker/blob, corner); its boxes, keys
  /// and results are left as they are, so it can be switched while working and tracked on from
  /// here. Undoable.
  [[nodiscard]] Status set_tracker_mode(int id, TrackerMode mode);
  /// Re-locks a tracker onto its feature on `frame`: a marker or corner tracker snaps to the
  /// nearest spot or corner inside its search box, a pattern tracker keeps its position, and either
  /// way the frame becomes a key, so tracking from here starts afresh on what is there now.
  [[nodiscard]] Result<GrabReport> grab(int id, int frame);
  /// Where auto-track would place features on `frame` with these settings: the strongest corners,
  /// no two closer than the spacing, inside the margin tracking needs, at most `max_active` of
  /// them. Nothing is changed; it is the preview before a run.
  [[nodiscard]] Result<std::vector<Vec2>> preview_features(int frame,
                                                           const track::AutotrackSettings& settings);
  /// Told by the window while a job runs on another thread. The grey frames are that job's while it
  /// runs: nothing else may read, replace or let go of them, so those calls refuse until it ends.
  void set_working(bool working) noexcept { working_.store(working); }
  /// Switch a stretch of frames of one tracker off or on for the solve, keeping its samples.
  [[nodiscard]] Status set_frames_enabled(int id, FrameRange range, bool enabled);
  [[nodiscard]] const Tracker* tracker(int id) const;
  /// Positions or settings have changed since the last solve, so the solved scene is out of date.
  [[nodiscard]] bool edited_since_solve() const noexcept {
    return edited_;
  }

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

  /// Writes the project and everything the session holds besides it, so opening the file puts the
  /// work back as it was: tracking options and picture, work range, auto-track region, matte, kept
  /// solves, the solve's health summary and the lens profile.
  [[nodiscard]] Status save(const std::filesystem::path& path) const;
  /// Before a project file is written over: keeps a copy of it as it is now in "<file>.backups/", named
  /// "<name>.<UTC date-time>.json", unless the newest copy there is younger than `min_interval`, and keeps the newest
  /// `keep` copies (older ones are removed; only LibreCam projects are ever replaced or removed). Returns the copy made,
  /// or nothing when none was needed (no file yet, or a recent copy). Autosave writes into the project file every few
  /// seconds, so without these one bad step saved over it could not be gone back from.
  [[nodiscard]] static Result<std::optional<std::filesystem::path>> back_up_project_file(
      const std::filesystem::path& project, std::chrono::system_clock::time_point now, int keep = 20,
      std::chrono::seconds min_interval = std::chrono::minutes(5));
  /// Loads a project file. The sequence is opened separately (attach_sequence keeps what this restored).
  [[nodiscard]] Status load(const std::filesystem::path& path);
  /// A number that is the same for the same saved content and changes with anything `save` would
  /// write differently: for "has this changed since it was saved".
  [[nodiscard]] std::size_t save_fingerprint() const;

 private:
  [[nodiscard]] Project project_for_save() const;
  [[nodiscard]] nlohmann::json session_state() const;
  void restore_session_state(const nlohmann::json& state);
  [[nodiscard]] std::vector<Marker> markers_at_distorted(int frame) const;

  /// Auto-track limited to the region: starts features inside it on its frame and follows each both ways.
  [[nodiscard]] Result<TrackSummary> track_in_region(const track::AutotrackSettings& settings,
                                                     const Progress& progress,
                                                     const std::atomic<bool>* cancel);
  void record_version(const SolveReport& report);
  void note_off(int id, const std::string& reason);
  void forget_off(int id);
  [[nodiscard]] Tracker* ensure_tracker(int id);
  void refresh_track(const Tracker& tracker);
  void remember(int id);
  /// The id a new point gets.
  [[nodiscard]] int next_track_id() const;
  struct WorldUndo {
    std::vector<FramePose> poses;
    std::vector<PointEntry> points;
    nlohmann::json extra;
  };
  std::vector<WorldUndo> world_undo_;
  TrackerRegion default_pattern_{.half_width = 8.0, .half_height = 8.0};   ///< for new points
  TrackerRegion default_search_{.half_width = 32.0, .half_height = 32.0};
  mutable std::map<std::string, std::shared_ptr<const ProxyMesh>> mesh_cache_;  ///< By file; null: unreadable
  bool survey_in_solve_ = true;
  [[nodiscard]] std::optional<Vec2> project_through_lens(const Sophus::SE3d& pose, const Vec3& point) const;
  /// Gray images of frames `first`..`last` in `gray_`, reading what is not there yet.
  /// Keeps the grey copy of a frame somebody has just decoded, while it fits the budget: the plate is
  /// read from disk once, for the viewer and for the tracker together.
  void cache_gray(int f, const ImageFrame& image) const;
  [[nodiscard]] track::GrayImage gray_of(const ImageFrame& image) const;
  /// Empties the grey frames, sized for the open sequence.
  void reset_gray();
  /// Reads one frame into `gray_` when it is not there (no budget handling: the caller sized `gray_`).
  [[nodiscard]] Status read_gray_frame(int f);
  std::size_t gray_budget_floats_ = std::size_t{256} * 1024 * 1024;  ///< Cap on the tracker's read frames.
  [[nodiscard]] Status load_gray(int first, int last, const Progress& progress, double from,
                                 double to, const std::atomic<bool>* cancel);

  std::atomic<bool> working_{false};
  std::unique_ptr<ImageSource> source_;
  std::filesystem::path spec_;
  /// Indexed by frame, one entry for every frame number up to the last (empty where not read). The
  /// vector is never resized while frames are in use; entries are filled once under `gray_mutex_` by
  /// the tracker, or by whoever decoded the frame first (see `frame`), and let go only at the start of a job.
  mutable std::vector<track::GrayImage> gray_;
  mutable std::mutex gray_mutex_;
  std::vector<Vec2> region_outline_;    ///< Auto-track is limited to inside this (plate pixels).
  std::string input_space_;  ///< Colour space the footage was opened as, for the saved project.
  [[nodiscard]] bool in_any_region(const Vec2& p) const;
  std::vector<std::vector<Vec2>> region_more_;  ///< Further regions; features start in any region
  std::vector<Vec2> region_blocked_;    ///< Candidates the person removed; cleared with the region.
  int region_frame_ = -1;               ///< The frame the outline was drawn on; features start there.
  std::optional<FrameRange> track_range_;  ///< The work range for tracking.
  ProxySpec proxy_spec_;                ///< What the tracker sees; the default is plain luma.
  std::optional<ProxyMaker> proxy_maker_;  ///< Set only when proxy_spec_ is not the default.
  /// One point as it was before an edit. Entries with the same step undo and redo together.
  /// The solve as it stood: what Refine replaces, so one undo puts it back.
  struct SolveState {
    decltype(Project::poses) poses;
    decltype(Project::points) points;
    decltype(Project::lens) lens;
    decltype(Project::camera) camera;
    nlohmann::json world_up;  ///< The chosen up as it was stored (null: none)
    std::optional<HealthReport> health;
    bool edited = false;
  };
  struct Undo {
    int step = 0;
    int id = 0;
    std::optional<Tracker> tracker;  ///< Unset: there was no tracker.
    std::optional<Track> track;      ///< Unset: there was no track.
    std::shared_ptr<const SolveState> solve;  ///< Set: this record is the whole solve, not a point.
    /// Set: this record is the roto masks as they were (null JSON: there were none), not a point.
    std::shared_ptr<const nlohmann::json> masks;
  };
  [[nodiscard]] Undo snapshot_masks() const;
  [[nodiscard]] Undo snapshot_solve() const;
  /// A snapshot of what `like` records, as it is now (the solve, or its point).
  [[nodiscard]] Undo snapshot_like(const Undo& like) const;
  [[nodiscard]] Undo snapshot(int id) const;
  /// Puts a point back as a snapshot holds it.
  void restore(const Undo& state);
  /// Records a snapshot as part of the open step (or a step of its own) and forgets the redo list.
  void push_undo(Undo state);
  /// Takes back the last record of a step that turned out to change nothing.
  void drop_last_undo();
  void clear_undo();
  std::vector<Undo> redo_;
  int step_counter_ = 0;
  int open_step_ = 0;
  int group_depth_ = 0;
  std::shared_ptr<DepthPass> depth_;  ///< Open depth pass, if any; its files are registered as inputs.
  std::string depth_problem_;
  std::vector<SolveVersion> versions_;
  std::optional<UndistortDiskCache> disk_cache_;
  mutable std::string disk_cache_error_;  ///< Why the last cache frame could not be written (empty: it was)
  /// Undistort maps by lens, camera (the frame's focal length on a zoom), overscan and plate size, shared by every
  /// frame they fit (making one is most of an undistort). A few are kept.
  mutable std::mutex undistort_map_mutex_;
  mutable std::map<std::string, std::shared_ptr<const StmapGrid>> undistort_maps_;
  /// Writes one undistorted, overscanned frame to the disk cache with what it was made with.
  [[nodiscard]] Status write_undistort_cache_file(int frame_number, const ImageFrame& full) const;
  /// The depth pass as a weak cue for a solve or a refine, or null when it may not be used (why goes in `notes`); `used`
  /// says what was used when it is returned.
  [[nodiscard]] std::shared_ptr<DepthTerm> depth_cue(std::vector<std::string>& notes, std::string& used) const;
  /// The project as the solve sees it: the observations and the filled cameras of the untrackable sections taken out.
  [[nodiscard]] Project solvable(const Project& project) const;
  /// Fills the camera across every untrackable section of `project` (its poses) from the solved frames either side.
  /// Returns the frames filled.
  std::vector<int> fill_untrackable(Project& project) const;
  /// What a solve says about the untrackable sections: how many frames were filled, and a side that could not be
  /// placed with the rest.
  void note_untrackable(const Project& solved, const std::vector<int>& filled, std::vector<std::string>& notes) const;
  /// The disk cache file's options for the lens as it is now: compression and what the frame was made with.
  [[nodiscard]] ImageWriteOptions undistort_write_options() const;
  /// One writer per cache frame at a time (the viewer and a background fill): false when another holds it.
  [[nodiscard]] bool claim_disk_frame(int frame) const;
  void release_disk_frame(int frame) const;
  mutable std::mutex disk_claim_mutex_;
  mutable std::set<int> disk_claimed_;
  /// Background fills running now; stop_disk_fills asks them to stop and waits (before the plate source changes).
  mutable std::mutex disk_fill_mutex_;
  mutable std::condition_variable disk_fill_idle_;
  mutable int disk_fills_ = 0;
  mutable std::atomic<bool> disk_fill_stop_{false};
  void stop_disk_fills();
  /// The undistorted frame made fresh (no cache), as frame_view did before there was one.
  [[nodiscard]] Result<std::shared_ptr<const ImageFrame>> undistort_frame(int frame_number,
                                                                          const Overscan& overscan = {}) const;
  /// Writes the zoom curve of the health report into the project (or removes it after a fixed-focal solve).
  void keep_zoom();
  TrackingOptions tracking_options_;
  void watch(track::DriverOptions& driver);  ///< Make a run report its positions as live marks.
  mutable std::mutex live_mutex_;
  std::map<int, LiveMark> live_;
  std::map<int, LiveTrail> live_trails_;
  std::vector<track::GrayImage> matte_;  ///< Occluding matte per frame number, reduced; empty: none.
  std::filesystem::path matte_spec_;     ///< What the matte was read from; saved with the project.
  /// Switches off the frames of these tracks (every track when empty) that a roto mask covers; one undo step.
  int mask_off_frames(const std::set<int>& only);
  /// The occluding matte with the roto masks drawn in, one picture per frame up to `last` (empty where neither
  /// covers anything), for auto-track.
  [[nodiscard]] std::vector<track::GrayImage> exclusion_with_masks(int last) const;
  std::set<int> moving_judged_;          ///< Tracks already judged for moving by themselves.
  std::vector<Undo> undo_;
  bool edited_ = false;
  mutable std::vector<ObjectSolution> objects_;
  /// The mocap clip as read from the file the project names (session_mocap.cpp), and that file.
  mutable std::optional<MocapClip> mocap_clip_;
  mutable std::string mocap_clip_file_;
  std::optional<DepthScene> depth_scene_;
  void add_fits_to_scene(SceneData& out) const;
  void push_world_undo() {
    world_undo_.push_back(WorldUndo{project_.poses, project_.points, project_.extra});
  }
  mutable std::string objects_sig_ = "-";
  mutable std::string objects_note_;
  mutable std::vector<PlanarSolution> planar_;
  mutable std::optional<ScanCloud> scan_;
  mutable std::string planar_sig_ = "-";
  mutable std::string planar_note_;
  std::optional<DistortionAdjustResult> distortion_last_;
  Project project_;
  std::optional<HealthReport> health_;
  std::optional<ProjectLens> profile_;
  std::vector<double> profile_sigma_;
};

}  // namespace librecam
