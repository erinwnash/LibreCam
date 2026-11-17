#pragma once

#include <atomic>
#include <filesystem>
#include <functional>
#include <map>
#include <span>
#include <vector>

#include "librecam/result.hpp"
#include "librecam/track/driver.hpp"
#include "librecam/tracker.hpp"

namespace librecam::track {

struct AutotrackSettings {
  /// Features are added, up to `max_active`, whenever fewer than `min_active` are being tracked
  /// in the region on a detection frame.
  int min_active = 20;
  int max_active = 60;
  double min_distance_px = 12.0;  ///< Between a new feature and every other active one.
  int min_track_length = 5;       ///< Shorter tracks are thrown away.
  /// 0..1. A corner is a candidate when its strength is at least 10^(-4 * sensitivity) of the
  /// strongest in the frame: 0 takes only the very best, 1 nearly anything with texture.
  double sensitivity = 0.5;
  int search_interval = 1;    ///< Frames between detection passes.
  int image_scale = 1;        ///< Detect on the frame reduced by this whole factor.
  double pattern_half = 8.0;  ///< Pattern half size given to new trackers.
  double search_half = 8.0;   ///< Search half size given to new trackers.
  /// A short trial before a feature is kept: it is followed for this many frames and dropped when
  /// it does not hold (fewer than half of them matched, or a mean match score under `trial_min_score`),
  /// or when it is brighter and darker against its surroundings than a real mark is (a reflection or
  /// glint moving over the surface). 0 skips the trial.
  int trial_frames = 8;
  double trial_min_score = 0.85;
};

/// The settings for keeping about `target_points` features alive on an image of this size: the
/// target is the most held, and features are added as soon as it falls 15 % short. Everything
/// measured in pixels (spacing, pattern, search) is the value chosen for a 1920 wide image scaled to
/// the image's width, so 4K plates are not tracked with HD-sized windows; it never shrinks below
/// that HD value. The rest are the defaults.
[[nodiscard]] AutotrackSettings autotrack_settings_for(int image_width, int image_height,
                                                       int target_points);

enum class RegionKind {
  kWholeFrame,
  kMatteSequence,  ///< Inside where the matte image of the frame is over one half.
  kSplineMatte,    ///< Inside a closed spline through keyed control points.
};

struct AutotrackRegion {
  RegionKind kind = RegionKind::kWholeFrame;
  int point_group = 0;  ///< Given to every tracker the region creates.
  AutotrackSettings settings;
  /// kMatteSequence: one image per frame, frame-sized; the last is held for later frames.
  std::vector<GrayImage> mattes;
  /// kSplineMatte: control points per key frame (the same number on every key), interpolated
  /// linearly between keys and held outside them.
  std::map<int, std::vector<Vec2>> spline_keys;
  /// Frames in which the region is switched off: nothing is detected there and the region's
  /// tracks stop before them.
  std::vector<FrameRange> disabled;
  /// Occluding mattes (a moving object, say), one image per frame of any size: where a matte is
  /// over one half nothing is detected, and a feature that goes behind one has no result there (it
  /// is picked up again on the far side when `DriverOptions::reacquire` is on). The last matte is
  /// held for later frames. Empty means no occluder.
  std::vector<GrayImage> exclusion;
  /// Spots the person took out of the candidates they were shown: no feature is started within
  /// `blocked_radius_px` of one.
  std::vector<Vec2> blocked;
  double blocked_radius_px = 8.0;
};

struct AutotrackOptions {
  std::vector<AutotrackRegion> regions;
  unsigned seed = 0;       ///< Orders equally strong candidates.
  DriverOptions tracking;  ///< How features are followed (direction is always forward).
  int first_id = 1;        ///< New trackers are numbered from here, skipping ids in use.
  /// A feature whose forward and backward runs agree (within `vet_px`) takes the blend of the two as
  /// its track, which spreads whatever drift the one way built up over the whole length. One whose
  /// runs disagree by more than `vet_px` is not corrected: it is rejected (kept, switched off).
  bool correct_drift = true;
  /// Other pictures of the same frames (a band-pass, edges), indexed like the frames, that each new
  /// feature may be followed on instead: the trial runs on every picture and the one that holds
  /// best is the one the feature is followed on. Heavy: each is a whole extra copy of the shot.
  std::vector<std::span<const GrayImage>> pictures;
  /// Called on the calling thread before each frame is processed: the frame, the frame count
  /// and the trackers held so far.
  std::function<void(int frame, int frame_count, int trackers)> progress;
  /// Polled before each frame; true stops with a cancelled error and returns nothing.
  const std::atomic<bool>* cancel = nullptr;

  /// After the forward run, every new feature is followed back from the frame it was started on
  /// to the first frame, so a feature that appeared while the run went forward covers the frames
  /// before it too.
  bool backward_pass = false;
  /// Above 0: every new feature is then tracked both ways between its first and last frame and
  /// compared with itself; one whose forward and backward results disagree by more than this many
  /// pixels somewhere is reported in `AutotrackReport::rejected` (it is kept, for the caller to
  /// switch off, never deleted here).
  double vet_px = 0.0;
  int threads = 0;  ///< Workers for the backward pass and the vetting; 0 is one per core.
  /// Called on the calling thread while features are extended and vetted: how many are done.
  std::function<void(int done, int total)> vet_progress;
};

struct AutotrackReport {
  /// Manual trackers first (tracked from their anchors, in the order given), then the new ones
  /// in order of creation.
  std::vector<Tracker> trackers;
  int manual = 0;           ///< How many of `trackers` were handed in.
  int created = 0;          ///< New trackers kept.
  int discarded_short = 0;  ///< New trackers thrown away for being under the minimum length.
  int discarded_trial = 0;  ///< Candidates that did not hold up in the short trial.
  /// Stopped by the person part-way: `trackers` holds what was finished up to that point (nothing
  /// half-made), and the checks that come after the forward run were not carried out.
  bool cancelled = false;
  int on_other_picture = 0; ///< Features followed on a picture other than the main one.
  int extended_back = 0;    ///< Frames added by the backward pass, over all new trackers.
  /// Ids of new trackers the vetting did not trust (forward and backward results disagree).
  std::vector<int> rejected;
};

struct Feature {
  Vec2 position = Vec2::Zero();
  double strength = 0.0;  ///< Smaller eigenvalue of the gradient structure tensor.
};

/// Outline of a closed Catmull-Rom spline through `control`, as a polygon.
[[nodiscard]] std::vector<Vec2> spline_outline(std::span<const Vec2> control,
                                               int segments_per_span = 12);

/// Whether `position` on `frame` lies inside the region (and the region is switched on there).
[[nodiscard]] bool region_contains(const AutotrackRegion& region, int frame, const Vec2& position);

/// Corner candidates of one frame, strongest first, already thinned so that no two are closer
/// than `settings.min_distance_px`. Positions are in full-frame pixels.
[[nodiscard]] std::vector<Feature> detect_features(const GrayImage& image,
                                                   const AutotrackSettings& settings,
                                                   unsigned seed = 0);

/// Reads an occluding matte sequence for frames `first`..`last` of a plate, by frame number (a
/// shorter matte holds its first and last frames). Each frame is reduced to at most about 640 pixels
/// across and holds the brightest colour channel; above one half is the occluder. The result is
/// indexed by frame number, with the frames below `first` empty, and is meant for
/// `AutotrackRegion::exclusion`. An error when the sequence cannot be opened or holds no frames.
[[nodiscard]] Result<std::vector<GrayImage>> load_exclusion_matte(const std::filesystem::path& spec,
                                                                  int first, int last);

/// Detect and follow features through `frames` (indexed by frame number), keeping each region
/// stocked between its minimum and maximum. `manual` trackers are tracked from their own anchors
/// and count as active wherever they hold a usable position (so the autotracker fills in only
/// where they are absent, disabled or lost, and never doubles them). Deterministic for a seed.
[[nodiscard]] Result<AutotrackReport> autotrack(std::span<const GrayImage> frames,
                                                const AutotrackOptions& options,
                                                std::span<const Tracker> manual = {});

}  // namespace librecam::track
