#pragma once

// Tracks from an external dense matcher (RoMaV2, run as a separate Python process by the application).
// This is the matcher-independent part: the request the helper reads, the bytes each frame is sent as,
// the events it answers with, and the trackers its tracks become. Nothing here starts a process or
// touches a file. The protocol is described in tools/romav2/librecam_romav2.py.

#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/result.hpp"
#include "librecam/track/zncc.hpp"
#include "librecam/tracker.hpp"

namespace librecam::track {

inline constexpr int kDenseProtocolVersion = 1;

struct DenseRequest {
  int width = 0;
  int height = 0;
  std::vector<int> frames;  ///< Frame numbers, increasing; the frames are sent in this order.
  int target = 300;         ///< Points kept alive.
  double min_distance_px = 12.0;
  double min_certainty = 0.5;  ///< 0..1: a point below it is lost.
  double fb_px = 1.0;          ///< Forward-backward agreement in pixels; 0 is off.
  std::string setting = "precise";
  int min_track_length = 5;
};

/// The request as one line of JSON, newline included.
[[nodiscard]] std::string dense_request(const DenseRequest& request);

/// Black and white points for sending a sequence to the matcher: the 0.5th and 99.5th percentiles of
/// `reference`. One pair is used for every frame, so the frames stay comparable. Never equal.
[[nodiscard]] std::pair<float, float> matcher_levels(const GrayImage& reference);

/// The frame as 8-bit grey, row by row, `lo` black and `hi` white (clamped).
[[nodiscard]] std::vector<unsigned char> matcher_bytes(const GrayImage& image, float lo, float hi);

struct DensePoint {
  int frame = 0;
  Vec2 position = Vec2::Zero();  ///< LibreCam pixels (centre of the top-left pixel at 0).
  double certainty = 0.0;        ///< 0..1, the matcher's own.
};

struct DenseTrack {
  std::vector<DensePoint> points;  ///< Frames increasing.
};

struct DenseEvent {
  enum class Kind { kReady, kProgress, kTracks, kError };
  Kind kind = Kind::kReady;
  std::string message;  ///< kReady: the device; kError: what went wrong.
  int done = 0;         ///< kProgress
  int total = 0;
  int live = 0;
  std::vector<DenseTrack> tracks;  ///< kTracks
};

/// One line the helper wrote on its standard output.
[[nodiscard]] Result<DenseEvent> parse_dense_event(std::string_view line);

/// Trackers from dense tracks, numbered from `first_id`, each in `point_group`. A track shorter than
/// `min_track_length` frames (and never under two) is left out. The first frame is the start, the last
/// the end, the rest tracked; the matcher's certainty is kept as the per-frame quality.
[[nodiscard]] std::vector<Tracker> dense_trackers(std::span<const DenseTrack> tracks, int first_id,
                                                  int min_track_length, int point_group = 0);

}  // namespace librecam::track
