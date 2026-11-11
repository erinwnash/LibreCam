#pragma once

#include "librecam/geometry.hpp"
#include "librecam/track/zncc.hpp"
#include "librecam/tracker.hpp"

namespace librecam::track {

/// Settings shared by the modes that locate a feature afresh in every frame.
struct ModeOptions {
  int half_width = 8;  ///< Measurement window is (2 * half + 1) pixels each way.
  int half_height = 8;
  int search_half_width = 8;  ///< How far from the predicted position the feature may be.
  int search_half_height = 8;
  int max_iterations = 30;
  double tolerance_px = 1e-4;  ///< Iteration stops when a step is smaller than this.
  double min_contrast = 0.02;  ///< Marker: spot against surround. Corner: mean gradient length.
  double min_score = 0.5;      ///< A score below this is reported as not found.
};

struct FeatureLocation {
  bool found = false;
  Vec2 position = Vec2::Zero();
  /// Marker: correlation of the window with itself turned half a turn about the centre, 1 for a
  /// perfectly symmetric spot. Corner: 2 * l_min / (l_min + l_max) of the gradient structure
  /// tensor, 1 when the two edge directions carry equal energy and 0 for a single edge.
  double score = 0.0;
  int iterations = 0;
};

/// Centre of a symmetric uniform spot (light on dark or dark on light) near `predicted`. Nothing
/// is carried from frame to frame, so the result cannot drift. The spot must fit the window.
[[nodiscard]] FeatureLocation locate_marker(const GrayImage& image, const Vec2& predicted,
                                            const ModeOptions& options = {});

/// Apex of a corner or saddle near `predicted`: the point every nearby edge passes through.
/// Converges from a start within about half the window of the corner.
[[nodiscard]] FeatureLocation locate_corner(const GrayImage& image, const Vec2& predicted,
                                            const ModeOptions& options = {});

/// Window and search sizes taken from the tracker's regions.
[[nodiscard]] ModeOptions mode_options_for(const Tracker& tracker);

/// Locate the tracker's feature in one frame according to its mode. Pattern mode needs a
/// reference frame (see `track_sequence`) and is reported here as not found.
[[nodiscard]] FeatureLocation locate_feature(const Tracker& tracker, const GrayImage& image,
                                             const Vec2& predicted);

}  // namespace librecam::track
