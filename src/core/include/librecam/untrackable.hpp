#pragma once

// Untrackable sections of a shot: stretches of frames the user marks as impossible to track (a whip pan, a flash,
// something covering the lens). Their observations take no part in a solve; the camera is solved on the frames either
// side and a likely camera is filled in across each section from the motion on both sides.

#include <vector>

#include "librecam/project.hpp"

namespace librecam {

/// A stretch of frames, both ends included.
struct FrameSpan {
  int first = 0;
  int last = -1;
  [[nodiscard]] bool contains(int frame) const {
    return frame >= first && frame <= last;
  }
};

/// The spans sorted, overlapping or touching ones joined, empty ones dropped.
[[nodiscard]] std::vector<FrameSpan> normalised_spans(std::vector<FrameSpan> spans);

/// Whether a frame lies in any of the spans.
[[nodiscard]] bool in_spans(const std::vector<FrameSpan>& spans, int frame);

/// The project as a solve should see it: the observations and the camera poses inside the spans taken out.
[[nodiscard]] Project without_spans(const Project& project, const std::vector<FrameSpan>& spans);

/// Puts back into `solved` the observations of `original` inside the spans (a solve worked on a project without them),
/// for every track both have.
void restore_span_observations(Project& solved, const Project& original, const std::vector<FrameSpan>& spans);

/// Fills a camera pose for every frame of each span from the solved cameras outside the spans: between two solved
/// sides the camera centre follows a cubic that leaves and arrives with the motion of each side (its speed from the
/// nearest few solved frames), and the rotation does the same in the rotation's own space; a span at the start or the
/// end of the shot continues the nearest solved motion at constant speed. Poses already inside a span are replaced.
/// A span with no solved frame on either side gets nothing. Returns the frames filled, in order.
std::vector<int> interpolate_span_poses(std::vector<FramePose>& poses, const std::vector<FrameSpan>& spans);

}  // namespace librecam
