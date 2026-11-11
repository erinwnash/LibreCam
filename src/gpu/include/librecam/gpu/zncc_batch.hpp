// Batch ZNCC tracking on a Device: the exhaustive whole-pixel scan runs on the device (GPU when
// there is one), and the sub-pixel refinement is the CPU reference's own, so the result of a
// batch is the result of match_zncc up to ties in the scan.
#pragma once

#include <span>
#include <vector>

#include "librecam/gpu/device.hpp"
#include "librecam/track/zncc.hpp"

namespace librecam::gpu {

struct ZnccQuery {                       // Vec2 is librecam::Vec2.
  Vec2 reference_centre = Vec2::Zero();  ///< Pattern centre in the reference image.
  Vec2 predicted = Vec2::Zero();         ///< Where the search is centred.
  track::ZnccOptions options;
};

/// One match per query, in order. Queries of different pattern and search sizes are batched by
/// size class. Never fails: a device that cannot run the scan is replaced by its CPU twin.
[[nodiscard]] std::vector<track::ZnccMatch> match_zncc_batch(Device& device,
                                                             const track::GrayImage& reference,
                                                             const track::GrayImage& target,
                                                             std::span<const ZnccQuery> queries);

}  // namespace librecam::gpu
