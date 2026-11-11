// Batch affine KLT on a Device. The per-pattern template (gradients, Hessian) is built on the
// host with the CPU reference's own code; the iterations run on the device. Trackers the device
// path does not cover (translation or projective models, large patterns) go through track_klt.
#pragma once

#include <span>
#include <vector>

#include "librecam/gpu/device.hpp"
#include "librecam/track/klt.hpp"

namespace librecam::gpu {

struct KltQuery {
  Vec2 reference_centre = Vec2::Zero();
  track::PatternWarp initial;
  track::KltOptions options;
};

/// One result per query, in order, with the convergence flag of each. Never fails: a device that
/// cannot run the batch is replaced by its CPU twin.
[[nodiscard]] std::vector<track::KltResult> track_klt_batch(Device& device,
                                                            const track::GrayImage& reference,
                                                            const track::GrayImage& target,
                                                            std::span<const KltQuery> queries);

}  // namespace librecam::gpu
