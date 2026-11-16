#include "klt_gpu.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <tuple>

#include "librecam/gpu/klt_batch.hpp"
#include "parallel_for.hpp"

namespace librecam::gpu {

#ifdef LIBRECAM_HAVE_VULKAN
bool vulkan_klt_batch(VulkanContext& context, const KltBatch& batch,
                      std::vector<KltBatchResult>& out) {
  const std::size_t n = batch.count();
  const int hw = batch.half_w;
  const int hh = batch.half_h;
  if (batch.image == nullptr || hw < 1 || hh < 1 || hw > kMaxBatchHalfSize ||
      hh > kMaxBatchHalfSize || n == 0) {
    return false;
  }
  const std::size_t npix = std::size_t{2U * static_cast<unsigned>(hw) + 1U} *
                           std::size_t{2U * static_cast<unsigned>(hh) + 1U};
  if (batch.patterns.size() != n * npix || batch.descent.size() != n * npix * 6 ||
      batch.hessian_inverse.size() != n * 36) {
    return false;
  }
  struct Raw {
    float warp[6];
    std::int32_t converged;
    std::int32_t iterations;
    float residual_rms;
    float score;
  };
  std::vector<Raw> raw(n);
  struct Push {
    std::int32_t width, height, count, half_w, half_h, max_iterations;
    float tolerance, max_scale, unit;
  };
  const Push push{batch.width, batch.height,         static_cast<std::int32_t>(n), hw,
                  hh,          batch.max_iterations, batch.tolerance_px,           batch.max_scale,
                  batch.unit};
  const KernelInput inputs[5] = {
      {batch.image, sizeof(float) * std::size_t{static_cast<unsigned>(batch.width)} *
                        std::size_t{static_cast<unsigned>(batch.height)}},
      {batch.patterns.data(), batch.patterns.size() * sizeof(float)},
      {batch.descent.data(), batch.descent.size() * sizeof(float)},
      {batch.hessian_inverse.data(), batch.hessian_inverse.size() * sizeof(float)},
      {batch.initial.data(), batch.initial.size() * sizeof(float)}};
  const KernelOutput outputs[1] = {{raw.data(), raw.size() * sizeof(Raw)}};
  if (!context.run("klt", inputs, outputs, &push, sizeof(push), static_cast<std::uint32_t>(n))) {
    return false;
  }
  out.assign(n, KltBatchResult{});
  for (std::size_t t = 0; t < n; ++t) {
    out[t].converged = raw[t].converged != 0;
    for (int k = 0; k < 6; ++k) {
      out[t].warp[k] = raw[t].warp[k];
    }
    out[t].iterations = raw[t].iterations;
    out[t].residual_rms = raw[t].residual_rms;
    out[t].score = raw[t].score;
  }
  return true;
}
#endif

std::vector<track::KltResult> track_klt_batch(Device& device, const track::GrayImage& reference,
                                              const track::GrayImage& target,
                                              std::span<const KltQuery> queries) {
  std::vector<track::KltResult> results(queries.size());
  using SizeClass = std::tuple<int, int, int, double, double>;
  struct Member {
    std::size_t query;
    double unit;
  };
  std::map<SizeClass, std::pair<KltBatch, std::vector<Member>>> classes;
  // The per-tracker host work (template, gradients, Hessian, and the fallback to the CPU tracker)
  // runs on all threads; the batches are then assembled in order.
  struct Prepared {
    int state = 0;  // 0 not found, 1 on the device, 2 done on the host
    track::KltTemplate tpl;
    Eigen::MatrixXd inverse;
  };
  std::vector<Prepared> prepared_all(queries.size());
  parallel_for(queries.size(), [&](std::size_t q) {
    const KltQuery& query = queries[q];
    const track::KltOptions& o = query.options;
    results[q].warp = query.initial;
    const bool device_path = o.model == track::WarpModel::kAffine &&
                             query.initial.perspective.norm() == 0.0 &&
                             o.half_width <= kMaxBatchHalfSize &&
                             o.half_height <= kMaxBatchHalfSize && o.max_iterations >= 1;
    if (!device_path) {
      results[q] = track::track_klt(reference, query.reference_centre, target, query.initial, o);
      prepared_all[q].state = 2;
      return;
    }
    Prepared& p = prepared_all[q];
    if (!track::prepare_klt_template(reference, query.reference_centre, o, p.tpl)) {
      return;  // track_klt returns the initial warp, not converged.
    }
    p.inverse = Eigen::LDLT<Eigen::MatrixXd>(p.tpl.hessian).solve(Eigen::MatrixXd::Identity(6, 6));
    p.state = 1;
  });
  for (std::size_t q = 0; q < queries.size(); ++q) {
    const KltQuery& query = queries[q];
    const track::KltOptions& o = query.options;
    if (prepared_all[q].state != 1) {
      continue;
    }
    const track::KltTemplate& prepared = prepared_all[q].tpl;
    const Eigen::MatrixXd& inverse = prepared_all[q].inverse;
    auto& [batch, members] = classes[SizeClass{o.half_width, o.half_height, o.max_iterations,
                                               o.tolerance_px, o.max_scale}];
    if (members.empty()) {
      batch.image = target.pixels.data();
      batch.width = target.width;
      batch.height = target.height;
      batch.half_w = o.half_width;
      batch.half_h = o.half_height;
      batch.max_iterations = o.max_iterations;
      batch.tolerance_px = static_cast<float>(o.tolerance_px);
      batch.max_scale = static_cast<float>(o.max_scale);
      batch.unit = static_cast<float>(prepared.unit);
    }
    for (Eigen::Index i = 0; i < prepared.centred_pattern.size(); ++i) {
      batch.patterns.push_back(static_cast<float>(prepared.centred_pattern(i)));
      for (Eigen::Index j = 0; j < 6; ++j) {
        batch.descent.push_back(static_cast<float>(prepared.descent(i, j)));
      }
    }
    for (Eigen::Index r = 0; r < 6; ++r) {
      for (Eigen::Index c = 0; c < 6; ++c) {
        batch.hessian_inverse.push_back(static_cast<float>(inverse(r, c)));
      }
    }
    const track::PatternWarp& w = query.initial;
    for (const double v : {w.linear(0, 0), w.linear(0, 1), w.linear(1, 0), w.linear(1, 1),
                           w.translation.x(), w.translation.y()}) {
      batch.initial.push_back(static_cast<float>(v));
    }
    members.push_back(Member{q, prepared.unit});
  }

  for (auto& [key, entry] : classes) {
    auto& [batch, members] = entry;
    std::vector<KltBatchResult> out;
    if (!device.klt_batch(batch, out) || out.size() != members.size()) {
      if (!cpu_klt_batch(batch, out)) {
        continue;
      }
    }
    for (std::size_t i = 0; i < members.size(); ++i) {
      track::KltResult& r = results[members[i].query];
      const KltBatchResult& b = out[i];
      r.converged = b.converged;
      r.iterations = b.iterations;
      r.residual_rms = b.residual_rms;
      r.score = b.score;
      r.warp.linear << b.warp[0], b.warp[1], b.warp[2], b.warp[3];
      r.warp.translation = Vec2(b.warp[4], b.warp[5]);
      r.warp.perspective = Vec2::Zero();
    }
  }
  return results;
}

}  // namespace librecam::gpu
