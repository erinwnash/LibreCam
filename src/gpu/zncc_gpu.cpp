#include "zncc_gpu.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <tuple>

#include "librecam/gpu/zncc_batch.hpp"
#include "parallel_for.hpp"

namespace librecam::gpu {

#ifdef LIBRECAM_HAVE_VULKAN
bool vulkan_zncc_scan(VulkanContext& context, const ZnccScanBatch& batch,
                      std::vector<ZnccScanResult>& out) {
  const std::size_t n = batch.count();
  const int hw = batch.half_w;
  const int hh = batch.half_h;
  if (batch.image == nullptr || hw < 1 || hh < 1 || hw > kMaxBatchHalfSize ||
      hh > kMaxBatchHalfSize || batch.search_w < 0 || batch.search_h < 0 || n == 0 ||
      batch.patterns.size() != n * (std::size_t{2U * static_cast<unsigned>(hw) + 1U} *
                                    std::size_t{2U * static_cast<unsigned>(hh) + 1U})) {
    return false;
  }
  struct Result {
    float score;
    std::int32_t index;
  };
  std::vector<Result> raw(n);
  const std::int32_t push[7] = {batch.width,    batch.height,  static_cast<std::int32_t>(n), hw, hh,
                                batch.search_w, batch.search_h};
  const KernelInput inputs[3] = {
      {batch.image, sizeof(float) * std::size_t{static_cast<unsigned>(batch.width)} *
                        std::size_t{static_cast<unsigned>(batch.height)}},
      {batch.patterns.data(), batch.patterns.size() * sizeof(float)},
      {batch.centres.data(), batch.centres.size() * sizeof(std::int32_t)}};
  const KernelOutput outputs[1] = {{raw.data(), raw.size() * sizeof(Result)}};
  if (!context.run("zncc", inputs, outputs, push, sizeof(push), static_cast<std::uint32_t>(n))) {
    return false;
  }
  const int dim_w = 2 * batch.search_w + 1;
  out.assign(n, ZnccScanResult{});
  for (std::size_t t = 0; t < n; ++t) {
    if (raw[t].index < 0) {
      continue;
    }
    out[t].valid = true;
    out[t].score = raw[t].score;
    out[t].x = batch.centres[2 * t] + raw[t].index % dim_w - batch.search_w;
    out[t].y = batch.centres[2 * t + 1] + raw[t].index / dim_w - batch.search_h;
  }
  return true;
}
#endif

std::vector<track::ZnccMatch> match_zncc_batch(Device& device, const track::GrayImage& reference,
                                               const track::GrayImage& target,
                                               std::span<const ZnccQuery> queries) {
  std::vector<track::ZnccMatch> matches(queries.size());

  // Size classes: queries sharing pattern and search sizes go to the device together.
  using SizeClass = std::tuple<int, int, int, int>;
  struct Member {
    std::size_t query;
    int base_x;
    int base_y;
  };
  std::map<SizeClass, std::pair<ZnccScanBatch, std::vector<Member>>> classes;
  std::vector<std::vector<float>> patterns(queries.size());
  std::vector<char> usable(queries.size(), 0);
  parallel_for(queries.size(), [&](std::size_t q) {
    const track::ZnccOptions& o = queries[q].options;
    usable[q] = track::normalised_zncc_pattern(reference, queries[q].reference_centre,
                                               o.pattern_half_width, o.pattern_half_height,
                                               patterns[q])
                    ? 1
                    : 0;
  });
  for (std::size_t q = 0; q < queries.size(); ++q) {
    if (usable[q] == 0) {
      continue;  // Not found, exactly as match_zncc reports it.
    }
    const ZnccQuery& query = queries[q];
    const track::ZnccOptions& o = query.options;
    const std::vector<float>& pattern = patterns[q];
    auto& [batch, members] = classes[SizeClass{o.pattern_half_width, o.pattern_half_height,
                                               o.search_half_width, o.search_half_height}];
    if (members.empty()) {
      batch.image = target.pixels.data();
      batch.width = target.width;
      batch.height = target.height;
      batch.half_w = o.pattern_half_width;
      batch.half_h = o.pattern_half_height;
      batch.search_w = o.search_half_width;
      batch.search_h = o.search_half_height;
    }
    const int base_x = static_cast<int>(std::lround(query.predicted.x()));
    const int base_y = static_cast<int>(std::lround(query.predicted.y()));
    batch.patterns.insert(batch.patterns.end(), pattern.begin(), pattern.end());
    batch.centres.push_back(base_x);
    batch.centres.push_back(base_y);
    members.push_back(Member{q, base_x, base_y});
  }

  for (auto& [key, entry] : classes) {
    auto& [batch, members] = entry;
    std::vector<ZnccScanResult> results;
    if (!device.zncc_scan(batch, results) || results.size() != members.size()) {
      if (!cpu_zncc_scan(batch, results)) {
        continue;
      }
    }
    parallel_for(members.size(), [&](std::size_t i) {
      const Member& m = members[i];
      const ZnccQuery& query = queries[m.query];
      const bool valid = results[i].valid;
      const Vec2 peak = valid ? Vec2(results[i].x, results[i].y) : Vec2(m.base_x, m.base_y);
      matches[m.query] = track::refine_zncc_peak(
          reference, query.reference_centre, target, peak,
          valid ? static_cast<double>(results[i].score) : -1.0, query.options);
    });
  }
  return matches;
}

}  // namespace librecam::gpu
