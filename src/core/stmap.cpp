#include "librecam/stmap.hpp"

#include <cmath>
#include <limits>
#include <memory>
#include <utility>

namespace librecam {

namespace {

Error fail(const std::string& msg) {
  return Error{"stmap: " + msg};
}

bool valid_intrinsics(const Intrinsics& k) {
  return std::isfinite(k.fx) && std::isfinite(k.fy) && std::isfinite(k.cx) && std::isfinite(k.cy) &&
         k.fx > 0.0 && k.fy > 0.0;
}

}  // namespace

Result<Overscan> resolve_overscan(const OverscanSpec& spec, int width, int height) {
  if (width <= 0 || height <= 0) return fail("the plate size must be positive");
  switch (spec.mode) {
    case OverscanMode::kPixels: {
      if (!(spec.amount >= 0.0) || spec.amount > 1e6) return fail("the overscan must be 0 or more pixels");
      return Overscan(static_cast<int>(std::lround(spec.amount)));
    }
    case OverscanMode::kPercent: {
      if (!(spec.amount >= 0.0) || spec.amount > 1000.0) return fail("the overscan must be 0 % or more");
      const int x = static_cast<int>(std::lround(width * spec.amount / 200.0));
      const int y = static_cast<int>(std::lround(height * spec.amount / 200.0));
      return Overscan(x, y, x, y);
    }
    case OverscanMode::kSize: {
      if (spec.width < width || spec.height < height) {
        return fail("the final size " + std::to_string(spec.width) + " x " + std::to_string(spec.height) +
                    " is smaller than the plate (" + std::to_string(width) + " x " + std::to_string(height) + ")");
      }
      const int dx = spec.width - width;
      const int dy = spec.height - height;
      return Overscan(dx / 2, dy / 2, dx - dx / 2, dy - dy / 2);
    }
  }
  return fail("unknown overscan mode");
}

Intrinsics overscanned(const Intrinsics& k, const Overscan& margins) {
  Intrinsics out = k;
  out.cx += margins.left;
  out.cy += margins.top;
  return out;
}

Result<StmapGrid> build_stmap(const StmapRequest& rq) {
  if (rq.model == nullptr) return fail("no lens model");
  const int np = rq.model->parameter_count();
  if (rq.params.size() != static_cast<std::size_t>(np)) {
    return fail("parameter vector length does not match the lens model");
  }
  if (!rq.estimated.empty() && rq.estimated.size() != rq.params.size()) {
    return fail("estimated flags length does not match the parameter vector");
  }
  if (rq.width <= 0 || rq.height <= 0) return fail("grid size must be positive");
  if (!rq.overscan.valid()) return fail("overscan must be non-negative");
  if (!valid_intrinsics(rq.source_intrinsics) || !valid_intrinsics(rq.output_intrinsics)) {
    return fail("source and output intrinsics must be provided (finite, positive focal length)");
  }

  StmapMetadata meta;
  meta.lens_model_id = std::string(rq.model->id());
  meta.lens_model_version = rq.model->version();
  meta.kind = rq.kind;
  meta.base_width = rq.width;
  meta.base_height = rq.height;
  meta.overscan = rq.overscan.left;
  meta.margins = rq.overscan;
  meta.source_intrinsics = rq.source_intrinsics;
  meta.output_intrinsics = rq.output_intrinsics;
  const bool undistort = rq.kind == StmapKind::kUndistort;
  meta.source_width = rq.source_width > 0 ? rq.source_width : (undistort ? 0 : rq.width);
  meta.source_height = rq.source_height > 0 ? rq.source_height : (undistort ? 0 : rq.height);
  meta.output_width = rq.output_width > 0 ? rq.output_width : (undistort ? rq.width : 0);
  meta.output_height = rq.output_height > 0 ? rq.output_height : (undistort ? rq.height : 0);
  const int sample_w = undistort ? meta.source_width : meta.output_width;
  const int sample_h = undistort ? meta.source_height : meta.output_height;
  if (sample_w <= 0 || sample_h <= 0) return fail("size of the sampled image is required");
  for (int i = 0; i < np; ++i) {
    const bool est = rq.estimated.empty() ? true : static_cast<bool>(rq.estimated[i]);
    meta.parameters.push_back(StmapParam{
        .name = std::string(rq.model->parameter_name(i)), .value = rq.params[i], .estimated = est});
  }

  const int w = rq.width + rq.overscan.left + rq.overscan.right;
  const int h = rq.height + rq.overscan.top + rq.overscan.bottom;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  std::vector<float> pixels(static_cast<std::size_t>(w) * h * 4);
  for (int r = 0; r < h; ++r) {
    for (int c = 0; c < w; ++c) {
      // Continuous pixel-centre coordinate relative to the base frame.
      const Vec2 p(c - rq.overscan.left + 0.5, r - rq.overscan.top + 0.5);
      Vec2 target;
      bool ok = false;
      if (undistort) {
        const Vec2 u = pixel_to_normalized(rq.output_intrinsics, p);
        Vec2 d;
        if (rq.model->distort(rq.params.data(), u, d)) {
          target = normalized_to_pixel(rq.source_intrinsics, d);
          ok = true;
        }
      } else {
        const Vec2 d = pixel_to_normalized(rq.source_intrinsics, p);
        Vec2 u;
        if (rq.model->undistort(rq.params.data(), d, u)) {
          target = normalized_to_pixel(rq.output_intrinsics, u);
          ok = true;
        }
      }
      ok = ok && target.allFinite();
      float* px = &pixels[(static_cast<std::size_t>(r) * w + c) * 4];
      px[0] = ok ? static_cast<float>(target.x() / sample_w) : nan;
      px[1] = ok ? static_cast<float>(target.y() / sample_h) : nan;
      px[2] = 0.0F;
      px[3] = ok ? 1.0F : 0.0F;
    }
  }

  return StmapGrid{.metadata = std::move(meta), .width = w, .height = h, .rgba = std::move(pixels)};
}

}  // namespace librecam
