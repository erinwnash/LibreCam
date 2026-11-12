#include "tracking/proxy_panel.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <thread>
#include <utility>
#include <vector>

namespace librecam {

namespace {

constexpr std::array<double, 3> kRec709LumaWeights = {0.2126, 0.7152, 0.0722};

inline double hue_from_rgb(double r, double g, double b, double max, double delta) noexcept {
  if (delta <= 0.0) {
    return 0.0;
  }
  double h = 0.0;
  if (max == r) {
    h = (g - b) / delta;
    h -= 6.0 * std::floor(h / 6.0);
  } else if (max == g) {
    h = (b - r) / delta + 2.0;
  } else {
    h = (r - g) / delta + 4.0;
  }
  return h / 6.0;
}

inline double mix_pixel_value(const ProxySpec& spec, double r, double g, double b) noexcept {
  const double luma =
      kRec709LumaWeights[0] * r + kRec709LumaWeights[1] * g + kRec709LumaWeights[2] * b;
  const double s = spec.saturation;
  r = luma + s * (r - luma);
  g = luma + s * (g - luma);
  b = luma + s * (b - luma);
  const double max_val = std::max({r, g, b});
  const double min_val = std::min({r, g, b});
  const double delta = max_val - min_val;

  switch (spec.mix) {
    case MixKind::kWeights:
      return spec.weights[0] * r + spec.weights[1] * g + spec.weights[2] * b;
    case MixKind::kLuma:
      return luma;
    case MixKind::kRed:
      return r;
    case MixKind::kGreen:
      return g;
    case MixKind::kBlue:
      return b;
    case MixKind::kCb:
      return 0.5 + (b - luma) / 1.8556;
    case MixKind::kCr:
      return 0.5 + (r - luma) / 1.5748;
    case MixKind::kHsvHue:
    case MixKind::kHslHue:
      return hue_from_rgb(r, g, b, max_val, delta);
    case MixKind::kHsvSaturation:
      return max_val > 0.0 ? delta / max_val : 0.0;
    case MixKind::kHsvValue:
      return max_val;
    case MixKind::kHslSaturation: {
      const double l = 0.5 * (max_val + min_val);
      const double d = 1.0 - std::abs(2.0 * l - 1.0);
      return d > 0.0 ? delta / d : 0.0;
    }
    case MixKind::kHslLightness:
      return 0.5 * (max_val + min_val);
  }
  return luma;
}

std::vector<float> make_gaussian_kernel(double sigma, int& out_radius) {
  out_radius = std::max(1, static_cast<int>(std::ceil(3.0 * sigma)));
  const int size = 2 * out_radius + 1;
  std::vector<float> kernel(static_cast<std::size_t>(size));
  double total = 0.0;
  std::size_t idx = 0;
  for (int i = -out_radius; i <= out_radius; ++i, ++idx) {
    const double v = std::exp(-0.5 * (static_cast<double>(i * i)) / (sigma * sigma));
    kernel[idx] = static_cast<float>(v);
    total += v;
  }
  for (float& val : kernel) {
    val = static_cast<float>(static_cast<double>(val) / total);
  }
  return kernel;
}

void parallel_for(int start, int end, const std::function<void(int, int)>& fn) {
  const int total = end - start;
  if (total <= 0) {
    return;
  }
  const unsigned int hw = std::thread::hardware_concurrency();
  const unsigned int thread_count = std::clamp(hw, 1u, 8u);
  if (thread_count <= 1u || total < 64) {
    fn(start, end);
    return;
  }
  std::vector<std::thread> workers;
  workers.reserve(thread_count - 1);
  const int chunk = (total + static_cast<int>(thread_count) - 1) / static_cast<int>(thread_count);
  for (unsigned int t = 1; t < thread_count; ++t) {
    const int c_start = start + static_cast<int>(t) * chunk;
    const int c_end = std::min(end, c_start + chunk);
    if (c_start < c_end) {
      workers.emplace_back([&fn, c_start, c_end]() { fn(c_start, c_end); });
    }
  }
  const int c_end_0 = std::min(end, start + chunk);
  fn(start, c_end_0);

  for (auto& w : workers) {
    if (w.joinable()) {
      w.join();
    }
  }
}

std::vector<float> fast_blur(const std::vector<float>& in, int w, int h, double sigma) {
  int radius = 1;
  const std::vector<float> kernel = make_gaussian_kernel(sigma, radius);
  const float* k_ptr = kernel.data();
  const int k_size = 2 * radius + 1;
  const std::size_t count = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);
  std::vector<float> tmp(count);
  std::vector<float> out(count);

  // 1. Horizontal pass
  parallel_for(0, h, [&](int row_start, int row_end) {
    for (int y = row_start; y < row_end; ++y) {
      const float* in_row = in.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(w);
      float* tmp_row = tmp.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(w);

      // Left boundary
      const int left_end = std::min(radius, w);
      for (int x = 0; x < left_end; ++x) {
        float sum = 0.0f;
        std::size_t k_idx = 0;
        for (int i = -radius; i <= radius; ++i, ++k_idx) {
          const int sx = std::clamp(x + i, 0, w - 1);
          sum += k_ptr[k_idx] * in_row[sx];
        }
        tmp_row[x] = sum;
      }

      // Interior: unroll 4 at a time
      const int right_start = std::max(radius, w - radius);
      int x = left_end;
      for (; x + 3 < right_start; x += 4) {
        const float* p = in_row + x - radius;
        float s0 = 0.0f;
        float s1 = 0.0f;
        float s2 = 0.0f;
        float s3 = 0.0f;
        for (int i = 0; i < k_size; ++i) {
          const float k = k_ptr[i];
          s0 += k * p[i];
          s1 += k * p[i + 1];
          s2 += k * p[i + 2];
          s3 += k * p[i + 3];
        }
        tmp_row[x + 0] = s0;
        tmp_row[x + 1] = s1;
        tmp_row[x + 2] = s2;
        tmp_row[x + 3] = s3;
      }
      for (; x < right_start; ++x) {
        float sum = 0.0f;
        const float* p = in_row + x - radius;
        for (int i = 0; i < k_size; ++i) {
          sum += k_ptr[i] * p[i];
        }
        tmp_row[x] = sum;
      }

      // Right boundary
      for (int rx = right_start; rx < w; ++rx) {
        float sum = 0.0f;
        std::size_t k_idx = 0;
        for (int i = -radius; i <= radius; ++i, ++k_idx) {
          const int sx = std::clamp(rx + i, 0, w - 1);
          sum += k_ptr[k_idx] * in_row[sx];
        }
        tmp_row[rx] = sum;
      }
    }
  });

  // 2. Vertical pass (cache-friendly contiguous row accumulation)
  parallel_for(0, h, [&](int row_start, int row_end) {
    for (int y = row_start; y < row_end; ++y) {
      float* out_row = out.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(w);
      const int top_bound = y - radius;
      const int bottom_bound = y + radius;

      if (top_bound >= 0 && bottom_bound < h) {
        const float k0 = k_ptr[0];
        const float* first_row =
            tmp.data() + static_cast<std::size_t>(top_bound) * static_cast<std::size_t>(w);
        for (int x = 0; x < w; ++x) {
          out_row[x] = k0 * first_row[x];
        }
        std::size_t k_idx = 1;
        for (int i = -radius + 1; i <= radius; ++i, ++k_idx) {
          const float k = k_ptr[k_idx];
          const float* row_ptr =
              tmp.data() + static_cast<std::size_t>(y + i) * static_cast<std::size_t>(w);
          for (int x = 0; x < w; ++x) {
            out_row[x] += k * row_ptr[x];
          }
        }
      } else {
        const int sy0 = std::clamp(y - radius, 0, h - 1);
        const float k0 = k_ptr[0];
        const float* first_row =
            tmp.data() + static_cast<std::size_t>(sy0) * static_cast<std::size_t>(w);
        for (int x = 0; x < w; ++x) {
          out_row[x] = k0 * first_row[x];
        }
        std::size_t k_idx = 1;
        for (int i = -radius + 1; i <= radius; ++i, ++k_idx) {
          const float k = k_ptr[k_idx];
          const int sy = std::clamp(y + i, 0, h - 1);
          const float* row_ptr =
              tmp.data() + static_cast<std::size_t>(sy) * static_cast<std::size_t>(w);
          for (int x = 0; x < w; ++x) {
            out_row[x] += k * row_ptr[x];
          }
        }
      }
    }
  });

  return out;
}

std::vector<float> fast_sobel(const std::vector<float>& in, int w, int h) {
  const std::size_t count = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);
  std::vector<float> out(count);

  const auto at = [&](int x, int y) noexcept -> float {
    return in[static_cast<std::size_t>(std::clamp(y, 0, h - 1)) * static_cast<std::size_t>(w) +
              static_cast<std::size_t>(std::clamp(x, 0, w - 1))];
  };

  parallel_for(0, h, [&](int row_start, int row_end) {
    for (int y = row_start; y < row_end; ++y) {
      float* out_row = out.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(w);
      if (y > 0 && y < h - 1) {
        // Left column
        {
          const int x = 0;
          const float gx = (at(x + 1, y - 1) + 2.0f * at(x + 1, y) + at(x + 1, y + 1) -
                            at(x - 1, y - 1) - 2.0f * at(x - 1, y) - at(x - 1, y + 1)) *
                           0.125f;
          const float gy = (at(x - 1, y + 1) + 2.0f * at(x, y + 1) + at(x + 1, y + 1) -
                            at(x - 1, y - 1) - 2.0f * at(x, y - 1) - at(x + 1, y - 1)) *
                           0.125f;
          out_row[x] = std::sqrt(gx * gx + gy * gy);
        }
        // Interior columns: pure contiguous row pointer streaming
        const float* prev_row =
            in.data() + static_cast<std::size_t>(y - 1) * static_cast<std::size_t>(w);
        const float* cur_row =
            in.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(w);
        const float* next_row =
            in.data() + static_cast<std::size_t>(y + 1) * static_cast<std::size_t>(w);

        for (int x = 1; x < w - 1; ++x) {
          const float gx = (prev_row[x + 1] + 2.0f * cur_row[x + 1] + next_row[x + 1] -
                            prev_row[x - 1] - 2.0f * cur_row[x - 1] - next_row[x - 1]) *
                           0.125f;
          const float gy = (next_row[x - 1] + 2.0f * next_row[x] + next_row[x + 1] -
                            prev_row[x - 1] - 2.0f * prev_row[x] - prev_row[x + 1]) *
                           0.125f;
          out_row[x] = std::sqrt(gx * gx + gy * gy);
        }
        // Right column
        if (w > 1) {
          const int x = w - 1;
          const float gx = (at(x + 1, y - 1) + 2.0f * at(x + 1, y) + at(x + 1, y + 1) -
                            at(x - 1, y - 1) - 2.0f * at(x - 1, y) - at(x - 1, y + 1)) *
                           0.125f;
          const float gy = (at(x - 1, y + 1) + 2.0f * at(x, y + 1) + at(x + 1, y + 1) -
                            at(x - 1, y - 1) - 2.0f * at(x, y - 1) - at(x + 1, y - 1)) *
                           0.125f;
          out_row[x] = std::sqrt(gx * gx + gy * gy);
        }
      } else {
        // Boundary rows
        for (int x = 0; x < w; ++x) {
          const float gx = (at(x + 1, y - 1) + 2.0f * at(x + 1, y) + at(x + 1, y + 1) -
                            at(x - 1, y - 1) - 2.0f * at(x - 1, y) - at(x - 1, y + 1)) *
                           0.125f;
          const float gy = (at(x - 1, y + 1) + 2.0f * at(x, y + 1) + at(x + 1, y + 1) -
                            at(x - 1, y - 1) - 2.0f * at(x, y - 1) - at(x + 1, y - 1)) *
                           0.125f;
          out_row[x] = std::sqrt(gx * gx + gy * gy);
        }
      }
    }
  });

  return out;
}

}  // namespace

const char* to_string(ProxyScope scope) {
  switch (scope) {
    case ProxyScope::kGlobal:
      return "global";
    case ProxyScope::kPerTracker:
      return "per_tracker";
  }
  return "global";
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------

SetGlobalProxyCommand::SetGlobalProxyCommand(std::optional<ProxySpec> before,
                                             std::optional<ProxySpec> after)
    : Command(Kind::kNone), before_(std::move(before)), after_(std::move(after)) {}

void SetGlobalProxyCommand::do_edit(Project& project) const {
  project.proxy = after_;
}

void SetGlobalProxyCommand::undid_on(Project& project) const {
  project.proxy = before_;
}

SetTrackerChannelFilterCommand::SetTrackerChannelFilterCommand(int tracker_id, ChannelFilter before,
                                                               ChannelFilter after)
    : Command(Kind::kTrackDrag), tracker_id_(tracker_id), before_(before), after_(after) {}

void SetTrackerChannelFilterCommand::do_edit(Project& project) const {
  for (auto& t : project.trackers) {
    if (t.id == tracker_id_) {
      t.channel = after_;
      break;
    }
  }
}

void SetTrackerChannelFilterCommand::undid_on(Project& project) const {
  for (auto& t : project.trackers) {
    if (t.id == tracker_id_) {
      t.channel = before_;
      break;
    }
  }
}

SetTrackerProxySpecCommand::SetTrackerProxySpecCommand(
    int tracker_id, std::optional<ProxySpec> before_spec, std::optional<ProxySpec> after_spec,
    ChannelFilter before_chan, ChannelFilter after_chan,
    std::function<void(int, std::optional<ProxySpec>)> apply_spec_cb)
    : Command(Kind::kTrackDrag),
      tracker_id_(tracker_id),
      before_spec_(std::move(before_spec)),
      after_spec_(std::move(after_spec)),
      before_chan_(before_chan),
      after_chan_(after_chan),
      apply_spec_cb_(std::move(apply_spec_cb)) {}

void SetTrackerProxySpecCommand::do_edit(Project& project) const {
  for (auto& t : project.trackers) {
    if (t.id == tracker_id_) {
      t.channel = after_chan_;
      break;
    }
  }
  if (apply_spec_cb_) {
    apply_spec_cb_(tracker_id_, after_spec_);
  }
}

void SetTrackerProxySpecCommand::undid_on(Project& project) const {
  for (auto& t : project.trackers) {
    if (t.id == tracker_id_) {
      t.channel = before_chan_;
      break;
    }
  }
  if (apply_spec_cb_) {
    apply_spec_cb_(tracker_id_, before_spec_);
  }
}

// ---------------------------------------------------------------------------
// ProxyPanel Implementation
// ---------------------------------------------------------------------------

ProxyPanel::ProxyPanel(Project& project, EditStack* edit_stack, SelectionModel* selection,
                       LibreCam::JobSystem* job_system)
    : project_(project), edit_stack_(edit_stack), selection_(selection), job_system_(job_system) {
  if (selection_) {
    selection_->observe([this]() { on_selection_changed(); });
    if (selection_->selected_track().has_value()) {
      target_tracker_id_ = selection_->selected_track();
    }
  }
}

ProxyPanel::~ProxyPanel() {
  wait();
}

ProxyPanel::ProxyPanel(ProxyPanel&& other) noexcept
    : project_(other.project_),
      edit_stack_(other.edit_stack_),
      selection_(other.selection_),
      job_system_(other.job_system_),
      scope_(other.scope_),
      target_tracker_id_(other.target_tracker_id_),
      follow_selection_(other.follow_selection_),
      tracker_overrides_(std::move(other.tracker_overrides_)),
      frame_(std::move(other.frame_)),
      auto_update_preview_(other.auto_update_preview_),
      is_updating_(other.is_updating_.load()),
      active_job_id_(other.active_job_id_),
      last_preview_(std::move(other.last_preview_)),
      preview_callback_(std::move(other.preview_callback_)) {}

ProxyPanel& ProxyPanel::operator=(ProxyPanel&& other) noexcept {
  if (this != &other) {
    wait();
    edit_stack_ = other.edit_stack_;
    selection_ = other.selection_;
    job_system_ = other.job_system_;
    scope_ = other.scope_;
    target_tracker_id_ = other.target_tracker_id_;
    follow_selection_ = other.follow_selection_;
    tracker_overrides_ = std::move(other.tracker_overrides_);
    frame_ = std::move(other.frame_);
    auto_update_preview_ = other.auto_update_preview_;
    is_updating_.store(other.is_updating_.load());
    active_job_id_ = other.active_job_id_;
    last_preview_ = std::move(other.last_preview_);
    preview_callback_ = std::move(other.preview_callback_);
  }
  return *this;
}

void ProxyPanel::on_selection_changed() {
  if (!selection_ || !follow_selection_) {
    return;
  }
  const auto picked = selection_->selected_track();
  if (picked.has_value()) {
    target_tracker_id_ = picked;
    if (scope_ == ProxyScope::kPerTracker) {
      maybe_trigger_preview();
    }
  }
}

void ProxyPanel::maybe_trigger_preview() {
  if (auto_update_preview_ && has_frame()) {
    (void)update_preview();
  }
}

Tracker* ProxyPanel::find_tracker(int id) {
  for (auto& t : project_.trackers) {
    if (t.id == id) {
      return &t;
    }
  }
  return nullptr;
}

const Tracker* ProxyPanel::find_tracker(int id) const {
  for (const auto& t : project_.trackers) {
    if (t.id == id) {
      return &t;
    }
  }
  return nullptr;
}

void ProxyPanel::set_scope(ProxyScope scope) {
  if (scope_ == scope) {
    return;
  }
  scope_ = scope;
  maybe_trigger_preview();
}

void ProxyPanel::set_target_tracker_id(std::optional<int> id) {
  if (target_tracker_id_ == id) {
    return;
  }
  target_tracker_id_ = id;
  if (scope_ == ProxyScope::kPerTracker) {
    maybe_trigger_preview();
  }
}

ProxySpec ProxyPanel::global_spec() const {
  return project_.proxy.value_or(ProxySpec{});
}

void ProxyPanel::set_global_spec(const ProxySpec& spec) {
  const std::optional<ProxySpec> before = project_.proxy;
  const std::optional<ProxySpec> after = spec;
  project_.proxy = after;
  if (edit_stack_) {
    edit_stack_->record(project_, std::make_unique<SetGlobalProxyCommand>(before, after));
  }
  if (scope_ == ProxyScope::kGlobal) {
    maybe_trigger_preview();
  }
}

bool ProxyPanel::has_tracker_override(int tracker_id) const {
  return tracker_overrides_.contains(tracker_id);
}

std::optional<ProxySpec> ProxyPanel::tracker_spec(int tracker_id) const {
  const auto it = tracker_overrides_.find(tracker_id);
  if (it != tracker_overrides_.end()) {
    return it->second;
  }
  return std::nullopt;
}

void ProxyPanel::internal_set_tracker_override(int tracker_id, std::optional<ProxySpec> spec) {
  if (spec.has_value()) {
    tracker_overrides_[tracker_id] = std::move(spec.value());
  } else {
    tracker_overrides_.erase(tracker_id);
  }
}

void ProxyPanel::set_tracker_spec(int tracker_id, const ProxySpec& spec) {
  Tracker* tracker = find_tracker(tracker_id);
  const ChannelFilter before_chan = tracker ? tracker->channel : ChannelFilter{};
  ChannelFilter after_chan = before_chan;
  if (spec.mix == MixKind::kWeights) {
    after_chan.rgb_weights = spec.weights;
  }

  const std::optional<ProxySpec> before_spec = tracker_spec(tracker_id);
  const std::optional<ProxySpec> after_spec = spec;

  if (tracker) {
    tracker->channel = after_chan;
  }
  internal_set_tracker_override(tracker_id, after_spec);

  if (edit_stack_) {
    edit_stack_->record(project_, std::make_unique<SetTrackerProxySpecCommand>(
                                      tracker_id, before_spec, after_spec, before_chan, after_chan,
                                      [this](int id, std::optional<ProxySpec> s) {
                                        internal_set_tracker_override(id, std::move(s));
                                      }));
  }

  if (scope_ == ProxyScope::kPerTracker && target_tracker_id_ == tracker_id) {
    maybe_trigger_preview();
  }
}

void ProxyPanel::clear_tracker_override(int tracker_id) {
  if (!tracker_overrides_.contains(tracker_id)) {
    return;
  }
  const std::optional<ProxySpec> before_spec = tracker_spec(tracker_id);
  Tracker* tracker = find_tracker(tracker_id);
  const ChannelFilter before_chan = tracker ? tracker->channel : ChannelFilter{};
  ChannelFilter after_chan;

  if (tracker) {
    tracker->channel = after_chan;
  }
  tracker_overrides_.erase(tracker_id);

  if (edit_stack_) {
    edit_stack_->record(project_, std::make_unique<SetTrackerProxySpecCommand>(
                                      tracker_id, before_spec, std::nullopt, before_chan,
                                      after_chan, [this](int id, std::optional<ProxySpec> s) {
                                        internal_set_tracker_override(id, std::move(s));
                                      }));
  }

  if (scope_ == ProxyScope::kPerTracker && target_tracker_id_ == tracker_id) {
    maybe_trigger_preview();
  }
}

std::array<double, 3> ProxyPanel::tracker_channel_weights(int tracker_id) const {
  const Tracker* tracker = find_tracker(tracker_id);
  if (tracker) {
    return tracker->channel.rgb_weights;
  }
  return kRec709LumaWeights;
}

void ProxyPanel::set_tracker_channel_weights(int tracker_id, const std::array<double, 3>& weights) {
  Tracker* tracker = find_tracker(tracker_id);
  if (!tracker) {
    return;
  }
  const ChannelFilter before = tracker->channel;
  ChannelFilter after;
  after.rgb_weights = weights;

  tracker->channel = after;

  if (edit_stack_) {
    edit_stack_->record(
        project_, std::make_unique<SetTrackerChannelFilterCommand>(tracker_id, before, after));
  }

  // Also update tracker override if one is present
  const auto it = tracker_overrides_.find(tracker_id);
  if (it != tracker_overrides_.end()) {
    it->second.weights = weights;
    it->second.mix = MixKind::kWeights;
  }

  if (scope_ == ProxyScope::kPerTracker && target_tracker_id_ == tracker_id) {
    maybe_trigger_preview();
  }
}

void ProxyPanel::reset_tracker_to_global(int tracker_id) {
  clear_tracker_override(tracker_id);
  set_tracker_channel_weights(tracker_id, global_spec().weights);
}

void ProxyPanel::copy_global_to_all_trackers() {
  const ProxySpec g = global_spec();
  for (const auto& t : project_.trackers) {
    set_tracker_channel_weights(t.id, g.weights);
    if (tracker_overrides_.contains(t.id)) {
      set_tracker_spec(t.id, g);
    }
  }
}

void ProxyPanel::copy_active_to_all_trackers() {
  const ProxySpec eff = effective_spec();
  for (const auto& t : project_.trackers) {
    set_tracker_channel_weights(t.id, eff.weights);
    set_tracker_spec(t.id, eff);
  }
}

ProxySpec ProxyPanel::effective_spec_for_tracker(int tracker_id) const {
  // If explicit spec override exists, return it
  const auto it = tracker_overrides_.find(tracker_id);
  if (it != tracker_overrides_.end()) {
    return it->second;
  }

  // Otherwise base on global spec with tracker's channel filter weights
  ProxySpec spec = global_spec();
  const Tracker* tracker = find_tracker(tracker_id);
  if (tracker) {
    spec.mix = MixKind::kWeights;
    spec.weights = tracker->channel.rgb_weights;
  }
  return spec;
}

ProxySpec ProxyPanel::effective_spec() const {
  if (scope_ == ProxyScope::kPerTracker && target_tracker_id_.has_value()) {
    return effective_spec_for_tracker(target_tracker_id_.value());
  }
  return global_spec();
}

MixKind ProxyPanel::mix() const {
  return effective_spec().mix;
}

void ProxyPanel::set_mix(MixKind kind) {
  ProxySpec s = effective_spec();
  s.mix = kind;
  if (scope_ == ProxyScope::kPerTracker && target_tracker_id_.has_value()) {
    set_tracker_spec(target_tracker_id_.value(), s);
  } else {
    set_global_spec(s);
  }
}

std::array<double, 3> ProxyPanel::weights() const {
  return effective_spec().weights;
}

void ProxyPanel::set_weights(const std::array<double, 3>& weights) {
  if (scope_ == ProxyScope::kPerTracker && target_tracker_id_.has_value()) {
    set_tracker_channel_weights(target_tracker_id_.value(), weights);
  } else {
    ProxySpec s = global_spec();
    s.weights = weights;
    s.mix = MixKind::kWeights;
    set_global_spec(s);
  }
}

double ProxyPanel::saturation() const {
  return effective_spec().saturation;
}

void ProxyPanel::set_saturation(double s) {
  ProxySpec spec = effective_spec();
  spec.saturation = std::max(0.0, s);
  if (scope_ == ProxyScope::kPerTracker && target_tracker_id_.has_value()) {
    set_tracker_spec(target_tracker_id_.value(), spec);
  } else {
    set_global_spec(spec);
  }
}

FilterKind ProxyPanel::filter() const {
  return effective_spec().filter;
}

void ProxyPanel::set_filter(FilterKind kind) {
  ProxySpec spec = effective_spec();
  spec.filter = kind;
  if (scope_ == ProxyScope::kPerTracker && target_tracker_id_.has_value()) {
    set_tracker_spec(target_tracker_id_.value(), spec);
  } else {
    set_global_spec(spec);
  }
}

double ProxyPanel::low_sigma_px() const {
  return effective_spec().low_sigma_px;
}

void ProxyPanel::set_low_sigma_px(double sigma) {
  ProxySpec spec = effective_spec();
  spec.low_sigma_px = std::max(0.1, sigma);
  if (scope_ == ProxyScope::kPerTracker && target_tracker_id_.has_value()) {
    set_tracker_spec(target_tracker_id_.value(), spec);
  } else {
    set_global_spec(spec);
  }
}

double ProxyPanel::high_sigma_px() const {
  return effective_spec().high_sigma_px;
}

void ProxyPanel::set_high_sigma_px(double sigma) {
  ProxySpec spec = effective_spec();
  spec.high_sigma_px = std::max(spec.low_sigma_px + 0.1, sigma);
  if (scope_ == ProxyScope::kPerTracker && target_tracker_id_.has_value()) {
    set_tracker_spec(target_tracker_id_.value(), spec);
  } else {
    set_global_spec(spec);
  }
}

std::string ProxyPanel::input_space() const {
  return effective_spec().input_space;
}

void ProxyPanel::set_input_space(std::string space) {
  ProxySpec spec = effective_spec();
  spec.input_space = std::move(space);
  if (scope_ == ProxyScope::kPerTracker && target_tracker_id_.has_value()) {
    set_tracker_spec(target_tracker_id_.value(), spec);
  } else {
    set_global_spec(spec);
  }
}

std::string ProxyPanel::working_space() const {
  return effective_spec().working_space;
}

void ProxyPanel::set_working_space(std::string space) {
  ProxySpec spec = effective_spec();
  spec.working_space = std::move(space);
  if (scope_ == ProxyScope::kPerTracker && target_tracker_id_.has_value()) {
    set_tracker_spec(target_tracker_id_.value(), spec);
  } else {
    set_global_spec(spec);
  }
}

void ProxyPanel::select_luma() {
  set_mix(MixKind::kLuma);
}

void ProxyPanel::select_red() {
  set_mix(MixKind::kRed);
}

void ProxyPanel::select_green() {
  set_mix(MixKind::kGreen);
}

void ProxyPanel::select_blue() {
  set_mix(MixKind::kBlue);
}

void ProxyPanel::select_cb() {
  set_mix(MixKind::kCb);
}

void ProxyPanel::select_cr() {
  set_mix(MixKind::kCr);
}

void ProxyPanel::select_hsv_saturation() {
  set_mix(MixKind::kHsvSaturation);
}

void ProxyPanel::select_band_pass(double low_sigma, double high_sigma) {
  ProxySpec spec = effective_spec();
  spec.filter = FilterKind::kBandPass;
  spec.low_sigma_px = low_sigma;
  spec.high_sigma_px = high_sigma;
  if (scope_ == ProxyScope::kPerTracker && target_tracker_id_.has_value()) {
    set_tracker_spec(target_tracker_id_.value(), spec);
  } else {
    set_global_spec(spec);
  }
}

void ProxyPanel::select_edge_detect(double low_sigma) {
  ProxySpec spec = effective_spec();
  spec.filter = FilterKind::kEdge;
  spec.low_sigma_px = low_sigma;
  if (scope_ == ProxyScope::kPerTracker && target_tracker_id_.has_value()) {
    set_tracker_spec(target_tracker_id_.value(), spec);
  } else {
    set_global_spec(spec);
  }
}

void ProxyPanel::clear_filter() {
  set_filter(FilterKind::kNone);
}

void ProxyPanel::set_frame(ImageFrame frame) {
  frame_ = std::move(frame);
  maybe_trigger_preview();
}

void ProxyPanel::set_plate(const LibreCam::Plate& plate) {
  ImageFrame f;
  f.width = plate.width;
  f.height = plate.height;
  f.rgba = plate.rgbaLinear;
  set_frame(std::move(f));
}

const ImageFrame* ProxyPanel::frame() const noexcept {
  return frame_.has_value() ? &*frame_ : nullptr;
}

PreviewResult ProxyPanel::render_preview(const ImageFrame& frame, const ProxySpec& spec,
                                         ProxyScope scope, std::optional<int> tracker_id) {
  const auto t_start = std::chrono::steady_clock::now();

  PreviewResult result;
  result.width = frame.width;
  result.height = frame.height;
  result.spec = spec;
  result.scope = scope;
  result.tracker_id = tracker_id;

  if (frame.width <= 0 || frame.height <= 0 || frame.rgba.empty()) {
    result.elapsed_ms = 0.0;
    return result;
  }

  const std::size_t count =
      static_cast<std::size_t>(frame.width) * static_cast<std::size_t>(frame.height);

  // 1. Colour transform if specified
  bool used_maker_transform = false;
  if (!spec.input_space.empty() && !spec.working_space.empty()) {
    const auto maker = ProxyMaker::create(spec);
    if (maker.ok()) {
      const ProxyImage proxy_img = maker.value().make(frame);
      result.pixels = proxy_img.pixels;
      used_maker_transform = true;
    }
  }

  if (!used_maker_transform) {
    // Single pass inline unpremultiply + mix into result.pixels
    result.pixels.resize(count);
    parallel_for(0, frame.height, [&](int y_start, int y_end) {
      for (int y = y_start; y < y_end; ++y) {
        const float* src_row = frame.rgba.data() + static_cast<std::size_t>(y) *
                                                       static_cast<std::size_t>(frame.width) * 4u;
        float* dst_row = result.pixels.data() +
                         static_cast<std::size_t>(y) * static_cast<std::size_t>(frame.width);
        for (int x = 0; x < frame.width; ++x) {
          const float alpha = src_row[4 * x + 3];
          const float scale = alpha > 0.0f ? 1.0f / alpha : 1.0f;
          const double r = src_row[4 * x + 0] * scale;
          const double g = src_row[4 * x + 1] * scale;
          const double b = src_row[4 * x + 2] * scale;
          dst_row[x] = static_cast<float>(mix_pixel_value(spec, r, g, b));
        }
      }
    });

    switch (spec.filter) {
      case FilterKind::kNone:
        break;
      case FilterKind::kBandPass: {
        const std::vector<float> low =
            fast_blur(result.pixels, frame.width, frame.height, spec.low_sigma_px);
        const std::vector<float> high =
            fast_blur(result.pixels, frame.width, frame.height, spec.high_sigma_px);
        parallel_for(0, frame.height, [&](int y_start, int y_end) {
          for (int y = y_start; y < y_end; ++y) {
            float* dst_row = result.pixels.data() +
                             static_cast<std::size_t>(y) * static_cast<std::size_t>(frame.width);
            const float* low_row =
                low.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(frame.width);
            const float* high_row =
                high.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(frame.width);
            for (int x = 0; x < frame.width; ++x) {
              dst_row[x] = low_row[x] - high_row[x];
            }
          }
        });
        break;
      }
      case FilterKind::kEdge: {
        const std::vector<float> blurred =
            fast_blur(result.pixels, frame.width, frame.height, spec.low_sigma_px);
        result.pixels = fast_sobel(blurred, frame.width, frame.height);
        break;
      }
    }
  }

  // 2. Generate RGBA8 bytes for UI display
  result.rgba.resize(4 * count);
  parallel_for(0, frame.height, [&](int y_start, int y_end) {
    for (int y = y_start; y < y_end; ++y) {
      const float* pix_row = result.pixels.data() +
                             static_cast<std::size_t>(y) * static_cast<std::size_t>(frame.width);
      unsigned char* rgba_row = result.rgba.data() + static_cast<std::size_t>(y) *
                                                         static_cast<std::size_t>(frame.width) * 4u;
      for (int x = 0; x < frame.width; ++x) {
        const float val = pix_row[x];
        const float clamped = std::clamp(val * 255.0f, 0.0f, 255.0f);
        const auto u8 = static_cast<unsigned char>(std::lround(clamped));
        rgba_row[4 * x + 0] = u8;
        rgba_row[4 * x + 1] = u8;
        rgba_row[4 * x + 2] = u8;
        rgba_row[4 * x + 3] = 255;
      }
    }
  });

  const auto t_end = std::chrono::steady_clock::now();
  result.elapsed_ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();
  return result;
}

Result<PreviewResult> ProxyPanel::update_preview() {
  if (!frame_.has_value()) {
    return Error{"no frame set for proxy preview"};
  }
  const ProxySpec spec = effective_spec();
  if (const std::string problem = spec.validate(); !problem.empty()) {
    return Error{"invalid proxy specification: " + problem};
  }

  is_updating_.store(true);
  PreviewResult result = render_preview(frame_.value(), spec, scope_, target_tracker_id_);
  last_preview_ = result;
  is_updating_.store(false);

  if (preview_callback_) {
    preview_callback_(result);
  }
  return result;
}

std::optional<LibreCam::JobId> ProxyPanel::update_preview_async() {
  if (!frame_.has_value() || !job_system_) {
    return std::nullopt;
  }
  const ProxySpec spec = effective_spec();
  if (const std::string problem = spec.validate(); !problem.empty()) {
    return std::nullopt;
  }

  is_updating_.store(true);
  const ImageFrame f = frame_.value();
  const ProxyScope sc = scope_;
  const std::optional<int> tid = target_tracker_id_;

  const LibreCam::JobId jid = job_system_->submit(
      [this, f, spec, sc, tid](LibreCam::Job& job, LibreCam::CancellationToken& cancel) {
        if (cancel.isCancellationRequested()) {
          job.status = LibreCam::JobStatus::Cancelled;
          is_updating_.store(false);
          return;
        }
        job.progress.fraction = 0.2;
        PreviewResult res = render_preview(f, spec, sc, tid);
        job.progress.fraction = 1.0;
        last_preview_ = std::move(res);
        is_updating_.store(false);
        job.status = LibreCam::JobStatus::Completed;
        if (preview_callback_ && last_preview_) {
          preview_callback_(*last_preview_);
        }
      });

  active_job_id_ = jid;
  return jid;
}

void ProxyPanel::wait() {
  if (job_system_) {
    job_system_->quiesce();
    active_job_id_.reset();
  }
  is_updating_.store(false);
}

}  // namespace librecam
