#include "tracking/pattern_viewer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/track/zncc.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "viewer/overlay.hpp"
#include "viewer/viewer_panel.hpp"

namespace librecam {

namespace {

constexpr double kDefaultMagnification = 4.0;
constexpr double kDefaultOpacity = 0.55;
constexpr double kMinContrastNorm = 1e-12;

// Maps a normalized correlation score in [0, 1] to an RGB color heatmap.
std::array<std::uint8_t, 3> score_to_heatmap_rgb(double t) {
  t = std::clamp(t, 0.0, 1.0);
  double r = 0.0;
  double g = 0.0;
  double b = 0.0;

  if (t < 0.25) {
    const double f = t / 0.25;
    r = 0.0;
    g = f;
    b = 1.0;
  } else if (t < 0.5) {
    const double f = (t - 0.25) / 0.25;
    r = 0.0;
    g = 1.0;
    b = 1.0 - f;
  } else if (t < 0.75) {
    const double f = (t - 0.5) / 0.25;
    r = f;
    g = 1.0;
    b = 0.0;
  } else {
    const double f = (t - 0.75) / 0.25;
    r = 1.0;
    g = 1.0 - f;
    b = 0.0;
  }

  return {static_cast<std::uint8_t>(std::clamp(r * 255.0, 0.0, 255.0)),
          static_cast<std::uint8_t>(std::clamp(g * 255.0, 0.0, 255.0)),
          static_cast<std::uint8_t>(std::clamp(b * 255.0, 0.0, 255.0))};
}

// Samples a region from a GrayImage around centre with half_width and half_height.
track::GrayImage extract_patch_clamped(const track::GrayImage& image, const Vec2& centre,
                                       int half_width, int half_height) {
  if (half_width < 1 || half_height < 1 || image.width <= 0 || image.height <= 0) {
    return {};
  }
  const int w = 2 * half_width + 1;
  const int h = 2 * half_height + 1;
  track::GrayImage patch(w, h);
  for (int dy = -half_height; dy <= half_height; ++dy) {
    for (int dx = -half_width; dx <= half_width; ++dx) {
      const double x = centre.x() + dx;
      const double y = centre.y() + dy;
      patch.at(dx + half_width, dy + half_height) = static_cast<float>(track::sample(image, x, y));
    }
  }
  return patch;
}

// Converts a plate to a single channel GrayImage using tracker channel weights.
track::GrayImage plate_to_gray(const LibreCam::Plate& plate, const std::array<double, 3>& weights) {
  if (plate.width <= 0 || plate.height <= 0 || plate.rgbaLinear.empty()) {
    return {};
  }
  track::GrayImage gray(plate.width, plate.height);
  const std::size_t total =
      static_cast<std::size_t>(plate.width) * static_cast<std::size_t>(plate.height);
  for (std::size_t i = 0; i < total; ++i) {
    const float r = plate.rgbaLinear[4 * i + 0];
    const float g = plate.rgbaLinear[4 * i + 1];
    const float b = plate.rgbaLinear[4 * i + 2];
    const double val = weights[0] * r + weights[1] * g + weights[2] * b;
    gray.pixels[i] = static_cast<float>(std::clamp(val, 0.0, 1.0));
  }
  return gray;
}

// Overlay displaying pattern and search boxes, plus correlation peak indicator.
class PatternViewerOverlay final : public LibreCam::Overlay {
 public:
  explicit PatternViewerOverlay(PatternViewer& viewer) : viewer_(viewer) {}

  [[nodiscard]] std::string id() const override {
    return "pattern_viewer";
  }

  [[nodiscard]] std::string title() const override {
    return "Pattern & Search Boxes";
  }

  void draw(const LibreCam::OverlayContext& context,
            std::vector<LibreCam::DrawCommand>& out) const override {
    if (!visible()) {
      return;
    }
    const Tracker* tracker = viewer_.selected_tracker();
    if (!tracker) {
      return;
    }

    const auto sample = tracker->sample(context.frame);
    if (!sample) {
      return;
    }
    const Vec2 pos = tracker->shown_position(context.frame).value_or(sample->position);

    // Search box
    const double sw = tracker->search.half_width;
    const double sh = tracker->search.half_height;
    out.push_back(LibreCam::DrawCommand{
        .kind = LibreCam::DrawKind::kRect,
        .a = LibreCam::Point2{.x = pos.x() - sw, .y = pos.y() - sh},
        .b = LibreCam::Point2{.x = pos.x() + sw, .y = pos.y() + sh},
        .colour = "muted",
    });

    // Pattern box
    const double pw = tracker->pattern.half_width;
    const double ph = tracker->pattern.half_height;
    out.push_back(LibreCam::DrawCommand{
        .kind = LibreCam::DrawKind::kRect,
        .a = LibreCam::Point2{.x = pos.x() - pw, .y = pos.y() - ph},
        .b = LibreCam::Point2{.x = pos.x() + pw, .y = pos.y() + ph},
        .colour = "tracked",
    });

    // Crosshair at tracker center
    out.push_back(LibreCam::DrawCommand{
        .kind = LibreCam::DrawKind::kLine,
        .a = LibreCam::Point2{.x = pos.x() - pw * 0.5, .y = pos.y()},
        .b = LibreCam::Point2{.x = pos.x() + pw * 0.5, .y = pos.y()},
        .colour = "tracked",
    });
    out.push_back(LibreCam::DrawCommand{
        .kind = LibreCam::DrawKind::kLine,
        .a = LibreCam::Point2{.x = pos.x(), .y = pos.y() - ph * 0.5},
        .b = LibreCam::Point2{.x = pos.x(), .y = pos.y() + ph * 0.5},
        .colour = "tracked",
    });

    // Correlation peak indicator when correlation surface is requested
    if (viewer_.show_correlation() && viewer_.has_correlation_surface()) {
      const auto& surf = viewer_.correlation_surface();
      out.push_back(LibreCam::DrawCommand{
          .kind = LibreCam::DrawKind::kCircle,
          .a = LibreCam::Point2{.x = surf.peak_position.x(), .y = surf.peak_position.y()},
          .radius = 3.0 / (context.zoom > 0.0 ? context.zoom : 1.0),
          .colour = "accent",
      });

      std::array<char, 32> buf{};
      std::snprintf(buf.data(), buf.size(), "%.2f", surf.peak_score);
      out.push_back(LibreCam::DrawCommand{
          .kind = LibreCam::DrawKind::kLabel,
          .a = LibreCam::Point2{.x = surf.peak_position.x() + 4.0,
                                .y = surf.peak_position.y() - 4.0},
          .text = buf.data(),
          .colour = "accent",
      });
    }
  }

 private:
  PatternViewer& viewer_;
};

}  // namespace

PatternViewer::PatternViewer(Project& project, SelectionModel* selection)
    : project_(project),
      selection_(selection),
      magnification_(kDefaultMagnification),
      correlation_opacity_(kDefaultOpacity) {
  if (selection_ != nullptr) {
    selection_->observe([this]() { on_selection_changed(); });
  }
  sync_selection();
}

PatternViewer::~PatternViewer() = default;

void PatternViewer::set_current_frame(int frame) {
  if (frame == current_frame_) {
    return;
  }
  current_frame_ = frame;
  update();
}

void PatternViewer::set_frames(std::span<const track::GrayImage> frames) {
  frames_ = frames;
  update();
}

void PatternViewer::set_frame_image(int frame, track::GrayImage image) {
  custom_frames_[frame] = std::move(image);
  update();
}

void PatternViewer::set_plate(int frame, const LibreCam::Plate& plate) {
  const Tracker* t = selected_tracker();
  std::array<double, 3> weights = {0.2126, 0.7152, 0.0722};
  if (t) {
    weights = t->channel.rgb_weights;
  }
  set_frame_image(frame, plate_to_gray(plate, weights));
}

std::optional<int> PatternViewer::selected_tracker_id() const {
  if (follow_selection_ && selection_ != nullptr) {
    return selection_->selected_track();
  }
  return explicit_tracker_id_;
}

void PatternViewer::set_selected_tracker_id(std::optional<int> id) {
  explicit_tracker_id_ = id;
  if (selection_ != nullptr && follow_selection_ && id.has_value()) {
    selection_->select_track(*id);
  }
  update();
}

bool PatternViewer::has_selected_tracker() const {
  return selected_tracker() != nullptr;
}

const Tracker* PatternViewer::selected_tracker() const {
  const auto id = selected_tracker_id();
  if (!id) {
    return nullptr;
  }
  for (const auto& t : project_.trackers) {
    if (t.id == *id) {
      return &t;
    }
  }
  return nullptr;
}

void PatternViewer::sync_selection() {
  if (follow_selection_ && selection_ != nullptr) {
    explicit_tracker_id_ = selection_->selected_track();
  }
  update();
}

void PatternViewer::on_selection_changed() {
  if (follow_selection_ && selection_ != nullptr) {
    explicit_tracker_id_ = selection_->selected_track();
    update();
  }
}

void PatternViewer::set_magnification(double mag) {
  const double clamped = std::clamp(mag, 1.0, 32.0);
  if (std::abs(magnification_ - clamped) > 1e-4) {
    magnification_ = clamped;
    render_magnified_buffers();
    notify_listeners();
  }
}

void PatternViewer::set_view_mode(PatternViewMode mode) {
  if (view_mode_ != mode) {
    view_mode_ = mode;
    render_magnified_buffers();
    notify_listeners();
  }
}

void PatternViewer::set_show_correlation(bool show) {
  if (show_correlation_ != show) {
    show_correlation_ = show;
    if (show && !correlation_surface_.valid) {
      recompute_search_and_correlation();
    }
    render_magnified_buffers();
    notify_listeners();
  }
}

void PatternViewer::set_correlation_opacity(double opacity) {
  const double clamped = std::clamp(opacity, 0.0, 1.0);
  if (std::abs(correlation_opacity_ - clamped) > 1e-4) {
    correlation_opacity_ = clamped;
    render_magnified_buffers();
    notify_listeners();
  }
}

void PatternViewer::set_min_display_score(double min_score) {
  const double clamped = std::clamp(min_score, -1.0, 1.0);
  if (std::abs(min_display_score_ - clamped) > 1e-4) {
    min_display_score_ = clamped;
    render_magnified_buffers();
    notify_listeners();
  }
}

void PatternViewer::set_reference_frame(std::optional<int> ref_frame) {
  if (manual_reference_frame_ != ref_frame) {
    manual_reference_frame_ = ref_frame;
    update();
  }
}

int PatternViewer::effective_reference_frame() const {
  if (manual_reference_frame_) {
    return *manual_reference_frame_;
  }
  const Tracker* t = selected_tracker();
  if (!t || t->samples().empty()) {
    return current_frame_;
  }

  // Look for nearest anchor at or before current frame
  int best_anchor = -1;
  int earliest_anchor = -1;
  for (const auto& [frame, sample] : t->samples()) {
    const bool is_anchor = sample.state == TrackerState::kStart ||
                           sample.state == TrackerState::kUserKey ||
                           sample.state == TrackerState::kEnd;
    if (is_anchor) {
      if (earliest_anchor < 0 || frame < earliest_anchor) {
        earliest_anchor = frame;
      }
      if (frame <= current_frame_ && frame > best_anchor) {
        best_anchor = frame;
      }
    }
  }

  if (best_anchor >= 0) {
    return best_anchor;
  }
  if (earliest_anchor >= 0) {
    return earliest_anchor;
  }
  return t->samples().begin()->first;
}

bool PatternViewer::is_valid() const {
  return has_selected_tracker() && is_pattern_available() && is_search_available();
}

bool PatternViewer::is_pattern_available() const {
  return pattern_patch_.width > 0 && pattern_patch_.height > 0;
}

bool PatternViewer::is_search_available() const {
  return search_patch_.width > 0 && search_patch_.height > 0;
}

const track::GrayImage* PatternViewer::image_for_frame(int frame) const {
  const auto it = custom_frames_.find(frame);
  if (it != custom_frames_.end()) {
    return &it->second;
  }
  if (frame >= 0 && static_cast<std::size_t>(frame) < frames_.size()) {
    return &frames_[static_cast<std::size_t>(frame)];
  }
  return nullptr;
}

void PatternViewer::update() {
  recompute_pattern();
  recompute_search_and_correlation();
  render_magnified_buffers();
  ++update_count_;
  notify_listeners();
}

void PatternViewer::add_update_listener(std::function<void()> listener) {
  if (listener) {
    update_listeners_.push_back(std::move(listener));
  }
}

void PatternViewer::notify_listeners() {
  for (const auto& listener : update_listeners_) {
    if (listener) {
      listener();
    }
  }
}

void PatternViewer::recompute_pattern() {
  pattern_patch_ = {};
  const Tracker* t = selected_tracker();
  if (!t) {
    return;
  }

  const int ref_frame = effective_reference_frame();
  const track::GrayImage* ref_image = image_for_frame(ref_frame);
  if (!ref_image) {
    return;
  }

  const auto sample = t->sample(ref_frame);
  if (!sample) {
    return;
  }

  const int hw = std::max(1, static_cast<int>(std::lround(t->pattern.half_width)));
  const int hh = std::max(1, static_cast<int>(std::lround(t->pattern.half_height)));

  pattern_patch_ = extract_patch_clamped(*ref_image, sample->position, hw, hh);
}

void PatternViewer::recompute_search_and_correlation() {
  search_patch_ = {};
  correlation_surface_ = {};

  const Tracker* t = selected_tracker();
  if (!t) {
    return;
  }

  const track::GrayImage* cur_image = image_for_frame(current_frame_);
  if (!cur_image) {
    return;
  }

  const auto sample = t->sample(current_frame_);
  if (!sample) {
    return;
  }

  const Vec2 search_centre = t->shown_position(current_frame_).value_or(sample->position);
  const int sw = std::max(1, static_cast<int>(std::lround(t->search.half_width)));
  const int sh = std::max(1, static_cast<int>(std::lround(t->search.half_height)));
  const int hw = std::max(1, static_cast<int>(std::lround(t->pattern.half_width)));
  const int hh = std::max(1, static_cast<int>(std::lround(t->pattern.half_height)));

  search_patch_ = extract_patch_clamped(*cur_image, search_centre, sw, sh);

  if (!show_correlation_) {
    return;
  }

  const int ref_frame = effective_reference_frame();
  const track::GrayImage* ref_image = image_for_frame(ref_frame);
  const auto ref_sample = t->sample(ref_frame);
  if (!ref_image || !ref_sample) {
    return;
  }

  const Vec2 ref_centre = ref_sample->position;
  const int surf_w = 2 * sw + 1;
  const int surf_h = 2 * sh + 1;

  CorrelationSurface surf;
  surf.width = surf_w;
  surf.height = surf_h;
  surf.search_half_width = sw;
  surf.search_half_height = sh;
  surf.pattern_half_width = hw;
  surf.pattern_half_height = hh;
  surf.search_center = search_centre;
  surf.scores.resize(static_cast<std::size_t>(surf_w) * static_cast<std::size_t>(surf_h), -1.0f);

  float min_score = 1.0f;
  float max_score = -1.0f;
  Vec2 best_offset = Vec2::Zero();
  double best_score = -1.0;

  for (int dy = -sh; dy <= sh; ++dy) {
    for (int dx = -sw; dx <= sw; ++dx) {
      const Vec2 target_pos = search_centre + Vec2(dx, dy);
      const double score =
          track::zncc_score(*ref_image, ref_centre, *cur_image, target_pos, hw, hh);
      const auto fscore = static_cast<float>(score);

      const int col = dx + sw;
      const int row = dy + sh;
      surf.scores[static_cast<std::size_t>(row) * static_cast<std::size_t>(surf_w) +
                  static_cast<std::size_t>(col)] = fscore;

      if (fscore > max_score) {
        max_score = fscore;
        best_score = score;
        best_offset = Vec2(dx, dy);
      }
      if (fscore < min_score) {
        min_score = fscore;
      }
    }
  }

  surf.min_score = min_score;
  surf.max_score = max_score;
  surf.peak_offset = best_offset;
  surf.peak_position = search_centre + best_offset;
  surf.peak_score = best_score;
  surf.valid = true;

  correlation_surface_ = std::move(surf);
}

void PatternViewer::render_magnified_buffers() {
  magnified_pattern_rgba_.clear();
  magnified_pattern_width_ = 0;
  magnified_pattern_height_ = 0;

  magnified_search_rgba_.clear();
  magnified_search_width_ = 0;
  magnified_search_height_ = 0;

  composite_rgba_.clear();
  composite_width_ = 0;
  composite_height_ = 0;

  const Tracker* t = selected_tracker();
  if (!t) {
    return;
  }

  const double mag = magnification_;

  // 1. Render Magnified Pattern
  if (pattern_patch_.width > 0 && pattern_patch_.height > 0) {
    const int pw = pattern_patch_.width;
    const int ph = pattern_patch_.height;
    const int mag_pw = std::max(1, static_cast<int>(std::lround(pw * mag)));
    const int mag_ph = std::max(1, static_cast<int>(std::lround(ph * mag)));

    magnified_pattern_width_ = mag_pw;
    magnified_pattern_height_ = mag_ph;
    magnified_pattern_rgba_.resize(static_cast<std::size_t>(mag_pw) *
                                   static_cast<std::size_t>(mag_ph) * 4);

    for (int y = 0; y < mag_ph; ++y) {
      const int src_y = std::clamp(static_cast<int>(y / mag), 0, ph - 1);
      for (int x = 0; x < mag_pw; ++x) {
        const int src_x = std::clamp(static_cast<int>(x / mag), 0, pw - 1);
        const float val = std::clamp(pattern_patch_.at(src_x, src_y), 0.0f, 1.0f);
        const auto b = static_cast<std::uint8_t>(std::lround(val * 255.0f));

        const std::size_t idx = (static_cast<std::size_t>(y) * static_cast<std::size_t>(mag_pw) +
                                 static_cast<std::size_t>(x)) *
                                4;
        magnified_pattern_rgba_[idx + 0] = b;
        magnified_pattern_rgba_[idx + 1] = b;
        magnified_pattern_rgba_[idx + 2] = b;
        magnified_pattern_rgba_[idx + 3] = 255;
      }
    }
  }

  // 2. Render Magnified Search Window (with optional Correlation Heatmap Overlay)
  if (search_patch_.width > 0 && search_patch_.height > 0) {
    const int sw = search_patch_.width;
    const int sh = search_patch_.height;
    const int mag_sw = std::max(1, static_cast<int>(std::lround(sw * mag)));
    const int mag_sh = std::max(1, static_cast<int>(std::lround(sh * mag)));

    magnified_search_width_ = mag_sw;
    magnified_search_height_ = mag_sh;
    magnified_search_rgba_.resize(static_cast<std::size_t>(mag_sw) *
                                  static_cast<std::size_t>(mag_sh) * 4);

    const bool has_corr = show_correlation_ && correlation_surface_.valid;
    const double corr_alpha = correlation_opacity_;

    for (int y = 0; y < mag_sh; ++y) {
      const int src_y = std::clamp(static_cast<int>(y / mag), 0, sh - 1);
      for (int x = 0; x < mag_sw; ++x) {
        const int src_x = std::clamp(static_cast<int>(x / mag), 0, sw - 1);
        const float base_val = std::clamp(search_patch_.at(src_x, src_y), 0.0f, 1.0f);
        auto base_b = static_cast<std::uint8_t>(std::lround(base_val * 255.0f));

        std::uint8_t r = base_b;
        std::uint8_t g = base_b;
        std::uint8_t b = base_b;

        if (has_corr) {
          const float score = correlation_surface_.score_at_index(src_x, src_y);
          if (score >= min_display_score_) {
            const double norm_score =
                min_display_score_ < 1.0
                    ? std::clamp((score - min_display_score_) / (1.0 - min_display_score_), 0.0,
                                 1.0)
                    : (score >= 1.0 ? 1.0 : 0.0);
            const auto heat = score_to_heatmap_rgb(norm_score);
            r = static_cast<std::uint8_t>(
                std::lround((1.0 - corr_alpha) * r + corr_alpha * heat[0]));
            g = static_cast<std::uint8_t>(
                std::lround((1.0 - corr_alpha) * g + corr_alpha * heat[1]));
            b = static_cast<std::uint8_t>(
                std::lround((1.0 - corr_alpha) * b + corr_alpha * heat[2]));
          }
        }

        const std::size_t idx = (static_cast<std::size_t>(y) * static_cast<std::size_t>(mag_sw) +
                                 static_cast<std::size_t>(x)) *
                                4;
        magnified_search_rgba_[idx + 0] = r;
        magnified_search_rgba_[idx + 1] = g;
        magnified_search_rgba_[idx + 2] = b;
        magnified_search_rgba_[idx + 3] = 255;
      }
    }

    // Draw pattern box border on magnified search image
    const int hw = std::max(1, static_cast<int>(std::lround(t->pattern.half_width)));
    const int hh = std::max(1, static_cast<int>(std::lround(t->pattern.half_height)));
    const int search_hw = static_cast<int>(std::lround(t->search.half_width));
    const int search_hh = static_cast<int>(std::lround(t->search.half_height));

    const int box_min_x = static_cast<int>(std::lround((search_hw - hw) * mag));
    const int box_max_x = static_cast<int>(std::lround((search_hw + hw + 1) * mag)) - 1;
    const int box_min_y = static_cast<int>(std::lround((search_hh - hh) * mag));
    const int box_max_y = static_cast<int>(std::lround((search_hh + hh + 1) * mag)) - 1;

    for (int y = box_min_y; y <= box_max_y; ++y) {
      if (y < 0 || y >= mag_sh) {
        continue;
      }
      for (int x = box_min_x; x <= box_max_x; ++x) {
        if (x < 0 || x >= mag_sw) {
          continue;
        }
        if (x == box_min_x || x == box_max_x || y == box_min_y || y == box_max_y) {
          const std::size_t idx = (static_cast<std::size_t>(y) * static_cast<std::size_t>(mag_sw) +
                                   static_cast<std::size_t>(x)) *
                                  4;
          magnified_search_rgba_[idx + 0] = 50;
          magnified_search_rgba_[idx + 1] = 220;
          magnified_search_rgba_[idx + 2] = 50;
        }
      }
    }
  }

  // 3. Render Composite View
  switch (view_mode_) {
    case PatternViewMode::kSearch:
      composite_width_ = magnified_search_width_;
      composite_height_ = magnified_search_height_;
      composite_rgba_ = magnified_search_rgba_;
      break;

    case PatternViewMode::kPattern:
      composite_width_ = magnified_pattern_width_;
      composite_height_ = magnified_pattern_height_;
      composite_rgba_ = magnified_pattern_rgba_;
      break;

    case PatternViewMode::kSideBySide: {
      if (magnified_pattern_width_ > 0 && magnified_search_width_ > 0) {
        const int divider_px = 4;
        composite_width_ = magnified_pattern_width_ + divider_px + magnified_search_width_;
        composite_height_ = std::max(magnified_pattern_height_, magnified_search_height_);
        composite_rgba_.assign(static_cast<std::size_t>(composite_width_) *
                                   static_cast<std::size_t>(composite_height_) * 4,
                               30);

        // Copy pattern on left
        for (int y = 0; y < magnified_pattern_height_; ++y) {
          for (int x = 0; x < magnified_pattern_width_; ++x) {
            const std::size_t s_idx =
                (static_cast<std::size_t>(y) * static_cast<std::size_t>(magnified_pattern_width_) +
                 static_cast<std::size_t>(x)) *
                4;
            const std::size_t d_idx =
                (static_cast<std::size_t>(y) * static_cast<std::size_t>(composite_width_) +
                 static_cast<std::size_t>(x)) *
                4;
            composite_rgba_[d_idx + 0] = magnified_pattern_rgba_[s_idx + 0];
            composite_rgba_[d_idx + 1] = magnified_pattern_rgba_[s_idx + 1];
            composite_rgba_[d_idx + 2] = magnified_pattern_rgba_[s_idx + 2];
            composite_rgba_[d_idx + 3] = 255;
          }
        }

        // Copy search on right
        const int offset_x = magnified_pattern_width_ + divider_px;
        for (int y = 0; y < magnified_search_height_; ++y) {
          for (int x = 0; x < magnified_search_width_; ++x) {
            const std::size_t s_idx =
                (static_cast<std::size_t>(y) * static_cast<std::size_t>(magnified_search_width_) +
                 static_cast<std::size_t>(x)) *
                4;
            const std::size_t d_idx =
                (static_cast<std::size_t>(y) * static_cast<std::size_t>(composite_width_) +
                 static_cast<std::size_t>(offset_x + x)) *
                4;
            composite_rgba_[d_idx + 0] = magnified_search_rgba_[s_idx + 0];
            composite_rgba_[d_idx + 1] = magnified_search_rgba_[s_idx + 1];
            composite_rgba_[d_idx + 2] = magnified_search_rgba_[s_idx + 2];
            composite_rgba_[d_idx + 3] = 255;
          }
        }
      }
      break;
    }

    case PatternViewMode::kDifference: {
      if (pattern_patch_.width > 0 && search_patch_.width > 0) {
        const int pw = pattern_patch_.width;
        const int ph = pattern_patch_.height;
        const int mag_w = std::max(1, static_cast<int>(std::lround(pw * mag)));
        const int mag_h = std::max(1, static_cast<int>(std::lround(ph * mag)));

        composite_width_ = mag_w;
        composite_height_ = mag_h;
        composite_rgba_.resize(static_cast<std::size_t>(mag_w) * static_cast<std::size_t>(mag_h) *
                               4);

        const int search_hw = static_cast<int>(std::lround(t->search.half_width));
        const int search_hh = static_cast<int>(std::lround(t->search.half_height));
        const int pat_hw = static_cast<int>(std::lround(t->pattern.half_width));
        const int pat_hh = static_cast<int>(std::lround(t->pattern.half_height));

        for (int y = 0; y < mag_h; ++y) {
          const int py = std::clamp(static_cast<int>(y / mag), 0, ph - 1);
          const int sy = search_hh - pat_hh + py;
          for (int x = 0; x < mag_w; ++x) {
            const int px = std::clamp(static_cast<int>(x / mag), 0, pw - 1);
            const int sx = search_hw - pat_hw + px;

            const float p_val = pattern_patch_.at(px, py);
            const float s_val =
                (sx >= 0 && sx < search_patch_.width && sy >= 0 && sy < search_patch_.height)
                    ? search_patch_.at(sx, sy)
                    : p_val;
            const float diff = std::abs(p_val - s_val);
            const auto b = static_cast<std::uint8_t>(std::clamp(diff * 255.0f, 0.0f, 255.0f));

            const std::size_t idx = (static_cast<std::size_t>(y) * static_cast<std::size_t>(mag_w) +
                                     static_cast<std::size_t>(x)) *
                                    4;
            composite_rgba_[idx + 0] = b;
            composite_rgba_[idx + 1] = b;
            composite_rgba_[idx + 2] = b;
            composite_rgba_[idx + 3] = 255;
          }
        }
      }
      break;
    }
  }
}

std::unique_ptr<LibreCam::Overlay> PatternViewer::create_overlay() {
  return std::make_unique<PatternViewerOverlay>(*this);
}

std::vector<LibreCam::DrawCommand> PatternViewer::draw_commands() const {
  std::vector<LibreCam::DrawCommand> commands;
  const Tracker* t = selected_tracker();
  if (!t) {
    return commands;
  }

  const double mag = magnification_;
  const double sw = t->search.half_width;
  const double sh = t->search.half_height;
  const double pw = t->pattern.half_width;
  const double ph = t->pattern.half_height;

  // Search box outline in widget coordinates
  commands.push_back(LibreCam::DrawCommand{
      .kind = LibreCam::DrawKind::kRect,
      .a = LibreCam::Point2{.x = 0.0, .y = 0.0},
      .b = LibreCam::Point2{.x = (2.0 * sw + 1.0) * mag, .y = (2.0 * sh + 1.0) * mag},
      .colour = "muted",
  });

  // Pattern box outline centered in search view
  const double center_x = (sw + 0.5) * mag;
  const double center_y = (sh + 0.5) * mag;
  commands.push_back(LibreCam::DrawCommand{
      .kind = LibreCam::DrawKind::kRect,
      .a = LibreCam::Point2{.x = center_x - pw * mag, .y = center_y - ph * mag},
      .b = LibreCam::Point2{.x = center_x + pw * mag, .y = center_y + ph * mag},
      .colour = "tracked",
  });

  // Crosshair at center
  commands.push_back(LibreCam::DrawCommand{
      .kind = LibreCam::DrawKind::kLine,
      .a = LibreCam::Point2{.x = center_x - pw * mag * 0.5, .y = center_y},
      .b = LibreCam::Point2{.x = center_x + pw * mag * 0.5, .y = center_y},
      .colour = "tracked",
  });
  commands.push_back(LibreCam::DrawCommand{
      .kind = LibreCam::DrawKind::kLine,
      .a = LibreCam::Point2{.x = center_x, .y = center_y - ph * mag * 0.5},
      .b = LibreCam::Point2{.x = center_x, .y = center_y + ph * mag * 0.5},
      .colour = "tracked",
  });

  // Peak marker if correlation surface is requested and valid
  if (show_correlation_ && correlation_surface_.valid) {
    const double peak_px = center_x + correlation_surface_.peak_offset.x() * mag;
    const double peak_py = center_y + correlation_surface_.peak_offset.y() * mag;
    commands.push_back(LibreCam::DrawCommand{
        .kind = LibreCam::DrawKind::kCircle,
        .a = LibreCam::Point2{.x = peak_px, .y = peak_py},
        .radius = 4.0,
        .colour = "accent",
    });

    std::array<char, 32> buf{};
    std::snprintf(buf.data(), buf.size(), "%.2f", correlation_surface_.peak_score);
    commands.push_back(LibreCam::DrawCommand{
        .kind = LibreCam::DrawKind::kLabel,
        .a = LibreCam::Point2{.x = peak_px + 6.0, .y = peak_py - 4.0},
        .text = buf.data(),
        .colour = "accent",
    });
  }

  return commands;
}

}  // namespace librecam
