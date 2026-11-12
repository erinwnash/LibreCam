#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "librecam/geometry.hpp"
#include "librecam/project.hpp"
#include "librecam/track/zncc.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "panes/panel_registry.hpp"
#include "viewer/overlay.hpp"
#include "viewer/viewer_panel.hpp"

namespace librecam {

inline constexpr const char* kPatternViewerPanelId = "pattern_viewer";

/// Panel descriptor for the Pattern and Match Viewer (chunk S09 09G).
[[nodiscard]] inline LibreCam::PanelRegistry::Descriptor pattern_viewer_descriptor() {
  return LibreCam::PanelRegistry::Descriptor{
      .id = kPatternViewerPanelId,
      .name = "Pattern Viewer",
  };
}

/// View mode determining what content is presented in the magnified inspection panel.
enum class PatternViewMode : std::uint8_t {
  kSearch = 0,      ///< Shows the search region with optional correlation surface.
  kPattern = 1,     ///< Shows the reference pattern template.
  kSideBySide = 2,  ///< Shows the reference pattern side-by-side with the search region.
  kDifference = 3,  ///< Shows the absolute difference between reference and target patch.
};

/// 2D correlation surface containing normalized cross-correlation scores across the search area.
struct CorrelationSurface {
  int width = 0;   ///< 2 * search_half_width + 1
  int height = 0;  ///< 2 * search_half_height + 1
  int search_half_width = 0;
  int search_half_height = 0;
  int pattern_half_width = 0;
  int pattern_half_height = 0;
  Vec2 search_center = Vec2::Zero();
  std::vector<float> scores;  ///< ZNCC scores in [-1.0, 1.0], row-major order
  float min_score = -1.0f;
  float max_score = -1.0f;
  Vec2 peak_offset = Vec2::Zero();    ///< Offset (dx, dy) from search_center with highest score
  Vec2 peak_position = Vec2::Zero();  ///< Sub-pixel or pixel image location of peak
  double peak_score = -1.0;
  bool valid = false;

  /// Correlation score at offset (dx, dy) relative to the search center.
  [[nodiscard]] float score_at_offset(int dx, int dy) const {
    if (!valid || scores.empty() || dx < -search_half_width || dx > search_half_width ||
        dy < -search_half_height || dy > search_half_height) {
      return -1.0f;
    }
    const int x = dx + search_half_width;
    const int y = dy + search_half_height;
    return scores[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                  static_cast<std::size_t>(x)];
  }

  /// Correlation score at column x, row y in the surface grid.
  [[nodiscard]] float score_at_index(int x, int y) const {
    if (!valid || scores.empty() || x < 0 || x >= width || y < 0 || y >= height) {
      return -1.0f;
    }
    return scores[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                  static_cast<std::size_t>(x)];
  }
};

/// Pattern and match viewer controller and visualizer (chunk S09 09G).
///
/// Provides a magnified pattern/search view with correlation overlay for the selected tracker.
/// Automatically updates as the frame or selection changes, and displays the 2D correlation
/// surface on request.
class PatternViewer {
 public:
  explicit PatternViewer(Project& project, SelectionModel* selection = nullptr);
  ~PatternViewer();

  PatternViewer(const PatternViewer&) = delete;
  PatternViewer& operator=(const PatternViewer&) = delete;
  PatternViewer(PatternViewer&&) = delete;
  PatternViewer& operator=(PatternViewer&&) = delete;

  // ---- Frame Management (Requirement 1: Updates as frame changes) ----
  [[nodiscard]] int current_frame() const noexcept {
    return current_frame_;
  }
  void set_current_frame(int frame);
  void set_frame(int frame) {
    set_current_frame(frame);
  }

  void set_frames(std::span<const track::GrayImage> frames);
  [[nodiscard]] std::span<const track::GrayImage> frames() const noexcept {
    return frames_;
  }

  void set_frame_image(int frame, track::GrayImage image);
  void set_plate(int frame, const LibreCam::Plate& plate);

  // ---- Selection Management ----
  [[nodiscard]] std::optional<int> selected_tracker_id() const;
  void set_selected_tracker_id(std::optional<int> id);
  [[nodiscard]] bool has_selected_tracker() const;
  [[nodiscard]] const Tracker* selected_tracker() const;

  [[nodiscard]] bool follow_selection() const noexcept {
    return follow_selection_;
  }
  void set_follow_selection(bool follow) noexcept {
    follow_selection_ = follow;
  }
  void sync_selection();

  // ---- Display Options and Magnification ----
  [[nodiscard]] double magnification() const noexcept {
    return magnification_;
  }
  void set_magnification(double mag);
  [[nodiscard]] double zoom() const noexcept {
    return magnification_;
  }
  void set_zoom(double z) {
    set_magnification(z);
  }

  [[nodiscard]] PatternViewMode view_mode() const noexcept {
    return view_mode_;
  }
  void set_view_mode(PatternViewMode mode);

  // ---- Correlation Surface Display (Requirement 2: Displayed on request) ----
  [[nodiscard]] bool show_correlation() const noexcept {
    return show_correlation_;
  }
  void set_show_correlation(bool show);
  void toggle_correlation() {
    set_show_correlation(!show_correlation_);
  }

  [[nodiscard]] double correlation_opacity() const noexcept {
    return correlation_opacity_;
  }
  void set_correlation_opacity(double opacity);

  [[nodiscard]] double min_display_score() const noexcept {
    return min_display_score_;
  }
  void set_min_display_score(double min_score);

  // ---- Reference Frame Configuration ----
  [[nodiscard]] std::optional<int> reference_frame() const noexcept {
    return manual_reference_frame_;
  }
  void set_reference_frame(std::optional<int> ref_frame);
  [[nodiscard]] int effective_reference_frame() const;

  // ---- State Queries ----
  [[nodiscard]] bool is_valid() const;
  [[nodiscard]] bool is_pattern_available() const;
  [[nodiscard]] bool is_search_available() const;
  [[nodiscard]] bool has_correlation_surface() const {
    return correlation_surface_.valid;
  }

  // ---- Extracted Patches & Correlation Data ----
  [[nodiscard]] const track::GrayImage& pattern_patch() const {
    return pattern_patch_;
  }
  [[nodiscard]] const track::GrayImage& search_patch() const {
    return search_patch_;
  }
  [[nodiscard]] const CorrelationSurface& correlation_surface() const {
    return correlation_surface_;
  }

  // ---- Magnified RGBA Rendering ----
  [[nodiscard]] const std::vector<std::uint8_t>& magnified_pattern_rgba() const {
    return magnified_pattern_rgba_;
  }
  [[nodiscard]] int magnified_pattern_width() const {
    return magnified_pattern_width_;
  }
  [[nodiscard]] int magnified_pattern_height() const {
    return magnified_pattern_height_;
  }

  [[nodiscard]] const std::vector<std::uint8_t>& magnified_search_rgba() const {
    return magnified_search_rgba_;
  }
  [[nodiscard]] int magnified_search_width() const {
    return magnified_search_width_;
  }
  [[nodiscard]] int magnified_search_height() const {
    return magnified_search_height_;
  }

  [[nodiscard]] const std::vector<std::uint8_t>& composite_rgba() const {
    return composite_rgba_;
  }
  [[nodiscard]] int composite_width() const {
    return composite_width_;
  }
  [[nodiscard]] int composite_height() const {
    return composite_height_;
  }

  // ---- Update Listeners and Force Update ----
  void update();
  void add_update_listener(std::function<void()> listener);
  [[nodiscard]] int update_count() const noexcept {
    return update_count_;
  }

  // ---- Overlay System Integration (Chunk 09A / 08G) ----
  [[nodiscard]] std::unique_ptr<LibreCam::Overlay> create_overlay();
  [[nodiscard]] std::vector<LibreCam::DrawCommand> draw_commands() const;

 private:
  [[nodiscard]] const track::GrayImage* image_for_frame(int frame) const;
  void recompute_pattern();
  void recompute_search_and_correlation();
  void render_magnified_buffers();
  void notify_listeners();
  void on_selection_changed();

  Project& project_;
  SelectionModel* selection_{nullptr};

  int current_frame_{0};
  std::optional<int> explicit_tracker_id_{std::nullopt};
  bool follow_selection_{true};

  std::span<const track::GrayImage> frames_;
  std::unordered_map<int, track::GrayImage> custom_frames_;

  double magnification_{4.0};
  PatternViewMode view_mode_{PatternViewMode::kSearch};
  bool show_correlation_{false};
  double correlation_opacity_{0.55};
  double min_display_score_{0.0};

  std::optional<int> manual_reference_frame_{std::nullopt};

  // Extracted data
  track::GrayImage pattern_patch_;
  track::GrayImage search_patch_;
  CorrelationSurface correlation_surface_;

  // Rendered buffers
  int magnified_pattern_width_{0};
  int magnified_pattern_height_{0};
  std::vector<std::uint8_t> magnified_pattern_rgba_;

  int magnified_search_width_{0};
  int magnified_search_height_{0};
  std::vector<std::uint8_t> magnified_search_rgba_;

  int composite_width_{0};
  int composite_height_{0};
  std::vector<std::uint8_t> composite_rgba_;

  int update_count_{0};
  std::vector<std::function<void()>> update_listeners_;
};

using PatternViewerPanel = PatternViewer;

}  // namespace librecam

namespace LibreCam {
using librecam::pattern_viewer_descriptor;
using librecam::PatternViewer;
using librecam::PatternViewerPanel;
using librecam::PatternViewMode;
}  // namespace LibreCam
