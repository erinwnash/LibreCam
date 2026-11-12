#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "jobs/job_system.hpp"
#include "librecam/image_source.hpp"
#include "librecam/project.hpp"
#include "librecam/proxy.hpp"
#include "librecam/result.hpp"
#include "librecam/tracker.hpp"
#include "model/selection.hpp"
#include "model/undo.hpp"
#include "panes/panel_registry.hpp"
#include "viewer/viewer_panel.hpp"

namespace librecam {

/// Scope determining whether proxy settings apply to the whole project or a single tracker.
enum class ProxyScope : std::uint8_t {
  kGlobal = 0,      ///< Settings apply to the project default proxy.
  kPerTracker = 1,  ///< Settings apply to the active tracker's channel filter / proxy.
};

[[nodiscard]] const char* to_string(ProxyScope scope);

/// Output of a tracking proxy preview computation.
struct PreviewResult {
  int width = 0;
  int height = 0;
  std::vector<float> pixels;        ///< Single-channel float values in [0, 1].
  std::vector<unsigned char> rgba;  ///< RGBA8 bytes for display widgets.
  double elapsed_ms = 0.0;          ///< Time taken to render the preview in milliseconds.
  ProxySpec spec;                   ///< The specification used for this render.
  ProxyScope scope = ProxyScope::kGlobal;
  std::optional<int> tracker_id = std::nullopt;
};

/// Undoable command for setting the project-level global proxy specification.
class SetGlobalProxyCommand final : public Command {
 public:
  SetGlobalProxyCommand(std::optional<ProxySpec> before, std::optional<ProxySpec> after);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kNone;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

  [[nodiscard]] const std::optional<ProxySpec>& before() const noexcept {
    return before_;
  }
  [[nodiscard]] const std::optional<ProxySpec>& after() const noexcept {
    return after_;
  }

 private:
  std::optional<ProxySpec> before_;
  std::optional<ProxySpec> after_;
};

/// Undoable command for changing a tracker's channel filter weights.
class SetTrackerChannelFilterCommand final : public Command {
 public:
  SetTrackerChannelFilterCommand(int tracker_id, ChannelFilter before, ChannelFilter after);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kTrackDrag;
  }
  [[nodiscard]] int target() const noexcept override {
    return tracker_id_;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

  [[nodiscard]] const ChannelFilter& before() const noexcept {
    return before_;
  }
  [[nodiscard]] const ChannelFilter& after() const noexcept {
    return after_;
  }

 private:
  int tracker_id_ = -1;
  ChannelFilter before_;
  ChannelFilter after_;
};

/// Undoable command for changing a tracker's proxy specification override.
class SetTrackerProxySpecCommand final : public Command {
 public:
  SetTrackerProxySpecCommand(
      int tracker_id, std::optional<ProxySpec> before_spec, std::optional<ProxySpec> after_spec,
      ChannelFilter before_chan, ChannelFilter after_chan,
      std::function<void(int, std::optional<ProxySpec>)> apply_spec_cb = nullptr);

  [[nodiscard]] Kind kind() const noexcept override {
    return Kind::kTrackDrag;
  }
  [[nodiscard]] int target() const noexcept override {
    return tracker_id_;
  }
  void do_edit(Project& project) const override;
  void undid_on(Project& project) const override;

 private:
  int tracker_id_ = -1;
  std::optional<ProxySpec> before_spec_;
  std::optional<ProxySpec> after_spec_;
  ChannelFilter before_chan_;
  ChannelFilter after_chan_;
  std::function<void(int, std::optional<ProxySpec>)> apply_spec_cb_;
};

/// Tracking proxy controller and live preview panel (chunk S09 09F).
class ProxyPanel {
 public:
  explicit ProxyPanel(Project& project, EditStack* edit_stack = nullptr,
                      SelectionModel* selection = nullptr,
                      LibreCam::JobSystem* job_system = nullptr);
  ~ProxyPanel();

  ProxyPanel(const ProxyPanel&) = delete;
  ProxyPanel& operator=(const ProxyPanel&) = delete;
  ProxyPanel(ProxyPanel&&) noexcept;
  ProxyPanel& operator=(ProxyPanel&&) noexcept;

  // ---- Scope and Target Configuration ----
  [[nodiscard]] ProxyScope scope() const noexcept {
    return scope_;
  }
  void set_scope(ProxyScope scope);
  [[nodiscard]] bool is_global() const noexcept {
    return scope_ == ProxyScope::kGlobal;
  }
  [[nodiscard]] bool is_per_tracker() const noexcept {
    return scope_ == ProxyScope::kPerTracker;
  }

  [[nodiscard]] std::optional<int> target_tracker_id() const noexcept {
    return target_tracker_id_;
  }
  void set_target_tracker_id(std::optional<int> id);

  [[nodiscard]] bool follow_selection() const noexcept {
    return follow_selection_;
  }
  void set_follow_selection(bool follow) noexcept {
    follow_selection_ = follow;
  }

  // ---- Global Specification ----
  [[nodiscard]] ProxySpec global_spec() const;
  void set_global_spec(const ProxySpec& spec);

  // ---- Per-Tracker Specifications & Overrides ----
  [[nodiscard]] bool has_tracker_override(int tracker_id) const;
  [[nodiscard]] std::optional<ProxySpec> tracker_spec(int tracker_id) const;
  void set_tracker_spec(int tracker_id, const ProxySpec& spec);
  void clear_tracker_override(int tracker_id);

  [[nodiscard]] std::array<double, 3> tracker_channel_weights(int tracker_id) const;
  void set_tracker_channel_weights(int tracker_id, const std::array<double, 3>& weights);

  void reset_tracker_to_global(int tracker_id);
  void copy_global_to_all_trackers();
  void copy_active_to_all_trackers();

  // ---- Effective Specification Query ----
  [[nodiscard]] ProxySpec effective_spec() const;
  [[nodiscard]] ProxySpec effective_spec_for_tracker(int tracker_id) const;

  // ---- Active Setting Accessors (Mutates active scope: global or active tracker) ----
  [[nodiscard]] MixKind mix() const;
  void set_mix(MixKind kind);

  [[nodiscard]] std::array<double, 3> weights() const;
  void set_weights(const std::array<double, 3>& weights);

  [[nodiscard]] double saturation() const;
  void set_saturation(double s);

  [[nodiscard]] FilterKind filter() const;
  void set_filter(FilterKind kind);

  [[nodiscard]] double low_sigma_px() const;
  void set_low_sigma_px(double sigma);

  [[nodiscard]] double high_sigma_px() const;
  void set_high_sigma_px(double sigma);

  [[nodiscard]] std::string input_space() const;
  void set_input_space(std::string space);

  [[nodiscard]] std::string working_space() const;
  void set_working_space(std::string space);

  // ---- Quick Channel / Filter Selectors ----
  void select_luma();
  void select_red();
  void select_green();
  void select_blue();
  void select_cb();
  void select_cr();
  void select_hsv_saturation();
  void select_band_pass(double low_sigma = 1.0, double high_sigma = 4.0);
  void select_edge_detect(double low_sigma = 1.0);
  void clear_filter();

  // ---- Plate / Frame Management ----
  void set_frame(ImageFrame frame);
  void set_plate(const LibreCam::Plate& plate);
  [[nodiscard]] const ImageFrame* frame() const noexcept;
  [[nodiscard]] bool has_frame() const noexcept {
    return frame_.has_value();
  }
  void clear_frame() noexcept {
    frame_.reset();
  }

  // ---- Live Preview Execution ----
  [[nodiscard]] Result<PreviewResult> update_preview();
  [[nodiscard]] std::optional<LibreCam::JobId> update_preview_async();
  void wait();
  [[nodiscard]] bool is_updating() const noexcept {
    return is_updating_.load();
  }

  [[nodiscard]] const std::optional<PreviewResult>& last_preview() const noexcept {
    return last_preview_;
  }
  [[nodiscard]] double last_preview_elapsed_ms() const noexcept {
    return last_preview_ ? last_preview_->elapsed_ms : 0.0;
  }

  void set_auto_update_preview(bool enable) noexcept {
    auto_update_preview_ = enable;
  }
  [[nodiscard]] bool auto_update_preview() const noexcept {
    return auto_update_preview_;
  }

  void set_preview_callback(std::function<void(const PreviewResult&)> cb) {
    preview_callback_ = std::move(cb);
  }

  // ---- Static Rendering Pipeline ----
  [[nodiscard]] static PreviewResult render_preview(const ImageFrame& frame, const ProxySpec& spec,
                                                    ProxyScope scope = ProxyScope::kGlobal,
                                                    std::optional<int> tracker_id = std::nullopt);

  // ---- Internal helpers ----
  void internal_set_tracker_override(int tracker_id, std::optional<ProxySpec> spec);

 private:
  void on_selection_changed();
  void maybe_trigger_preview();
  Tracker* find_tracker(int id);
  const Tracker* find_tracker(int id) const;

  Project& project_;
  EditStack* edit_stack_{nullptr};
  SelectionModel* selection_{nullptr};
  LibreCam::JobSystem* job_system_{nullptr};

  ProxyScope scope_ = ProxyScope::kGlobal;
  std::optional<int> target_tracker_id_ = std::nullopt;
  bool follow_selection_ = true;

  std::unordered_map<int, ProxySpec> tracker_overrides_;
  std::optional<ImageFrame> frame_ = std::nullopt;

  bool auto_update_preview_ = true;
  std::atomic<bool> is_updating_{false};
  std::optional<LibreCam::JobId> active_job_id_ = std::nullopt;
  std::optional<PreviewResult> last_preview_ = std::nullopt;
  std::function<void(const PreviewResult&)> preview_callback_;
};

inline constexpr const char* kProxyPanelId = "proxy";

[[nodiscard]] inline LibreCam::PanelRegistry::Descriptor proxy_panel_descriptor() {
  return LibreCam::PanelRegistry::Descriptor{.id = kProxyPanelId, .name = "Tracking Proxy"};
}

}  // namespace librecam

namespace LibreCam {  // NOLINT(readability-identifier-naming)
using librecam::kProxyPanelId;
using librecam::PreviewResult;
using librecam::proxy_panel_descriptor;
using librecam::ProxyPanel;
using librecam::ProxyScope;
using librecam::SetGlobalProxyCommand;
using librecam::SetTrackerChannelFilterCommand;
using librecam::SetTrackerProxySpecCommand;
}  // namespace LibreCam
