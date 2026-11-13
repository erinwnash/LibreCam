#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "librecam/bad_tracks.hpp"
#include "librecam/degenerate.hpp"
#include "librecam/geometry.hpp"
#include "librecam/identifiability.hpp"
#include "librecam/pipeline.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"
#include "model/selection.hpp"
#include "panes/panel_registry.hpp"

namespace librecam {

/// Structured warning describing a health or degeneracy issue, linking directly to
/// offending trackers and frames with plain-language advice for improvement.
struct HealthWarning {
  Severity severity = Severity::kWarning;
  std::string code;     ///< Warning code (e.g. "low_parallax", "near_planar", "bad_tracks")
  std::string message;  ///< Plain-language description of the issue
  std::string advice;   ///< Plain-language actionable advice on how to improve the capture/solve
  std::vector<int> offending_track_ids{};  ///< IDs of offending or degraded trackers
  std::vector<int> offending_frames{};     ///< Offending frame numbers

  [[nodiscard]] bool has_track_links() const noexcept {
    return !offending_track_ids.empty();
  }
  [[nodiscard]] bool has_frame_links() const noexcept {
    return !offending_frames.empty();
  }
  [[nodiscard]] const std::string& suggested_advice() const noexcept {
    return advice;
  }
};

/// Health report panel presenter (Chunk S10 10F).
/// Presents measured data first (Reprojection RMS, Parallax distribution),
/// uncertainty secondary (Relative depth uncertainty sigma_z / z),
/// and degenerate warnings with plain-language advice linked to offending trackers and frames.
/// Provides copyable report text and clipboard interaction.
class HealthPanel {
 public:
  static constexpr std::string_view kPanelId = "healthPanel";
  [[nodiscard]] static LibreCam::PanelRegistry::Descriptor descriptor();

  HealthPanel();
  explicit HealthPanel(Project& project, SelectionModel* selection = nullptr);
  explicit HealthPanel(Project* project, SelectionModel* selection = nullptr);
  explicit HealthPanel(const HealthReport& report, SelectionModel* selection = nullptr);
  HealthPanel(Project* project, const HealthReport& report, SelectionModel* selection = nullptr);
  ~HealthPanel();

  HealthPanel(const HealthPanel&) = delete;
  HealthPanel& operator=(const HealthPanel&) = delete;
  HealthPanel(HealthPanel&&) noexcept;
  HealthPanel& operator=(HealthPanel&&) noexcept;

  // ---- Measured Data First ----
  [[nodiscard]] double reprojection_rms() const noexcept {
    return rms_px_;
  }
  [[nodiscard]] double rms_px() const noexcept {
    return rms_px_;
  }
  [[nodiscard]] const ParallaxDistribution& parallax() const noexcept {
    return parallax_;
  }
  [[nodiscard]] double parallax_min() const noexcept {
    return parallax_.minimum;
  }
  [[nodiscard]] double parallax_median() const noexcept {
    return parallax_.median;
  }
  [[nodiscard]] double parallax_p90() const noexcept {
    return parallax_.p90;
  }
  [[nodiscard]] double parallax_max() const noexcept {
    return parallax_.maximum;
  }
  [[nodiscard]] int registered_frames() const noexcept {
    return registered_frames_;
  }
  [[nodiscard]] int total_frames() const noexcept {
    return total_frames_;
  }
  [[nodiscard]] int points_count() const noexcept {
    return points_count_;
  }
  [[nodiscard]] PipelineMode pipeline_mode() const noexcept {
    return pipeline_mode_;
  }
  [[nodiscard]] ShotKind shot_kind() const noexcept {
    return shot_kind_;
  }
  [[nodiscard]] SolveStrategy solve_strategy() const noexcept {
    return solve_strategy_;
  }

  // ---- Uncertainty Secondary ----
  [[nodiscard]] double depth_uncertainty_median() const noexcept {
    return depth_uncertainty_median_;
  }
  [[nodiscard]] double depth_uncertainty_p90() const noexcept {
    return depth_uncertainty_p90_;
  }
  [[nodiscard]] double depth_uncertainty_min() const noexcept {
    return depth_uncertainty_min_;
  }
  [[nodiscard]] double depth_uncertainty_max() const noexcept {
    return depth_uncertainty_max_;
  }

  // ---- Degenerate Warnings & Advice ----
  [[nodiscard]] const std::vector<HealthWarning>& warnings() const noexcept {
    return warnings_;
  }
  [[nodiscard]] std::size_t warning_count() const noexcept {
    return warnings_.size();
  }
  [[nodiscard]] const HealthWarning& warning_at(std::size_t index) const;
  [[nodiscard]] const HealthWarning* find_warning(std::string_view code) const noexcept;
  [[nodiscard]] bool has_warning(std::string_view code) const noexcept;
  [[nodiscard]] bool has_critical_warnings() const noexcept;
  [[nodiscard]] const std::vector<TrackVerdict>& bad_tracks() const noexcept {
    return bad_tracks_;
  }
  [[nodiscard]] const std::vector<std::string>& notes() const noexcept {
    return notes_;
  }

  void add_warning(HealthWarning warning);
  void clear_warnings();

  // ---- Project & Report Configuration ----
  void set_project(Project* project);
  [[nodiscard]] const Project* project() const noexcept {
    return project_;
  }
  [[nodiscard]] Project* project() noexcept {
    return project_;
  }
  void set_report(const HealthReport& report);
  [[nodiscard]] const HealthReport& raw_report() const noexcept {
    return raw_report_;
  }
  void refresh();

  // ---- Requirement 1: Warnings link to offending trackers/frames ----
  void click_warning_track(std::size_t warning_index, int track_id);
  void click_warning_frame(std::size_t warning_index, int frame);
  void click_warning(std::size_t warning_index);

  using JumpCallback = std::function<void(int frame)>;
  void set_jump_callback(JumpCallback callback);
  void jump_to_frame(int frame, bool update_selection = true);
  [[nodiscard]] int current_frame() const noexcept {
    return current_frame_;
  }

  [[nodiscard]] SelectionModel* selection() noexcept {
    return selection_;
  }
  void set_selection_model(SelectionModel* selection) noexcept {
    selection_ = selection;
  }

  // ---- Requirement 2: Copyable report text & Clipboard ----
  [[nodiscard]] std::string report_text() const;
  [[nodiscard]] std::string copyable_text() const {
    return report_text();
  }
  [[nodiscard]] std::string to_markdown() const;

  void copy_to_clipboard();
  [[nodiscard]] const std::string& clipboard_text() const noexcept {
    return clipboard_text_;
  }

  using ClipboardCallback = std::function<void(std::string_view)>;
  void set_clipboard_callback(ClipboardCallback callback);

  // ---- Scripting / Automation ----
  [[nodiscard]] std::string to_json() const;
  [[nodiscard]] std::string execute_script_action(const std::string& action,
                                                  const std::string& json_args);

 private:
  void compute_from_project();
  void populate_warnings_from_report();
  void enrich_warning_links();

  Project* project_{nullptr};
  SelectionModel* selection_{nullptr};

  // Measured Data First
  double rms_px_{0.0};
  ParallaxDistribution parallax_{};
  int registered_frames_{0};
  int total_frames_{0};
  int points_count_{0};
  PipelineMode pipeline_mode_{PipelineMode::kGeneral};
  ShotKind shot_kind_{ShotKind::kUnknown};
  SolveStrategy solve_strategy_{SolveStrategy::kIncremental};

  // Uncertainty Secondary
  double depth_uncertainty_median_{0.0};
  double depth_uncertainty_p90_{0.0};
  double depth_uncertainty_min_{0.0};
  double depth_uncertainty_max_{0.0};

  // Warnings & verdicts
  std::vector<HealthWarning> warnings_{};
  std::vector<TrackVerdict> bad_tracks_{};
  std::vector<std::string> notes_{};
  HealthReport raw_report_{};

  // Navigation & Clipboard
  int current_frame_{0};
  JumpCallback jump_callback_{};
  std::string clipboard_text_{};
  ClipboardCallback clipboard_callback_{};
};

}  // namespace librecam

namespace LibreCam {
using librecam::HealthPanel;
using librecam::HealthWarning;
}  // namespace LibreCam
