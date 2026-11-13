#pragma once

// Stabilisation preview and export (chunk 11H). A plate is stabilised by making its stabilising
// points follow the smoothed path instead of the solved one: per frame, a move and a roll that
// carry the points where the filtered camera would have seen them. The correction is applied by
// the graph's `stabilize` node, for the preview and for the export alike, so what the panel shows
// is what the node produces.

#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "librecam/graph.hpp"
#include "librecam/graph_nodes.hpp"
#include "librecam/path_filter.hpp"
#include "librecam/project.hpp"
#include "librecam/result.hpp"

namespace librecam {

/// The correction for one frame, in the units of the `stabilize` node.
struct StabiliseParams {
  double dx = 0.0;
  double dy = 0.0;
  double roll_deg = 0.0;
  bool valid = false;  ///< False when the frame is not on the solved path.
};

class StabilisePanelModel {
 public:
  /// `stabilising_ids` are track ids of points in the project; empty picks them with
  /// `select_stabilising_points`. Fails when the project has no solved path or no usable point.
  [[nodiscard]] static Result<StabilisePanelModel> create(const Project& project,
                                                          const PathFilterStrengths& strengths,
                                                          std::vector<int> stabilising_ids = {});

  [[nodiscard]] const PathFilterStrengths& strengths() const {
    return strengths_;
  }
  /// Recomputes the filtered path and every correction.
  void set_strengths(const PathFilterStrengths& strengths);
  /// True when the filtered path moved further than the deviation budget allows.
  [[nodiscard]] bool oversmoothed() const {
    return filtered_.oversmoothed;
  }
  [[nodiscard]] const std::vector<int>& stabilising_ids() const {
    return ids_;
  }
  [[nodiscard]] const std::vector<int>& frames() const {
    return frames_;
  }

  [[nodiscard]] StabiliseParams params_for_frame(int frame) const;
  /// The same, as the parameters of a `stabilize` node.
  [[nodiscard]] nlohmann::json node_params(int frame) const;
  /// RMS distance in pixels between the stabilising points and where the filtered path puts them,
  /// before (`corrected` false) or after the correction.
  [[nodiscard]] double residual_px(int frame, bool corrected) const;

  /// The stabilised frame, made by running the `stabilize` node.
  [[nodiscard]] Result<ImageFrame> preview(const ImageFrame& source, int frame) const;

  /// Reads `first`..`last` of `input_pattern`, stabilises each and writes `output_pattern`.
  /// Both are printf-style patterns with a frame number, such as "plate.%04d.exr". Returns the
  /// number of frames written; frames off the solved path are an error, nothing is skipped
  /// silently.
  [[nodiscard]] Result<int> export_plates(const std::string& input_pattern,
                                          const std::string& output_pattern, int first,
                                          int last) const;

 private:
  StabilisePanelModel(Project project, std::vector<int> ids, const PathFilterStrengths& strengths);
  void recompute();
  [[nodiscard]] std::size_t index_of(int frame) const;

  Project project_;
  std::vector<int> ids_;
  PathFilterStrengths strengths_;
  std::vector<int> frames_;
  FilteredPath filtered_;
  std::vector<StabiliseParams> params_;
  std::vector<double> before_px_;
  std::vector<double> after_px_;
  std::unique_ptr<NodeRegistry> registry_;  ///< Heap, so graphs built on it survive a move.
};

}  // namespace librecam
