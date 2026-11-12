// LibreCam Image Viewer pane helper (chunk S08 08F).

#include "viewer_panel.hpp"

namespace LibreCam {

constexpr const char* kImageViewerPanelId = "viewer";

[[nodiscard]] const char* imageViewerPanelId() noexcept {
  return kImageViewerPanelId;
}

}  // namespace LibreCam
