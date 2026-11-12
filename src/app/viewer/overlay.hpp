// Composable, toggleable viewer overlays (chunk S08 08G). An overlay turns some project data into
// drawing commands in image pixels, answers hit tests, and exposes handles for editing what it
// shows. The registry holds them in drawing order and accepts overlays from outside the
// application, so a Python module can register one over this same interface later.
//
// Nothing here knows about Qt: the viewer panel executes the draw commands with its own painter.

#pragma once

#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace LibreCam {

struct Point2 {
  double x = 0.0;
  double y = 0.0;
};

/// What an overlay needs to know about the picture it is drawn over.
struct OverlayContext {
  int imageWidth = 0;
  int imageHeight = 0;
  int frame = 0;
  double zoom = 1.0;  ///< Widget pixels per image pixel; handles keep a fixed size on screen.
};

enum class DrawKind { kLine, kRect, kCircle, kArrow, kLabel };

/// One primitive, in image pixels. `colour` names a theme token ("accent", "tracked", "warning",
/// "error", "idle", "muted"): overlays never carry a hard-coded colour.
struct DrawCommand {
  DrawKind kind = DrawKind::kLine;
  Point2 a;           ///< Line/arrow start, rect corner, circle centre, label anchor.
  Point2 b;           ///< Line/arrow end, opposite rect corner.
  double radius = 0;  ///< Circle radius.
  std::string text;   ///< Label text.
  std::string colour = "muted";
};

enum class HandleKind { kMove, kResize };

/// A grab point on an editable item, in image pixels.
struct Handle {
  std::string id;
  HandleKind kind = HandleKind::kMove;
  Point2 position;
};

/// What a hit test found: the overlay, the item in it and, when the pointer is on one, the handle.
struct Hit {
  std::string overlayId;
  std::string itemId;
  std::string handleId;  ///< Empty when the pointer is on the item but not on a handle.
  double distancePx = 0.0;
};

class Overlay {
 public:
  virtual ~Overlay() = default;

  [[nodiscard]] virtual std::string id() const = 0;     ///< Stable, unique.
  [[nodiscard]] virtual std::string title() const = 0;  ///< For the toggle menu.

  [[nodiscard]] bool visible() const noexcept {
    return visible_;
  }
  void setVisible(bool visible) noexcept {
    visible_ = visible;
  }

  virtual void draw(const OverlayContext& context, std::vector<DrawCommand>& out) const = 0;

  /// The item under `point`, within `tolerancePx` screen pixels. Overlays with nothing to pick
  /// keep the default.
  [[nodiscard]] virtual std::optional<Hit> hitTest(const Point2& point, double tolerancePx,
                                                   const OverlayContext& context) const;

  /// The grab points of an item (empty when the overlay is not editable).
  [[nodiscard]] virtual std::vector<Handle> handlesOf(const std::string& itemId) const;

  /// Moves a handle to `to`. False when the item or handle is unknown or the overlay is read-only.
  virtual bool dragHandle(const std::string& itemId, const std::string& handleId, const Point2& to);

 private:
  bool visible_ = true;
};

/// Overlays in drawing order (first drawn first, so the last registered is on top).
class OverlayRegistry {
 public:
  /// False when an overlay with the same id is already registered; the new one is dropped.
  bool registerOverlay(std::unique_ptr<Overlay> overlay);
  bool unregisterOverlay(const std::string& id);

  [[nodiscard]] Overlay* find(const std::string& id);
  [[nodiscard]] const Overlay* find(const std::string& id) const;
  [[nodiscard]] std::vector<std::string> ids() const;
  [[nodiscard]] std::size_t size() const noexcept {
    return overlays_.size();
  }

  bool setVisible(const std::string& id, bool visible);

  /// Draw commands of every visible overlay, in drawing order.
  [[nodiscard]] std::vector<DrawCommand> drawAll(const OverlayContext& context) const;

  /// The topmost visible hit, preferring a handle over an item body.
  [[nodiscard]] std::optional<Hit> hitTestAll(const Point2& point, double tolerancePx,
                                              const OverlayContext& context) const;

 private:
  std::vector<std::unique_ptr<Overlay>> overlays_;
};

// ---- The built-in overlays. Each is fed plain data by the panel that owns the project. --------

struct TrackerMark {
  std::string id;
  Point2 position;
  double patternHalf = 8.0;    ///< Pattern box half size, image pixels.
  double searchHalf = 16.0;    ///< Search box half size.
  std::string state = "idle";  ///< "idle", "tracked", "warning" or "error": picks the colour.
};

/// Trackers with their pattern and search boxes. Editable: the centre moves the tracker, the
/// "pattern" and "search" handles resize the boxes. `onChange` is called after every edit.
[[nodiscard]] std::unique_ptr<Overlay> makeTrackerOverlay(
    std::vector<TrackerMark> marks, std::function<void(const TrackerMark&)> onChange = {});

struct ResidualVector {
  Point2 observed;
  Point2 reprojected;
};

/// An arrow from each observed position to where the solve puts it, scaled by `magnify`.
[[nodiscard]] std::unique_ptr<Overlay> makeResidualOverlay(std::vector<ResidualVector> residuals,
                                                           double magnify = 10.0);

/// A regular grid, bent by `distort` if given (image pixels in, image pixels out): the lens grid.
[[nodiscard]] std::unique_ptr<Overlay> makeLensGridOverlay(
    int divisions = 10, std::function<Point2(const Point2&)> distort = {});

struct SurveyMark {
  std::string id;
  Point2 position;
};

[[nodiscard]] std::unique_ptr<Overlay> makeSurveyOverlay(std::vector<SurveyMark> marks);

/// The horizon line and a ground-plane grid beneath it, from the horizon's height in the image
/// (image pixels from the top) and its roll in radians.
[[nodiscard]] std::unique_ptr<Overlay> makeHorizonOverlay(double horizonY,
                                                          double rollRadians = 0.0);

/// Action- and title-safe rectangles as fractions of the frame (defaults 93 % and 90 %).
[[nodiscard]] std::unique_ptr<Overlay> makeSafeAreasOverlay(double action = 0.93,
                                                            double title = 0.90);

}  // namespace LibreCam
