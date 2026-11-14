#pragma once

#include <QFrame>
#include <QImage>
#include <QPointF>
#include <QString>
#include <QWidget>
#include <optional>
#include <vector>

#include "session/session.hpp"

namespace LibreCam {

// A magnified look at the pixels around the tracker being edited: whole pixels as squares, a pixel
// grid, and a cross at the exact (sub-pixel) position. A child of the plate view that can be
// dragged by its title bar anywhere inside it; it starts at the top right.
class Loupe : public QFrame {
  Q_OBJECT

 public:
  explicit Loupe(QWidget* parent = nullptr);
  void look(const QImage& image, const QPointF& position, const QString& label);
  [[nodiscard]] bool userMoved() const noexcept {
    return m_moved;
  }
  [[nodiscard]] static constexpr int pixelsAcross() {
    return kAcross;
  }
  [[nodiscard]] static constexpr int zoom() {
    return kZoom;
  }

 protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;

 private:
  static constexpr int kAcross = 17;  // odd: the pixel under the position is in the middle
  static constexpr int kZoom = 10;
  static constexpr int kTitle = 18;
  QImage m_image;
  QPointF m_position;
  QString m_label;
  QPoint m_grab;
  bool m_moved = false;  // dragged by the user: keep it where they put it
};

// The plate with the track markers over it, fitted to the widget. Click empty plate to place a
// tracker, click a marker to select it. With a marker selected, Alt+drag moves it in whole pixels,
// Ctrl+Alt+drag in tenths of a pixel (finer than the mouse moves), and the numpad nudges it by a
// pixel, or by a tenth with Ctrl. The edit is only committed on release.
class PlateView : public QWidget {
  Q_OBJECT

 public:
  explicit PlateView(QWidget* parent = nullptr);
  void setImage(const QImage& image);
  void setMarkers(std::vector<librecam::Marker> markers);
  void setSelected(int trackId);
  /// False while a step is running or the plate shows the undistorted picture: no edits then.
  void setEditable(bool editable);
  void setLoupeVisible(bool visible);
  [[nodiscard]] bool loupeVisible() const noexcept {
    return m_loupeOn;
  }
  void setFrameLabel(int frame);
  /// Where a track's marker is drawn, in widget coordinates; empty when it has none on this frame.
  /// For scripted runs that send real mouse events.
  [[nodiscard]] std::optional<QPointF> widgetPositionOf(int trackId) const;

  /// Pixels of the plate moved per pixel of mouse motion in a fine drag, and the step of a fine
  /// numpad nudge.
  static constexpr double kFineDrag = 0.05;
  static constexpr double kFineStep = 0.1;

 signals:
  /// A click on empty plate, in image pixels.
  void clicked(double x, double y);
  void markerPicked(int trackId);
  /// An edit finished: the selected tracker should be at (x, y) on the current frame.
  void markerMoved(int trackId, double x, double y);
  /// A numpad nudge, in image pixels.
  void nudged(double dx, double dy);
  /// The arrow keys, Home and End on the main keyboard: step the frame (Home/End: to the ends).
  void frameStep(int delta);
  /// A message about what editing needs (e.g. why nothing happened).
  void hint(const QString& text);

 protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void keyPressEvent(QKeyEvent* event) override;
  void resizeEvent(QResizeEvent* event) override;

 private:
  [[nodiscard]] QRectF imageRect() const;
  [[nodiscard]] std::optional<QPointF> selectedPosition() const;
  [[nodiscard]] QPointF toImage(const QPointF& widgetPoint) const;
  [[nodiscard]] int nearestMarker(const QPointF& widgetPoint) const;
  void refreshLoupe();

  QImage m_image;
  int m_selected = -1;
  int m_frame = 0;
  bool m_editable = true;
  bool m_loupeOn = true;
  std::vector<librecam::Marker> m_markers;
  Loupe* m_loupe = nullptr;

  // A drag in progress.
  bool m_dragging = false;
  bool m_dragFine = false;
  QPointF m_dragPress;  // widget coordinates
  QPointF m_dragStart;  // image coordinates of the marker at the press
  QPointF m_dragNow;    // image coordinates being previewed
};

}  // namespace LibreCam
