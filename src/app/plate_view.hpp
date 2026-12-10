#pragma once

#include <QColor>
#include <QFrame>
#include <QImage>
#include <QPointF>
#include <QString>
#include <QWidget>
#include <map>
#include <optional>
#include <set>
#include <vector>

#include "roto_overlay.hpp"
#include "group_outline.hpp"
#include "session/session.hpp"
#include "viewer/view_transform.hpp"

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
// What a click or drag on the plate does. Nothing adds a tracker except the Add tool.
enum class PlateTool {
  kSelect,         ///< Click a marker to pick it; clicking empty plate does nothing.
  kAdd,            ///< Click empty plate to place a tracker.
  kMarqueeSelect,  ///< Drag a rectangle: the markers inside are selected (Shift adds).
  kLassoSelect,    ///< Draw an outline: the markers inside are selected (Shift adds).
  kMarqueeRegion,  ///< Drag a rectangle: auto-track works inside it.
  kLassoRegion,    ///< Draw an outline: auto-track works inside it.
  kRoto,           ///< Draw and edit roto masks (see RotoOverlay).
};

class PlateView : public QWidget {
  Q_OBJECT

 public:
  explicit PlateView(QWidget* parent = nullptr);
  void setTool(PlateTool tool);
  [[nodiscard]] PlateTool tool() const noexcept {
    return m_tool;
  }
  /// More markers than the picked one drawn as selected (a marquee or lasso selection).
  void setSelectedSet(std::set<int> ids);
  /// Show only the selected markers.
  void setIsolate(bool isolate);
  /// The colours of the point markers: before a solve placed them, and after. Each has a dark halo, so
  /// whichever colour is chosen reads over bright and dark footage alike.
  void setMarkerColours(const QColor& tracked, const QColor& solved);
  /// Points with a colour of their own (it replaces the shared marker colours for them).
  void setPointColours(std::map<int, QColor> colours);
  /// Markers of these tracks are not drawn and cannot be picked (a group whose eye is closed).
  void setHiddenTracks(std::set<int> ids);
  /// Text in the top corners of the picture, e.g. what is being shown and the size.
  void setBadges(const QString& left, const QString& right);
  /// The region auto-track is limited to (plate pixels); empty clears it. Drawn as a dashed outline.
  void setRegionOutline(std::vector<QPointF> outline);
  /// Further auto-track regions (after the first), drawn the same way.
  void setMoreRegionOutlines(std::vector<std::vector<QPointF>> outlines);
  void setImage(const QImage& image);
  void setMarkers(std::vector<librecam::Marker> markers);
  /// Draw where the solve puts each point (a small cross and the line to the marker: its error).
  void setShowProjected(bool show) {
    m_showProjected = show;
    update();
  }
  /// Proxy geometry as the solved camera sees it (plate-pixel segments); empty draws none.
  void setProxyLines(std::vector<std::pair<QPointF, QPointF>> lines) {
    m_proxyLines = std::move(lines);
    update();
  }
  /// A named layer of line segments in plate pixels drawn over the picture (lens grid, lines,
  /// ellipses); an empty list removes the layer.
  void setOverlayLayer(const QString& name, std::vector<std::pair<QPointF, QPointF>> lines, const QColor& colour,
                       double width = 1.0) {
    std::erase_if(m_layers, [&](const OverlayLayer& l) { return l.name == name; });
    if (!lines.empty()) {
      m_layers.push_back(OverlayLayer{name, std::move(lines), colour, width});
    }
    update();
  }
  /// While on, a left click on the plate only reports where it was (pointCaptured); nothing is
  /// selected or placed.
  void setPointCapture(bool on) {
    m_capture = on;
    setCursor(on ? Qt::CrossCursor : Qt::ArrowCursor);
  }
  /// Groups of points (coplanar groups, as track ids) outlined with a dotted line in each group's colour, when shown.
  void setGroups(std::vector<std::vector<int>> groups, bool show, const GroupStyle& style = {}) {
    m_groups = std::move(groups);
    m_showGroups = show;
    m_groupStyle = style;
    update();
  }
  /// Point names drawn beside the markers, when shown.
  void setNames(std::map<int, QString> names, bool show) {
    m_names = std::move(names);
    m_showNames = show;
    update();
  }
  void setSelected(int trackId);
  /// False while a step is running or the plate shows the undistorted picture: no edits then.
  void setEditable(bool editable);
  void setLoupeVisible(bool visible);
  [[nodiscard]] bool loupeVisible() const noexcept {
    return m_loupeOn;
  }
  void setFrameLabel(int frame);
  /// The roto masks drawn over the plate and edited with the Mask tool.
  [[nodiscard]] RotoOverlay& roto() noexcept {
    return m_roto;
  }
  /// An aligned mocap skeleton on the frame shown, in plate pixels: its joints (NaN where not placed) and its bones
  /// as pairs of joint indices. Empty hides it.
  /// The fitted rotomation rig (joints and bones) and the deforming objects' points, over the plate.
  void setRigOverlay(std::vector<librecam::Vec2> joints, std::vector<std::pair<int, int>> bones,
                     std::vector<librecam::Vec2> points) {
    if (joints.empty() && points.empty() && m_rigJoints.empty() && m_rigPoints.empty()) {
      return;
    }
    m_rigJoints = std::move(joints);
    m_rigBones = std::move(bones);
    m_rigPoints = std::move(points);
    update();
  }
  /// The set scan's points seen through the camera, as a check of the solve.
  void setScanOverlay(std::vector<librecam::Vec2> points) {
    if (!points.empty() || !m_scanPoints.empty()) {
      m_scanPoints = std::move(points);
      update();
    }
  }
  void setSkeleton(std::vector<librecam::Vec2> joints, std::vector<std::pair<int, int>> bones) {
    m_skeletonJoints = std::move(joints);
    m_skeletonBones = std::move(bones);
    update();
  }

  // Zoom and pan. The mouse wheel zooms about the cursor; the middle button, or Space and the left
  // button, pans; Ctrl+0 fits the plate, Ctrl+1 shows it at one screen pixel per plate pixel and
  // Ctrl+plus / Ctrl+minus step the zoom.
  void zoomFit();
  void zoomActual();
  void zoomBy(double factor);
  [[nodiscard]] double zoom() const noexcept {
    return m_xf.zoom();
  }
  /// While zoomed in, keep the selected track at the centre of the view as the frame changes.
  void setFollowSelected(bool follow);
  /// Follow centres on where the solve puts the point (the cross) rather than the tracked position, when it has one.
  void setFollowSolved(bool solved);
  [[nodiscard]] bool followSelected() const noexcept {
    return m_follow;
  }

  /// The pattern and search boxes of the selected tracker (half sizes in plate pixels), drawn around
  /// its marker with a handle on every edge and corner. Dragging a handle resizes the box about the
  /// marker; `regionsChanged` is emitted when the drag ends.
  void setSelectedRegions(int trackId, double patternHalfW, double patternHalfH, double searchHalfW,
                          double searchHalfH, double patternOffsetX = 0.0, double patternOffsetY = 0.0,
                          double searchOffsetX = 0.0, double searchOffsetY = 0.0);
  void clearRegions();
  /// The boxes of the other trackers, drawn faint (the "all" setting of View > Tracking boxes). Positions are
  /// plate pixels on the frame being shown.
  struct OtherBox {
    QPointF at;
    double patternW = 0.0;
    double patternH = 0.0;
    double searchW = 0.0;
    double searchH = 0.0;
    QPointF patternOffset;
    QPointF searchOffset;
  };
  void setOtherBoxes(std::vector<OtherBox> boxes);
  /// Hides the selected tracker's boxes as well (the "none" setting). They cannot be dragged while hidden.
  void setBoxesVisible(bool visible);

  /// A track's positions over a stretch of frames, for drawing its motion path.
  struct MotionPath {
    int id = 0;
    std::vector<std::pair<int, QPointF>> points;  ///< (frame, plate pixels), in frame order
  };
  /// Motion paths drawn over the plate: the frames up to the current one in blue, the ones after it
  /// in pink, a dot on every frame. Empty clears them.
  void setPaths(std::vector<MotionPath> paths);

  /// Where auto-track would start features on this frame (plate pixels), drawn as small orange
  /// marks that are not trackers. Empty clears them.
  void setPreviewPoints(std::vector<QPointF> points);
  /// Which of the preview points are picked (by index): drawn filled red, to be removed.
  void setPreviewSelected(std::set<int> picked);
  [[nodiscard]] bool previewShown() const noexcept {
    return !m_preview.empty();
  }
  /// A position a tracking run has just found (image pixels). `quality` is 0 (about to fail) to 1
  /// (a perfect match) and colours the dot red to green; -1 when it is not measured.
  struct LiveDot {
    QPointF position;
    double quality = -1.0;
  };
  /// Positions found a moment ago by a tracking run in progress, drawn bright.
  void setLiveMarks(std::vector<LiveDot> points);
  /// Centres the view on an image position while it is zoomed in (a run being watched: the point
  /// being tracked stays where the eye is). Does nothing at fit zoom or while the mouse drags.
  void followPoint(const QPointF& imagePosition);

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
  /// A click while point capture is on, in plate pixels.
  void pointCaptured(double x, double y);
  void markerPicked(int trackId);
  void rigJointDragged(int joint, QPointF imagePoint);
  /// A preview point (a candidate auto-track would start) was clicked with the Select tool.
  void previewPicked(int index, bool additive);
  /// An edit finished: the selected tracker should be at (x, y) on the current frame.
  void markerMoved(int trackId, double x, double y);
  /// A numpad nudge, in image pixels.
  void nudged(double dx, double dy);
  /// The arrow keys, Home and End on the main keyboard: step the frame (Home/End: to the ends).
  void frameStep(int delta);
  /// A message about what editing needs (e.g. why nothing happened).
  void hint(const QString& text);
  /// The user finished resizing a tracker's boxes (half sizes, plate pixels).
  void regionsChanged(int trackId, double patternHalfW, double patternHalfH, double searchHalfW,
                      double searchHalfH, double patternOffsetX, double patternOffsetY, double searchOffsetX,
                      double searchOffsetY);
  /// Ctrl-dragged the selected point: the pattern box now sits this far from the point (plate pixels).
  void patternOffsetChanged(int trackId, double dx, double dy);
  /// Right-clicked the selected point while its pattern is offset: put the pattern back on the point.
  void patternOffsetCleared(int trackId);
  /// The zoom changed (1 is the plate fitted to the view).
  void zoomChanged(double zoom);
  /// A marquee or lasso was drawn with `tool`: its outline in plate pixels, and whether Shift was
  /// held (add to the selection).
  void shapeDrawn(LibreCam::PlateTool tool, std::vector<QPointF> outline, bool additive);
  /// Empty plate (or the black around it) was clicked, or Escape pressed: clear the selection.
  void selectionCleared();
  /// A click (not a drag) with the region marquee or lasso, in plate pixels; the window clears the auto-track
  /// regions when it is outside all of them.
  void regionToolClicked(double x, double y);
  /// A marker was clicked with Shift: add it to the selection, or take it out when already in.
  void markerToggled(int trackId);
  /// Right click. `trackId` is the marker under the cursor, or -1 over empty plate; `image` is the
  /// spot in plate pixels and `global` where the menu should open.
  void contextRequested(int trackId, QPointF image, QPoint global);

 protected:
  void paintEvent(QPaintEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void keyReleaseEvent(QKeyEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void mouseDoubleClickEvent(QMouseEvent* event) override;
  bool event(QEvent* event) override;
  void keyPressEvent(QKeyEvent* event) override;
  void resizeEvent(QResizeEvent* event) override;

 private:
  [[nodiscard]] QRectF imageRect() const;
  [[nodiscard]] std::optional<QPointF> selectedPosition() const;
  [[nodiscard]] QPointF toImage(const QPointF& widgetPoint) const;
  [[nodiscard]] int nearestMarker(const QPointF& widgetPoint) const;
  [[nodiscard]] int nearestPreview(const QPointF& widgetPoint) const;
  void refreshLoupe();
  void syncTransform();
  void followIfNeeded();
  /// The box a handle belongs to, drawn around the selected marker, in widget coordinates.
  [[nodiscard]] std::optional<Rect2> boxRect(bool search) const;
  [[nodiscard]] BoxHandle handleAt(const QPointF& widgetPoint, bool* onSearch) const;

  ViewTransform m_xf;
  PlateTool m_tool = PlateTool::kSelect;
  QColor m_trackedColour = QColor(140, 195, 255);
  QColor m_solvedColour = QColor(110, 225, 170);
  std::set<int> m_selectedSet;
  bool m_isolate = false;
  std::vector<QPointF> m_regionOutline;  // plate pixels
  std::vector<std::vector<QPointF>> m_moreRegionOutlines;
  bool m_shaping = false;                // a marquee or lasso is being drawn
  std::vector<QPointF> m_shape;          // widget pixels
  std::vector<QPointF> m_preview;
  std::set<int> m_previewPicked;
  std::vector<LiveDot> m_live;
  std::vector<MotionPath> m_paths;
  std::set<int> m_hidden;
  std::map<int, QColor> m_pointColours;
  bool m_showProjected = true;
  bool m_showNames = false;
  std::map<int, QString> m_names;
  std::vector<std::pair<QPointF, QPointF>> m_proxyLines;
  struct OverlayLayer {
    QString name;
    std::vector<std::pair<QPointF, QPointF>> lines;
    QColor colour;
    double width = 1.0;
  };
  std::vector<OverlayLayer> m_layers;
  bool m_capture = false;
  QString m_badgeLeft;
  QString m_badgeRight;
  bool m_follow = false;
  bool m_panning = false;
  bool m_spaceDown = false;
  QPointF m_panLast;
  QPointF m_pressAt;  // widget coordinates of the last left press on the plate

  // The selected tracker's boxes (half sizes) and a resize in progress.
  bool m_followSolved = false;
  std::vector<OtherBox> m_otherBoxes;
  bool m_boxesVisible = true;
  struct Regions {
    bool valid = false;
    int track = -1;
    HalfSize pattern;
    HalfSize search;
    QPointF patternOffset;  ///< box centre relative to the point
    QPointF searchOffset;
  } m_regions;
  bool m_offsetDragging = false;  ///< Ctrl-dragging the point to offset its pattern
  QPointF m_offsetStart;
  bool m_boxDragging = false;
  bool m_boxIsSearch = false;
  /// The boxes as the drag started: a pattern drag grows or shrinks the search box in the same proportion.
  HalfSize m_dragStartPattern;
  HalfSize m_dragStartSearch;
  QPointF m_dragStartPatternOffset;
  QPointF m_dragStartSearchOffset;
  BoxHandle m_boxHandle = BoxHandle::kNone;

  RotoOverlay m_roto;
  std::vector<librecam::Vec2> m_skeletonJoints;
  std::vector<std::pair<int, int>> m_skeletonBones;
  std::vector<librecam::Vec2> m_rigJoints;
  std::vector<std::pair<int, int>> m_rigBones;
  std::vector<librecam::Vec2> m_rigPoints;
  std::vector<librecam::Vec2> m_scanPoints;
  int m_rigDrag = -1;  ///< The rig joint being dragged with Ctrl held.
  QImage m_image;
  int m_selected = -1;
  int m_frame = 0;
  bool m_editable = true;
  bool m_loupeOn = true;
  std::vector<librecam::Marker> m_markers;
  std::vector<std::vector<int>> m_groups;
  bool m_showGroups = false;
  GroupStyle m_groupStyle;  ///< How the group outlines are drawn.
  Loupe* m_loupe = nullptr;

  // A drag in progress.
  bool m_dragging = false;
  bool m_dragFine = false;
  QPointF m_dragPress;  // widget coordinates
  QPointF m_dragStart;  // image coordinates of the marker at the press
  QPointF m_dragNow;    // image coordinates being previewed
};

}  // namespace LibreCam
