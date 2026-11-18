#pragma once

// The camera path as curves over time: position and rotation channels of the solved camera, with the
// solve's error per frame underneath. Points can be picked, dragged, smoothed, filtered and cleared of
// spikes; the edits stay in this window (with their own undo) until "Apply to the camera" puts the
// edited path on the project as one undoable world change. Built on the Qt-free CurveEditor model.

#include <QWidget>
#include <optional>
#include <vector>

#include "curves/curve_editor.hpp"
#include "model/undo.hpp"
#include "session/session.hpp"

class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QListWidget;
class QPushButton;
class QSpinBox;

namespace LibreCam {

class CurvePlot;

class CurveWindow : public QWidget {
  Q_OBJECT

 public:
  explicit CurveWindow(librecam::Session& session, QWidget* parent = nullptr);

  /// Takes the camera path and errors from the session afresh, dropping edits not applied.
  void reload();
  void setCurrentFrame(int frame);

 signals:
  void frameRequested(int frame);
  /// The edited path was put on the project.
  void applied(const QString& message);

 private:
  void rebuildList();
  /// The path of `edited` in place of the curves (their undo history starts again); visibility and
  /// the active curve are kept.
  void replacePath(const librecam::Project& edited, const QString& note);
  /// The project with the curves as edited.
  [[nodiscard]] librecam::Project editedProject() const;
  /// Frames to work on: those with picked points, else every frame.
  [[nodiscard]] std::vector<int> workFrames() const;
  void updateButtons();
  void applyToCamera();
  /// Every visible channel, or the active one when `onlyActive`.
  [[nodiscard]] std::vector<int> targets(bool onlyActive) const;

  librecam::Session& m_session;
  librecam::Project m_project;
  librecam::EditStack m_stack;
  librecam::CurveEditor m_editor;
  CurvePlot* m_plot = nullptr;
  QListWidget* m_list = nullptr;
  QLabel* m_info = nullptr;
  QSpinBox* m_window = nullptr;
  QDoubleSpinBox* m_strength = nullptr;
  QDoubleSpinBox* m_posFilter = nullptr;
  QDoubleSpinBox* m_rotFilter = nullptr;
  QString m_note;
  QPushButton* m_undo = nullptr;
  QPushButton* m_redo = nullptr;
  QPushButton* m_apply = nullptr;
  bool m_dirty = false;
};

/// The drawing and mouse handling of the curves.
class CurvePlot : public QWidget {
  Q_OBJECT

 public:
  CurvePlot(librecam::CurveEditor& editor, QWidget* parent = nullptr);
  void setCurrentFrame(int frame);
  void fitView();

 signals:
  void frameRequested(int frame);
  void edited();
  void selectionChanged();

 protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void resizeEvent(QResizeEvent* event) override;

 private:
  struct Range {
    double lo = 0.0;
    double hi = 1.0;
  };
  [[nodiscard]] QRectF plotRect() const;
  [[nodiscard]] Range rangeOf(const librecam::CurveChannel& ch) const;
  [[nodiscard]] double xOf(double frame) const;
  [[nodiscard]] double frameAt(double x) const;
  [[nodiscard]] double yOf(double value, const Range& r) const;
  [[nodiscard]] double valueAt(double y, const Range& r) const;

  librecam::CurveEditor& m_editor;
  double m_first = 0.0;  ///< Frames shown.
  double m_last = 100.0;
  int m_frame = 0;
  enum class Drag { kNone, kBox, kPoints, kPan, kScrub };
  Drag m_drag = Drag::kNone;
  QPointF m_pressAt;
  QPointF m_lastAt;
  Range m_dragRange;  ///< The active channel's range, frozen while points are dragged.
};

}  // namespace LibreCam
