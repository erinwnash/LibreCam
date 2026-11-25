#pragma once

#include <QDialog>
#include <QPointF>
#include <QWidget>
#include <functional>
#include <set>
#include <vector>

#include "session/session.hpp"

class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;

namespace librecam::app {

/// The error of every point on every frame as lines over time, with a limit drawn over them that is a
/// polyline with as many handles as wanted, so it can be tight where the shot struggles and loose where it
/// is fine. Two tools: Select (click or box handles, Shift adds; drag moves every selected handle; drag a
/// segment moves both its ends) and Add (click anywhere to put a handle there and drag it into place).
/// Delete removes the selected handles; right-click removes one. What goes over the limit is drawn hot.
class ErrorGraph : public QWidget {
  Q_OBJECT

 public:
  explicit ErrorGraph(QWidget* parent = nullptr);
  void setData(std::vector<librecam::Session::TrackError> errors, int firstFrame, int lastFrame);
  void setSelected(std::set<int> ids);
  [[nodiscard]] const librecam::Session::ErrorCurve& limit() const noexcept {
    return m_limit;
  }
  void setLimit(librecam::Session::ErrorCurve limit);
  enum class Tool { kSelect, kAdd };
  void setTool(Tool tool);
  [[nodiscard]] Tool tool() const noexcept {
    return m_tool;
  }
  /// Removes the selected handles (two are always kept). False when nothing was removed.
  bool deleteSelectedHandles();
  [[nodiscard]] std::size_t selectedHandleCount() const noexcept {
    return m_selectedHandles.size();
  }
  /// Scales the error axis to the errors alone (the limit may then run off the top), so errors that have
  /// become small fill the graph again. It stays fitted through reloads until the limit is set again.
  void fitToView();
  [[nodiscard]] QSize sizeHint() const override {
    return {720, 340};
  }

 signals:
  void limitChanged();
  void handleSelectionChanged();
  void trackClicked(int id, bool add);

 protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void mouseDoubleClickEvent(QMouseEvent* event) override;
  void keyPressEvent(QKeyEvent* event) override;

 private:
  [[nodiscard]] QRectF plot() const;
  [[nodiscard]] QPointF toScreen(double frame, double px) const;
  [[nodiscard]] QPointF toData(const QPointF& screen) const;
  /// Where handle `index` is drawn: on the top edge when it is above the top of the axis.
  [[nodiscard]] QPointF handleOnScreen(std::size_t index) const;
  [[nodiscard]] int handleAt(const QPointF& screen) const;
  [[nodiscard]] int segmentAt(const QPointF& screen) const;
  [[nodiscard]] int trackAt(const QPointF& screen) const;
  /// Sorts the handles by frame, keeping which ones are selected.
  void sortLimit();
  /// Puts a handle at `data` (frame, px) and returns its index after sorting.
  int addHandle(const QPointF& data);

  std::vector<librecam::Session::TrackError> m_errors;
  std::set<int> m_selected;
  librecam::Session::ErrorCurve m_limit;
  int m_first = 0;
  int m_last = 1;
  double m_top = 1.0;  ///< The pixel value at the top of the plot.
  bool m_fitted = false;  ///< The error axis fits the errors alone (Fit to view).
  /// The top of the error axis: the largest error, and the limit unless fitted, with a little headroom.
  [[nodiscard]] double topFor(bool withLimit) const;
  Tool m_tool = Tool::kSelect;
  std::set<int> m_selectedHandles;  ///< indices into m_limit
  enum class Drag { kNone, kHandle, kSegment, kBox } m_drag = Drag::kNone;
  QPointF m_boxFrom;
  std::set<int> m_boxBase;  ///< what was selected before the box (kept with Shift)
  int m_dragIndex = -1;
  QPointF m_dragLast;
};

/// The window: the graph, the flat-limit box, and the two things to do with the limit.
class ErrorPanel : public QDialog {
  Q_OBJECT

 public:
  struct Hooks {
    std::function<std::vector<int>()> selection;          ///< Track ids selected elsewhere.
    std::function<void(const std::vector<int>&)> select;  ///< Select these tracks everywhere.
    std::function<void(int frames, int tracks)> trimmed;  ///< After a trim.
    std::function<void()> refine;  ///< Refine from the current solve (a background step).
  };
  ErrorPanel(librecam::Session& session, Hooks hooks, QWidget* parent = nullptr);

  /// Reads the errors again (after a solve, a trim or any edit) and shows the current selection.
  void reload();

 private:
  void updateCounts();

  librecam::Session& m_session;
  Hooks m_hooks;
  ErrorGraph* m_graph = nullptr;
  QDoubleSpinBox* m_flat = nullptr;
  QCheckBox* m_onlySelected = nullptr;
  QPushButton* m_deleteHandles = nullptr;
  QLabel* m_counts = nullptr;
  std::vector<librecam::Session::TrackError> m_cache;  ///< The errors as of the last reload.
};

}  // namespace librecam::app
