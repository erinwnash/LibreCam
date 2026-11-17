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

namespace librecam::app {

/// The error of every point on every frame as lines over time, with a limit drawn over them that is a
/// polyline: drag a handle, drag a segment (both its ends move), double-click a line to add a handle,
/// right-click a handle to take it away. What goes over the limit is drawn hot.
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
  [[nodiscard]] QSize sizeHint() const override {
    return {720, 340};
  }

 signals:
  void limitChanged();
  void trackClicked(int id, bool add);

 protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void mouseDoubleClickEvent(QMouseEvent* event) override;

 private:
  [[nodiscard]] QRectF plot() const;
  [[nodiscard]] QPointF toScreen(double frame, double px) const;
  [[nodiscard]] QPointF toData(const QPointF& screen) const;
  [[nodiscard]] int handleAt(const QPointF& screen) const;
  [[nodiscard]] int segmentAt(const QPointF& screen) const;
  [[nodiscard]] int trackAt(const QPointF& screen) const;
  void sortLimit();

  std::vector<librecam::Session::TrackError> m_errors;
  std::set<int> m_selected;
  librecam::Session::ErrorCurve m_limit;
  int m_first = 0;
  int m_last = 1;
  double m_top = 1.0;  ///< The pixel value at the top of the plot.
  enum class Drag { kNone, kHandle, kSegment } m_drag = Drag::kNone;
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
  QLabel* m_counts = nullptr;
  std::vector<librecam::Session::TrackError> m_cache;  ///< The errors as of the last reload.
};

}  // namespace librecam::app
