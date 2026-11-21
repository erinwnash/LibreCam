// Parameter boxes: undo for the values a person types or steps, and no accidental changes from the mouse wheel.
//
// One object watches every spin box in the application (it is an application-wide event filter, so panels
// need no changes):
//  - A change made by the person (the box has focus, or its arrows are being pressed) is recorded as
//    old value -> new value. Quick consecutive changes to one box (typing, holding an arrow) are one step.
//    Changes the program makes itself (refreshing a panel from the project) are not recorded.
//  - The wheel does nothing to a spin box or a drop-down that is not focused; the event goes on to the scroll
//    area behind it instead. Click a value to change it.
//
// Undo and redo are ordered against the session's own point-edit history by a step number: a value change
// remembers the session's step at the time, so Ctrl+Z takes back whichever edit came last.

#pragma once

#include <QElapsedTimer>
#include <QHash>
#include <QObject>
#include <QPointer>

#include <vector>

class QAbstractSpinBox;

namespace LibreCam {

class ValueUndo : public QObject {
  Q_OBJECT
 public:
  explicit ValueUndo(QObject* parent = nullptr);

  /// The session's current step counter, read when a change is recorded (set by the main window).
  void setStepSource(int (*source)(const void*), const void* context) {
    m_stepSource = source;
    m_stepContext = context;
  }

  [[nodiscard]] bool canUndo() const;
  [[nodiscard]] bool canRedo() const {
    return !m_redo.empty();
  }
  /// The session step the newest recorded change was made after (0 when there is none).
  [[nodiscard]] int newestStep() const;
  bool undo();
  bool redo();
  /// Forgets everything (a project was opened or closed: the boxes show other values now).
  void clear();

  /// Whether a wheel event would change a box that has not been clicked. Exposed for tests.
  [[nodiscard]] static bool blocksWheelOn(const QWidget* target);

 protected:
  bool eventFilter(QObject* watched, QEvent* event) override;

 private:
  struct Entry {
    QPointer<QAbstractSpinBox> box;
    double before = 0.0;
    double after = 0.0;
    int step = 0;
  };
  void track(QAbstractSpinBox* box);
  void changed(QAbstractSpinBox* box, double value);
  static void set(QAbstractSpinBox* box, double value);
  [[nodiscard]] static bool userIsEditing(const QAbstractSpinBox* box);

  std::vector<Entry> m_undo;
  std::vector<Entry> m_redo;
  QHash<QObject*, double> m_last;
  QElapsedTimer m_clock;
  qint64 m_lastChangeMs = -100000;
  bool m_restoring = false;
  int (*m_stepSource)(const void*) = nullptr;
  const void* m_stepContext = nullptr;
};

}  // namespace LibreCam
