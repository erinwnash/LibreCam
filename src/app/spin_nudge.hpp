#pragma once

// How every number box in the app is nudged, installed once on the application (see main.cpp):
//
//   Up / Down             change the digit at the text cursor (the one to its left; the first digit when the cursor is
//                         before the number, the last when it is after): 10s, 1s, 0.1s... instead of one fixed step.
//                         The box takes the keys even where the window has Up / Down shortcuts.
//   Alt + drag            on a digit, left / right: scrub that digit's place. Holding Alt over a box shows a <.> cursor.
//   Wheel                 does nothing to the value (too coarse to be precise); the panel behind scrolls instead.
//   Right button + drag   a ladder of steps (10, 1, 0.1, 0.01, 0.001) at the cursor, as in a 3D package: move up or down
//                         to choose the step, then left or right to change the value by it. A plain right click still
//                         gives the box's own menu.
//
// Applies to QSpinBox and QDoubleSpinBox (steps finer than the box shows are left out).

#include <QObject>
#include <QPoint>
#include <QPointer>
#include <QString>
#include <vector>

class QAbstractSpinBox;
class QCursor;
class QLineEdit;
class QWidget;

namespace LibreCam {

/// The place value of the digit at `cursor` in `text` (the digit to the left of the cursor, else the one to its right),
/// within [number_begin, number_end) and with `decimal_point` as the separator. 0 when there is no digit there.
[[nodiscard]] double digitPlaceAt(const QString& text, int cursor, int number_begin, int number_end, QChar decimal_point);

class SpinNudge : public QObject {
  Q_OBJECT

 public:
  explicit SpinNudge(QObject* parent = nullptr);
  bool eventFilter(QObject* watched, QEvent* event) override;

 private:
  [[nodiscard]] static QAbstractSpinBox* spinOf(QObject* watched);
  [[nodiscard]] static double placeAtCursor(QAbstractSpinBox* spin, int cursor);
  [[nodiscard]] static double value(QAbstractSpinBox* spin);
  static void setValue(QAbstractSpinBox* spin, double value);
  [[nodiscard]] static int decimals(QAbstractSpinBox* spin);
  bool stepDigit(QAbstractSpinBox* spin, int direction);
  void showLadder(QAbstractSpinBox* spin, const QPoint& global);
  void moveLadder(const QPoint& global);
  void endLadder();
  /// The <.> cursor over the box under the mouse while Alt is held (or a drag is on); the usual cursor otherwise.
  void updateHoverCursor();
  [[nodiscard]] static const QCursor& nudgeCursor();

  // Alt + drag on a digit.
  QPointer<QAbstractSpinBox> m_scrub;
  double m_scrubPlace = 0.0;
  double m_scrubStart = 0.0;
  int m_scrubX = 0;

  // The right-button ladder.
  QPointer<QAbstractSpinBox> m_ladderSpin;
  QPointer<QWidget> m_ladder;
  std::vector<double> m_steps;
  int m_row = 1;
  bool m_dragging = false;  ///< Moving sideways: the value follows the step of the row chosen
  int m_dragX = 0;
  double m_dragStart = 0.0;
  bool m_ladderUsed = false;  ///< The value was changed: no context menu on release
  bool m_swallowMenu = false;

  QPointer<QAbstractSpinBox> m_hover;  ///< The number box under the mouse
  bool m_cursorShown = false;          ///< The <.> cursor is set (as an override)
};

}  // namespace LibreCam
