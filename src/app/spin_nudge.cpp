#include "spin_nudge.hpp"

#include <QApplication>
#include <QCursor>
#include <QGuiApplication>
#include <QPainterPath>
#include <QPixmap>
#include <QWheelEvent>
#include <QContextMenuEvent>
#include <QDoubleSpinBox>
#include <QKeyEvent>
#include <QLineEdit>
#include <QMouseEvent>
#include <QPainter>
#include <QSpinBox>
#include <QTimer>
#include <algorithm>
#include <cmath>

namespace LibreCam {

namespace {

constexpr int kScrubPixels = 6;    ///< Alt + drag: pixels per step of the digit's place
constexpr int kLadderPixels = 10;  ///< Ladder: pixels per step of the row chosen
constexpr int kRowHeight = 26;
constexpr int kLadderWidth = 96;

QString prefixOf(const QAbstractSpinBox* spin) {
  if (const auto* d = qobject_cast<const QDoubleSpinBox*>(spin)) {
    return d->prefix();
  }
  if (const auto* i = qobject_cast<const QSpinBox*>(spin)) {
    return i->prefix();
  }
  return {};
}

QString suffixOf(const QAbstractSpinBox* spin) {
  if (const auto* d = qobject_cast<const QDoubleSpinBox*>(spin)) {
    return d->suffix();
  }
  if (const auto* i = qobject_cast<const QSpinBox*>(spin)) {
    return i->suffix();
  }
  return {};
}

QLineEdit* editOf(QAbstractSpinBox* spin) {
  return spin != nullptr ? spin->findChild<QLineEdit*>() : nullptr;
}

QString stepText(double step) {
  return step >= 1.0 ? QString::number(step, 'f', 0) : QString::number(step, 'g', 3);
}

// The ladder: a column of steps drawn at the cursor; the row chosen is lit, with the value while dragging.
class LadderWidget : public QWidget {
 public:
  explicit LadderWidget(std::vector<double> steps)
      : QWidget(nullptr, Qt::ToolTip | Qt::FramelessWindowHint), m_steps(std::move(steps)) {
    setAttribute(Qt::WA_ShowWithoutActivating);
    setAttribute(Qt::WA_TransparentForMouseEvents);
    setAttribute(Qt::WA_DeleteOnClose);
    resize(kLadderWidth, kRowHeight * static_cast<int>(m_steps.size()));
  }
  void setState(int row, const QString& value) {
    m_row = row;
    m_value = value;
    update();
  }

 protected:
  void paintEvent(QPaintEvent*) override {
    QPainter p(this);
    p.fillRect(rect(), QColor(38, 38, 44));
    for (int i = 0; i < static_cast<int>(m_steps.size()); ++i) {
      const QRect cell(0, i * kRowHeight, width(), kRowHeight);
      if (i == m_row) {
        p.fillRect(cell.adjusted(1, 1, -1, -1), QColor(70, 110, 170));
      }
      p.setPen(QColor(90, 90, 100));
      p.drawRect(cell.adjusted(0, 0, -1, -1));
      p.setPen(QColor(235, 235, 240));
      p.drawText(cell, Qt::AlignCenter, i == m_row && !m_value.isEmpty() ? m_value : stepText(m_steps[i]));
    }
  }

 private:
  std::vector<double> m_steps;
  int m_row = 0;
  QString m_value;
};

}  // namespace

double digitPlaceAt(const QString& text, int cursor, int number_begin, int number_end, QChar decimal_point) {
  number_begin = std::clamp(number_begin, 0, static_cast<int>(text.size()));
  number_end = std::clamp(number_end, number_begin, static_cast<int>(text.size()));
  const auto is_digit = [&](int i) { return i >= number_begin && i < number_end && text[i].isDigit(); };
  int at = cursor - 1;  // the digit to the left of the cursor
  if (!is_digit(at)) {
    at = cursor;  // else the one to its right
    if (!is_digit(at)) {
      return 0.0;
    }
  }
  int point = static_cast<int>(text.indexOf(decimal_point, number_begin));
  if (point < 0 || point >= number_end) {
    point = number_end;  // no fraction: the point is after the last digit
    while (point > number_begin && !text[point - 1].isDigit()) {
      --point;
    }
  }
  const int places = at < point ? point - at - 1 : -(at - point);
  return std::pow(10.0, places);
}

SpinNudge::SpinNudge(QObject* parent) : QObject(parent) {}

QAbstractSpinBox* SpinNudge::spinOf(QObject* watched) {
  if (qobject_cast<QSpinBox*>(watched) != nullptr || qobject_cast<QDoubleSpinBox*>(watched) != nullptr) {
    return static_cast<QAbstractSpinBox*>(watched);
  }
  if (auto* edit = qobject_cast<QLineEdit*>(watched)) {
    QObject* parent = edit->parent();
    if (qobject_cast<QSpinBox*>(parent) != nullptr || qobject_cast<QDoubleSpinBox*>(parent) != nullptr) {
      return static_cast<QAbstractSpinBox*>(parent);
    }
  }
  return nullptr;
}

int SpinNudge::decimals(QAbstractSpinBox* spin) {
  if (const auto* d = qobject_cast<QDoubleSpinBox*>(spin)) {
    return d->decimals();
  }
  return 0;
}

double SpinNudge::value(QAbstractSpinBox* spin) {
  if (const auto* d = qobject_cast<QDoubleSpinBox*>(spin)) {
    return d->value();
  }
  if (const auto* i = qobject_cast<QSpinBox*>(spin)) {
    return i->value();
  }
  return 0.0;
}

void SpinNudge::setValue(QAbstractSpinBox* spin, double v) {
  if (auto* d = qobject_cast<QDoubleSpinBox*>(spin)) {
    d->setValue(v);
  } else if (auto* i = qobject_cast<QSpinBox*>(spin)) {
    i->setValue(static_cast<int>(std::lround(v)));
  }
}

double SpinNudge::placeAtCursor(QAbstractSpinBox* spin, int cursor) {
  QLineEdit* edit = editOf(spin);
  if (edit == nullptr) {
    return 0.0;
  }
  const QString text = edit->text();
  const int begin = static_cast<int>(prefixOf(spin).size());
  const int end = static_cast<int>(text.size() - suffixOf(spin).size());
  cursor = std::clamp(cursor, begin, end);  // in the suffix or the prefix: the nearest end of the number
  const double place = digitPlaceAt(text, cursor, begin, end, spin->locale().decimalPoint().at(0));
  const double finest = std::pow(10.0, -decimals(spin));
  return place >= finest * 0.999 ? place : 0.0;
}

bool SpinNudge::stepDigit(QAbstractSpinBox* spin, int direction) {
  QLineEdit* edit = editOf(spin);
  if (edit == nullptr || spin->isReadOnly()) {
    return false;
  }
  spin->interpretText();  // a value typed but not yet entered counts
  const int cursor = edit->cursorPosition();
  const double place = placeAtCursor(spin, cursor);
  if (place <= 0.0) {
    return false;  // not on a digit (the "unknown" text, the suffix): the box steps as it always has
  }
  // The cursor keeps its distance from the end of the number, so the same digit stays under it as digits are added.
  const int number_end = static_cast<int>(edit->text().size() - suffixOf(spin).size());
  const int from_end = std::max(0, number_end - cursor);
  setValue(spin, value(spin) + direction * place);
  const int end = static_cast<int>(edit->text().size() - suffixOf(spin).size());
  edit->setCursorPosition(std::clamp(end - from_end, static_cast<int>(prefixOf(spin).size()), end));
  emit spin->editingFinished();  // as a step by the arrows: the owner applies it now
  return true;
}

void SpinNudge::showLadder(QAbstractSpinBox* spin, const QPoint& global) {
  m_steps.clear();
  const double finest = std::pow(10.0, -decimals(spin));
  for (const double step : {10.0, 1.0, 0.1, 0.01, 0.001}) {
    if (step >= finest * 0.999) {
      m_steps.push_back(step);
    }
  }
  m_row = std::min<int>(1, static_cast<int>(m_steps.size()) - 1);  // 1 to start with
  auto* ladder = new LadderWidget(m_steps);
  ladder->setState(m_row, {});
  ladder->move(global - QPoint(kLadderWidth / 2, m_row * kRowHeight + kRowHeight / 2));
  ladder->show();
  m_ladder = ladder;
  m_ladderSpin = spin;
  m_dragging = false;
  m_ladderUsed = false;
  spin->interpretText();
  updateHoverCursor();
}

void SpinNudge::moveLadder(const QPoint& global) {
  auto* ladder = static_cast<LadderWidget*>(m_ladder.data());
  if (ladder == nullptr || m_ladderSpin == nullptr) {
    return;
  }
  const QPoint local = ladder->mapFromGlobal(global);
  const bool in_column = local.x() >= 0 && local.x() < ladder->width();
  if (in_column) {
    // Over the ladder: up and down choose the step. Coming back to it ends a sideways drag.
    m_dragging = false;
    m_row = std::clamp(local.y() / kRowHeight, 0, static_cast<int>(m_steps.size()) - 1);
    ladder->setState(m_row, {});
    return;
  }
  if (!m_dragging) {
    m_dragging = true;
    m_dragX = global.x();
    m_dragStart = value(m_ladderSpin);
  }
  const int steps = (global.x() - m_dragX) / kLadderPixels;
  setValue(m_ladderSpin, m_dragStart + steps * m_steps[static_cast<std::size_t>(m_row)]);
  if (steps != 0) {
    m_ladderUsed = true;
  }
  ladder->setState(m_row, m_ladderSpin->text());
}

const QCursor& SpinNudge::nudgeCursor() {
  // "<.>": a value that can be dragged left and right. White with a black edge so it reads on any background.
  static const QCursor cursor = [] {
    QPixmap pixmap(32, 32);
    pixmap.fill(Qt::transparent);
    QPainter p(&pixmap);
    p.setRenderHint(QPainter::Antialiasing);
    QPainterPath shape;
    shape.moveTo(3, 16);
    shape.lineTo(10, 9);
    shape.lineTo(10, 23);
    shape.closeSubpath();
    shape.moveTo(29, 16);
    shape.lineTo(22, 9);
    shape.lineTo(22, 23);
    shape.closeSubpath();
    shape.addEllipse(QPointF(16, 16), 3.0, 3.0);
    p.setPen(QPen(Qt::black, 2.0));
    p.setBrush(Qt::white);
    p.drawPath(shape);
    p.end();
    return QCursor(pixmap, 16, 16);
  }();
  return cursor;
}

void SpinNudge::updateHoverCursor() {
  const bool alt = (QGuiApplication::queryKeyboardModifiers() & Qt::AltModifier) != 0;
  const bool want = m_scrub != nullptr || m_ladder != nullptr ||
                    (alt && m_hover != nullptr && m_hover->isEnabled() && !m_hover->isReadOnly() &&
                     m_hover->underMouse());
  if (want && !m_cursorShown) {
    QApplication::setOverrideCursor(nudgeCursor());
    m_cursorShown = true;
  } else if (!want && m_cursorShown) {
    QApplication::restoreOverrideCursor();
    m_cursorShown = false;
  }
}

void SpinNudge::endLadder() {
  if (m_ladder != nullptr) {
    m_ladder->close();
  }
  if (m_ladderSpin != nullptr && m_ladderUsed) {
    emit m_ladderSpin->editingFinished();
  }
  m_ladder = nullptr;
  updateHoverCursor();
}

bool SpinNudge::eventFilter(QObject* watched, QEvent* event) {
  const QEvent::Type type = event->type();
  // Alt pressed or let go anywhere: the cursor over a number box says whether a drag would change it.
  if ((type == QEvent::KeyPress || type == QEvent::KeyRelease) &&
      static_cast<QKeyEvent*>(event)->key() == Qt::Key_Alt) {
    QTimer::singleShot(0, this, [this] { updateHoverCursor(); });  // once the modifiers have changed
  }
  if (type != QEvent::KeyPress && type != QEvent::ShortcutOverride && type != QEvent::MouseButtonPress &&
      type != QEvent::MouseMove && type != QEvent::MouseButtonRelease && type != QEvent::ContextMenu &&
      type != QEvent::Wheel && type != QEvent::Enter && type != QEvent::Leave) {
    return QObject::eventFilter(watched, event);
  }
  QAbstractSpinBox* spin = spinOf(watched);
  if (spin == nullptr || !spin->isEnabled()) {
    return QObject::eventFilter(watched, event);
  }
  switch (type) {
    case QEvent::Enter:
      m_hover = spin;
      updateHoverCursor();
      break;
    case QEvent::Leave:
      if (m_hover == spin && watched == spin) {
        m_hover = nullptr;
        updateHoverCursor();
      }
      break;
    case QEvent::Wheel: {
      // The wheel is too coarse to set a value: it scrolls the panel behind the box instead.
      if (QWidget* behind = spin->parentWidget()) {
        auto* wheel = static_cast<QWheelEvent*>(event);
        QWheelEvent passed(behind->mapFromGlobal(wheel->globalPosition().toPoint()), wheel->globalPosition(),
                           wheel->pixelDelta(), wheel->angleDelta(), wheel->buttons(), wheel->modifiers(),
                           wheel->phase(), wheel->inverted());
        QApplication::sendEvent(behind, &passed);
      }
      return true;
    }
    case QEvent::ShortcutOverride:
    case QEvent::KeyPress: {
      const auto* key = static_cast<QKeyEvent*>(event);
      const bool plain = (key->modifiers() & ~Qt::KeypadModifier) == Qt::NoModifier;
      if (!plain || (key->key() != Qt::Key_Up && key->key() != Qt::Key_Down) || spin->isReadOnly()) {
        break;
      }
      if (type == QEvent::ShortcutOverride) {
        // The window's Up / Down shortcuts (next / previous point) would take the key first: the box keeps it.
        event->accept();
        return true;
      }
      // The key reaches the box's line edit or the box itself, by Qt version: handled once, wherever it comes.
      if (stepDigit(spin, key->key() == Qt::Key_Up ? 1 : -1)) {
        return true;
      }
      break;
    }
    case QEvent::MouseButtonPress: {
      const auto* mouse = static_cast<QMouseEvent*>(event);
      if (mouse->button() == Qt::LeftButton && (mouse->modifiers() & Qt::AltModifier) != 0 && !spin->isReadOnly()) {
        QLineEdit* edit = editOf(spin);
        if (edit != nullptr && watched == edit) {
          spin->interpretText();
          const double place = placeAtCursor(spin, edit->cursorPositionAt(mouse->position().toPoint()));
          if (place > 0.0) {
            m_scrub = spin;
            m_scrubPlace = place;
            m_scrubStart = value(spin);
            m_scrubX = mouse->globalPosition().toPoint().x();
            updateHoverCursor();
            return true;
          }
        }
      }
      if (mouse->button() == Qt::RightButton && !spin->isReadOnly()) {
        showLadder(spin, mouse->globalPosition().toPoint());
        return true;
      }
      break;
    }
    case QEvent::MouseMove: {
      const auto* mouse = static_cast<QMouseEvent*>(event);
      if (m_scrub == spin) {
        const int steps = (mouse->globalPosition().toPoint().x() - m_scrubX) / kScrubPixels;
        setValue(spin, m_scrubStart + steps * m_scrubPlace);
        return true;
      }
      if (m_ladder != nullptr && m_ladderSpin == spin) {
        moveLadder(mouse->globalPosition().toPoint());
        return true;
      }
      break;
    }
    case QEvent::MouseButtonRelease: {
      const auto* mouse = static_cast<QMouseEvent*>(event);
      if (m_scrub == spin && mouse->button() == Qt::LeftButton) {
        m_scrub = nullptr;
        emit spin->editingFinished();
        updateHoverCursor();
        return true;
      }
      if (m_ladder != nullptr && m_ladderSpin == spin && mouse->button() == Qt::RightButton) {
        const bool used = m_ladderUsed;
        endLadder();
        if (!used) {
          // A plain right click: the box's own menu, sent once the release is done.
          QPointer<QAbstractSpinBox> target = spin;
          const QPoint global = mouse->globalPosition().toPoint();
          QTimer::singleShot(0, this, [this, target, global] {
            if (target == nullptr) {
              return;
            }
            m_swallowMenu = false;
            QContextMenuEvent menu(QContextMenuEvent::Other, target->mapFromGlobal(global), global);
            QApplication::sendEvent(target, &menu);
          });
        }
        return true;
      }
      break;
    }
    case QEvent::ContextMenu: {
      // The window's own right-click menu event (on press or on release, by platform) is replaced by the ladder; the
      // one sent above for a plain click has reason Other and goes through.
      const auto* menu = static_cast<QContextMenuEvent*>(event);
      if (menu->reason() == QContextMenuEvent::Mouse) {
        return true;
      }
      break;
    }
    default:
      break;
  }
  return QObject::eventFilter(watched, event);
}

}  // namespace LibreCam
