#include "value_undo.hpp"

#include <QAbstractSpinBox>
#include <QApplication>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QKeyEvent>
#include <QKeySequence>
#include <QMetaObject>
#include <QSpinBox>
#include <QWheelEvent>

#include <algorithm>

namespace LibreCam {

namespace {

constexpr qint64 kJoinMs = 1000;        // changes this close together are one step
constexpr std::size_t kDepth = 300;

const QWidget* wheelOwner(const QWidget* w) {
  // The spin box or drop-down the wheel is over: the widget itself or its line edit. A pop-up list is a
  // window of its own, so the walk stops there and the open list scrolls as usual.
  for (const QWidget* p = w; p != nullptr; p = p->parentWidget()) {
    if (qobject_cast<const QAbstractSpinBox*>(p) != nullptr || qobject_cast<const QComboBox*>(p) != nullptr) {
      return p;
    }
    if (p->isWindow()) {
      break;
    }
  }
  return nullptr;
}

}  // namespace

ValueUndo::ValueUndo(QObject* parent) : QObject(parent) {
  m_clock.start();
  if (qApp != nullptr) {
    qApp->installEventFilter(this);
  }
}

bool ValueUndo::blocksWheelOn(const QWidget* target) {
  const QWidget* owner = wheelOwner(target);
  return owner != nullptr && !owner->hasFocus();
}

bool ValueUndo::userIsEditing(const QAbstractSpinBox* box) {
  // Typing and the keyboard arrows need focus; the mouse arrows are a press over the box.
  return box->hasFocus() || ((QApplication::mouseButtons() != Qt::NoButton) && box->underMouse());
}

void ValueUndo::set(QAbstractSpinBox* box, double value) {
  if (auto* d = qobject_cast<QDoubleSpinBox*>(box)) {
    d->setValue(value);
  } else if (auto* i = qobject_cast<QSpinBox*>(box)) {
    i->setValue(static_cast<int>(value));
  }
  // Many panels act on the box when editing finishes (not on every change): tell them, as typing would.
  QMetaObject::invokeMethod(box, "editingFinished", Qt::DirectConnection);
}

void ValueUndo::track(QAbstractSpinBox* box) {
  if (m_last.contains(box)) {
    return;
  }
  if (auto* d = qobject_cast<QDoubleSpinBox*>(box)) {
    m_last.insert(box, d->value());
    connect(d, &QDoubleSpinBox::valueChanged, this, [this, d](double v) { changed(d, v); });
  } else if (auto* i = qobject_cast<QSpinBox*>(box)) {
    m_last.insert(box, i->value());
    connect(i, &QSpinBox::valueChanged, this, [this, i](int v) { changed(i, static_cast<double>(v)); });
  } else {
    return;
  }
  connect(box, &QObject::destroyed, this, [this](QObject* o) { m_last.remove(o); });
}

void ValueUndo::changed(QAbstractSpinBox* box, double value) {
  const double before = m_last.value(box, value);
  m_last[box] = value;
  if (m_restoring || before == value || !userIsEditing(box)) {
    return;
  }
  const qint64 now = m_clock.elapsed();
  const bool join = !m_undo.empty() && m_undo.back().box == box && (now - m_lastChangeMs) < kJoinMs;
  m_lastChangeMs = now;
  m_redo.clear();
  if (join) {
    m_undo.back().after = value;
    return;
  }
  Entry e;
  e.box = box;
  e.before = before;
  e.after = value;
  e.step = m_stepSource != nullptr ? m_stepSource(m_stepContext) : 0;
  m_undo.push_back(std::move(e));
  if (m_undo.size() > kDepth) {
    m_undo.erase(m_undo.begin());
  }
}

bool ValueUndo::canUndo() const {
  return std::any_of(m_undo.begin(), m_undo.end(), [](const Entry& e) { return !e.box.isNull(); });
}

int ValueUndo::newestStep() const {
  return m_undo.empty() ? 0 : m_undo.back().step;
}

bool ValueUndo::undo() {
  while (!m_undo.empty()) {
    Entry e = std::move(m_undo.back());
    m_undo.pop_back();
    if (e.box.isNull()) {
      continue;
    }
    m_restoring = true;
    set(e.box, e.before);
    m_restoring = false;
    m_last[e.box] = e.before;
    m_lastChangeMs = -100000;  // a later change is a step of its own
    m_redo.push_back(std::move(e));
    return true;
  }
  return false;
}

bool ValueUndo::redo() {
  while (!m_redo.empty()) {
    Entry e = std::move(m_redo.back());
    m_redo.pop_back();
    if (e.box.isNull()) {
      continue;
    }
    m_restoring = true;
    set(e.box, e.after);
    m_restoring = false;
    m_last[e.box] = e.after;
    m_lastChangeMs = -100000;
    m_undo.push_back(std::move(e));
    return true;
  }
  return false;
}

void ValueUndo::clear() {
  m_undo.clear();
  m_redo.clear();
  m_lastChangeMs = -100000;
}

bool ValueUndo::eventFilter(QObject* watched, QEvent* event) {
  switch (event->type()) {
    case QEvent::Polish: {
      if (auto* box = qobject_cast<QAbstractSpinBox*>(watched)) {
        track(box);
      }
      break;
    }
    case QEvent::ShortcutOverride: {
      // A focused number box would keep Ctrl+Z for its own text history, which is empty or stale once the value is
      // committed: the window's undo (which includes the box's value) gets it instead.
      auto* key = static_cast<QKeyEvent*>(event);
      const auto* w = qobject_cast<QWidget*>(watched);
      if (w != nullptr && wheelOwner(w) != nullptr && qobject_cast<const QAbstractSpinBox*>(wheelOwner(w)) != nullptr &&
          (key->matches(QKeySequence::Undo) || key->matches(QKeySequence::Redo))) {
        event->ignore();
        return true;
      }
      break;
    }
    case QEvent::Wheel: {
      auto* w = qobject_cast<QWidget*>(watched);
      if (w == nullptr || !blocksWheelOn(w)) {
        break;
      }
      // Not clicked: the box keeps its value. The wheel goes on to whatever scrolls behind it.
      const QWidget* owner = wheelOwner(w);
      if (QWidget* behind = owner != nullptr ? owner->parentWidget() : nullptr) {
        QCoreApplication::sendEvent(behind, event);
      } else {
        event->ignore();
      }
      return true;
    }
    default:
      break;
  }
  return QObject::eventFilter(watched, event);
}

}  // namespace LibreCam
