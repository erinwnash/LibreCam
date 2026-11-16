#include "command_palette.hpp"

#include <QAction>
#include <QKeyEvent>
#include <QLineEdit>
#include <QListWidget>
#include <QVBoxLayout>
#include <algorithm>

namespace LibreCam {

CommandPalette::CommandPalette(QWidget* parent) : QDialog(parent, Qt::Popup | Qt::FramelessWindowHint) {
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(6, 6, 6, 6);
  m_search = new QLineEdit(this);
  m_search->setPlaceholderText(tr("Type a command..."));
  m_list = new QListWidget(this);
  layout->addWidget(m_search);
  layout->addWidget(m_list);
  resize(520, 380);
  connect(m_search, &QLineEdit::textChanged, this, [this] { refilter(); });
  connect(m_search, &QLineEdit::returnPressed, this, [this] { runCurrent(); });
  connect(m_list, &QListWidget::itemActivated, this, [this] { runCurrent(); });
  m_search->installEventFilter(this);
}

bool CommandPalette::eventFilter(QObject* watched, QEvent* event) {
  if (watched == m_search && event->type() == QEvent::KeyPress) {
    const int key = static_cast<QKeyEvent*>(event)->key();
    if (key == Qt::Key_Down || key == Qt::Key_Up) {
      const int row = std::clamp(m_list->currentRow() + (key == Qt::Key_Down ? 1 : -1), 0,
                                 std::max(0, m_list->count() - 1));
      m_list->setCurrentRow(row);
      return true;
    }
  }
  return QDialog::eventFilter(watched, event);
}

void CommandPalette::setEntries(std::vector<Entry> entries) {
  m_entries = std::move(entries);
}

void CommandPalette::open() {
  m_search->clear();
  refilter();
  if (QWidget* top = parentWidget()) {
    move(top->mapToGlobal(QPoint((top->width() - width()) / 2, 80)));
  }
  QDialog::open();
  m_search->setFocus();
}

void CommandPalette::refilter() {
  const QString needle = m_search->text().trimmed();
  m_list->clear();
  m_shown.clear();
  for (std::size_t i = 0; i < m_entries.size(); ++i) {
    const Entry& e = m_entries[i];
    bool match = true;
    for (const QString& word : needle.split(QLatin1Char(' '), Qt::SkipEmptyParts)) {
      match = match && e.path.contains(word, Qt::CaseInsensitive);
    }
    if (!match) {
      continue;
    }
    QString line = e.path;
    const QString keys = e.action->shortcut().toString(QKeySequence::NativeText);
    if (!keys.isEmpty()) {
      line += QStringLiteral("    [%1]").arg(keys);
    }
    m_list->addItem(line);
    if (!e.action->isEnabled()) {
      m_list->item(m_list->count() - 1)->setFlags(Qt::NoItemFlags);
    }
    m_shown.push_back(static_cast<int>(i));
  }
  if (m_list->count() > 0) {
    m_list->setCurrentRow(0);
  }
}

void CommandPalette::runCurrent() {
  const int row = m_list->currentRow();
  if (row < 0 || row >= static_cast<int>(m_shown.size())) {
    return;
  }
  QAction* action = m_entries[static_cast<std::size_t>(m_shown[static_cast<std::size_t>(row)])].action;
  close();
  if (action->isEnabled()) {
    action->trigger();
  }
}

}  // namespace LibreCam
