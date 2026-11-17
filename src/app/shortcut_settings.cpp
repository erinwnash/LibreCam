#include "shortcut_settings.hpp"

#include <QAbstractItemView>
#include <QAction>
#include <QDialogButtonBox>
#include <QHeaderView>
#include <QKeySequenceEdit>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QPushButton>
#include <QRegularExpression>
#include <QSet>
#include <QSettings>
#include <QStringList>
#include <QTableWidget>
#include <QVBoxLayout>
#include <QWidget>
#include <algorithm>

namespace librecam::app {

namespace {

const QString kGroup = QStringLiteral("shortcuts");
const QString kNone = QStringLiteral("none");  // saved for a command whose keys were all taken away

QStringList portable(const QList<QKeySequence>& keys) {
  QStringList out;
  for (const QKeySequence& key : keys) {
    if (!key.isEmpty()) {
      out << key.toString(QKeySequence::PortableText);
    }
  }
  return out;
}

QList<QKeySequence> fromPortable(const QStringList& texts) {
  QList<QKeySequence> out;
  for (const QString& text : texts) {
    const QKeySequence key = QKeySequence::fromString(text, QKeySequence::PortableText);
    if (text != kNone && !key.isEmpty()) {
      out << key;
    }
  }
  return out;
}

QString plain(QString text) {
  text.remove(QLatin1Char('&'));
  return text.simplified();
}

bool inMenu(const QAction* action) {
  const auto owners = action->associatedObjects();
  return std::any_of(owners.begin(), owners.end(),
                     [](const QObject* o) { return qobject_cast<const QMenu*>(o) != nullptr; });
}

}  // namespace

QString ShortcutSettings::withoutHint(const QString& text, bool* hint) {
  static const QRegularExpression tail(QStringLiteral("^(.*?)\\s+\\(([^()]*)\\)$"));
  *hint = false;
  const auto match = tail.match(text);
  if (!match.hasMatch()) {
    return text;
  }
  const QString inside = match.captured(2);
  // A hint names a key; a note ("wheel, Ctrl +", "Esc, or click empty plate") does not.
  if (inside.contains(QLatin1Char(',')) || inside.contains(QStringLiteral("wheel")) ||
      inside.contains(QStringLiteral("click"))) {
    return text;
  }
  *hint = true;
  return match.captured(1);
}

QString ShortcutSettings::idFor(const QString& text) {
  QString id;
  for (const QChar c : plain(text).toLower()) {
    if (c.unicode() < 128 && c.isLetterOrNumber()) {
      id += c;
    } else if (!id.isEmpty() && !id.endsWith(QLatin1Char('_'))) {
      id += QLatin1Char('_');
    }
  }
  while (id.endsWith(QLatin1Char('_'))) {
    id.chop(1);
  }
  return id;
}

void ShortcutSettings::collect(QWidget* root) {
  m_entries.clear();
  QSet<QString> used;
  QSet<const QAction*> seen;
  QSettings saved;
  saved.beginGroup(kGroup);
  for (QAction* action : root->findChildren<QAction*>()) {
    if (action->isSeparator() || action->menu() != nullptr || seen.contains(action)) {
      continue;
    }
    seen.insert(action);
    const QString text = action->text();
    bool hint = false;
    QString base = withoutHint(text, &hint);
    if (plain(base).isEmpty()) {
      // A command that is only a key, or an icon button: named by its tip.
      base = withoutHint(action->toolTip(), &hint);
      hint = false;  // the tip's hint is not kept in step
      if (plain(base).isEmpty()) {
        continue;
      }
    }
    if (action->shortcuts().isEmpty() && !inMenu(action)) {
      continue;  // nothing to change, and no menu entry to give a key to
    }
    const QString stem = idFor(base);
    if (stem.isEmpty()) {
      continue;
    }
    QString id = stem;
    for (int n = 2; used.contains(id); ++n) {
      id = stem + QLatin1Char('_') + QString::number(n);
    }
    used.insert(id);
    ShortcutEntry entry;
    entry.action = action;
    entry.id = id;
    entry.title = plain(base);
    entry.baseText = base;
    entry.hint = hint;
    entry.defaults = action->shortcuts();
    if (saved.contains(id)) {
      action->setShortcuts(fromPortable(saved.value(id).toStringList()));
    }
    m_entries.push_back(std::move(entry));
    refreshText(m_entries.back());
  }
  std::sort(m_entries.begin(), m_entries.end(),
            [](const ShortcutEntry& a, const ShortcutEntry& b) { return a.title.localeAwareCompare(b.title) < 0; });
}

QList<QKeySequence> ShortcutSettings::keys(std::size_t index) const {
  return m_entries.at(index).action->shortcuts();
}

bool ShortcutSettings::isDefault(std::size_t index) const {
  return portable(keys(index)) == portable(m_entries.at(index).defaults);
}

void ShortcutSettings::refreshText(ShortcutEntry& entry) const {
  if (!entry.hint) {
    return;
  }
  const QList<QKeySequence> keys = entry.action->shortcuts();
  entry.action->setText(keys.isEmpty() ? entry.baseText
                                       : entry.baseText + QStringLiteral("  (") +
                                             keys.first().toString(QKeySequence::NativeText) + QLatin1Char(')'));
}

void ShortcutSettings::assign(std::size_t index, const QList<QKeySequence>& keys) {
  ShortcutEntry& entry = m_entries.at(index);
  entry.action->setShortcuts(keys);
  refreshText(entry);
}

void ShortcutSettings::save() const {
  QSettings saved;
  saved.beginGroup(kGroup);
  saved.remove(QString());
  for (std::size_t i = 0; i < m_entries.size(); ++i) {
    if (!isDefault(i)) {
      QStringList texts = portable(keys(i));
      if (texts.isEmpty()) {
        texts << kNone;
      }
      saved.setValue(m_entries[i].id, texts);
    }
  }
}

ShortcutDialog::ShortcutDialog(ShortcutSettings& settings, QWidget* parent) : QDialog(parent), m_settings(settings) {
  setWindowTitle(tr("Keyboard shortcuts"));
  resize(660, 640);
  auto* layout = new QVBoxLayout(this);
  layout->addWidget(new QLabel(tr("Click a key box and press the new key; its clear button takes the key away. A key "
                                  "given to a command is taken from the one that had it."),
                               this));
  m_filter = new QLineEdit(this);
  m_filter->setPlaceholderText(tr("Search commands"));
  m_filter->setClearButtonEnabled(true);
  layout->addWidget(m_filter);
  m_table = new QTableWidget(this);
  m_table->setColumnCount(3);
  m_table->setHorizontalHeaderLabels({tr("Command"), tr("Key"), tr("Alternate")});
  m_table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
  m_table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Interactive);
  m_table->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Interactive);
  m_table->setColumnWidth(1, 170);
  m_table->setColumnWidth(2, 170);
  m_table->verticalHeader()->setVisible(false);
  m_table->setSelectionMode(QAbstractItemView::NoSelection);
  m_table->setEditTriggers(QAbstractItemView::NoEditTriggers);
  layout->addWidget(m_table, 1);
  fill();
  connect(m_filter, &QLineEdit::textChanged, this, [this](const QString& text) {
    for (int row = 0; row < m_table->rowCount(); ++row) {
      m_table->setRowHidden(row, !text.isEmpty() && !m_table->item(row, 0)->text().contains(text, Qt::CaseInsensitive));
    }
  });
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
  auto* reset = buttons->addButton(tr("Reset all to defaults"), QDialogButtonBox::ResetRole);
  connect(reset, &QPushButton::clicked, this, [this] {
    const auto& entries = m_settings.entries();
    for (std::size_t i = 0; i < entries.size(); ++i) {
      m_primary[i]->setKeySequence(entries[i].defaults.value(0));
      m_alternate[i]->setKeySequence(entries[i].defaults.value(1));
    }
  });
  connect(buttons, &QDialogButtonBox::accepted, this, [this] { apply(); });
  connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
  layout->addWidget(buttons);
}

void ShortcutDialog::fill() {
  const auto& entries = m_settings.entries();
  m_table->setRowCount(static_cast<int>(entries.size()));
  m_primary.clear();
  m_alternate.clear();
  for (std::size_t i = 0; i < entries.size(); ++i) {
    const int row = static_cast<int>(i);
    m_table->setItem(row, 0, new QTableWidgetItem(entries[i].title));
    for (const int column : {1, 2}) {
      auto* edit = new QKeySequenceEdit(m_table);
      edit->setMaximumSequenceLength(1);
      edit->setClearButtonEnabled(true);
      edit->setKeySequence(m_settings.keys(i).value(column - 1));
      m_table->setCellWidget(row, column, edit);
      (column == 1 ? m_primary : m_alternate).push_back(edit);
    }
  }
}

QList<QKeySequence> ShortcutDialog::editedKeys(std::size_t row) const {
  QList<QKeySequence> out;
  for (const QKeySequenceEdit* edit : {m_primary[row], m_alternate[row]}) {
    if (!edit->keySequence().isEmpty() && !out.contains(edit->keySequence())) {
      out << edit->keySequence();
    }
  }
  return out;
}

void ShortcutDialog::apply() {
  const auto& entries = m_settings.entries();
  std::vector<QList<QKeySequence>> wanted;
  std::vector<bool> changed;
  for (std::size_t i = 0; i < entries.size(); ++i) {
    wanted.push_back(editedKeys(i));
    changed.push_back(portable(wanted.back()) != portable(m_settings.keys(i)));
  }
  // A key newly given to a command is taken from any other that wants it.
  QStringList moved;
  for (std::size_t i = 0; i < entries.size(); ++i) {
    if (!changed[i]) {
      continue;
    }
    const QList<QKeySequence> before = m_settings.keys(i);
    for (const QKeySequence& key : wanted[i]) {
      if (before.contains(key)) {
        continue;
      }
      for (std::size_t j = 0; j < entries.size(); ++j) {
        if (j != i && wanted[j].contains(key)) {
          wanted[j].removeAll(key);
          changed[j] = true;
          moved << tr("%1 moved from \"%2\" to \"%3\"")
                       .arg(key.toString(QKeySequence::NativeText), entries[j].title, entries[i].title);
        }
      }
    }
  }
  for (std::size_t i = 0; i < entries.size(); ++i) {
    if (changed[i]) {
      m_settings.assign(i, wanted[i]);
    }
  }
  m_settings.save();
  if (!moved.isEmpty()) {
    QMessageBox::information(this, tr("Keyboard shortcuts"), moved.join(QLatin1Char('\n')));
  }
  accept();
}

}  // namespace librecam::app
