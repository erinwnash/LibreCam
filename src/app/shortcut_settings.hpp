#pragma once

#include <QDialog>
#include <QKeySequence>
#include <QList>
#include <QString>
#include <cstddef>
#include <vector>

class QAction;
class QKeySequenceEdit;
class QLineEdit;
class QTableWidget;
class QWidget;

namespace librecam::app {

/// One command that has a keyboard shortcut, or can be given one.
struct ShortcutEntry {
  QAction* action = nullptr;
  QString id;                    ///< Stable name the saved setting is kept under.
  QString title;                 ///< What the settings window shows.
  QString baseText;              ///< The action's text without a "(key)" hint at the end.
  bool hint = false;             ///< The text carries a "(key)" hint that follows the keys.
  QList<QKeySequence> defaults;  ///< The keys the command shipped with.
};

/// Every command of a window, with its keys: found once, the saved changes applied, and kept up to
/// date as the user edits them. The keys live on the actions themselves, so a command keeps working
/// wherever it is offered (menu, toolbar, keyboard).
class ShortcutSettings {
 public:
  /// Finds the actions under `root` (menu commands, and the ones that are only a key) and applies
  /// the changes saved by an earlier run.
  void collect(QWidget* root);

  [[nodiscard]] const std::vector<ShortcutEntry>& entries() const noexcept {
    return m_entries;
  }
  [[nodiscard]] QList<QKeySequence> keys(std::size_t index) const;
  [[nodiscard]] bool isDefault(std::size_t index) const;

  /// Gives the command these keys now. Not saved until `save`.
  void assign(std::size_t index, const QList<QKeySequence>& keys);
  /// Writes every command whose keys differ from the default; the others are forgotten.
  void save() const;

  /// Splits "Track &forward  (Alt+Right)" into its text and its hint; `hint` is false (and the
  /// text unchanged) when the end of the text is not a key hint.
  static QString withoutHint(const QString& text, bool* hint);
  /// A setting name from a command's text: lower case letters and digits, joined by underscores.
  static QString idFor(const QString& text);

 private:
  void refreshText(ShortcutEntry& entry) const;

  std::vector<ShortcutEntry> m_entries;
};

/// The settings window: every command with its key and an alternate key, searchable. A key given
/// to a command is taken from the one that had it.
class ShortcutDialog : public QDialog {
  Q_OBJECT

 public:
  ShortcutDialog(ShortcutSettings& settings, QWidget* parent = nullptr);

 private:
  void apply();
  void fill();
  [[nodiscard]] QList<QKeySequence> editedKeys(std::size_t row) const;

  ShortcutSettings& m_settings;
  QTableWidget* m_table = nullptr;
  QLineEdit* m_filter = nullptr;
  std::vector<QKeySequenceEdit*> m_primary;
  std::vector<QKeySequenceEdit*> m_alternate;
};

}  // namespace librecam::app
