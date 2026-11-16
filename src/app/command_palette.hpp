#pragma once

#include <QDialog>
#include <QString>
#include <vector>

class QAction;
class QLineEdit;
class QListWidget;

namespace LibreCam {

/// Command search: type part of a command's name and press Enter to run it. Every menu command is
/// listed with its menu path and its shortcut.
class CommandPalette : public QDialog {
  Q_OBJECT

 public:
  struct Entry {
    QString path;       ///< "Point > Track forward"
    QAction* action = nullptr;
  };
  explicit CommandPalette(QWidget* parent = nullptr);
  void setEntries(std::vector<Entry> entries);
  void open() override;

 protected:
  bool eventFilter(QObject* watched, QEvent* event) override;

 private:
  void refilter();
  void runCurrent();

  QLineEdit* m_search = nullptr;
  QListWidget* m_list = nullptr;
  std::vector<Entry> m_entries;
  std::vector<int> m_shown;  // index into m_entries for each row
};

}  // namespace LibreCam
