#pragma once

#include <QString>
#include <QStringList>
#include <QWidget>

class QComboBox;
class QLabel;
class QLineEdit;
class QPushButton;

namespace LibreCam {

/// The Export workspace: pick a format and a folder and write the solved camera. The last choices are
/// remembered between runs.
class ExportPanel : public QWidget {
  Q_OBJECT

 public:
  explicit ExportPanel(QWidget* parent = nullptr);
  void setFormats(const QStringList& ids);
  /// Whether there is a solve to export; the button explains itself when there is not.
  void setReady(bool ready, const QString& why);

 signals:
  void exportRequested(const QString& formatId, const QString& directory);

 private:
  QComboBox* m_format = nullptr;
  QLineEdit* m_folder = nullptr;
  QPushButton* m_export = nullptr;
  QLabel* m_note = nullptr;
};

}  // namespace LibreCam
