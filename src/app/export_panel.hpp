#pragma once

#include <QString>
#include <QStringList>
#include <QWidget>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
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
  /// The exporters' own options as chosen: frame rate, scale, rotation order (for chan) and whether
  /// only the work range goes out (the caller fills in the frames).
  [[nodiscard]] double fps() const;
  [[nodiscard]] double scale() const;
  [[nodiscard]] QString rotationOrder() const;
  [[nodiscard]] bool onlyWorkRange() const;

 signals:
  void exportRequested(const QString& formatId, const QString& directory);

 private:
  QComboBox* m_format = nullptr;
  QLineEdit* m_folder = nullptr;
  QPushButton* m_export = nullptr;
  QLabel* m_note = nullptr;
  QDoubleSpinBox* m_fps = nullptr;
  QDoubleSpinBox* m_scale = nullptr;
  QComboBox* m_order = nullptr;
  QCheckBox* m_range = nullptr;
};

}  // namespace LibreCam
