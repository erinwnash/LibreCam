#pragma once

#include <QString>
#include <QStringList>
#include <QWidget>
#include <string>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QSpinBox;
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
  /// Added to the frame numbers the files carry (0: the plate's own).
  [[nodiscard]] int frameOffset() const;
  void setFps(double fps);
  [[nodiscard]] double scale() const;
  [[nodiscard]] QString rotationOrder() const;
  /// "y" or "z": which way is up in the file (the world here is Z up; most packages are Y up).
  [[nodiscard]] std::string upAxis() const;
  [[nodiscard]] bool onlyWorkRange() const;
  /// The STMap options, shown for the "lens" format: "both", "undistort" or "redistort" (empty when
  /// neither map is ticked), the overscan in pixels, and whether only the current frame is written.
  [[nodiscard]] std::string lensKind() const;
  [[nodiscard]] int lensOverscan() const;
  [[nodiscard]] bool lensSingleFrame() const;

 signals:
  void exportRequested(const QString& formatId, const QString& directory);

 private:
  QComboBox* m_format = nullptr;
  QLineEdit* m_folder = nullptr;
  QPushButton* m_export = nullptr;
  QLabel* m_note = nullptr;
  QDoubleSpinBox* m_fps = nullptr;
  QSpinBox* m_offset = nullptr;
  QDoubleSpinBox* m_scale = nullptr;
  QComboBox* m_order = nullptr;
  QComboBox* m_up = nullptr;
  QCheckBox* m_range = nullptr;
  QWidget* m_lensOptions = nullptr;  ///< STMap options, visible only for the lens format
  QCheckBox* m_undistort = nullptr;
  QCheckBox* m_redistort = nullptr;
  QSpinBox* m_overscan = nullptr;
  QCheckBox* m_single = nullptr;
};

}  // namespace LibreCam
