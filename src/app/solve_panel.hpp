#pragma once

#include <QString>
#include <QStringList>
#include <QWidget>
#include <functional>

#include "sensor_catalog.hpp"

class QCheckBox;
class QFrame;
class QLineEdit;
class QToolButton;
class QTreeWidget;
class QTreeWidgetItem;
class QComboBox;
class QDoubleSpinBox;
class QSpinBox;
class QLabel;
class QListWidget;
class QPlainTextEdit;
class QPushButton;

namespace LibreCam {

/// What the user asked of the next solve, from the panel's controls.
struct SolveChoices {
  int mode = 0;                 ///< 0 automatic, 1 free camera, 2 planar, 3 nodal
  int focal = 0;                ///< 0 solve it from the shot, 1 hold the value, 2 variable (a zoom)
  double known_focal_px = 0.0;  ///< above 0: the focal length is known (pixels)
  bool focal_approximate = false;  ///< the focal length above is only a starting value: the solve may move it
  double squeeze = 0.0;            ///< anamorphic squeeze (fx = f / squeeze); 0: not given, look for it in the shot
  bool fit_lens = true;         ///< estimate lens distortion and keep it when it earns its place
  bool remove_bad = false;      ///< solve again without the tracks judged bad
  bool deactivate_moving = true;  ///< first switch off tracks that move by themselves
  double rolling_shutter = 0.0; ///< readout in frame periods; 0 is a global shutter
  int pixel_aspect_state = 0;   ///< 0 fixed, 1 fine adjust, 2 unknown
  int lens_centre_state = 0;    ///< 0 fixed, 1 fine adjust, 2 unknown
  double blend_edge_px = 0.0;   ///< fade a track's weight over this many pixels at the frame edge; 0 off
  int blend_lifetime_frames = 0;  ///< fade a track's weight over this many frames at each end; 0 off
};

/// The Solve workspace: how the camera is solved (the strategy is the user's to choose), what the
/// last solve achieved, why it may be failing, and the earlier solves to compare with or go back to.
class SolvePanel : public QWidget {
  Q_OBJECT

 public:
  enum class State { kNone, kStale, kGood, kWarning };

  explicit SolvePanel(QWidget* parent = nullptr);

  void setState(State state, const QString& headline);
  void setStats(const QString& error, const QString& coverage, const QString& focal, const QString& distortion);
  /// The explanation of the last solve: what it did, and what is wrong with it.
  void setDiagnosis(const QString& text);
  [[nodiscard]] QPlainTextEdit* diagnosis() const {
    return m_diagnosis;
  }
  [[nodiscard]] SolveChoices choices() const;
  /// The focal length the camera has now, so the field can start from it.
  void setFocalPx(double px);
  /// The plate's width in pixels, to turn a lens in millimetres and a sensor width into pixels.
  void setImageWidth(int width);
  /// The sensors to choose from (see loadSensorPresets), as a tree that twirls open: Digital cameras, Phones and Film,
  /// then each maker, each camera, and the camera's shooting formats. A custom size can always be typed instead.
  void setSensorPresets(const QList<SensorPreset>& presets);
  /// Puts a sensor size (mm) in the boxes, as a custom size (from the database browser).
  void setSensorMm(double width, double height);
  /// The sensor size in the boxes now, in millimetres (0 when not given).
  [[nodiscard]] double sensorWidthMm() const;
  [[nodiscard]] double sensorHeightMm() const;
  /// The lens focal length in the box (mm; 0 when not given) and whether it is marked approximate.
  [[nodiscard]] double focalMm() const;
  [[nodiscard]] bool focalApproximate() const;
  void setFocalMm(double mm, bool approximate);
  /// Shows the camera's squeeze: 0 (or a default of 1) as "detect from the shot"; otherwise the value, with where it
  /// came from ("metadata", "user", "detected") in the tooltip. No change is signalled.
  void setSqueeze(double value, const QString& source);
  /// The scene units shown ("m", "cm", ...); picking another asks the window to change them.
  void setUnits(const QString& unit);
  /// One line per kept solve, oldest first.
  void setVersions(const QStringList& lines);
  void setBusy(bool busy);
  /// The compact card (status, figures, View 3D Scene) or the whole panel with the strategy controls.
  void setCompact(bool compact);

 signals:
  void view3dRequested();
  void solveRequested();
  /// Solve again from the current solve (after trimming frames or keys).
  void refineRequested();
  void unitsRequested(const QString& unit);
  void restoreRequested(int index);
  void compareRequested(int index);

 private:
  QWidget* m_detail = nullptr;
  QPushButton* m_view3d = nullptr;
  QLabel* m_dot = nullptr;
  QLabel* m_headline = nullptr;
  QLabel* m_error = nullptr;
  QLabel* m_coverage = nullptr;
  QLabel* m_focal = nullptr;
  QLabel* m_distortion = nullptr;
  QComboBox* m_mode = nullptr;
  QComboBox* m_focalMode = nullptr;
  QDoubleSpinBox* m_known = nullptr;
  QDoubleSpinBox* m_focalMm = nullptr;
  QCheckBox* m_approx = nullptr;  ///< "Approximate": the focal length is a starting value, not held
  QComboBox* m_squeezePreset = nullptr;
  QDoubleSpinBox* m_squeeze = nullptr;  ///< Anamorphic squeeze; 0 = detect from the shot.
  QToolButton* m_sensorPreset = nullptr;  ///< Shows the chosen camera and format; opens the tree of presets
  QFrame* m_sensorPopup = nullptr;
  QTreeWidget* m_sensorTree = nullptr;
  QLineEdit* m_sensorFilter = nullptr;
  std::function<void()> m_fromMillimetres;  ///< The focal length in pixels from the lens and the sensor width
  void choosePreset(int index);
  void showCustomSize();
  void showSensorTree();
  void filterSensorTree(const QString& text);
  QDoubleSpinBox* m_sensorMm = nullptr;      ///< Sensor width (x), mm.
  QDoubleSpinBox* m_sensorHeightMm = nullptr;  ///< Sensor height (y), mm.
  QList<SensorPreset> m_presets;
  int m_imageWidth = 0;
  QCheckBox* m_lens = nullptr;
  QCheckBox* m_bad = nullptr;
  QCheckBox* m_moving = nullptr;
  QDoubleSpinBox* m_shutter = nullptr;
  QComboBox* m_aspectState = nullptr;
  QComboBox* m_centreState = nullptr;
  QDoubleSpinBox* m_blendEdge = nullptr;
  QSpinBox* m_blendLife = nullptr;
  QPushButton* m_solve = nullptr;
  QPushButton* m_refine = nullptr;
  QComboBox* m_units = nullptr;
  QPlainTextEdit* m_diagnosis = nullptr;
  QListWidget* m_versions = nullptr;
  QPushButton* m_restore = nullptr;
  QPushButton* m_compare = nullptr;
};

}  // namespace LibreCam
