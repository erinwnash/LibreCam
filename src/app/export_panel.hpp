#pragma once

#include <optional>

#include <QString>
#include <QStringList>
#include <QWidget>
#include <string>

#include "librecam/stmap.hpp"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QGroupBox;
class QLabel;
class QLineEdit;
class QSpinBox;
class QPushButton;

namespace LibreCam {

/// Everything that is written out, in three sections that each workspace shows what it needs of:
/// the camera (Solve and QC), the 2D tracks and 3D points (Track), the lens: STMaps, the undistorted plate
/// and redistorting a render, with their overscan (Distortion). The Export workspace shows all three. One
/// folder serves them all. The last choices are remembered between runs.
class ExportPanel : public QWidget {
  Q_OBJECT

 public:
  enum class Context { kTrack, kCamera, kDistortion, kAll };

  explicit ExportPanel(QWidget* parent = nullptr);
  /// Which sections are shown.
  void setContext(Context context);
  /// The camera formats (the lens maps have their own section and are left out of this list).
  void setFormats(const QStringList& ids);
  /// Whether there is a solve to export; the camera button explains itself when there is not.
  void setReady(bool ready, const QString& why);
  /// Whether there is a lens for the maps and plates; the distortion buttons explain themselves when not.
  void setLensReady(bool ready, const QString& why);
  /// Whether there are points to write.
  void setTracksReady(bool ready);
  /// The plate's size, for the overscan readout and as the smallest final size.
  void setPlateSize(int width, int height);
  /// The least overscan that keeps every plate pixel through the lens (nothing without a lens): shown beside the
  /// sizes, and a setting under it is flagged.
  void setNeededOverscan(std::optional<librecam::Overscan> needed);
  /// The project's overscan (set on the Distortion page). The overscan here shows it, locked, unless Override is
  /// ticked: then the boxes are free and red, and the exports use them instead.
  void setProjectOverscan(const librecam::OverscanSpec& spec);
  [[nodiscard]] bool overscanOverridden() const;

  // ----- Camera -----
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
  /// The ground and the proxies go in (the exporters that write geometry: USD, Alembic).
  [[nodiscard]] bool withGeometry() const;
  /// Key the package scripts' camera linearly (the "keys" export setting).
  [[nodiscard]] bool linearKeys() const;

  // ----- 2D tracks and 3D points -----
  /// Index into the "Write" list: 0..5 the 2D track formats (TrackFormat order), 6.. the 3D point formats.
  [[nodiscard]] int trackWhat() const;
  [[nodiscard]] int trackCoordinates() const;
  [[nodiscard]] bool trackSelectedOnly() const;
  [[nodiscard]] bool trackIncludeLost() const;
  [[nodiscard]] bool trackWorkRange() const;

  // ----- Distortion -----
  /// "both", "undistort" or "redistort" (empty when neither map is ticked), and whether only the current
  /// frame's maps are written.
  [[nodiscard]] std::string lensKind() const;
  /// What the export's files are called (the typed name, else the project's), for settings "name".
  [[nodiscard]] std::string exportName() const;
  /// The project's name, used when no name is typed. A different project clears a typed name.
  void setDefaultName(const QString& name);
  /// The project's pipeline settings: their export folder (filled in) replaces the folder, and the folder and the
  /// name say they came from `source`. `problem` (a template field with no value) is shown instead. Empty folder and
  /// problem: no pipeline; the folder goes back to the one last chosen here.
  void setPipelineDefaults(const QString& folder, const QString& source, const QString& problem);
  [[nodiscard]] bool lensSingleFrame() const;
  /// The overscan as asked for: pixels, a share of the plate, or the final size of the straight image. It
  /// widens the undistort map and the undistorted plate; redistort maps and redistorted renders are always
  /// the plate's size.
  [[nodiscard]] librecam::OverscanSpec overscan() const;

 signals:
  /// Write the camera in this format.
  void exportRequested(const QString& formatId, const QString& directory);
  void tracksRequested(const QString& directory);
  /// The frame rate box was changed by hand: it is the project's frame rate (the exports and playback use it).
  void fpsEdited(double fps);
  void stmapsRequested(const QString& directory);
  void undistortedPlateRequested(const QString& directory);
  /// Asks for the render to put the lens back on, then for the folder (the window does both).
  void redistortRequested();

 private:
  /// The folder, asking for one when the box is empty; empty when cancelled. Remembers it.
  [[nodiscard]] QString folder();
  void saveChoices();
  void updateOverscanReadout();
  /// Shows the project's overscan in the boxes (when not overridden), and the locked or overridden look.
  void applyOverscanLock();
  void showSpec(const librecam::OverscanSpec& spec);

  QLineEdit* m_folder = nullptr;
  QLineEdit* m_name = nullptr;
  QString m_defaultName;
  QString m_pipelineFolder;  ///< The folder the pipeline settings gave, while it is shown.
  QGroupBox* m_camera = nullptr;
  QGroupBox* m_tracks = nullptr;
  QGroupBox* m_lens = nullptr;
  // Camera
  QComboBox* m_format = nullptr;
  QPushButton* m_export = nullptr;
  QLabel* m_note = nullptr;
  QDoubleSpinBox* m_fps = nullptr;
  QSpinBox* m_offset = nullptr;
  QDoubleSpinBox* m_scale = nullptr;
  QComboBox* m_order = nullptr;
  QComboBox* m_up = nullptr;
  QCheckBox* m_range = nullptr;
  QCheckBox* m_geometry = nullptr;
  QCheckBox* m_linearKeys = nullptr;
  // Tracks
  QComboBox* m_trackWhat = nullptr;
  QComboBox* m_trackCoords = nullptr;
  QCheckBox* m_trackSelected = nullptr;
  QCheckBox* m_trackLost = nullptr;
  QCheckBox* m_trackRange = nullptr;
  QPushButton* m_trackExport = nullptr;
  // Distortion
  QCheckBox* m_undistort = nullptr;
  QCheckBox* m_redistort = nullptr;
  QCheckBox* m_single = nullptr;
  QComboBox* m_overscanMode = nullptr;
  QDoubleSpinBox* m_overscanPixels = nullptr;
  QDoubleSpinBox* m_overscanPercent = nullptr;
  QWidget* m_overscanSize = nullptr;
  QSpinBox* m_overscanWidth = nullptr;
  QSpinBox* m_overscanHeight = nullptr;
  QLabel* m_overscanReadout = nullptr;
  QCheckBox* m_overscanOverride = nullptr;
  librecam::OverscanSpec m_projectOverscan;
  QPushButton* m_writeMaps = nullptr;
  QPushButton* m_writePlate = nullptr;
  QPushButton* m_redistortRender = nullptr;
  QLabel* m_lensNote = nullptr;
  int m_plateWidth = 0;
  int m_plateHeight = 0;
  std::optional<librecam::Overscan> m_neededOverscan;
};

}  // namespace LibreCam
