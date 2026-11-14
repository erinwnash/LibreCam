#pragma once

#include <QImage>
#include <QLabel>
#include <QMainWindow>
#include <QProgressBar>
#include <QSlider>
#include <QString>
#include <atomic>
#include <librecam/version.hpp>
#include <memory>
#include <vector>

#include "scene_view.hpp"
#include "session/session.hpp"

class QAction;
class QListWidget;
class QPlainTextEdit;
class QThread;

// Main window of the LibreCam desktop application (Qt6 Widgets).
//
// Open an image sequence, scrub it, track it, solve it, and see the tracks drawn on the plate. The
// work is done by librecam::Session (Qt-free, tested headless); this window only shows it. Track and
// solve run on a worker thread and never block the UI thread; the session is read only while idle.
namespace LibreCam {

// The plate with the track markers over it, fitted to the widget.
class PlateView : public QWidget {
  Q_OBJECT

 public:
  explicit PlateView(QWidget* parent = nullptr);
  void setImage(const QImage& image);
  void setMarkers(std::vector<librecam::Marker> markers);
  void setSelected(int trackId) {
    m_selected = trackId;
    update();
  }

 signals:
  /// A click on the plate, in image pixels.
  void clicked(double x, double y);

 protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;

 private:
  QRectF imageRect() const;
  QImage m_image;
  int m_selected = -1;
  std::vector<librecam::Marker> m_markers;
};

class MainWindow : public QMainWindow {
  Q_OBJECT

 public:
  explicit MainWindow(QWidget* parent = nullptr);
  ~MainWindow() override;
  [[nodiscard]] QString title() const;

  /// Opens a sequence. False (and the reason in the status bar) on failure.
  bool openSequence(const QString& spec);
  /// Tracks, then solves. `finished` carries the outcome when both are done.
  void trackAndSolve();
  void trackOnly();
  void solveOnly();
  void showLastFrame() {
    m_slider->setValue(m_slider->maximum());
    showFrame(m_slider->maximum());
  }
  [[nodiscard]] const librecam::Session& session() const {
    return m_session;
  }
  [[nodiscard]] bool busy() const {
    return m_busy;
  }
  /// Loads a measured lens (calibration or lens profile file) as the starting point of the next
  /// solve. False, with the reason in the status bar, when it cannot be read.
  bool loadLensProfile(const QString& path);
  /// Exports the solved camera with the named exporter into `directory`.
  bool exportTo(const QString& exporterId, const QString& directory);
  void setUndistorted(bool on);
  [[nodiscard]] SceneView* sceneView() const {
    return m_scene;
  }

 signals:
  /// A background step ended; `message` is what the status bar shows.
  void stepFinished(bool ok, const QString& message);
  void progressed(const QString& stage, double fraction);

 private:
  void showFrame(int frame);
  void refreshPanels();
  void deleteSelectedTracker();
  void startStep(bool track, bool solve);
  void setBusy(bool busy);
  void openSequenceDialog();
  void openProjectDialog();
  void saveProjectDialog();
  void lensProfileDialog();
  void exportDialog();

  librecam::Session m_session;
  PlateView* m_view = nullptr;
  QSlider* m_slider = nullptr;
  QLabel* m_statusLabel = nullptr;
  QProgressBar* m_progress = nullptr;
  QListWidget* m_trackList = nullptr;
  QPlainTextEdit* m_health = nullptr;
  SceneView* m_scene = nullptr;
  QAction* m_undistortAction = nullptr;
  QAction* m_trackAction = nullptr;
  QAction* m_solveAction = nullptr;
  QAction* m_runAction = nullptr;
  librecam::track::AutotrackSettings m_settings;
  bool m_busy = false;
  QThread* m_worker = nullptr;
};

}  // namespace LibreCam
