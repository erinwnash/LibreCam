#include "main_window.hpp"

#include "crash_report.hpp"
#include "librecam/report/crash_trace.hpp"
#include "report/report_dialog.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <numbers>

#include "curve_window.hpp"
#include <QDesktopServices>
#include <QUrl>

#include "extra_tools.hpp"
#include "librecam/depth_fusion.hpp"
#include "librecam/output_guard.hpp"
#include "librecam/pipeline_settings.hpp"
#include "live/live_server.hpp"
#include "script_console.hpp"
#include "value_undo.hpp"
#include "lens/db_browser.hpp"
#include "sensor_catalog.hpp"
#include "lens_window.hpp"
#include "librecam/lens_profile.hpp"

#include <librecam/version_up.hpp>

#include <array>
#include <cmath>
#include <filesystem>
#include <limits>
#include <sstream>

#include <QAction>
#include <QActionGroup>
#include <QApplication>
#include <QCheckBox>
#include <QStyle>
#include <QToolButton>
#include <QWidgetAction>
#include <QColorDialog>
#include <QCloseEvent>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QGuiApplication>
#include <QDir>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileInfo>
#include <QFormLayout>
#include <QSpinBox>
#include <QAbstractSpinBox>
#include <QKeyEvent>
#include <QTextEdit>
#include <QTimer>
#include <QFileDialog>
#include <QInputDialog>
#include <QLabel>
#include <iostream>
#include <QHBoxLayout>
#include <QLineEdit>
#include <QListWidget>
#include <QStandardPaths>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <fstream>
#include <iterator>
#include <QMetaObject>
#include <QIcon>
#include <QPainter>
#include <QPixmap>
#include <QPlainTextEdit>
#include <QProgressDialog>
#include <QPushButton>
#include <QScrollArea>
#include <QSettings>
#include <QSignalBlocker>
#include <QStatusBar>
#include <QTabBar>
#include <QThread>
#include <QToolBar>
#include <QVBoxLayout>
#include <QWidget>
#include <algorithm>
#include <cstring>

#include "librecam/clip_metadata.hpp"
#include <cctype>
#include <utility>

namespace {
// The colour-space ID a file carries for itself: OpenEXR's colorInteropID, or what OpenImageIO read as its colour
// space. Empty when there is none.
std::string interop_id_of(const nlohmann::json& metadata) {
  if (!metadata.is_object()) {
    return {};
  }
  for (const char* key : {"colorInteropID", "colorInteropId", "oiio:ColorSpace"}) {
    if (const auto it = metadata.find(key); it != metadata.end() && it->is_string() && !it->get<std::string>().empty()) {
      return it->get<std::string>();
    }
  }
  return {};
}
}  // namespace

namespace LibreCam {

namespace {

// Display defaults for what a file holds: float images are scene-linear, the rest sRGB encoded.
bool holds_linear_light(const std::filesystem::path& file) {
  std::string ext = file.extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return ext == ".exr" || ext == ".hdr";
}

// A transport button's picture: a filled triangle or bar, drawn in code so no image files ship.
QIcon transport_icon(const QLatin1String& kind) {
  QPixmap pm(40, 40);
  pm.setDevicePixelRatio(2.0);
  pm.fill(Qt::transparent);
  QPainter p(&pm);
  p.setRenderHint(QPainter::Antialiasing);
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(234, 236, 239));
  const auto triangle = [&](double x, bool right) {
    QPolygonF t;
    if (right) {
      t << QPointF(x, 4) << QPointF(x + 11, 10) << QPointF(x, 16);
    } else {
      t << QPointF(x + 11, 4) << QPointF(x, 10) << QPointF(x + 11, 16);
    }
    p.drawPolygon(t);
  };
  // Play is a bare triangle; a frame step is a small triangle against a bar; first and last are two triangles
  // against a bar, so none of the others can be taken for play.
  const auto small = [&](double x, bool right) {
    QPolygonF t;
    if (right) {
      t << QPointF(x, 6) << QPointF(x + 7, 10) << QPointF(x, 14);
    } else {
      t << QPointF(x + 7, 6) << QPointF(x, 10) << QPointF(x + 7, 14);
    }
    p.drawPolygon(t);
  };
  if (kind == QLatin1String("play")) {
    triangle(5.0, true);
  } else if (kind == QLatin1String("playback")) {
    triangle(4.0, false);
  } else if (kind == QLatin1String("next")) {  // bar, then a small triangle
    p.drawRect(QRectF(5.0, 5.0, 2.0, 10.0));
    small(8.5, true);
  } else if (kind == QLatin1String("prev")) {  // a small triangle, then a bar
    small(4.5, false);
    p.drawRect(QRectF(13.0, 5.0, 2.0, 10.0));
  } else if (kind == QLatin1String("last")) {  // two small triangles, then a bar
    small(1.5, true);
    small(7.5, true);
    p.drawRect(QRectF(15.5, 5.0, 2.0, 10.0));
  } else {  // first: a bar, then two small triangles
    p.drawRect(QRectF(2.5, 5.0, 2.0, 10.0));
    small(5.5, false);
    small(11.5, false);
  }
  return QIcon(pm);
}

}  // namespace

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
  qApp->installEventFilter(this);  // eventFilter: Shift+arrows never select anything
  m_valueUndo = new ValueUndo(this);  // first: it watches every box that is shown from here on
  m_valueUndo->setStepSource([](const void* s) { return static_cast<const librecam::Session*>(s)->edit_step_counter(); },
                             &m_session);
  auto* central = new QWidget(this);
  m_centralWidget = central;
  auto* layout = new QVBoxLayout(central);
  m_centralLayout = layout;
  m_view = new PlateView(central);
  m_slider = new QSlider(Qt::Horizontal, central);
  m_slider->setEnabled(false);
  m_timeline = new GroupTimeline(this);  // lives in the bottom dock, with the track groups
  layout->addWidget(m_view, 1);
  layout->addWidget(m_slider);
  layout->setContentsMargins(0, 0, 0, 0);
  layout->setSpacing(0);
  setCentralWidget(central);

  m_statusLabel = new QLabel(QString::fromUtf8(librecam::version().data()), this);
  // A long message must not widen the window (it jumps about when it does): it is cut at the edge.
  m_statusLabel->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  m_statusLabel->setMinimumWidth(0);
  m_progress = new QProgressBar(this);
  m_progress->setRange(0, 1000);
  m_progress->setMaximumWidth(200);
  m_progress->setVisible(false);
  m_cancelButton = new QPushButton(tr("Cancel (Esc)"), this);
  m_cancelButton->setVisible(false);
  statusBar()->addWidget(m_statusLabel, 1);
  m_cacheLabel = new QLabel(this);
  m_cacheLabel->setToolTip(tr("Frames held in memory, ready to scrub and play"));
  statusBar()->addPermanentWidget(m_cacheLabel);
  m_clearCacheButton = new QToolButton(this);
  m_clearCacheButton->setIcon(style()->standardIcon(QStyle::SP_TrashIcon));
  m_clearCacheButton->setAutoRaise(true);
  m_clearCacheButton->setToolTip(tr("Clear the frame cache (asks first). Cached frames are kept until you do "
                                    "this; they are read again from disk as they are next needed."));
  connect(m_clearCacheButton, &QToolButton::clicked, this, [this] { clearCacheDialog(); });
  statusBar()->addPermanentWidget(m_clearCacheButton);
  // The undistorted plate's disk cache filling in the background: in red, with its own stop button.
  m_diskFillLabel = new QLabel(this);
  m_diskFillLabel->setStyleSheet(QStringLiteral("color: #e53935; font-weight: bold;"));
  m_diskFillLabel->setVisible(false);
  statusBar()->addPermanentWidget(m_diskFillLabel);
  m_diskFillCancelButton = new QToolButton(this);
  m_diskFillCancelButton->setText(tr("Stop caching"));
  m_diskFillCancelButton->setToolTip(tr("Stop writing undistorted frames to the disk cache (the frames written stay)"));
  m_diskFillCancelButton->setVisible(false);
  connect(m_diskFillCancelButton, &QToolButton::clicked, this, [this] { m_diskFillCancel = true; });
  statusBar()->addPermanentWidget(m_diskFillCancelButton);
  m_prefetch = std::make_unique<FramePrefetcher>(m_store, this);
  m_undistortPrefetch = std::make_unique<FramePrefetcher>(m_undistortStore, this);
  connect(m_undistortPrefetch.get(), &FramePrefetcher::frameReady, this, [this](int) { updateCacheLabel(); });
  // Back to the usual colour once the caching stops.
  connect(m_undistortPrefetch.get(), &FramePrefetcher::idle, this, [this] { updateCacheLabel(); });
  connect(m_prefetch.get(), &FramePrefetcher::idle, this, [this] { updateCacheLabel(); });
  connect(m_prefetch.get(), &FramePrefetcher::frameReady, this, [this](int frame) {
    updateCacheLabel();
    if (frame % 6 == 0) {
      assessShot();  // now and then as frames arrive, not on every one
    }
  });
  {
    QSettings saved;
    m_target = std::clamp(saved.value("autotrack/target", 100).toInt(), 5, 3000);
    m_spacing = std::max(0.0, saved.value("autotrack/spacing", 0.0).toDouble());
    m_sensitivity = std::clamp(saved.value("autotrack/sensitivity", 0.5).toDouble(), 0.0, 1.0);
  }
  m_previewTimer = new QTimer(this);
  m_previewTimer->setSingleShot(true);
  m_previewTimer->setInterval(250);
  connect(m_previewTimer, &QTimer::timeout, this, [this] { updateAutotrackPreview(); });
  // The user's cache size, when they have set one; otherwise half of this machine's memory.
  // The frames the tracker reads are kept in memory too, so tracking runs from memory and not from disk:
  // up to 40 % of the machine (the viewer's cache has its own share).
  m_session.set_tracking_cache_budget(physical_memory_bytes() / 10 * 3);  // 30 %
  if (const double gb = QSettings().value("cache/budgetGB", 0.0).toDouble(); gb > 0.0) {
    m_store.set_budget(static_cast<std::uint64_t>(gb * 1024.0 * 1024.0 * 1024.0), 0);
  }
  statusBar()->addPermanentWidget(m_progress);
  statusBar()->addPermanentWidget(m_cancelButton);
  connect(m_cancelButton, &QPushButton::clicked, this, [this] { cancelStep(); });

  auto* file = menuBar()->addMenu(tr("&File"));
  // A project starts from its footage: New asks for the sequence (and for unsaved work first).
  file->addAction(tr("&New Project..."), QKeySequence::New, this, [this] { openSequenceDialog(); });
  file->addAction(tr("Open &Sequence..."), QKeySequence::Open, this,
                  [this] { openSequenceDialog(); });
  m_rangeAction = file->addAction(tr("Sequence &Frame Range..."), this, [this] { frameRangeDialog(); });
  m_rangeAction->setEnabled(false);
  file->addAction(tr("Open &Project..."), this, [this] { openProjectDialog(); });
  file->addAction(tr("Read Camera from &Original Clip..."), this, [this] { readClipCamera(); })
      ->setToolTip(tr("Frames converted from a phone video lose its metadata: point at the original .mov (or a photo "
                      "from the same lens) to read its focal length and work out the sensor size of the picture."));
  file->addAction(tr("Re&link Footage..."), this, [this] { relinkFootage(); })
      ->setToolTip(tr("The plate moved or was renamed: point the project at it again. Tracks, solve and everything "
                      "else are kept; the frames must be the same size."));
  m_recentMenu = file->addMenu(tr("Open &Recent"));
  rebuildRecentMenu();
  file->addAction(tr("&Save Project"), QKeySequence::Save, this, [this] { saveProject(); });
  file->addAction(tr("Save Project &As..."), QKeySequence(QStringLiteral("Ctrl+Shift+S")), this,
                  [this] { saveProjectDialog(); });
  file->addAction(tr("Save &Next Version"), QKeySequence(QStringLiteral("Ctrl+Alt+S")), this,
                  [this] { saveNextVersion(); });
  file->addAction(tr("&Export Camera..."), this, [this] { exportDialog(); });
  file->addAction(tr("Project Se&ttings..."), this, [this] { projectSettingsDialog(); });
  file->addAction(tr("Export 2D &Tracks or 3D Points..."), this, [this] { exportTracksDialog(); });
  file->addAction(tr("&Import 2D Tracks..."), this, [this] { importTracksDialog(); });
  file->addSeparator();
  file->addAction(tr("Load &Depth Pass Beside the Plate..."), this, [this] { depthPassDialog(); });
  m_removeDepthAction = file->addAction(tr("Remove the Depth Pass"), this, [this] {
    m_session.clear_depth_pass();
    m_depthAction->setChecked(false);
    m_removeDepthAction->setEnabled(false);
    statusLine(tr("depth pass removed; its files were never changed"));
    showFrame(m_slider->value());
  });
  m_removeDepthAction->setEnabled(false);
  file->addAction(tr("Check the Depth Pass Against the &Solve..."), this, [this] { depthAlignReport(); });
  file->addSeparator();
  m_writePlateAction = file->addAction(tr("Write &Undistorted Plate..."), this, [this] { writePlateDialog(); });
  m_redistortAction = file->addAction(tr("&Redistort a Render..."), this, [this] { redistortDialog(); });
  m_writePlateAction->setEnabled(false);
  m_redistortAction->setEnabled(false);
  file->addAction(tr("Write &Preview (proxies and grid through the camera)..."), this, [this] { writePreviewDialog(); });
  file->addAction(tr("Write S&tabilised Plate..."), this, [this] { writeStabilisedDialog(); });
  file->addAction(tr("Write Undistort / Redistort &STMaps (EXR)..."), this, [this] { writeStMapsDialog(); });
  file->addSeparator();
  file->addAction(tr("A&utosave interval..."), this, [this] { autosaveSettingsDialog(); });
  file->addAction(tr("&Quit"), QKeySequence::Quit, this, &QWidget::close);

  auto* edit = menuBar()->addMenu(tr("&Edit"));
  m_undoAction = edit->addAction(tr("&Undo point edit"), QKeySequence::Undo, this, [this] { undoOrRedo(false); });
  m_undoAction->setShortcuts({QKeySequence(QKeySequence::Undo), QKeySequence(Qt::Key_U)});
  m_undoAction->setEnabled(false);
  m_redoAction = edit->addAction(tr("&Redo point edit"), this, [this] { undoOrRedo(true); });
  m_redoAction->setShortcuts({QKeySequence(QStringLiteral("Ctrl+Shift+Z")), QKeySequence(QStringLiteral("Ctrl+Y"))});
  m_redoAction->setEnabled(false);
  m_deleteAction = edit->addAction(tr("&Delete selected points"), QKeySequence::Delete, this,
                                   [this] { deleteSelected(); });
  addAction(m_deleteAction);
  edit->addSeparator();
  edit->addAction(tr("&Preferences..."), this, [this] { openPreferences(); });
  edit->addSeparator();
  edit->addAction(tr("Select &all points"), QKeySequence::SelectAll, this, [this] {
    std::vector<int> ids;
    for (const librecam::TrackRow& r : m_session.track_rows()) {
      ids.push_back(r.id);
    }
    m_tracks->setSelection(ids, ids.empty() ? -1 : ids.front());
  });
  edit->addAction(tr("&Grow selection  (Shift+Up)"), QKeySequence(Qt::SHIFT | Qt::Key_Up), this,
                  [this] { growSelection(); })
      ->setToolTip(tr("Add the points around the selection on this frame, a wider ring each press."));
  edit->addAction(tr("S&hrink selection  (Shift+Down)"), QKeySequence(Qt::SHIFT | Qt::Key_Down), this,
                  [this] { shrinkSelection(); })
      ->setToolTip(tr("Drop the outermost points of the selection, down to the one at its centre."));
  m_deselectAction = edit->addAction(tr("D&eselect  (Esc, or click empty plate)"), QKeySequence(Qt::Key_Escape),
                                     this, [this] { m_tracks->setSelection({}); });
  addAction(m_deselectAction);

  auto* calc = menuBar()->addMenu(tr("&Calc"));
  m_trackAction = calc->addAction(tr("&Track"), QKeySequence(Qt::Key_T), this, [this] { chooseAndTrack(false); });
  m_solveAction = calc->addAction(tr("&Solve"), QKeySequence(Qt::Key_S), this, [this] { solveOnly(); });
  calc->addAction(tr("&Frame rate..."), this, [this] {
    bool accepted = false;
    const double fps = QInputDialog::getDouble(this, tr("Frame rate"), tr("Frames a second for this shot (playback and exports):"),
                                               m_session.fps(), 1.0, 1000.0, 3, &accepted);
    if (!accepted) {
      return;
    }
    const auto done = m_session.set_fps(fps);
    if (done.ok()) {
      m_playTimer->setInterval(std::max(1, static_cast<int>(1000.0 / (fps * m_playSpeed->value() / 100.0))));
      m_exportPanel->setFps(fps);
    }
    statusLine(done.ok() ? tr("frame rate %1").arg(fps) : QString::fromStdString(done.error().message));
  });
  calc->addAction(tr("&Object groups..."), this, [this] { objectGroupsDialog(); });
  buildDeformMenu(calc);
  buildMocapMenu(calc);
  calc->addAction(tr("&Quick look at the errors after edits"), this, [this] { quickLook(); });
  m_refineAction = calc->addAction(tr("&Refine from the current solve  (Shift+S)"), QKeySequence(Qt::SHIFT | Qt::Key_S), this,
                                   [this] { refineSolve(); });
  m_refineAction->setToolTip(tr("Solve again starting from the current solve (after trimming frames or keys): the first "
                                "solve guides the second, and the world stays where it is."));
  m_runAction = calc->addAction(tr("Track and Solve  (Ctrl+R)"), QKeySequence(Qt::CTRL | Qt::Key_R), this,
                                [this] { chooseAndTrack(true); });
  m_retrackAction = calc->addAction(tr("Track Selected Points &Both Ways  (Shift+T)"), QKeySequence(Qt::SHIFT | Qt::Key_T), this,
                                    [this] { retrackSelected(); });
  m_fillDeadAction = calc->addAction(tr("&Fill Dead Frames of Selected Points"), this, [this] { fillDeadFrames(); });
  m_fillDeadAction->setToolTip(tr("Frames lost for a moment between good ones: each is matched again from the frame "
                                  "before and the frame after, and kept only where both find the same place."));
  m_recoverAction = calc->addAction(tr("Re-track with the solved &Camera (recover lost frames)"), this,
                                    [this] { retrackWithCamera(); });
  m_recoverAction->setToolTip(tr("After a solve: look for frames a point was lost or tracked badly on, where the "
                                 "camera and the point's 3D position say it should be."));
  m_recoverAction->setEnabled(false);
  m_extendAction = calc->addAction(tr("&Extend Tracks and Camera into New Frames"), this, [this] { extendTracks(); });
  m_extendAction->setEnabled(false);
  m_movingAction = calc->addAction(tr("Switch Off &Moving-Object Tracks"), this, [this] { findMovingObjects(); });
  m_movingAction->setToolTip(tr("Find tracks that slide against the rest of the scene and switch them off (kept, not deleted)."));
  m_movingAction->setEnabled(false);
  {
    QMenu* untrackable = calc->addMenu(tr("&Untrackable sections"));
    untrackable->setToolTip(tr("Frames that cannot be tracked (a whip pan, a flash, a lens covered): left out of the "
                               "solve, the camera filled in from the motion either side."));
    untrackable->addAction(tr("Section &starts here (playhead)"), this, [this] { untrackableStart(); });
    untrackable->addAction(tr("Section &ends here (playhead)"), this, [this] { untrackableEnd(); });
    untrackable->addAction(tr("&Remove the section here"), this, [this] { untrackableRemove(); });
    untrackable->addAction(tr("&Clear all sections"), this, [this] { untrackableClear(); });
  }
  calc->addSeparator();
  calc->addAction(tr("&World: ground, orientation, proxy geometry..."), this, [this] { openWorldPanel(); });
  calc->addAction(tr("&Error graph and trim..."), this, [this] { openErrorPanel(); });
  calc->addAction(tr("Camera &path curves (edit, smooth, filter)..."), this, [this] { openCurveWindow(); });
  calc->addAction(tr("Le&ns: grid, straight lines and handles..."), this, [this] { openLensWindow(); });
  calc->addAction(tr("Camera &details..."), this, [this] { cameraDetailsDialog(); });
  calc->addAction(tr("Reset lens &centre to the middle"), this, [this] {
    if (m_busy || !m_session.has_sequence()) {
      return;
    }
    statusLine(m_session.reset_lens_centre() ? tr("Lens centre back in the middle; solve or refine again")
                                             : tr("The lens centre is already in the middle"));
  });
  calc->addAction(tr("Where the &scale could come from..."), this, [this] { scaleSourcesDialog(); });
  calc->addAction(tr("Align world to a set scan (LIDAR, PLY)..."), this, [this] { scanAlignDialog(); });
  calc->addAction(tr("Rough scene from the &depth pass..."), this, [this] { roughSceneFromDepth(); });
  calc->addAction(tr("Surface of This Frame from the Depth Pass..."), this, [this] { exportDepthSurface(); });
  calc->addAction(tr("Apply a Scale Source to the World..."), this, [this] { applyScaleSource(); });
  calc->addAction(tr("Check the Solve Against the Set Scan"), this, [this] { checkAgainstScan(); });
  calc->addAction(tr("Solve Again Using the Set Scan"), this, [this] { solveWithScan(); });
  m_depthCueAction = calc->addAction(tr("Use the depth pass as a weak cue in the solve"));
  m_depthCueAction->setCheckable(true);
  m_depthCueAction->setToolTip(tr("Off by default. A weak guide to the points' relative spacing, from a depth pass of any kind (a "
                                  "depth model's too). Needs a known focal length and an earlier solve to align the pass to; "
                                  "the solve refuses it and says why when it cannot be trusted, and solves again without it if "
                                  "the tracks fit worse with it."));
  connect(m_depthCueAction, &QAction::toggled, this, [this](bool on) { m_session.set_depth_cue_in_solve(on); });
  calc->addAction(tr("Lens and camera &database..."), this, [this] { databaseDialog(); });
  calc->addSeparator();
  m_cancelAction = calc->addAction(tr("&Cancel"), QKeySequence(Qt::Key_Escape), this, [this] { cancelStep(); });
  m_cancelAction->setEnabled(false);
  addAction(m_cancelAction);
  auto* detect = calc->addMenu(tr("Feature detection size"));
  auto* group = new QActionGroup(this);
  for (const int scale : {1, 2, 4}) {
    QAction* a = detect->addAction(scale == 1 ? tr("Full size") : tr("1/%1 size (faster)").arg(scale));
    a->setCheckable(true);
    a->setChecked(scale == 1);
    group->addAction(a);
    connect(a, &QAction::triggered, this, [this, scale] { m_settings.image_scale = scale; });
  }
  calc->addAction(tr("Auto-track &Settings (Advanced panel)"), this, [this] { autotrackDialog(); });
  calc->addAction(tr("Load &Lens Profile..."), this, [this] { lensProfileDialog(); });
  for (QAction* a : {m_trackAction, m_solveAction, m_runAction, m_retrackAction}) {
    a->setEnabled(false);
  }
  // The tracker's type can be changed at any moment while working with it; Grab re-locks it onto the
  // feature as it is on the current frame. Letters are free: T, S and R belong to Calc, and digits
  // would collide with the numpad nudges.
  auto* trackerMenu = menuBar()->addMenu(tr("Trac&ker"));
  auto* modeGroup = new QActionGroup(this);
  struct ModeItem {
    const char* text;
    Qt::Key key;
    librecam::TrackerMode mode;
  };
  const ModeItem modeItems[] = {{"&Pattern  (P)", Qt::Key_P, librecam::TrackerMode::kPattern},
                                {"&Blob / marker  (Shift+B)", Qt::Key_B, librecam::TrackerMode::kMarker},
                                {"&Corner  (C)", Qt::Key_C, librecam::TrackerMode::kCorner}};
  for (int i = 0; i < 3; ++i) {
    QAction* a = trackerMenu->addAction(tr(modeItems[i].text));
    // R, G, B and Y pick the view's channel: Blob is Shift+B.
    a->setShortcut(modeItems[i].key == Qt::Key_B ? QKeySequence(Qt::SHIFT | Qt::Key_B) : QKeySequence(modeItems[i].key));
    a->setCheckable(true);
    modeGroup->addAction(a);
    m_modeActions[i] = a;
    connect(a, &QAction::triggered, this, [this, mode = modeItems[i].mode] { setSelectedMode(mode); });
  }
  m_modeActions[0]->setChecked(true);
  trackerMenu->addSeparator();
  m_grabAction = trackerMenu->addAction(tr("&Grab: re-lock on the feature here  (Shift+G)"));
  m_grabAction->setShortcut(QKeySequence(Qt::SHIFT | Qt::Key_G));
  connect(m_grabAction, &QAction::triggered, this, [this] { grabSelected(); });
  {
    QAction* worst = trackerMenu->addAction(tr("Select the &worst point on this frame"));
    worst->setToolTip(tr("The point whose tracked position is farthest from where the solve puts it, on this frame."));
    connect(worst, &QAction::triggered, this, [this] {
      if (!m_session.has_sequence()) {
        return;
      }
      int best = -1;
      double most = -1.0;
      for (const librecam::Marker& m : m_session.markers_at(m_slider->value())) {
        if (!m.projected || m.lost || m.off) {
          continue;
        }
        const double d = std::hypot(m.x - m.px, m.y - m.py);
        if (d > most) {
          most = d;
          best = m.track_id;
        }
      }
      if (best < 0) {
        statusLine(tr("no solved point on this frame: solve first"));
        return;
      }
      m_tracks->select(best);
      statusLine(tr("point %1 is %2 px from the solve on this frame").arg(best).arg(most, 0, 'f', 2));
    });
  }

  // What the tracker looks at. F flips between the normal picture and the alternative chosen here,
  // at any moment; Track Selected Again (Shift+T) then follows the one tracker with it.
  trackerMenu->addSeparator();
  auto* imageMenu = trackerMenu->addMenu(tr("Tracking &image"));
  auto* imageGroup = new QActionGroup(this);
  struct ImageItem {
    const char* text;
    int kind;
  };
  const ImageItem imageItems[] = {{"&Luma (Rec.709)", 0},
                                  {"&Red channel only", 1},
                                  {"&Green channel only", 2},
                                  {"&Blue channel only", 3},
                                  {"&Band-pass (plate minus a blur of itself)", 4},
                                  {"&Edges (gradient)", 5},
                                  {"&Y (linear-light luminance)", 6},
                                  {"&Desaturated", 7}};
  for (const ImageItem& item : imageItems) {
    QAction* a = imageMenu->addAction(tr(item.text));
    a->setCheckable(true);
    a->setChecked(item.kind == m_altImage);
    imageGroup->addAction(a);
    m_imageActions[item.kind] = a;
    connect(a, &QAction::triggered, this, [this, kind = item.kind] {
      m_altImage = kind;
      m_altActive = true;  // choosing one switches to it
      syncImageUi();
      applyTrackingImage();
    });
  }
  m_altToggle = trackerMenu->addAction(tr("Track on the alternative image  (F)"));
  m_altToggle->setShortcut(QKeySequence(Qt::Key_F));
  m_altToggle->setCheckable(true);
  m_altToggle->setToolTip(tr("Flip between the normal picture and the one chosen under Tracking image."));
  connect(m_altToggle, &QAction::toggled, this, [this](bool on) {
    m_altActive = on;
    syncImageUi();
    applyTrackingImage();
  });

  // Points: everything that can be done with the selected points, on keys and in this menu. The same
  // actions are in the right-click menu on a point.
  auto* point = menuBar()->addMenu(tr("Poi&nt"));
  const auto pointAction = [this, point](const QString& text, const QKeySequence& key, const QString& tip,
                                         std::function<void()> work) {
    QAction* a = point->addAction(text);
    if (!key.isEmpty()) {
      a->setShortcut(key);
    }
    a->setToolTip(tip);
    a->setEnabled(false);
    connect(a, &QAction::triggered, this, [work = std::move(work)] { work(); });
    m_pointActions.push_back(a);
    return a;
  };
  m_trackFwdAction = pointAction(tr("Track &forward from here  (Alt+Right)"), QKeySequence(Qt::ALT | Qt::Key_Right),
                                 tr("Follow the selected points from the playhead to the next key (or the end of the shot). Keys are never changed."),
                                 [this] { trackSelected(librecam::track::TrackDirection::kForward); });
  m_trackBackAction = pointAction(tr("Track &backward from here  (Alt+Left)"), QKeySequence(Qt::ALT | Qt::Key_Left),
                                  tr("Follow the selected points from the playhead back to the previous key (or the start of the shot). Keys are never changed."),
                                  [this] { trackSelected(librecam::track::TrackDirection::kBackward); });
  m_stepFwdAction = pointAction(tr("Track one frame forw&ard  (Shift+Right)"), QKeySequence(Qt::SHIFT | Qt::Key_Right),
                                tr("Follow the selected points to the next frame and go there; hold the key to keep stepping."),
                                [this] { stepTrack(true); });
  m_stepBackAction = pointAction(tr("Track one frame bac&kward  (Shift+Left)"), QKeySequence(Qt::SHIFT | Qt::Key_Left),
                                 tr("Follow the selected points to the previous frame and go there."),
                                 [this] { stepTrack(false); });
  point->addAction(m_retrackAction);  // Track both ways (Shift+T)
  point->addSeparator();
  m_clearFwdAction = pointAction(tr("Clear keys and results &after this frame  (Ctrl+Delete)"),
                                 QKeySequence(Qt::CTRL | Qt::Key_Delete),
                                 tr("Forget everything after this frame; this frame becomes a key to track on from."),
                                 [this] { clearSelectedRange(true); });
  m_clearBackAction = pointAction(tr("Clear keys and results be&fore this frame  (Ctrl+Backspace)"),
                                  QKeySequence(Qt::CTRL | Qt::Key_Backspace),
                                  tr("Forget everything before this frame; this frame becomes a key to track back from."),
                                  [this] { clearSelectedRange(false); });
  QAction* groupAction = pointAction(tr("&Group selected points...  (Ctrl+G)"), QKeySequence(Qt::CTRL | Qt::Key_G),
              tr("Put the selected points in a named, coloured group shown in the tracks panel."),
              [this] { assignGroup(0); });
  m_deleteKeyAction = pointAction(tr("&Delete the key on this frame  (Backspace)"), QKeySequence(Qt::Key_Backspace),
                                  tr("Remove the selected point's key on this frame."), [this] {
                                    const std::vector<int> ids = selection();
                                    if (ids.empty() || m_busy || !m_session.has_sequence()) {
                                      statusLine(tr("Select a point first"));
                                      return;
                                    }
                                    QStringList problems;
                                    for (const int id : ids) {
                                      const auto done = m_session.remove_tracker_key(id, m_slider->value());
                                      if (!done.ok()) {
                                        problems << QString::fromStdString(done.error().message);
                                      }
                                    }
                                    statusLine(problems.isEmpty()
                                                               ? tr("key removed on frame %1 (track again to fill the gap)")
                                                                     .arg(m_slider->value())
                                                               : problems.first());
                                    showFrame(m_slider->value());
                                    refreshPanels();
                                  });
  m_endAction = pointAction(tr("Set or clear the &end here  (E)"), QKeySequence(Qt::Key_E),
                            tr("The point ends on this frame; press again to let it run on."),
                            [this] { toggleSelectedBoundary(false); });
  m_startAction = pointAction(tr("Set or clear the &start here  (Shift+E)"), QKeySequence(Qt::SHIFT | Qt::Key_E),
                              tr("The point starts on this frame; press again to let it run back."),
                              [this] { toggleSelectedBoundary(true); });
  point->addSeparator();
  m_activeAction = pointAction(tr("Switch off / on in the &solve  (X)"), QKeySequence(Qt::Key_X),
                               tr("Leave the selected points out of the solve, or put them back."),
                               [this] { toggleSelectedActive(); });
  m_deactivateFromAction = pointAction(tr("&Deactivate from this frame on  (D)"), QKeySequence(Qt::Key_D),
                                       tr("A deactivation key: from this frame on the point is off in the solve."),
                                       [this] { setActiveKey(false); });
  m_reactivateFromAction = pointAction(tr("&Reactivate from this frame on  (Shift+D)"), QKeySequence(Qt::SHIFT | Qt::Key_D),
                                       tr("A reactivation key: from this frame on the point is on again."),
                                       [this] { setActiveKey(true); });
  m_acceptAction = pointAction(tr("&Accept: switch back on for good"), QKeySequence(),
                               tr("Undo a rejection: weight back, every frame on, and the checks do not judge it again."),
                               [this] { acceptSelected(); });
  point->addSeparator();
  point->addAction(tr("Mark as &coplanar (on one plane)"), this, [this] { markCoplanar(); })
      ->setToolTip(tr("The selected points lie on one plane (a wall, the floor, a table top). Solve and Refine find "
                      "that plane and pull the points onto it. Four or more points."));
  point->addAction(tr("Take out of &their coplanar groups"), this, [this] {
    int removed = 0;
    const int changed = m_session.remove_from_coplanar_groups(selection(), &removed);
    pushGroups();
    statusLine(changed == 0 ? tr("The selected points are in no coplanar group")
                            : tr("Taken out of %1 group(s)%2; solve or refine again")
                                  .arg(changed)
                                  .arg(removed > 0 ? tr(", %1 left under four points and removed").arg(removed) : QString()));
  })->setToolTip(tr("The selected points leave every coplanar group they are in. Edit or remove groups in Calc > World."));
  point->addAction(tr("Clear coplanar groups"), this, [this] { clearCoplanar(); });
  auto* frames = point->addMenu(tr("Frames in the solve"));
  const QString frameTexts[4] = {tr("Switch this frame off"), tr("Switch off from this frame on"),
                                 tr("Switch off up to this frame"), tr("Switch every frame back on")};
  for (int i = 0; i < 4; ++i) {
    m_frameActions[i] = frames->addAction(frameTexts[i]);
    m_frameActions[i]->setEnabled(false);
    connect(m_frameActions[i], &QAction::triggered, this, [this, i] { setSelectedFrames(i); });
    m_pointActions.push_back(m_frameActions[i]);
  }
  // What stays available when tracking is not: switching points and frames on and off in the solve, and
  // grouping. Everything else in the point actions edits keys or tracks.
  for (QAction* a : {m_activeAction, m_deactivateFromAction, m_reactivateFromAction, m_acceptAction, groupAction,
                     m_frameActions[0], m_frameActions[1], m_frameActions[2], m_frameActions[3]}) {
    m_activationActions.insert(a);
  }
  // Whole-curve edits: merge, split, swap, shift in time, fill between keys, clear.
  m_curvesMenu = point->addMenu(tr("&Curves"));
  const auto curveAction = [this](const QString& text, const QKeySequence& key, const QString& tip,
                                  std::function<void()> work) {
    QAction* a = m_curvesMenu->addAction(text);
    if (!key.isEmpty()) {
      a->setShortcut(key);
      addAction(a);  // the key works whichever panel is showing
    }
    a->setToolTip(tip);
    a->setEnabled(false);
    connect(a, &QAction::triggered, this, [work = std::move(work)] { work(); });
    m_pointActions.push_back(a);
  };
  curveAction(tr("&Merge the selected points into one  (Ctrl+M)"), QKeySequence(Qt::CTRL | Qt::Key_M),
              tr("Join the curves of the selected points into the first one picked; on shared frames keys win."),
              [this] { mergeSelected(); });
  curveAction(tr("&Split off from this frame on into a new point"), QKeySequence(),
              tr("Everything from the current frame to the end becomes a new point; pick frames in the "
                 "Tracks strip to split off just a stretch."),
              [this] { splitSelectedFromHere(); });
  curveAction(tr("S&wap the curves of the two selected points"), QKeySequence(),
              tr("Exchange the positions of two points; each keeps its name and settings."),
              [this] { swapSelected(); });
  curveAction(tr("S&hift the curves in time..."), QKeySequence(),
              tr("Move the selected points' positions earlier or later by a number of frames."),
              [this] { shiftSelectedDialog(); });
  curveAction(tr("&Fill between keys (smooth curve)"), QKeySequence(),
              tr("Replace the frames between the keys with a smooth curve through the keys, inside the work "
                 "range (or the whole shot)."),
              [this] { fillSelected(); });
  curveAction(tr("Copy the &boxes to every key"), QKeySequence(),
              tr("Give every key of the selected points the pattern and search boxes in force on this frame, "
                 "so each key tracks with the same box size."),
              [this] { copyBoxesToKeys(); });
  curveAction(tr("&Clear the curve, keep the point"), QKeySequence(),
              tr("Remove every position of the selected points but keep the points, their names and settings."),
              [this] { clearCurveSelected(); });
  point->addSeparator();
  point->addAction(m_grabAction);
  for (QAction* a : m_modeActions) {
    point->addAction(a);
  }
  point->addSeparator();
  pointAction(tr("&Previous key  (Page Up)"), QKeySequence(Qt::Key_PageUp),
              tr("Go to the previous key of the selected point."), [this] { jumpToKey(false); });
  pointAction(tr("Ne&xt key  (Page Down)"), QKeySequence(Qt::Key_PageDown),
              tr("Go to the next key of the selected point."), [this] { jumpToKey(true); });

  buildMasksMenu();
  auto* view = menuBar()->addMenu(tr("&View"));
  m_undistortAction = view->addAction(tr("&Undistorted"));
  m_undistortAction->setCheckable(true);
  m_undistortAction->setEnabled(false);
  connect(m_undistortAction, &QAction::toggled, this, [this] {
    startPrefetch();
    showFrame(m_slider->value());
  });
  {
    QMenu* disk = view->addMenu(tr("Undistorted plate &disk cache"));
    disk->addAction(tr("Settings (Distortion page)..."), this, [this] {
      m_distortionDock->show();
      m_distortionDock->raise();
      updateDiskCacheStatus();
    });
    disk->addAction(tr("Cache every frame now"), this, [this] { fillDiskCache(); });
    disk->addAction(tr("Clear the disk cache"), this, [this] { clearDiskCache(); });
  }
  QAction* cacheSize = view->addAction(tr("&Cache size..."));
  cacheSize->setToolTip(tr("How much memory the frame cache may use"));
  connect(cacheSize, &QAction::triggered, this, [this] {
    constexpr double kGiB = 1024.0 * 1024.0 * 1024.0;
    const double total = static_cast<double>(physical_memory_bytes()) / kGiB;
    bool accepted = false;
    const double gb = QInputDialog::getDouble(
        this, tr("Frame cache size"),
        tr("Memory the frame cache may use, in GB (this machine has %1 GB). Frames are kept ready "
           "so scrubbing and playback are instant; a bigger cache holds more of the shot.")
            .arg(total, 0, 'f', 0),
        static_cast<double>(m_store.budget()) / kGiB, 0.5, std::max(1.0, total * 0.9), 1, &accepted);
    if (!accepted) {
      return;
    }
    QSettings().setValue("cache/budgetGB", gb);
    m_store.set_budget(static_cast<std::uint64_t>(gb * kGiB), m_slider->value());
    if (m_prefetch) {
      m_prefetch->setCurrent(m_slider->value());  // wake the worker: there may be room to fill now
    }
    updateCacheLabel();
  });
  QAction* markerColours = view->addAction(tr("Cycle marker &colours  (Shift+C)"));
  markerColours->setShortcut(QKeySequence(Qt::SHIFT | Qt::Key_C));
  markerColours->setToolTip(tr("Rotate the colours of the point markers through a few pairs that stand out on different footage."));
  connect(markerColours, &QAction::triggered, this, [this] { cycleMarkerColours(1); });
  addAction(markerColours);  // the key works whichever panel is showing
  QAction* loupe = view->addAction(tr("&Loupe (magnifier for the selected track)"));
  loupe->setCheckable(true);
  loupe->setChecked(true);
  connect(loupe, &QAction::toggled, this, [this](bool on) { m_view->setLoupeVisible(on); });
  view->addSeparator();
  // The same actions are on the keyboard (Ctrl+0, Ctrl+1, Ctrl +/-) and the mouse wheel when the
  // plate has the focus; the menu says so and does not bind them a second time.
  connect(view->addAction(tr("Zoom &in  (wheel, Ctrl +)")), &QAction::triggered, this, [this] { m_view->zoomBy(1.25); });
  connect(view->addAction(tr("Zoom &out  (wheel, Ctrl -)")), &QAction::triggered, this, [this] { m_view->zoomBy(0.8); });
  connect(view->addAction(tr("&Fit plate  (Ctrl 0)")), &QAction::triggered, this, [this] { m_view->zoomFit(); });
  connect(view->addAction(tr("&100%  (Ctrl 1)")), &QAction::triggered, this, [this] { m_view->zoomActual(); });
  // The view holds still by default: the picture does not move when a track is selected or played.
  // Follow centres the selected track while zoomed in (a stabilised view of it).
  m_followAction = view->addAction(tr("&Follow selected track  (Shift+F)"));
  m_followAction->setShortcut(QKeySequence(Qt::SHIFT | Qt::Key_F));
  m_followAction->setCheckable(true);
  m_followAction->setChecked(false);
  m_followAction->setToolTip(tr("Keep the selected track at the centre of the view as the frame changes (on the "
                                 "plate while zoomed in; in QC/Refine, through the camera at any zoom)."));
  connect(m_followAction, &QAction::toggled, this, [this](bool on) {
    m_view->setFollowSelected(on);
    if (m_scene != nullptr) {
      m_scene->setFollowSelected(on);
    }
    statusLine(on ? tr("following the selected track (Shift+F to stop)")
                              : tr("view held still while playing and stepping"));
  });
  {
    QMenu* boxes = view->addMenu(tr("Tracking &boxes"));
    auto* group = new QActionGroup(boxes);
    const QString names[3] = {tr("Selected point"), tr("All points"), tr("None")};
    m_boxMode = QSettings().value("view/boxMode", 0).toInt();
    for (int i = 0; i < 3; ++i) {
      QAction* a = boxes->addAction(names[i]);
      a->setCheckable(true);
      a->setChecked(i == m_boxMode);
      group->addAction(a);
      connect(a, &QAction::triggered, this, [this, i] {
        m_boxMode = i;
        QSettings().setValue("view/boxMode", i);
        refreshRegions();
      });
    }
  }
  {
    QAction* solved = view->addAction(tr("Follow the &solved point instead"));
    solved->setCheckable(true);
    solved->setToolTip(tr("When following, keep the centre on where the solve puts the point, not where it was tracked."));
    connect(solved, &QAction::toggled, this, [this](bool on) { m_view->setFollowSolved(on); });
  }
  m_watchAction = view->addAction(tr("&Watch tracking live"));
  m_watchAction->setCheckable(true);
  m_watchAction->setChecked(true);
  m_watchAction->setToolTip(tr("While tracking, show each position on the video as it is found, and follow the frame."));
  m_groupsAction = view->addAction(tr("Show &groups"));
  m_groupsAction->setCheckable(true);
  m_groupsAction->setChecked(QSettings().value("view/showGroups", true).toBool());
  m_groupsAction->setToolTip(tr("Outline each coplanar group's points with a dotted line in its own colour, in the "
                                "plate, the QC view and the 3D view."));
  connect(m_groupsAction, &QAction::toggled, this, [this](bool on) {
    QSettings().setValue("view/showGroups", on);
    pushGroups();
  });
  {
    // How the outlines are drawn: kept in the settings. A long press on a Show groups button opens this.
    QSettings s;
    const int lineSaved = s.value("view/groupLine", 0).toInt();
    m_groupStyle.line = lineSaved == 2 ? GroupStyle::Line::kSolid
                        : lineSaved == 1 ? GroupStyle::Line::kDashed
                                         : GroupStyle::Line::kDotted;
    m_groupStyle.thick = s.value("view/groupThick", false).toBool();
    m_groupStyle.aroundPoints = s.value("view/groupAroundPoints", false).toBool();
    m_groupStyleMenu = new QMenu(tr("Group outline st&yle"), this);
    auto* lines = new QActionGroup(m_groupStyleMenu);
    const QStringList names = {tr("Dotted lines"), tr("Dashed lines"), tr("Solid lines")};
    for (int i = 0; i < 3; ++i) {
      QAction* a = m_groupStyleMenu->addAction(names[i]);
      a->setCheckable(true);
      a->setChecked(i == lineSaved);
      lines->addAction(a);
      connect(a, &QAction::triggered, this, [this, i] {
        m_groupStyle.line = i == 2 ? GroupStyle::Line::kSolid : i == 1 ? GroupStyle::Line::kDashed : GroupStyle::Line::kDotted;
        QSettings().setValue("view/groupLine", i);
        pushGroups();
      });
    }
    m_groupStyleMenu->addSeparator();
    QAction* thick = m_groupStyleMenu->addAction(tr("Thicker lines"));
    thick->setCheckable(true);
    thick->setChecked(m_groupStyle.thick);
    connect(thick, &QAction::toggled, this, [this](bool on) {
      m_groupStyle.thick = on;
      QSettings().setValue("view/groupThick", on);
      pushGroups();
    });
    m_groupStyleMenu->addSeparator();
    auto* shapes = new QActionGroup(m_groupStyleMenu);
    QAction* whole = m_groupStyleMenu->addAction(tr("One outline round each group"));
    QAction* each = m_groupStyleMenu->addAction(tr("A ring round each point"));
    for (QAction* a : {whole, each}) {
      a->setCheckable(true);
      shapes->addAction(a);
    }
    (m_groupStyle.aroundPoints ? each : whole)->setChecked(true);
    connect(each, &QAction::toggled, this, [this](bool on) {
      m_groupStyle.aroundPoints = on;
      QSettings().setValue("view/groupAroundPoints", on);
      pushGroups();
    });
    view->addMenu(m_groupStyleMenu);
  }
  m_liveTimer = new QTimer(this);
  m_liveTimer->setInterval(40);
  connect(m_liveTimer, &QTimer::timeout, this, [this] { liveTick(); });
  m_pathsAction = view->addAction(tr("Motion &paths  (Shift+P)"));
  m_pathsAction->setShortcut(QKeySequence(Qt::SHIFT | Qt::Key_P));
  m_pathsAction->setCheckable(true);
  m_pathsAction->setChecked(true);
  m_pathsAction->setToolTip(tr("Draw where the selected points have been (blue) and are going (pink)."));
  connect(m_pathsAction, &QAction::toggled, this, [this] { updatePaths(m_slider->value()); });
  m_pathsAllAction = view->addAction(tr("Paths of &all points"));
  m_pathsAllAction->setCheckable(true);
  m_pathsAllAction->setToolTip(tr("Draw the paths of every point, not only the selected ones."));
  connect(m_pathsAllAction, &QAction::toggled, this, [this] { updatePaths(m_slider->value()); });
  QAction* projected = view->addAction(tr("Where the &solve puts each point"));
  m_projectedAction = projected;
  projected->setCheckable(true);
  projected->setChecked(QSettings().value("view/projected", true).toBool());
  projected->setToolTip(tr("After a solve: a small orange cross where the camera puts each point, and a line to the "
                           "marker. A long line is a point that disagrees with the solve on this frame."));
  connect(projected, &QAction::toggled, this, [this](bool on) {
    QSettings().setValue("view/projected", on);
    m_view->setShowProjected(on);
  });
  m_view->setShowProjected(projected->isChecked());
  m_proxiesAction = view->addAction(tr("Pro&xy geometry on the plate"));
  m_proxiesAction->setCheckable(true);
  m_proxiesAction->setChecked(QSettings().value("view/proxies", true).toBool());
  m_proxiesAction->setToolTip(tr("Draw the proxy geometry (Calc > World) through the solved camera: it stays put on "
                                 "the plate when the solve is right."));
  connect(m_proxiesAction, &QAction::toggled, this, [this](bool on) {
    QSettings().setValue("view/proxies", on);
    showFrame(m_slider->value());
  });
  m_uncertaintyAction = view->addAction(tr("Uncertainty &ellipses (2 sigma)"));
  m_uncertaintyAction->setCheckable(true);
  m_uncertaintyAction->setChecked(false);
  m_uncertaintyAction->setToolTip(tr("How well the solve pins each point: blue ellipses on the plate and ellipsoids in the "
                                     "3D view, two standard deviations, from the rays the point was seen along and its own "
                                     "error. The camera's own uncertainty is not included. Not a measured error."));
  connect(m_uncertaintyAction, &QAction::toggled, this, [this] {
    showFrame(m_slider->value());
    updateUncertainty3D();
  });
  m_namesAction = view->addAction(tr("Point &names"));
  m_namesAction->setCheckable(true);
  m_namesAction->setChecked(QSettings().value("view/names", false).toBool());
  connect(m_namesAction, &QAction::toggled, this, [this](bool on) {
    QSettings().setValue("view/names", on);
    showFrame(m_slider->value());
  });
  m_scanOverlayAction = view->addAction(tr("Set s&can on the plate"));
  m_scanOverlayAction->setCheckable(true);
  m_scanOverlayAction->setToolTip(tr("The aligned set scan's points through the solved camera and lens: they should sit "
                                     "on the set."));
  connect(m_scanOverlayAction, &QAction::toggled, this, [this] { refreshMocap(m_slider->value()); });
  m_depthAction = view->addAction(tr("&Depth pass on the plate"));
  m_depthAction->setCheckable(true);
  m_depthAction->setToolTip(tr("Colours the plate by the depth pass loaded beside it: warm is near, cool is far, grey is "
                               "no depth. A picture of what you brought, not a measurement."));
  connect(m_depthAction, &QAction::toggled, this, [this] { showFrame(m_slider->value()); });
  view->addSeparator();

  // The workspaces: connected views of one session, not steps of a wizard. Each brings its panels
  // forward; any of them can be used at any time (Alt+1 to Alt+4).
  {
    auto* bar = addToolBar(tr("Workspaces"));
    bar->setObjectName(QStringLiteral("workspaces"));
    bar->setMovable(false);
    bar->setFloatable(false);
    auto* brand = new QLabel(tr("LibreCam"), bar);
    brand->setProperty("role", "brand");
    bar->addWidget(brand);
    m_workspaceBar = new QTabBar(bar);
    m_workspaceBar->setDrawBase(false);
    m_workspaceBar->setExpanding(false);
    for (const QString& name : {tr("Track"), tr("Solve"), tr("Distortion"), tr("QC/Refine"), tr("Export")}) {
      m_workspaceBar->addTab(name);
    }
    bar->addWidget(m_workspaceBar);
    connect(m_workspaceBar, &QTabBar::currentChanged, this, [this](int i) { applyWorkspace(i); });
    addToolBarBreak();
  }

  // Colour management: what the pixels are encoded as, the display, the view, exposure, channel.
  auto* toolbar = addToolBar(tr("Display"));
  toolbar->setObjectName(QStringLiteral("display"));
  m_inputCombo = new QComboBox(toolbar);
  m_displayCombo = new QComboBox(toolbar);
  m_viewCombo = new QComboBox(toolbar);
  m_channelCombo = new QComboBox(toolbar);
  m_exposure = new QDoubleSpinBox(toolbar);
  m_exposure->setRange(-10.0, 10.0);
  m_exposure->setSingleStep(0.5);
  m_exposure->setDecimals(1);
  m_exposure->setSuffix(tr(" EV"));
  m_inputCombo->setToolTip(tr("What the plate's pixel values are encoded as"));
  m_displayCombo->setToolTip(tr("The display the picture is shown on"));
  m_viewCombo->setToolTip(tr("How the picture is shown on that display (Un-tone-mapped is the plate as it is)"));
  m_exposure->setToolTip(tr("Exposure in stops, applied in linear light"));
  m_channelCombo->addItems({tr("Colour"), tr("Luma"), tr("Red"), tr("Green"), tr("Blue")});
  toolbar->addWidget(new QLabel(tr(" Input "), toolbar));
  toolbar->addWidget(m_inputCombo);
  toolbar->addWidget(new QLabel(tr(" Display "), toolbar));
  toolbar->addWidget(m_displayCombo);
  toolbar->addWidget(m_viewCombo);
  toolbar->addWidget(m_exposure);
  toolbar->addWidget(m_channelCombo);
  fillDisplayChoices();
  connect(m_inputCombo, &QComboBox::activated, this, [this] { displayChanged(); });
  connect(m_displayCombo, &QComboBox::activated, this, [this] {
    m_viewCombo->clear();
    for (const std::string& v : m_display.views(m_displayCombo->currentText().toStdString())) {
      m_viewCombo->addItem(QString::fromStdString(v));
    }
    m_viewCombo->setCurrentText(QString::fromStdString(m_display.default_view(m_displayCombo->currentText().toStdString())));
    displayChanged();
  });
  connect(m_viewCombo, &QComboBox::activated, this, [this] { displayChanged(); });
  m_channelCombo->setToolTip(tr("Show one channel: R red, G green, B blue, Y luma; the same key again for the full "
                                 "colour. Nothing is recached."));
  connect(m_channelCombo, &QComboBox::activated, this, [this] { showFrame(m_slider->value()); });
  connect(m_exposure, &QDoubleSpinBox::valueChanged, this, [this] { displayChanged(); });

  // The panels. Tracks, Solve and Export share one column as tabs (the workspace brings the right one
  // forward, and picking a track brings the Tracks tab: the panel follows the selection); the 3D view
  // sits under them and can be pulled out to a window of its own, on a second display if wanted.
  m_tracks = new TrackPanel(this);
  m_workflow = new WorkflowPanel(this);
  m_solvePanel = new SolvePanel(this);
  m_distortionPanel = new DistortionPanel(this);
  m_solvePanel->setSensorPresets(loadSensorPresets());
  m_exportPanel = new ExportPanel(this);
  m_health = m_solvePanel->diagnosis();
  m_scene = new SceneView(this);
  // Points picked in 3D select their tracks everywhere; deleting needs a yes after a solve.
  connect(m_scene, &SceneView::tracksSelected, this, [this](QList<int> ids) {
    m_tracks->setSelection(std::vector<int>(ids.begin(), ids.end()), ids.isEmpty() ? -1 : ids.front());
  });
  connect(m_scene, &SceneView::deleteRequested, this, [this](QList<int> ids) {
    m_tracks->setSelection(std::vector<int>(ids.begin(), ids.end()), ids.isEmpty() ? -1 : ids.front());
    deleteSelected();
  });
  connect(m_scene, &SceneView::switchOffRequested, this, [this](QList<int> ids) {
    if (m_busy) {
      return;
    }
    for (const int id : ids) {
      (void)m_session.set_track_weight(id, 0.0);
    }
    statusLine(tr("%1 track(s) switched off: kept, out of the next solve").arg(ids.size()));
    showFrame(m_slider->value());
    refreshPanels();
  });
  const auto makeDock = [this](const QString& title, const QString& name, QWidget* content, Qt::DockWidgetArea area) {
    auto* dock = new QDockWidget(title, this);
    dock->setObjectName(name);
    dock->setWidget(content);
    addDockWidget(area, dock);
    return dock;
  };
  m_leftDock = makeDock(tr("Workflow"), QStringLiteral("workflow"), m_workflow, Qt::LeftDockWidgetArea);
  // Right column: the Solve card, which the point inspector shares as a tab (it comes forward when a
  // point is picked), over the 3D view. Bottom: the tracks as groups with their timeline, and the
  // Export card beside it.
  // The Solve card scrolls when it is taller than the window: its natural height must not push the
  // timeline and the playbar off the bottom.
  auto* solveScroll = new QScrollArea(this);
  solveScroll->setWidgetResizable(true);
  solveScroll->setFrameShape(QFrame::NoFrame);
  solveScroll->setWidget(m_solvePanel);
  m_solveDock = makeDock(tr("Solve"), QStringLiteral("solve"), solveScroll, Qt::RightDockWidgetArea);
  auto* inspectorScroll = new QScrollArea(this);  // the inspector keeps its natural size and scrolls when short
  inspectorScroll->setWidgetResizable(true);
  inspectorScroll->setFrameShape(QFrame::NoFrame);
  inspectorScroll->setWidget(m_tracks);
  m_tracksDock = makeDock(tr("Point inspector"), QStringLiteral("tracks"), inspectorScroll, Qt::RightDockWidgetArea);
  m_sceneDock = makeDock(tr("3D view"), QStringLiteral("scene"), m_scene, Qt::RightDockWidgetArea);
  splitDockWidget(m_solveDock, m_sceneDock, Qt::Vertical);  // 3D under Solve, then the inspector as a tab with Solve
  tabifyDockWidget(m_solveDock, m_tracksDock);
  m_distortionDock = makeDock(tr("Distortion"), QStringLiteral("distortion"), m_distortionPanel, Qt::RightDockWidgetArea);
  tabifyDockWidget(m_solveDock, m_distortionDock);
  m_solveDock->raise();
  // Export is the fourth tab of the right-hand block (Solve, Point inspector, Distortion, Export); it scrolls
  // when it is taller than the room it has.
  auto* exportScroll = new QScrollArea(this);
  exportScroll->setWidgetResizable(true);
  exportScroll->setFrameShape(QFrame::NoFrame);
  exportScroll->setWidget(m_exportPanel);
  m_exportDock = makeDock(tr("Export"), QStringLiteral("export"), exportScroll, Qt::RightDockWidgetArea);
  tabifyDockWidget(m_solveDock, m_exportDock);
  m_solveDock->raise();
  // The tracks and their timeline run along the whole bottom of the window, under the side columns too.
  setCorner(Qt::BottomLeftCorner, Qt::BottomDockWidgetArea);
  setCorner(Qt::BottomRightCorner, Qt::BottomDockWidgetArea);
  m_timelineDock = makeDock(tr("Tracks"), QStringLiteral("timeline"), m_timeline, Qt::BottomDockWidgetArea);
  resizeDocks({m_leftDock, m_solveDock}, {250, 380}, Qt::Horizontal);
  resizeDocks({m_solveDock, m_sceneDock}, {480, 260}, Qt::Vertical);
  resizeDocks({m_timelineDock}, {170}, Qt::Vertical);
  {
    QStringList ids;
    for (const std::string& id : librecam::Session::exporter_ids()) {
      ids << QString::fromStdString(id);
    }
    m_exportPanel->setFormats(ids);
  }

  connect(m_tracks, &TrackPanel::selected, this, [this](int id) { onTrackSelected(id); });
  connect(m_tracks, &TrackPanel::frameRequested, this, [this](int f) { m_slider->setValue(f); });
  connect(m_tracks, &TrackPanel::retrackRequested, this, [this](int) { retrackSelected(); });
  connect(m_tracks, &TrackPanel::deleteRequested, this, [this](int) { deleteSelected(); });
  connect(m_tracks, &TrackPanel::weightEdited, this, [this](int id, double w) {
    if (m_busy) {
      return;
    }
    // A weight typed with several points selected applies to all of them.
    std::vector<int> ids = m_tracks->selectedIds();
    if (std::find(ids.begin(), ids.end(), id) == ids.end()) {
      ids = {id};
    }
    librecam::Status last = librecam::ok_status();
    for (const int each : ids) {
      const auto set = m_session.set_track_weight(each, w);
      if (!set.ok()) {
        last = set;
      }
    }
    statusLine(last.ok() ? tr("%1 point(s) set to weight %2; solve again (S) to use it")
                                           .arg(ids.size())
                                           .arg(w)
                                     : QString::fromStdString(last.error().message));
    refreshPanels();
  });
  connect(m_tracks, &TrackPanel::settingsEdited, this,
          [this](int id, const QString& name, int mode, double pattern, double search) {
            if (m_busy) {
              return;
            }
            librecam::TrackerSettings s;
            s.name = name.toStdString();
            s.mode = static_cast<librecam::TrackerMode>(mode);
            s.pattern_half = pattern;
            s.search_half = search;
            const auto set = m_session.set_tracker_settings(id, s);
            statusLine(set.ok() ? tr("track %1 settings changed; Track Again (Shift+T) uses them").arg(id)
                                            : QString::fromStdString(set.error().message));
            refreshPanels();
          });

  connect(m_view, &PlateView::markerPicked, this, [this](int id) { m_tracks->select(id); });
  connect(m_view, &PlateView::rigJointDragged, this, [this](int joint, QPointF at) {
    const bool undistorted = m_undistortAction->isChecked() && m_session.project().lens.has_value();
    const auto done = m_session.drag_rig_joint(m_slider->value(), joint, librecam::Vec2(at.x(), at.y()), undistorted);
    refreshMocap(m_slider->value());
    statusLine(done.ok() ? tr("joint posed and keyed on this frame") : QString::fromStdString(done.error().message));
  });
  connect(m_view, &PlateView::markerToggled, this, [this](int id) {
    std::vector<int> ids = m_tracks->selectedIds();
    const auto at = std::find(ids.begin(), ids.end(), id);
    const bool removing = at != ids.end();
    if (removing) {
      ids.erase(at);  // Shift-click on a selected point takes it out
    } else {
      ids.push_back(id);
    }
    m_tracks->setSelection(ids, removing ? -1 : id);
  });
  connect(m_view, &PlateView::contextRequested, this,
          [this](int hit, QPointF image, QPoint global) { showPointMenu(global, hit, image); });
  connect(m_tracks, &TrackPanel::contextRequested, this, [this](QPoint global) { showPointMenu(global, -1, std::nullopt); });
  connect(m_tracks, &TrackPanel::selectionChanged, this, [this](QList<int> ids) { onSelectionChanged(ids); });
  connect(m_view, &PlateView::markerMoved, this, [this](int id, double x, double y) { onMarkerMoved(id, x, y); });
  connect(m_view, &PlateView::nudged, this, [this](double dx, double dy) { nudgeSelected(dx, dy); });
  connect(m_view, &PlateView::frameStep, this, [this](int delta) {
    m_slider->setValue(std::clamp(m_slider->value() + delta, m_slider->minimum(), m_slider->maximum()));
  });
  connect(m_view, &PlateView::hint, this, [this](const QString& text) { statusLine(text); });
  connect(m_view, &PlateView::clicked, this, [this](double x, double y) { addTrackerAt(x, y); });
  connect(m_slider, &QSlider::valueChanged, this, [this](int f) {
    showFrame(f);
    if (m_workflow->previewEnabled()) {
      m_previewTimer->start();  // the preview follows the playhead, a moment after it stops
    }
  });
  // The tools. Nothing adds a tracker but the Add tool; Select only picks.
  {
    auto* tools = addToolBar(tr("Tools"));
    tools->setObjectName(QStringLiteral("tools"));
    tools->setVisible(false);  // the tools live in the Workflow panel; the toolbar can be shown from the Window menu
    auto* group = new QActionGroup(this);
    struct ToolItem {
      const char* text;
      QKeySequence key;
      PlateTool tool;
      const char* tip;
    };
    const ToolItem items[] = {
        {"Select (V)", QKeySequence(Qt::Key_V), PlateTool::kSelect,
         "Click a marker to pick it. Clicking empty plate only deselects."},
        {"Add tracker (A)", QKeySequence(Qt::Key_A), PlateTool::kAdd, "Click the plate to place a tracker."},
        {"Marquee select (M)", QKeySequence(Qt::Key_M), PlateTool::kMarqueeSelect,
         "Drag a rectangle: the markers inside are selected. Shift adds to the selection."},
        {"Lasso select (L)", QKeySequence(Qt::Key_L), PlateTool::kLassoSelect,
         "Draw an outline: the markers inside are selected. Shift adds to the selection."},
        {"Marquee region (Shift+M)", QKeySequence(Qt::SHIFT | Qt::Key_M), PlateTool::kMarqueeRegion,
         "Drag a rectangle: auto-track places features only inside it."},
        {"Lasso region (Shift+L)", QKeySequence(Qt::SHIFT | Qt::Key_L), PlateTool::kLassoRegion,
         "Draw an outline: auto-track places features only inside it."},
        {"Roto mask (O)", QKeySequence(Qt::Key_O), PlateTool::kRoto,
         "Draw bezier masks over things to ignore: points inside them are not used. Click for corners, drag for "
         "curves, click the first point to close. Drag points or handles to key them on this frame."}};
    for (const ToolItem& item : items) {
      QAction* a = tools->addAction(tr(item.text));
      a->setShortcut(item.key);
      a->setToolTip(tr(item.tip));
      a->setCheckable(true);
      a->setData(static_cast<int>(item.tool));
      a->setChecked(item.tool == PlateTool::kSelect);
      group->addAction(a);
      m_toolActions.push_back(a);
      connect(a, &QAction::triggered, this, [this, tool = item.tool, tip = QString(tr(item.tip))] {
        m_view->setTool(tool);
        updateTrackContext();
        statusLine(tip);
      });
      const char* glyph = item.tool == PlateTool::kSelect          ? "select"
                          : item.tool == PlateTool::kAdd           ? "add"
                          : item.tool == PlateTool::kMarqueeSelect ? "marquee"
                          : item.tool == PlateTool::kLassoSelect   ? "lasso"
                          : item.tool == PlateTool::kMarqueeRegion ? "marquee_region"
                          : item.tool == PlateTool::kRoto          ? "roto"
                                                                   : "lasso_region";
      m_workflow->addTool(a, QString::fromLatin1(glyph));
      addAction(a);  // the key works whichever panel is showing
    }
    tools->addSeparator();
    m_isolateAction = tools->addAction(tr("Isolate (I)"));
    m_isolateAction->setShortcut(QKeySequence(Qt::Key_I));
    m_isolateAction->setToolTip(tr("Show only the selected trackers."));
    m_isolateAction->setCheckable(true);
    connect(m_isolateAction, &QAction::toggled, this, [this](bool on) { m_view->setIsolate(on); });
    QAction* clearRegion = tools->addAction(tr("Clear region"));
    clearRegion->setToolTip(tr("Let auto-track place features over the whole plate again."));
    connect(clearRegion, &QAction::triggered, this, [this] { clearAutotrackRegions(); });
    m_workflow->addTool(m_isolateAction, QStringLiteral("isolate"));
    m_workflow->addTool(clearRegion, QStringLiteral("clear"));
    addAction(m_isolateAction);
  }
  connect(m_view, &PlateView::shapeDrawn, this,
          [this](PlateTool tool, std::vector<QPointF> outline, bool additive) { onShapeDrawn(tool, outline, additive); });
  connect(m_view, &PlateView::regionToolClicked, this, [this](double x, double y) { onRegionToolClicked(x, y); });
  connect(m_view, &PlateView::selectionCleared, this, [this] {
    m_tracks->setSelection({});
    m_candidateSel.clear();
    m_view->setPreviewSelected({});
  });
  connect(m_view, &PlateView::previewPicked, this, [this](int index, bool additive) {
    if (!additive) {
      m_candidateSel.clear();
    }
    if (!m_candidateSel.erase(index)) {
      m_candidateSel.insert(index);
    }
    m_view->setPreviewSelected(m_candidateSel);
    m_deleteAction->setEnabled(!m_candidateSel.empty());
    statusLine(tr("%1 region points picked: Delete takes them out of what auto-track starts")
                               .arg(m_candidateSel.size()));
  });
  // The transport: play head moves, play, and the work range tracking is limited to.
  {
    // The transport sits right under the picture, as part of the viewer.
    auto* transport = new QToolBar(tr("Transport"), central);
    transport->setObjectName(QStringLiteral("transport"));
    transport->setMovable(false);
    layout->addWidget(transport);
    const auto step = [this](int target) {
      if (m_session.has_sequence()) {
        m_slider->setValue(std::clamp(target, m_session.first_frame(), m_session.last_frame()));
      }
    };
    const auto icon = [](const char* kind) { return transport_icon(QLatin1String(kind)); };
    transport->setIconSize(QSize(20, 20));
    transport->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    QAction* first = transport->addAction(icon("first"), QString());
    first->setToolTip(tr("First frame"));
    connect(first, &QAction::triggered, this, [this, step] { step(m_session.first_frame()); });
    QAction* prev = transport->addAction(icon("prev"), QString());
    prev->setToolTip(tr("Back one frame"));
    connect(prev, &QAction::triggered, this, [this, step] { step(m_slider->value() - 1); });
    // Space plays forward from the viewer, the slider or the timeline (see eventFilter); Enter does not play.
    m_playBackAction = transport->addAction(icon("playback"), QString());
    m_playBackAction->setToolTip(tr("Play backwards / pause"));
    m_playBackAction->setCheckable(true);
    connect(m_playBackAction, &QAction::triggered, this, [this] { togglePlay(-1); });
    m_playAction = transport->addAction(icon("play"), QString());
    m_playAction->setToolTip(tr("Play / pause  (Space, in the viewer or the timeline)"));
    m_playAction->setCheckable(true);
    connect(m_playAction, &QAction::triggered, this, [this] { togglePlay(1); });
    QAction* next = transport->addAction(icon("next"), QString());
    next->setToolTip(tr("Forward one frame"));
    connect(next, &QAction::triggered, this, [this, step] { step(m_slider->value() + 1); });
    QAction* last = transport->addAction(icon("last"), QString());
    last->setToolTip(tr("Last frame"));
    connect(last, &QAction::triggered, this, [this, step] { step(m_session.last_frame()); });
    transport->addSeparator();
    QAction* in = transport->addAction(tr("In ["));
    in->setShortcut(QKeySequence(Qt::Key_BracketLeft));
    in->setToolTip(tr("Start of the work range: tracking works only between in and out."));
    connect(in, &QAction::triggered, this, [this] {
      m_in = m_slider->value();
      applyWorkRange();
    });
    QAction* out = transport->addAction(tr("Out ]"));
    out->setShortcut(QKeySequence(Qt::Key_BracketRight));
    out->setToolTip(tr("End of the work range."));
    connect(out, &QAction::triggered, this, [this] {
      m_out = m_slider->value();
      applyWorkRange();
    });
    connect(transport->addAction(tr("Clear")), &QAction::triggered, this, [this] {
      m_in = m_out = -1;
      applyWorkRange();
    });
    transport->addSeparator();
    // What happens at the end of the range, and how fast.
    m_playMode = new QComboBox(transport);
    m_playMode->addItems({tr("Loop"), tr("Once"), tr("Ping-pong")});
    m_playMode->setCurrentIndex(QSettings().value("play/mode", 0).toInt());
    m_playMode->setToolTip(tr("At the end of the work range: start again, stop, or play back the other way."));
    connect(m_playMode, &QComboBox::currentIndexChanged, this,
            [](int i) { QSettings().setValue("play/mode", i); });
    transport->addWidget(m_playMode);
    m_playSpeed = new QSpinBox(transport);
    m_playSpeed->setRange(5, 400);
    m_playSpeed->setSingleStep(5);
    m_playSpeed->setSuffix(QStringLiteral(" %"));
    m_playSpeed->setValue(QSettings().value("play/speed", 100).toInt());
    m_playSpeed->setToolTip(tr("Playback speed as a share of the shot's frame rate (Calc > Frame rate)."));
    connect(m_playSpeed, &QSpinBox::valueChanged, this, [this](int percent) {
      QSettings().setValue("play/speed", percent);
      m_playTimer->setInterval(std::max(1, static_cast<int>(1000.0 / (m_session.fps() * percent / 100.0))));
    });
    transport->addWidget(m_playSpeed);
    transport->addSeparator();
    // Left and Right jump this many frames (the keyboard grid); Ctrl+Left and Ctrl+Right always one.
    m_stepBox = new QSpinBox(transport);
    m_stepBox->setRange(1, 100);
    m_stepBox->setValue(1);
    m_stepBox->setPrefix(tr("Jump "));
    m_stepBox->setToolTip(tr("How many frames Left and Right move (Ctrl+Left and Ctrl+Right move one)."));
    transport->addWidget(m_stepBox);
    auto* gap = new QWidget(transport);
    gap->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    transport->addWidget(gap);
    m_frameLabel = new QLabel(tr("Frame - / -"), transport);
    m_frameLabel->setMinimumWidth(110);
    m_frameLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    transport->addWidget(m_frameLabel);
    const auto key = [this](const QString& name, const QKeySequence& sequence, std::function<void()> work) {
      auto* a = new QAction(name, this);
      a->setShortcut(sequence);
      connect(a, &QAction::triggered, this, [work = std::move(work)] { work(); });
      addAction(a);
      return a;
    };
    key(tr("Step back by the step size"), QKeySequence(Qt::Key_Left), [this] { stepFrames(-m_stepBox->value()); });
    key(tr("Step forward by the step size"), QKeySequence(Qt::Key_Right), [this] { stepFrames(m_stepBox->value()); });
    key(tr("Step back one frame"), QKeySequence(Qt::CTRL | Qt::Key_Left), [this] { stepFrames(-1); });
    key(tr("Step forward one frame"), QKeySequence(Qt::CTRL | Qt::Key_Right), [this] { stepFrames(1); });
    key(tr("Go to the first frame"), QKeySequence(Qt::Key_Home), [this] { stepFrames(-1000000); });
    key(tr("Go to the last frame"), QKeySequence(Qt::Key_End), [this] { stepFrames(1000000); });
    key(tr("Previous point in the list"), QKeySequence(Qt::Key_Up), [this] { m_tracks->stepSelection(-1); });
    key(tr("Next point in the list"), QKeySequence(Qt::Key_Down), [this] { m_tracks->stepSelection(1); });
    m_playTimer = new QTimer(this);
    m_playTimer->setInterval(std::max(1, static_cast<int>(1000.0 / (m_session.fps() * m_playSpeed->value() / 100.0))));
    connect(m_playTimer, &QTimer::timeout, this, [this] { playTick(); });
  }
  buildTrackingBar();
  // What is drawn over the plate and how the view behaves: paths, and following a track.
  {
    auto* overlays = addToolBar(tr("Overlays"));
    overlays->setObjectName(QStringLiteral("overlays"));
    overlays->addAction(m_pathsAction);
    m_pathFrames = new QSpinBox(overlays);
    m_pathFrames->setRange(0, 1000);
    m_pathFrames->setValue(20);
    m_pathFrames->setPrefix(tr("path ± "));
    m_pathFrames->setSuffix(tr(" frames"));
    m_pathFrames->setSpecialValueText(tr("path: whole shot"));
    m_pathFrames->setToolTip(tr("How many frames of the path to draw each side of the current one (0: the whole shot)."));
    overlays->addWidget(m_pathFrames);
    connect(m_pathFrames, &QSpinBox::valueChanged, this, [this] { updatePaths(m_slider->value()); });
    overlays->addAction(m_pathsAllAction);
    overlays->addSeparator();
    // Which points are shown, in the viewer and in the list.
    overlays->addWidget(new QLabel(tr(" Show "), overlays));
    m_filterCombo = new QComboBox(overlays);
    m_filterCombo->addItems({tr("All points"), tr("Active"), tr("Switched off"), tr("Rejected by the check"),
                             tr("Moving objects"), tr("Bad in the solve"), tr("Placed by hand")});
    m_filterCombo->setToolTip(tr("Show only some of the points: in the viewer and in the list. Switched-off points "
                                 "are dimmed and can be picked and switched back on (X)."));
    overlays->addWidget(m_filterCombo);
    connect(m_filterCombo, &QComboBox::activated, this, [this](int i) {
      m_pointFilter = static_cast<librecam::PointFilter>(i);
      applyPointFilter();
    });
    overlays->addSeparator();
    overlays->addAction(m_followAction);
    overlays->addAction(m_watchAction);
    overlays->addAction(m_groupsAction);
    attachGroupStyleMenu(overlays);
    m_coplanarTrackAction = overlays->addAction(tr("Coplanar"), this, [this] { markCoplanar(); });
    m_coplanarTrackAction->setToolTip(tr("Mark the selected points as lying on one plane (four or more). The solve, "
                                         "the distortion adjustments and Refine all hold it."));
  }
  connect(m_view, &PlateView::patternOffsetChanged, this, [this](int id, double dx, double dy) {
    const auto done = m_session.set_pattern_offset(id, m_slider->value(), dx, dy);
    statusLine(done.ok() ? tr("tracker %1: pattern offset by %2, %3 from the point; the frame is a key. "
                                          "Track on to follow it; right-click the point to put it back")
                                           .arg(id)
                                           .arg(dx, 0, 'f', 0)
                                           .arg(dy, 0, 'f', 0)
                                     : QString::fromStdString(done.error().message));
    showFrame(m_slider->value());
    refreshPanels();
  });
  connect(m_view, &PlateView::patternOffsetCleared, this, [this](int id) {
    if (m_busy) {
      return;
    }
    const auto done = m_session.clear_pattern_offset(id, m_slider->value());
    if (!done.ok()) {
      statusLine(QString::fromStdString(done.error().message));
      return;
    }
    statusLine(tr("tracker %1: pattern back on the point, a new pattern is taken here; tracking on").arg(id));
    showFrame(m_slider->value());
    refreshPanels();
    trackSelected(librecam::track::TrackDirection::kForward);
  });
  connect(m_view, &PlateView::regionsChanged, this,
          [this](int id, double patternW, double patternH, double searchW, double searchH, double patternDx,
                 double patternDy, double searchDx, double searchDy) {
            const librecam::TrackerRegion pattern{patternW, patternH, patternDx, patternDy};
            const librecam::TrackerRegion search{searchW, searchH, searchDx, searchDy};
            // Boxes a key carries are edited where they are; otherwise it is the tracker's own boxes.
            const librecam::Tracker* tracker = m_session.tracker(id);
            const auto keyFrame = tracker != nullptr ? tracker->boxes_frame_at(m_slider->value()) : std::nullopt;
            const auto done = keyFrame ? m_session.set_key_boxes(id, *keyFrame, pattern, search)
                                       : m_session.set_tracker_regions(id, pattern, search);
            statusLine(done.ok() ? tr("tracker %1: pattern %2 x %3, search %4 x %5 (Retrack to use them)")
                                                   .arg(id)
                                                   .arg(2.0 * patternW, 0, 'f', 0)
                                                   .arg(2.0 * patternH, 0, 'f', 0)
                                                   .arg(2.0 * searchW, 0, 'f', 0)
                                                   .arg(2.0 * searchH, 0, 'f', 0)
                                             : QString::fromStdString(done.error().message));
            refreshRegions();
            refreshPanels();
          });
  connect(m_timeline, &GroupTimeline::frameRequested, this, [this](int f) { m_slider->setValue(f); });
  connect(m_timeline, &GroupTimeline::keysDeleteRequested, this,
          [this](std::vector<int> frames) { editPickedFrames(frames, EditKind::kDeleteKeys); });
  connect(m_timeline, &GroupTimeline::framesEnableRequested, this, [this](std::vector<int> frames, bool enabled) {
    editPickedFrames(frames, enabled ? EditKind::kSwitchOn : EditKind::kSwitchOff);
  });
  connect(m_timeline, &GroupTimeline::fillRequested, this,
          [this](std::vector<int> frames) { editPickedFrames(frames, EditKind::kFill); });
  connect(m_timeline, &GroupTimeline::fillDeadRequested, this, [this] { fillDeadFrames(); });
  connect(m_timeline, &GroupTimeline::untrackableStartRequested, this, [this] { untrackableStart(); });
  connect(m_timeline, &GroupTimeline::untrackableEndRequested, this, [this] { untrackableEnd(); });
  connect(m_timeline, &GroupTimeline::untrackableRemoveRequested, this, [this] { untrackableRemove(); });
  connect(m_timeline, &GroupTimeline::splitRequested, this,
          [this](std::vector<int> frames) { editPickedFrames(frames, EditKind::kSplit); });
  connect(m_timeline, &GroupTimeline::groupVisibilityChanged, this, [this](int group, bool visible) {
    if (visible) {
      m_hiddenGroups.erase(group);
    } else {
      m_hiddenGroups.insert(group);
    }
    updateGroups(m_lastRows);
  });
  connect(m_timeline, &GroupTimeline::groupClicked, this, [this](int group, bool additive) { selectGroup(group, additive); });
  connect(m_timeline, &GroupTimeline::trackClicked, this, [this](int id, bool additive) {
    if (!additive) {
      m_tracks->setSelection({id}, id);
      return;
    }
    std::vector<int> ids = m_tracks->selectedIds();
    const auto at = std::find(ids.begin(), ids.end(), id);
    const bool removing = at != ids.end();
    if (removing) {
      ids.erase(at);  // Shift-click on a selected track takes it out
    } else {
      ids.push_back(id);
    }
    m_tracks->setSelection(ids, removing ? -1 : id);
  });
  connect(this, &MainWindow::progressed, this, [this](const QString& stage, double fraction) {
    if (fraction < 0.0) {
      m_progress->setRange(0, 0);  // no measure of progress: show activity
    } else {
      m_progress->setRange(0, 1000);
      m_progress->setValue(static_cast<int>(fraction * 1000.0));
    }
    // Say plainly what is running, with how far along it is.
    QString what = stage;
    if (stage == QLatin1String("reading")) {
      what = tr("Reading frames");
    } else if (stage == QLatin1String("tracking")) {
      what = tr("Tracking (auto-track follows every feature through the frames)");
    } else if (stage == QLatin1String("solving")) {
      what = tr("Solving the camera");
    } else if (stage == QLatin1String("extending")) {
      what = tr("Extending tracks into the new frames");
    } else if (stage == QLatin1String("vetting")) {
      what = tr("Following new points back and checking them against themselves");
    } else if (stage == QLatin1String("undistort cache")) {
      what = tr("Writing the undistorted frames to the disk cache");
    } else if (stage == QLatin1String("preparing")) {
      what = tr("Preparing the band-pass and edge pictures (slow)");
    } else if (stage == QLatin1String("recovering")) {
      what = tr("Looking for lost frames where the camera says the points are");
    } else if (stage == QLatin1String("moving")) {
      what = tr("Looking for tracks that move by themselves");
    } else if (stage == QLatin1String("loading RoMaV2")) {
      what = tr("Starting RoMaV2 (the first run downloads its model weights)");
    } else if (stage == QLatin1String("RoMaV2 tracking")) {
      what = tr("Tracking with RoMaV2 (dense matching, frame to frame)");
    }
    statusLine(fraction >= 0.0 ? tr("%1: %2%").arg(what).arg(static_cast<int>(fraction * 100.0))
                                           : what + QStringLiteral("..."));
    if (m_modalDialog != nullptr && m_modalJob) {
      // How long is left, from how fast this stage has gone so far; a new stage (or one starting over) starts again.
      const auto now = std::chrono::steady_clock::now();
      if (stage != m_stageShown || (fraction >= 0.0 && fraction + 0.05 < m_stageFraction)) {
        m_stageShown = stage;
        m_stageStarted = now;
      }
      m_stageFraction = fraction;
      QString label = what;
      if (stage == QLatin1String("refining")) {
        label = tr("Refining the cameras and points together");
      } else if (stage == QLatin1String("checking")) {
        label = tr("Refitting the camera with the lens, then without it");
      }
      if (fraction >= 0.0) {
        label += tr("\n%1 %").arg(static_cast<int>(fraction * 100.0));
        const double elapsed = std::chrono::duration<double>(now - m_stageStarted).count();
        if (fraction > 0.03 && elapsed > 3.0) {
          const int left = static_cast<int>(std::lround(elapsed * (1.0 - fraction) / fraction));
          label += left >= 60 ? tr(", about %1 min %2 s left").arg(left / 60).arg(left % 60, 2, 10, QLatin1Char('0'))
                              : tr(", about %1 s left").arg(std::max(1, left));
        } else {
          label += tr(", working out how long is left...");
        }
      }
      m_modalDialog->setLabelText(label);
      m_modalDialog->setRange(0, fraction < 0.0 ? 0 : 1000);
      if (fraction >= 0.0) {
        m_modalDialog->setValue(static_cast<int>(fraction * 1000.0));
      }
    }
  });
  // --- The new panels. ---
  m_infoLabel = new QLabel(this);
  statusBar()->insertPermanentWidget(0, m_infoLabel);
  const auto go = [this](int workspace) {
    if (m_workspaceBar->currentIndex() == workspace) {
      applyWorkspace(workspace);
    } else {
      m_workspaceBar->setCurrentIndex(workspace);
    }
  };
  connect(m_workflow, &WorkflowPanel::stepRequested, this, [this, go](int step) {
    if (step == WorkflowPanel::kImport) {
      openSequenceDialog();
      return;
    }
    go(step == WorkflowPanel::kTrack        ? 0
       : step == WorkflowPanel::kSolve      ? 1
       : step == WorkflowPanel::kDistortion ? 2
       : step == WorkflowPanel::kReview     ? 3
                                            : 4);
  });
  connect(m_workflow, &WorkflowPanel::autotrackRequested, this, [this] { chooseAndTrack(false); });
  connect(m_workflow, &WorkflowPanel::autotrackSettingsChanged, this, [this](int target, double sensitivity) {
    m_target = target;
    m_sensitivity = sensitivity;
    QSettings saved;
    saved.setValue("autotrack/target", m_target);
    saved.setValue("autotrack/sensitivity", m_sensitivity);
    applyAutotrackSettings();
    if (m_workflow->previewEnabled()) {
      m_previewTimer->start();
    }
  });
  connect(m_workflow, &WorkflowPanel::spacingChanged, this, [this](double px) {
    m_spacing = px;
    QSettings().setValue("autotrack/spacing", m_spacing);
    applyAutotrackSettings();
    if (m_workflow->previewEnabled()) {
      m_previewTimer->start();
    }
  });
  connect(m_workflow, &WorkflowPanel::limitsChanged, this, [this](int topUp, int minLength, int interval) {
    m_topUpUnder = topUp;
    m_minTrackLength = minLength;
    m_searchInterval = interval;
    QSettings saved;
    saved.setValue("autotrack/topUpUnder", topUp);
    saved.setValue("autotrack/minTrackLength", minLength);
    saved.setValue("autotrack/searchInterval", interval);
    applyAutotrackSettings();
  });
  {
    QSettings saved;
    m_topUpUnder = saved.value("autotrack/topUpUnder", 0).toInt();
    m_minTrackLength = saved.value("autotrack/minTrackLength", 5).toInt();
    m_searchInterval = saved.value("autotrack/searchInterval", 1).toInt();
    m_workflow->setLimits(m_topUpUnder, m_minTrackLength, m_searchInterval);
  }
  connect(m_workflow, &WorkflowPanel::previewToggled, this, [this](bool) { updateAutotrackPreview(); });
  connect(m_workflow, &WorkflowPanel::matteRequested, this, [this] { chooseMatte(); });
  connect(m_workflow, &WorkflowPanel::patternUpdateChanged, this, [this](int kind, int period, double below) {
    librecam::TrackingOptions o = m_session.tracking_options();
    o.pattern_update = kind;
    o.update_period = period;
    o.regrab_below = below;
    m_session.set_tracking_options(o);
    QSettings saved;
    saved.setValue("tracking/patternUpdate", kind);
    saved.setValue("tracking/updatePeriod", period);
    saved.setValue("tracking/regrabBelow", below);
  });
  {
    QSettings saved;
    librecam::TrackingOptions o = m_session.tracking_options();
    o.pattern_update = saved.value("tracking/patternUpdate", 0).toInt();
    o.update_period = saved.value("tracking/updatePeriod", 10).toInt();
    o.regrab_below = saved.value("tracking/regrabBelow", 0.9).toDouble();
    m_session.set_tracking_options(o);
    m_workflow->setPatternUpdate(o.pattern_update, o.update_period, o.regrab_below);
  }
  connect(m_workflow, &WorkflowPanel::trackingOptionsChanged, this, [this](bool reacquire, bool backAndVet) {
    librecam::TrackingOptions o = m_session.tracking_options();
    o.reacquire = reacquire;
    o.backward_pass = backAndVet;
    o.vet = backAndVet;
    m_session.set_tracking_options(o);
    QSettings saved;
    saved.setValue("tracking/reacquire", reacquire);
    saved.setValue("tracking/backAndVetOptIn", backAndVet);
  });
  {
    QSettings saved;
    librecam::TrackingOptions o = m_session.tracking_options();
    o.reacquire = saved.value("tracking/reacquire", true).toBool();
    o.backward_pass = o.vet = saved.value("tracking/backAndVetOptIn", false).toBool();
    m_session.set_tracking_options(o);
    m_workflow->setTrackingOptions(o.reacquire, o.backward_pass);
  }
  connect(m_workflow, &WorkflowPanel::matchingChanged, this, [this](bool robust, bool blurAware, bool bestPicture) {
    m_robust = robust;
    m_blurAware = blurAware;
    m_bestPicture = bestPicture;
    m_robustChosen = true;  // the person decided: the assessment no longer switches it
    applyTrackingOptions();
    QSettings saved;
    saved.setValue("tracking/blurAware", blurAware);
  });
  {
    QSettings saved;
    m_blurAware = saved.value("tracking/blurAware", false).toBool();
    m_workflow->setMatching(false, m_blurAware, false);
    applyTrackingOptions();
  }
  connect(m_workflow, &WorkflowPanel::trackerTypeChosen, this, [this](int i) {
    const librecam::TrackerMode modes[3] = {librecam::TrackerMode::kPattern, librecam::TrackerMode::kMarker,
                                            librecam::TrackerMode::kCorner};
    setSelectedMode(modes[std::clamp(i, 0, 2)]);
  });
  connect(m_workflow, &WorkflowPanel::trackingImageChosen, this, [this](int kind) { changeTrackingImage(kind); });
  connect(m_workflow, &WorkflowPanel::trackingImageSwitched, this, [this](bool on) {
    if (m_altToggle->isChecked() != on) {
      m_altToggle->setChecked(on);
    }
  });
  // The picture is redone once the level controls have rested a moment, not on every step of a spin box.
  m_imageTimer = new QTimer(this);
  m_imageTimer->setSingleShot(true);
  m_imageTimer->setInterval(250);
  connect(m_imageTimer, &QTimer::timeout, this, [this] {
    if (m_altActive) {
      applyTrackingImage();
    }
  });
  connect(m_workflow, &WorkflowPanel::imageLevelsChanged, this, [this] {
    if (m_altActive) {
      m_imageTimer->start();
    }
  });
  connect(m_solvePanel, &SolvePanel::view3dRequested, this, [this] {
    m_sceneDock->setFloating(true);  // its own window, which can go to a second display
    m_sceneDock->resize(960, 680);
    m_sceneDock->raise();
  });
  connect(m_solvePanel, &SolvePanel::solveRequested, this, [this] { solveOnly(); });
  connect(m_solvePanel, &SolvePanel::refineRequested, this, [this] { refineSolve(); });
  connect(m_solvePanel, &SolvePanel::unitsRequested, this, [this](const QString& unit) { changeUnits(unit); });
  connect(m_solvePanel, &SolvePanel::restoreRequested, this, [this](int i) { restoreSolve(i); });
  connect(m_solvePanel, &SolvePanel::compareRequested, this, [this](int i) { compareSolve(i); });
  // The Distortion page: its setup is the session's (every solve's lens step starts from it); the grid and line
  // tools are the existing lens window.
  connect(m_distortionPanel, &DistortionPanel::setupChanged, this, [this] { pushDistortionSetup(); });
  connect(m_distortionPanel, &DistortionPanel::lensValueEdited, this, [this](int index, double value) {
    const auto set = m_session.set_lens_parameter(index, value);
    statusLine(set.ok() ? tr("lens term %1 set to %2 by hand; solve again (S) or refine (Shift+S) to use it with the tracks")
                              .arg(index + 1)
                              .arg(value, 0, 'g', 6)
                        : QString::fromStdString(set.error().message));
    showFrame(m_slider->value());
    refreshPanels();
  });
  connect(m_distortionPanel, &DistortionPanel::adjustRequested, this, [this] { adjustDistortion(); });
  connect(m_distortionPanel, &DistortionPanel::adjustThoroughRequested, this, [this] { adjustDistortion(true); });
  connect(m_distortionPanel, &DistortionPanel::checkRequested, this, [this] { checkDistortion(); });
  connect(m_distortionPanel, &DistortionPanel::solveRequested, this, [this] { solveOnly(); });
  connect(m_distortionPanel, &DistortionPanel::refineRequested, this, [this] { refineWithLensSetup(); });
  connect(m_distortionPanel, &DistortionPanel::saveLensRequested, this, [this] { saveLensDialog(); });
  connect(m_distortionPanel, &DistortionPanel::loadLensRequested, this, [this] { loadLensDialog(); });
  connect(m_distortionPanel, &DistortionPanel::cancelRequested, this, [this] { cancelStep(); });
  connect(m_distortionPanel, &DistortionPanel::gridRequested, this, [this] { openLensWindow(); });
  connect(m_distortionPanel, &DistortionPanel::linesRequested, this, [this] { openLensWindow(); });
  {
    // The undistorted plate's disk cache: kept in the settings, shown and changed on the Distortion page.
    QSettings s;
    m_distortionPanel->setDiskCache(s.value("undistortCache/on", false).toBool(),
                                    s.value("undistortCache/folder", QString()).toString(),
                                    s.value("undistortCache/compression", QStringLiteral("dwaa")).toString());
    applyDiskCache();
  }
  connect(m_distortionPanel, &DistortionPanel::diskCacheChanged, this, [this] {
    QSettings s;
    s.setValue("undistortCache/on", m_distortionPanel->diskCacheOn());
    s.setValue("undistortCache/folder", m_distortionPanel->diskCacheFolder());
    s.setValue("undistortCache/compression", m_distortionPanel->diskCacheCompression());
    applyDiskCache();
  });
  connect(m_distortionPanel, &DistortionPanel::overscanChanged, this, [this] {
    m_session.set_overscan_spec(m_distortionPanel->overscanSpec());
    refreshOverscan();
    if (m_session.undistort_disk_cache()) {
      updateDiskCacheStatus();  // the frames on disk were made with the old overscan: says so and offers to recache
    }
    showFrame(m_slider->value());
  });
  connect(m_distortionPanel, &DistortionPanel::fillDiskCacheRequested, this, [this] { fillDiskCache(); });
  connect(m_distortionPanel, &DistortionPanel::clearDiskCacheRequested, this, [this] { clearDiskCache(); });
  connect(m_exportPanel, &ExportPanel::exportRequested, this,
          [this](const QString& id, const QString& dir) { exportTo(id, dir); });
  connect(m_exportPanel, &ExportPanel::fpsEdited, this, [this](double fps) {
    const auto done = m_session.set_fps(fps);
    statusLine(done.ok() ? tr("frame rate %1 fps; the exports use it").arg(fps, 0, 'f', 3)
                         : QString::fromStdString(done.error().message));
    updateTitle();
  });
  connect(m_exportPanel, &ExportPanel::tracksRequested, this, [this](const QString& dir) {
    exportTracks(dir, m_exportPanel->trackWhat(), m_exportPanel->trackCoordinates(), m_exportPanel->trackSelectedOnly(),
                 m_exportPanel->trackIncludeLost(), m_exportPanel->trackWorkRange());
  });
  connect(m_exportPanel, &ExportPanel::stmapsRequested, this, [this](const QString& dir) { exportTo(QStringLiteral("lens"), dir); });
  connect(m_exportPanel, &ExportPanel::undistortedPlateRequested, this, [this](const QString& dir) { writeUndistortedPlate(dir); });
  connect(m_exportPanel, &ExportPanel::redistortRequested, this, [this] { redistortDialog(); });

  m_scriptsMenu = menuBar()->addMenu(tr("&Scripts"));
  connect(m_scriptsMenu, &QMenu::aboutToShow, this, [this] { fillScriptsMenu(); });
  fillScriptsMenu();

  auto* windowMenu = menuBar()->addMenu(tr("&Window"));
  const QString workspaceNames[5] = {tr("Track"), tr("Solve"), tr("Distortion"), tr("QC/Refine"), tr("Export")};
  for (int i = 0; i < 5; ++i) {
    QAction* a = windowMenu->addAction(tr("%1 workspace").arg(workspaceNames[i]));
    a->setShortcut(QKeySequence(Qt::ALT | static_cast<Qt::Key>(Qt::Key_1 + i)));
    connect(a, &QAction::triggered, this, [go, i] { go(i); });
  }
  windowMenu->addSeparator();
  for (QDockWidget* dock : {m_leftDock, m_solveDock, m_distortionDock, m_tracksDock, m_sceneDock, m_timelineDock, m_exportDock}) {
    windowMenu->addAction(dock->toggleViewAction());
  }
  for (QToolBar* bar : findChildren<QToolBar*>()) {
    if (bar->objectName() != QLatin1String("workspaces")) {
      windowMenu->addAction(bar->toggleViewAction());
    }
  }
  QAction* detach = windowMenu->addAction(tr("Detach the 3D view (to a second display)"));
  detach->setCheckable(true);
  connect(detach, &QAction::toggled, this, [this](bool on) { m_sceneDock->setFloating(on); });
  connect(m_sceneDock, &QDockWidget::topLevelChanged, detach, [detach](bool floating) {
    const QSignalBlocker block(detach);
    detach->setChecked(floating);
  });
  windowMenu->addSeparator();
  windowMenu->addAction(tr("&Command search..."), QKeySequence(Qt::CTRL | Qt::Key_K), this, [this] { openCommandSearch(); });
  windowMenu->addAction(tr("&Keyboard shortcuts..."), this, [this] { openShortcutSettings(); });
  windowMenu->addSeparator();
  windowMenu->addAction(tr("&Save layout as..."), this, [this] { saveLayoutAs(); });
  m_layoutMenu = windowMenu->addMenu(tr("Saved layouts"));
  connect(m_layoutMenu, &QMenu::aboutToShow, this, [this] {
    m_layoutMenu->clear();
    QSettings saved;
    saved.beginGroup(QStringLiteral("layouts"));
    for (const QString& name : saved.childKeys()) {
      m_layoutMenu->addAction(name, this, [this, name] { loadLayout(name); });
    }
    if (m_layoutMenu->isEmpty()) {
      m_layoutMenu->addAction(tr("(none saved)"))->setEnabled(false);
    }
  });
  windowMenu->addAction(tr("&Reset layout"), this, [this] {
    restoreState(m_defaultLayout);
    applyWorkspace(0);
  });
  auto* helpMenu = menuBar()->addMenu(tr("&Help"));
  helpMenu->addAction(tr("&User Guide"), this, [this] {
    // Installed beside the licence (share/doc/librecam); a build run from its build folder uses the source copy.
    const QString installed = QDir(QCoreApplication::applicationDirPath())
                                  .absoluteFilePath(QStringLiteral("../share/doc/librecam/librecam-user-guide.html"));
    QString guide = QFileInfo::exists(installed) ? installed : QString();
#ifdef LIBRECAM_GUIDE_SOURCE
    if (guide.isEmpty() && QFileInfo::exists(QStringLiteral(LIBRECAM_GUIDE_SOURCE))) {
      guide = QStringLiteral(LIBRECAM_GUIDE_SOURCE);
    }
#endif
    if (guide.isEmpty() || !QDesktopServices::openUrl(QUrl::fromLocalFile(QFileInfo(guide).canonicalFilePath()))) {
      statusLine(tr("Could not open the user guide: it is not at %1").arg(QDir::toNativeSeparators(installed)));
    }
  });
#ifdef LIBRECAM_PROBLEM_REPORTS
  helpMenu->addAction(tr("Report a &Problem..."), this, [this] { reportProblem(); });
#endif

  resize(1280, 820);
  applyWorkspace(0);
  m_defaultLayout = saveState();
  updateWorkflow();
  m_shortcuts.collect(this);  // last: every command exists now; the saved key changes are applied
  syncShortLabels();
  // Work is written into the project file in use every half minute when it changed.
  m_markerColours = QSettings().value("view/markerColours", 0).toInt();
  cycleMarkerColours(0);  // the colours chosen last time
  m_statusLabel->clear();
  m_autosaveTimer = new QTimer(this);
  connect(m_autosaveTimer, &QTimer::timeout, this, [this] { autosaveTick(); });
  applyAutosaveInterval(QSettings().value(QStringLiteral("autosave/seconds"), 30).toInt());
}

void MainWindow::statusLine(const QString& text) {
  m_statusLabel->setText(text);
  static const char* const kProblem[] = {"fail", "could not", "cannot", "can't", "error", "no such", "not found", "unable", "invalid", "first"};
  const QString lower = text.toLower();
  for (const char* word : kProblem) {
    if (lower.contains(QLatin1String(word))) {
      std::cerr << "librecam: " << text.toStdString() << std::endl;
      break;
    }
  }
}

void MainWindow::applyAutosaveInterval(int seconds) {
  if (seconds <= 0) {
    m_autosaveTimer->stop();  // off: the title still shows * and quitting still asks
    return;
  }
  m_autosaveTimer->start(seconds * 1000);
}

void MainWindow::autosaveSettingsDialog() {
  bool accepted = false;
  const int current = QSettings().value(QStringLiteral("autosave/seconds"), 30).toInt();
  const int seconds = QInputDialog::getInt(
      this, tr("Autosave"),
      tr("Write unsaved work into the project file every this many seconds (0 turns autosave off). "
         "The file as it was opened is kept once as a .bak beside it."),
      current, 0, 3600, 5, &accepted);
  if (!accepted) {
    return;
  }
  QSettings().setValue(QStringLiteral("autosave/seconds"), seconds);
  applyAutosaveInterval(seconds);
  statusLine(seconds > 0 ? tr("autosave every %1 s").arg(seconds) : tr("autosave is off"));
}

void MainWindow::closeEvent(QCloseEvent* event) {
  if (m_busy) {
    cancelStep();  // what a running step was doing is not kept; the rest is
  }
  if (!confirmLeave(tr("quit"))) {
    event->ignore();
    return;
  }
  QMainWindow::closeEvent(event);
}

bool MainWindow::hasUnsavedWork() {
  if (!m_session.has_sequence()) {
    return false;
  }
  m_session.set_input_space(m_inputCombo->currentText().toStdString());
  return m_session.save_fingerprint() != m_savedFingerprint;
}

void MainWindow::updateTitle() {
  const QString name = m_projectPath.isEmpty() ? tr("untitled") : QFileInfo(m_projectPath).fileName();
  setWindowTitle(tr("LibreCam - %1%2").arg(name, hasUnsavedWork() ? QStringLiteral(" *") : QString()));
}

bool MainWindow::confirmLeave(const QString& what) {
  if (!hasUnsavedWork()) {
    return true;
  }
  QMessageBox box(this);
  box.setIcon(QMessageBox::Question);
  box.setWindowTitle(tr("Unsaved work"));
  box.setText(tr("The work on %1 has changes that are not saved. Save them before you %2?")
                  .arg(m_projectPath.isEmpty() ? tr("this shot") : QFileInfo(m_projectPath).fileName(), what));
  box.setStandardButtons(QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel);
  box.setDefaultButton(QMessageBox::Save);
  const int answer = box.exec();
  if (answer == QMessageBox::Cancel) {
    return false;
  }
  if (answer == QMessageBox::Save) {
    if (m_projectPath.isEmpty()) {
      saveProjectDialog();
    } else {
      saveProjectTo(m_projectPath);
    }
    return !hasUnsavedWork();  // a cancelled or failed save keeps the person where they were
  }
  return true;
}

void MainWindow::autosaveTick() {
  if (m_busy || !m_session.has_sequence()) {
    return;
  }
  if (!hasUnsavedWork()) {
    return;
  }
  if (m_projectPath.isEmpty()) {
    updateTitle();  // no file to write into yet: the title shows the star, closing asks
    return;
  }
  // The file as it was when it was opened is kept once, beside it, before work is written over it.
  if (!m_backedUp) {
    // Through the output guard: an earlier backup is replaced only if it is itself a LibreCam project; anything else
    // that happens to be called .bak is left alone (no backup is made, and the status line says so).
    const QString backup = m_projectPath + QStringLiteral(".bak");
    QFile original(m_projectPath);
    if (original.open(QIODevice::ReadOnly)) {
      const QByteArray bytes = original.readAll();
      original.close();
      const auto kept = librecam::write_file_guarded(
          std::filesystem::path(backup.toStdWString()), std::string_view(bytes.constData(), static_cast<std::size_t>(bytes.size())),
          librecam::OutputKind::kProject,
          [](const std::filesystem::path& existing) { return librecam::is_json_with_keys(existing, {"schema_version", "camera"}); });
      if (!kept.ok()) {
        statusLine(tr("no backup was made: %1").arg(QString::fromStdString(kept.error().message)));
      }
    }
    m_backedUp = true;
  }
  if (saveProjectTo(m_projectPath)) {
    statusLine(tr("saved automatically to %1").arg(QDir::toNativeSeparators(m_projectPath)));
  }
}

void MainWindow::addRecent(const QString& path) {
  const QString clean = QDir::toNativeSeparators(QFileInfo(path).absoluteFilePath());
  QSettings settings;
  QStringList list = settings.value(QStringLiteral("recent/projects")).toStringList();
#ifdef Q_OS_WIN
  const Qt::CaseSensitivity sensitivity = Qt::CaseInsensitive;  // Windows paths ignore case
#else
  const Qt::CaseSensitivity sensitivity = Qt::CaseSensitive;
#endif
  for (auto it = list.begin(); it != list.end();) {
    it = it->compare(clean, sensitivity) == 0 ? list.erase(it) : it + 1;
  }
  list.prepend(clean);
  while (list.size() > 20) {
    list.removeLast();
  }
  settings.setValue(QStringLiteral("recent/projects"), list);
  rebuildRecentMenu();
}

void MainWindow::rebuildRecentMenu() {
  if (m_recentMenu == nullptr) {
    return;
  }
  m_recentMenu->clear();
  const QStringList list = QSettings().value(QStringLiteral("recent/projects")).toStringList();
  int n = 0;
  for (const QString& path : list) {
    ++n;
    const QFileInfo info(path);
    const QString label = QStringLiteral("%1%2 %3   -   %4")
                              .arg(n <= 9 ? QStringLiteral("&") : QString())
                              .arg(n)
                              .arg(info.fileName(), QDir::toNativeSeparators(info.absolutePath()));
    QAction* action = m_recentMenu->addAction(label);
    action->setToolTip(path);
    action->setEnabled(info.exists());
    connect(action, &QAction::triggered, this, [this, path] {
      if (m_busy || !confirmLeave(tr("open another project"))) {
        return;
      }
      if (!openProject(path)) {
        QSettings settings;
        QStringList kept = settings.value(QStringLiteral("recent/projects")).toStringList();
        kept.removeAll(path);
        settings.setValue(QStringLiteral("recent/projects"), kept);
        rebuildRecentMenu();
      }
    });
  }
  if (list.isEmpty()) {
    m_recentMenu->addAction(tr("(nothing opened yet)"))->setEnabled(false);
  } else {
    m_recentMenu->addSeparator();
    m_recentMenu->addAction(tr("Clear the list"), this, [this] {
      QSettings().remove(QStringLiteral("recent/projects"));
      rebuildRecentMenu();
    });
  }
}

void MainWindow::openWorldPanel() {
  if (m_worldPanel == nullptr) {
    librecam::app::WorldPanel::Hooks hooks;
    hooks.selection = [this] { return selection(); };
    hooks.select = [this](const std::vector<int>& ids) {
      m_tracks->setSelection(ids, ids.empty() ? -1 : ids.front());
    };
    hooks.changed = [this] {
      m_scene->setScene(m_session.scene());
      statusLine(tr("the world changed; the 3D view shows it"));
    };
    m_worldPanel = new librecam::app::WorldPanel(m_session, std::move(hooks), this);
  }
  m_worldPanel->reload();
  m_worldPanel->show();
  m_worldPanel->raise();
}

void MainWindow::openCurveWindow() {
  if (m_curveWindow == nullptr) {
    m_curveWindow = new CurveWindow(m_session, this);
    m_curvesDock = new QDockWidget(tr("Camera path curves"), this);
    m_curvesDock->setObjectName(QStringLiteral("curves"));
    m_curvesDock->setWidget(m_curveWindow);
    addDockWidget(Qt::BottomDockWidgetArea, m_curvesDock);
    tabifyDockWidget(m_timelineDock, m_curvesDock);
    connect(m_curveWindow, &CurveWindow::frameRequested, this, [this](int f) { m_slider->setValue(f); });
    connect(m_slider, &QSlider::valueChanged, m_curveWindow, &CurveWindow::setCurrentFrame);
    connect(m_curveWindow, &CurveWindow::applied, this, [this](const QString& message) {
      statusLine(message);
      showFrame(m_slider->value());
      refreshPanels();
    });
  } else {
    m_curveWindow->reload();
  }
  m_curveWindow->setCurrentFrame(m_slider->value());
  m_curvesDock->show();
  m_curvesDock->raise();
}

void MainWindow::openLensWindow() {
  if (!m_session.has_sequence()) {
    statusLine(tr("Open a sequence first"));
    return;
  }
  if (m_lensWindow == nullptr) {
    m_lensWindow = new LensWindow(m_session, m_view, [this] { return m_slider->value(); }, this);
    m_lensDock = new QDockWidget(tr("Lens"), this);
    m_lensDock->setObjectName(QStringLiteral("lens"));
    m_lensDock->setWidget(m_lensWindow);
    addDockWidget(Qt::RightDockWidgetArea, m_lensDock);
    tabifyDockWidget(m_solveDock, m_lensDock);
    connect(m_lensDock, &QDockWidget::visibilityChanged, m_lensWindow, [this](bool visible) {
      m_lensWindow->setActive(visible);
    });
    connect(m_lensWindow, &LensWindow::message, this, [this](const QString& text) { statusLine(text); });
    connect(m_lensWindow, &LensWindow::profileReady, this, [this](const QString& path) {
      if (loadLensProfile(path)) {
        refreshPanels();
      }
    });
  } else {
    m_lensWindow->reset();
  }
  m_lensDock->show();
  m_lensDock->raise();
  m_lensWindow->setActive(true);
}

void MainWindow::updateUncertainty3D() {
  if (m_scene == nullptr) {
    return;
  }
  std::vector<std::pair<librecam::Vec3, librecam::Vec3>> lines;
  if (m_uncertaintyAction != nullptr && m_uncertaintyAction->isChecked()) {
    // Each point's 2-sigma ellipsoid as three rings in its principal planes.
    for (const librecam::Session::PointCovariance& pc : m_session.point_covariances()) {
      const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(pc.covariance);
      if (es.info() != Eigen::Success) {
        continue;
      }
      const Eigen::Vector3d r = 2.0 * es.eigenvalues().cwiseMax(0.0).cwiseSqrt();
      const Eigen::Matrix3d v = es.eigenvectors();
      constexpr int kSegments = 16;
      for (int plane = 0; plane < 3; ++plane) {
        const int a = plane;
        const int b = (plane + 1) % 3;
        librecam::Vec3 last = pc.position + r(a) * v.col(a);
        for (int i = 1; i <= kSegments; ++i) {
          const double t = 2.0 * 3.14159265358979323846 * i / kSegments;
          const librecam::Vec3 next = pc.position + r(a) * std::cos(t) * v.col(a) + r(b) * std::sin(t) * v.col(b);
          lines.emplace_back(last, next);
          last = next;
        }
      }
    }
  }
  m_scene->setExtraLines(std::move(lines));
}

void MainWindow::writePreviewDialog() {
  if (m_session.project().poses.empty()) {
    statusLine(tr("Solve the shot first: the preview is drawn through the solved camera"));
    return;
  }
  QDialog dialog(this);
  dialog.setWindowTitle(tr("Write preview"));
  auto* form = new QFormLayout(&dialog);
  auto* grid = new QCheckBox(tr("Ground grid (y = 0)"), &dialog);
  grid->setChecked(true);
  form->addRow(grid);
  auto* extent = new QDoubleSpinBox(&dialog);
  extent->setRange(0.1, 1e6);
  extent->setValue(10.0);
  form->addRow(tr("Grid extent"), extent);
  auto* spacing = new QDoubleSpinBox(&dialog);
  spacing->setRange(0.001, 1e5);
  spacing->setDecimals(3);
  spacing->setValue(1.0);
  form->addRow(tr("Grid spacing"), spacing);
  auto* points = new QCheckBox(tr("Solved points"), &dialog);
  form->addRow(points);
  auto* range = new QCheckBox(tr("Only the work range"), &dialog);
  range->setEnabled(m_in >= 0 || m_out >= 0);
  form->addRow(range);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  form->addRow(buttons);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  if (dialog.exec() != QDialog::Accepted) {
    return;
  }
  const QString dir = QFileDialog::getExistingDirectory(this, tr("Write the preview frames to folder"));
  if (dir.isEmpty()) {
    return;
  }
  PreviewChoices choices;
  choices.grid = grid->isChecked();
  choices.grid_extent = extent->value();
  choices.grid_spacing = spacing->value();
  choices.points = points->isChecked();
  choices.first = range->isChecked() && m_in >= 0 ? m_in : m_session.first_frame();
  choices.last = range->isChecked() && m_out >= 0 ? m_out : m_session.last_frame();
  startJob([this, dir, choices](const librecam::Session::Progress& progress) -> JobResult {
    const auto written = write_preview_frames(m_session, dir.toStdString(), choices, progress, &m_cancel);
    if (!written.ok()) {
      return {false, QString::fromStdString(written.error().message)};
    }
    return {true, tr("%1 preview frames written to %2").arg(written.value()).arg(dir)};
  });
}

void MainWindow::writeStMapsDialog() {
  // The maps, the undistorted plate and redistorting are in the Distortion section of the Export tab, with
  // the overscan they share.
  m_exportPanel->setContext(m_workspace == 4 ? ExportPanel::Context::kAll : ExportPanel::Context::kDistortion);
  m_exportDock->show();
  m_exportDock->raise();
  statusLine(tr("STMaps: set the overscan and the maps in the Export tab, then Write STMaps"));
}

librecam::Result<librecam::Overscan> MainWindow::overscanMargins() const {
  const librecam::CameraDef& cam = m_session.project().camera;
  return librecam::resolve_overscan(m_exportPanel->overscan(), cam.image_width, cam.image_height);
}

nlohmann::json MainWindow::overscanSettings() const {
  const librecam::OverscanSpec spec = m_exportPanel->overscan();
  switch (spec.mode) {
    case librecam::OverscanMode::kPercent:
      return {{"mode", "percent"}, {"amount", spec.amount}};
    case librecam::OverscanMode::kSize:
      return {{"mode", "size"}, {"width", spec.width}, {"height", spec.height}};
    case librecam::OverscanMode::kPixels:
      break;
  }
  return {{"mode", "pixels"}, {"amount", spec.amount}};
}

void MainWindow::writeStabilisedDialog() {
  if (m_session.project().poses.empty()) {
    statusLine(tr("Solve the shot first: stabilising follows the solved camera"));
    return;
  }
  QDialog dialog(this);
  dialog.setWindowTitle(tr("Write stabilised plate"));
  auto* form = new QFormLayout(&dialog);
  auto* position = new QDoubleSpinBox(&dialog);
  position->setRange(0.0, 1.0);
  position->setSingleStep(0.05);
  position->setValue(0.5);
  position->setToolTip(tr("How much of the camera's movement is smoothed away: 0 none, 1 all but the slowest drift."));
  form->addRow(tr("Smooth position"), position);
  auto* rotation = new QDoubleSpinBox(&dialog);
  rotation->setRange(0.0, 1.0);
  rotation->setSingleStep(0.05);
  rotation->setValue(0.5);
  form->addRow(tr("Smooth rotation"), rotation);
  auto* selected = new QCheckBox(tr("Hold the selected points steady (else chosen automatically)"), &dialog);
  selected->setEnabled(!selection().empty());
  form->addRow(selected);
  auto* range = new QCheckBox(tr("Only the work range"), &dialog);
  range->setEnabled(m_in >= 0 || m_out >= 0);
  form->addRow(range);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  form->addRow(buttons);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  if (dialog.exec() != QDialog::Accepted) {
    return;
  }
  const QString dir = QFileDialog::getExistingDirectory(this, tr("Write the stabilised frames to folder"));
  if (dir.isEmpty()) {
    return;
  }
  StabiliseChoices choices;
  choices.position = position->value();
  choices.rotation = rotation->value();
  if (selected->isChecked()) {
    choices.points = selection();
  }
  choices.first = range->isChecked() && m_in >= 0 ? m_in : m_session.first_frame();
  choices.last = range->isChecked() && m_out >= 0 ? m_out : m_session.last_frame();
  startJob([this, dir, choices](const librecam::Session::Progress& progress) -> JobResult {
    std::string note;
    const auto written = write_stabilised_frames(m_session, dir.toStdString(), choices, progress, &m_cancel, &note);
    if (!written.ok()) {
      return {false, QString::fromStdString(written.error().message)};
    }
    return {true, tr("%1 stabilised frames written to %2 (%3)").arg(written.value()).arg(dir).arg(QString::fromStdString(note))};
  });
}

void MainWindow::databaseDialog() {
  const QString cache = QStandardPaths::writableLocation(QStandardPaths::CacheLocation);
  QDir().mkpath(cache);
  auto opened = librecam::DbBrowserModel::open(std::filesystem::path(cache.toStdWString()) / "browser.sqlite", databaseDirs());
  if (!opened.ok()) {
    statusLine(QString::fromStdString(opened.error().message));
    return;
  }
  const librecam::DbBrowserModel& db = opened.value();
  QDialog dialog(this);
  dialog.setWindowTitle(tr("Lens and camera database"));
  dialog.resize(720, 460);
  auto* layout = new QVBoxLayout(&dialog);
  auto* row = new QHBoxLayout();
  auto* search = new QLineEdit(&dialog);
  search->setPlaceholderText(tr("Maker and model words, e.g. arri alexa"));
  auto* kind = new QComboBox(&dialog);
  kind->addItems({tr("Everything"), tr("Cameras and sensors"), tr("Lenses")});
  row->addWidget(search, 1);
  row->addWidget(kind);
  layout->addLayout(row);
  auto* list = new QListWidget(&dialog);
  layout->addWidget(list, 1);
  auto* caveat = new QLabel(&dialog);
  caveat->setWordWrap(true);
  layout->addWidget(caveat);
  auto* buttons = new QHBoxLayout();
  auto* useSensor = new QPushButton(tr("Use this camera's sensor size"), &dialog);
  useSensor->setToolTip(tr("Puts the sensor size of a recording mode in the Solve panel (as a custom size)."));
  auto* useLens = new QPushButton(tr("Use this lens as the starting lens"), &dialog);
  useLens->setToolTip(tr("The next solve starts from this lens's typical distortion at the focal length you give, "
                         "and the footage can move it: a database lens is a design value, not your copy."));
  useLens->setEnabled(false);
  auto* close = new QPushButton(tr("Close"), &dialog);
  buttons->addWidget(useSensor);
  buttons->addWidget(useLens);
  buttons->addStretch(1);
  buttons->addWidget(close);
  layout->addLayout(buttons);
  auto* note = new QLabel(tr("Your own records go in %1 (YAML, as in data/sensors).")
                              .arg(QString::fromStdWString(databaseDirs().back().wstring())),
                          &dialog);
  note->setWordWrap(true);
  note->setProperty("role", "caption");
  layout->addWidget(note);
  std::vector<librecam::BrowserRow> rows;
  const auto refresh = [&] {
    librecam::DbQuery query;
    query.kind = kind->currentIndex() == 1 ? "sensor" : kind->currentIndex() == 2 ? "lens" : "";
    query.name = search->text().toStdString();
    const auto found = db.search(query);
    rows = found.ok() ? found.value() : std::vector<librecam::BrowserRow>{};
    list->clear();
    for (const librecam::BrowserRow& r : rows) {
      list->addItem(QStringLiteral("%1   %2 %3   %4   [%5]")
                        .arg(r.kind == "lens" ? tr("lens") : tr("camera"))
                        .arg(QString::fromStdString(r.maker), QString::fromStdString(r.model),
                             QString::fromStdString(r.summary), QString::fromStdString(r.confidence.label)));
    }
    caveat->setText(found.ok() ? tr("%1 record(s).").arg(rows.size()) : QString::fromStdString(found.error().message));
  };
  connect(search, &QLineEdit::textChanged, &dialog, refresh);
  connect(kind, &QComboBox::activated, &dialog, refresh);
  connect(list, &QListWidget::currentRowChanged, &dialog, [&](int i) {
    if (i >= 0 && i < static_cast<int>(rows.size())) {
      caveat->setText(QString::fromStdString(rows[static_cast<std::size_t>(i)].confidence.caveat));
      const librecam::BrowserRow& selected = rows[static_cast<std::size_t>(i)];
      useSensor->setEnabled(selected.kind != "lens");
      useLens->setEnabled(selected.kind == "lens" && selected.can_apply && m_session.has_sequence());
    }
  });
  connect(useLens, &QPushButton::clicked, &dialog, [&] {
    const int i = list->currentRow();
    if (i < 0 || i >= static_cast<int>(rows.size())) {
      return;
    }
    bool ok = true;
    const double focal = QInputDialog::getDouble(&dialog, tr("Focal length"), tr("Focal length of the lens in this shot (mm):"),
                                                 35.0, 1.0, 2000.0, 1, &ok);
    if (!ok) {
      return;
    }
    const auto lens = db.lens_from_record(rows[static_cast<std::size_t>(i)].id, focal);
    if (!lens.ok()) {
      caveat->setText(QString::fromStdString(lens.error().message));
      return;
    }
    const auto& l = lens.value();
    m_session.set_lens_profile(librecam::ProjectLens{l.model, l.version, l.parameters, librecam::ParamSource::kEstimated},
                               l.sigma);
    caveat->setText(tr("The next solve starts from this lens (confidence %1 %); the footage can move it.")
                        .arg(static_cast<int>(l.confidence * 100)));
    statusLine(tr("lens profile set from the database (estimated); solve again to use it"));
  });
  connect(close, &QPushButton::clicked, &dialog, &QDialog::accept);
  connect(useSensor, &QPushButton::clicked, &dialog, [&] {
    const int i = list->currentRow();
    if (i < 0 || i >= static_cast<int>(rows.size())) {
      return;
    }
    const auto choices = db.filmback_choices(rows[static_cast<std::size_t>(i)].id);
    if (!choices.ok()) {
      caveat->setText(QString::fromStdString(choices.error().message));
      return;
    }
    QStringList names;
    std::vector<const librecam::FilmbackChoice*> usable;
    for (const librecam::FilmbackChoice& c : choices.value()) {
      if (!c.custom) {
        names << QString::fromStdString(c.name);
        usable.push_back(&c);
      }
    }
    if (usable.empty()) {
      caveat->setText(tr("This record has no recording modes with a sensor size."));
      return;
    }
    bool ok = true;
    const QString chosen = usable.size() == 1 ? names.front()
                                              : QInputDialog::getItem(&dialog, tr("Recording mode"), tr("Mode:"), names, 0, false, &ok);
    if (!ok) {
      return;
    }
    const librecam::FilmbackChoice* c = usable[static_cast<std::size_t>(std::max<qsizetype>(0, names.indexOf(chosen)))];
    m_solvePanel->setSensorMm(c->filmback.width_mm(), c->filmback.height_mm());
    statusLine(tr("sensor %1 x %2 mm from the database (%3); a database size is a design value, not this camera "
                              "measured")
                               .arg(c->filmback.width_mm(), 0, 'f', 2)
                               .arg(c->filmback.height_mm(), 0, 'f', 2)
                               .arg(chosen));
  });
  refresh();
  dialog.exec();
}

void MainWindow::openScriptConsole() {
  if (m_scriptConsole == nullptr) {
    m_scriptConsole = new ScriptConsole(
        [this](const QString& path) { return m_session.save(path.toStdString()).ok(); }, this);
    connect(m_scriptConsole, &ScriptConsole::resultReady, this, [this](const QString& path) {
      const QString keep = m_projectPath;
      if (openProject(path)) {
        m_projectPath = keep;  // the result is a temporary file: Save asks for a real one
        statusLine(tr("opened the script's result; Save to keep it"));
      }
    });
  }
  m_scriptConsole->show();
  m_scriptConsole->raise();
}

void MainWindow::fillScriptsMenu() {
  m_scriptsMenu->clear();
  m_scriptsMenu->addAction(tr("Script &console..."), this, [this] { openScriptConsole(); });
  m_scriptsMenu->addAction(tr("Open the scripts &folder"), this, [] {
    QDesktopServices::openUrl(QUrl::fromLocalFile(scriptsDirectory()));
  });
  // The live connection: scripts (tools/live/librecam_live.py) and AI assistants (tools/live/librecam_mcp.py) drive
  // this window. Off until turned on; this computer only, with a token only this account can read.
  m_scriptsMenu->addAction(tr("&ML Plugins..."), this, [this] { mlPluginsDialog(); });
  m_liveAction = m_scriptsMenu->addAction(tr("&Live Connection (scripts and AI assistants)"));
  m_liveAction->setCheckable(true);
  m_liveAction->setChecked(m_live != nullptr && m_live->running());
  m_liveAction->setToolTip(tr("Lets a script or an AI assistant on this computer drive this window through the live "
                              "connection. Off until turned on."));
  connect(m_liveAction, &QAction::toggled, this, [this](bool on) { toggleLive(on); });
  const QStringList scripts = QDir(scriptsDirectory()).entryList({"*.py"}, QDir::Files, QDir::Name);
  if (!scripts.isEmpty()) {
    m_scriptsMenu->addSeparator();
  }
  for (const QString& name : scripts) {
    m_scriptsMenu->addAction(name, this, [this, name] {
      openScriptConsole();
      m_scriptConsole->runFile(scriptsDirectory() + "/" + name);
    });
  }
}

void MainWindow::cameraDetailsDialog() {
  if (!m_session.has_sequence()) {
    statusLine(tr("Open a sequence first"));
    return;
  }
  QMessageBox box(QMessageBox::Information, tr("Camera details"), camera_details_html(m_session), QMessageBox::Ok, this);
  box.setTextFormat(Qt::RichText);
  box.exec();
}

void MainWindow::openErrorPanel() {
  if (m_errorPanel == nullptr) {
    librecam::app::ErrorPanel::Hooks hooks;
    hooks.selection = [this] { return selection(); };
    hooks.select = [this](const std::vector<int>& ids) {
      m_tracks->setSelection(ids, ids.empty() ? -1 : ids.back());
      statusLine(tr("%1 points selected").arg(ids.size()));
    };
    hooks.trimmed = [this](int frames, int tracks) {
      statusLine(tr("%1 frames of %2 points are out of the solve; Refine (Shift+S) solves again from this solve")
                     .arg(frames)
                     .arg(tracks));
      refreshPanels();
    };
    hooks.refine = [this] { refineSolve(); };
    m_errorPanel = new librecam::app::ErrorPanel(m_session, std::move(hooks), this);
  }
  m_errorPanel->reload();
  m_errorPanel->show();
  m_errorPanel->raise();
}

void MainWindow::openShortcutSettings() {
  librecam::app::ShortcutDialog dialog(m_shortcuts, this);
  if (dialog.exec() == QDialog::Accepted) {
    syncShortLabels();
  }
}

// A toolbar button reads "Label  Key"; when the key was changed the label says the new one.
void MainWindow::syncShortLabels() {
  const auto& entries = m_shortcuts.entries();
  for (std::size_t i = 0; i < entries.size(); ++i) {
    if (m_shortcuts.isDefault(i)) {
      continue;
    }
    QAction* a = entries[i].action;
    const int split = a->iconText().lastIndexOf(QStringLiteral("  "));
    if (split <= 0 || a->iconText() == a->text()) {
      continue;
    }
    const QList<QKeySequence> keys = a->shortcuts();
    const QString label = a->iconText().left(split);
    a->setIconText(keys.isEmpty() ? label : label + QStringLiteral("  ") + keys.first().toString(QKeySequence::NativeText));
  }
}

void MainWindow::openPreferences() {
  QDialog dialog(this);
  dialog.setWindowTitle(tr("Preferences"));
  auto* layout = new QVBoxLayout(&dialog);
  auto* note = new QLabel(tr("Defaults for new projects. A project you open keeps its own settings; change those on "
                             "their pages."),
                          &dialog);
  note->setWordWrap(true);
  layout->addWidget(note);
  auto* form = new QFormLayout();
  QSettings saved;
  auto* mode = new QComboBox(&dialog);
  mode->addItems({tr("Automatic (the least that keeps every plate pixel)"), tr("Pixels on every side"),
                  tr("Percent of the plate")});
  mode->setCurrentIndex(std::clamp(saved.value("defaults/overscanMode", 0).toInt(), 0, 2));
  auto* pixels = new QDoubleSpinBox(&dialog);
  pixels->setRange(0.0, 20000.0);
  pixels->setDecimals(0);
  pixels->setSuffix(tr(" px"));
  pixels->setValue(saved.value("defaults/overscanPixels", 64.0).toDouble());
  auto* percent = new QDoubleSpinBox(&dialog);
  percent->setRange(0.0, 400.0);
  percent->setDecimals(2);
  percent->setSuffix(tr(" %"));
  percent->setValue(saved.value("defaults/overscanPercent", 10.0).toDouble());
  form->addRow(tr("Overscan"), mode);
  form->addRow(tr("Pixels on every side"), pixels);
  form->addRow(tr("Percent of the plate"), percent);
  const auto shown = [mode, pixels, percent] {
    pixels->setEnabled(mode->currentIndex() == 1);
    percent->setEnabled(mode->currentIndex() == 2);
  };
  connect(mode, &QComboBox::currentIndexChanged, &dialog, shown);
  shown();
  layout->addLayout(form);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  layout->addWidget(buttons);
  if (dialog.exec() != QDialog::Accepted) {
    return;
  }
  saved.setValue("defaults/overscanMode", mode->currentIndex());
  saved.setValue("defaults/overscanPixels", pixels->value());
  saved.setValue("defaults/overscanPercent", percent->value());
  statusLine(tr("Preferences saved: new projects start with them"));
}

void MainWindow::setViewChannel(int channel) {
  const int now = m_channelCombo->currentIndex() == channel ? 0 : channel;
  m_channelCombo->setCurrentIndex(now);
  const QString names[5] = {tr("full colour"), tr("luma"), tr("red"), tr("green"), tr("blue")};
  statusLine(tr("Showing %1").arg(names[now]));
  showFrame(m_slider->value());
}

bool MainWindow::eventFilter(QObject* watched, QEvent* event) {
  if (event->type() == QEvent::KeyPress) {
    // Space plays forward anywhere in the window (every page, the 3D view, the panels), except where it types: a
    // text or number box, an editable list. Dialogs keep it for their buttons.
    const auto* space = static_cast<QKeyEvent*>(event);
    if (space->key() == Qt::Key_Space && space->modifiers() == Qt::NoModifier) {
      auto* widget = qobject_cast<QWidget*>(watched);
      const auto* combo = qobject_cast<QComboBox*>(watched);
      const bool typing = qobject_cast<QLineEdit*>(watched) != nullptr ||
                          qobject_cast<QAbstractSpinBox*>(watched) != nullptr ||
                          qobject_cast<QPlainTextEdit*>(watched) != nullptr ||
                          qobject_cast<QTextEdit*>(watched) != nullptr || (combo != nullptr && combo->isEditable());
      QWidget* top = widget != nullptr ? widget->window() : nullptr;
      const bool ours = top == this || (top != nullptr && qobject_cast<QDockWidget*>(top) != nullptr);
      if (widget != nullptr && ours && !typing) {
        if (!space->isAutoRepeat()) {
          togglePlay(1);
        }
        return true;
      }
    }
    // R, G, B, Y: one channel in every view; the same key again, the full colour. Not where it types.
    {
      const auto* press = static_cast<QKeyEvent*>(event);
      const int k = press->key();
      if ((k == Qt::Key_R || k == Qt::Key_G || k == Qt::Key_B || k == Qt::Key_Y) && press->modifiers() == Qt::NoModifier) {
        auto* widget = qobject_cast<QWidget*>(watched);
        const auto* combo = qobject_cast<QComboBox*>(watched);
        const bool typing = qobject_cast<QLineEdit*>(watched) != nullptr ||
                            qobject_cast<QAbstractSpinBox*>(watched) != nullptr ||
                            qobject_cast<QPlainTextEdit*>(watched) != nullptr ||
                            qobject_cast<QTextEdit*>(watched) != nullptr || (combo != nullptr && combo->isEditable());
        QWidget* top = widget != nullptr ? widget->window() : nullptr;
        const bool ours = top == this || (top != nullptr && qobject_cast<QDockWidget*>(top) != nullptr);
        if (widget != nullptr && ours && !typing) {
          if (!press->isAutoRepeat()) {
            setViewChannel(k == Qt::Key_R ? 2 : k == Qt::Key_G ? 3 : k == Qt::Key_B ? 4 : 1);
          }
          return true;
        }
      }
    }
    // Delivered only when no shortcut took the key, so the one-frame track steps still work when they can.
    const auto* key = static_cast<QKeyEvent*>(event);
    // Shift+Up/Down are grow/shrink selection (shortcuts); if one is not taken here it must not reach a list.
    const bool arrow = key->key() == Qt::Key_Left || key->key() == Qt::Key_Right || key->key() == Qt::Key_Up ||
                       key->key() == Qt::Key_Down;
    // Text boxes keep Shift+arrow for selecting the text being typed.
    const bool text = qobject_cast<QLineEdit*>(watched) != nullptr || qobject_cast<QAbstractSpinBox*>(watched) != nullptr ||
                      qobject_cast<QPlainTextEdit*>(watched) != nullptr || qobject_cast<QTextEdit*>(watched) != nullptr;
    if (arrow && (key->modifiers() & Qt::ShiftModifier) != 0 && !text) {
      return true;
    }
  }
  return QMainWindow::eventFilter(watched, event);
}

namespace {
// Positions of the points shown on a frame, by track id.
std::map<int, QPointF> marker_positions(const std::vector<librecam::Marker>& markers) {
  std::map<int, QPointF> at;
  for (const librecam::Marker& m : markers) {
    at[m.track_id] = QPointF(m.x, m.y);
  }
  return at;
}
}  // namespace

void MainWindow::growSelection() {
  if (!m_session.has_sequence()) {
    return;
  }
  const std::vector<int> selected = m_tracks->selectedIds();
  if (selected.empty()) {
    statusLine(tr("Select a point first; Shift+Up then adds the points around it"));
    return;
  }
  const bool undistorted = m_undistortAction->isChecked() && m_session.project().lens.has_value();
  const std::map<int, QPointF> at = marker_positions(m_session.markers_at(m_slider->value(), undistorted));
  const std::set<int> chosen(selected.begin(), selected.end());
  std::vector<QPointF> inner;
  for (const int id : selected) {
    if (const auto it = at.find(id); it != at.end()) {
      inner.push_back(it->second);
    }
  }
  if (inner.empty()) {
    statusLine(tr("None of the selected points is on this frame"));
    return;
  }
  if (!m_growCenter.has_value()) {
    QPointF sum(0.0, 0.0);
    for (const QPointF& p : inner) {
      sum += p;
    }
    m_growCenter = sum / static_cast<double>(inner.size());
    m_growRadius = 0.0;
    for (const QPointF& p : inner) {
      m_growRadius = std::max(m_growRadius, std::hypot(p.x() - m_growCenter->x(), p.y() - m_growCenter->y()));
    }
  }
  const QPointF centre = *m_growCenter;
  const auto distance = [&](const QPointF& p) { return std::hypot(p.x() - centre.x(), p.y() - centre.y()); };
  double nearest_outside = std::numeric_limits<double>::infinity();
  for (const auto& [id, p] : at) {
    if (!chosen.contains(id)) {
      nearest_outside = std::min(nearest_outside, distance(p));
    }
  }
  if (!std::isfinite(nearest_outside)) {
    statusLine(tr("Every point on this frame is selected"));
    return;
  }
  // The step follows the plate size: 25 px on an HD plate.
  const double step = 25.0 * std::max(1.0, m_session.project().camera.image_width / 1920.0);
  m_growRadius = std::max(m_growRadius + step, nearest_outside);
  std::vector<int> ids = selected;
  for (const auto& [id, p] : at) {
    if (!chosen.contains(id) && distance(p) <= m_growRadius) {
      ids.push_back(id);
    }
  }
  m_growing = true;
  m_tracks->setSelection(ids, m_tracks->selectedId());
  m_growing = false;
  statusLine(tr("%1 points selected, within %2 px of the centre").arg(ids.size()).arg(m_growRadius, 0, 'f', 0));
}

void MainWindow::shrinkSelection() {
  if (!m_session.has_sequence()) {
    return;
  }
  const std::vector<int> selected = m_tracks->selectedIds();
  if (selected.size() <= 1) {
    statusLine(tr("Nothing to shrink: at most one point is selected"));
    return;
  }
  const bool undistorted = m_undistortAction->isChecked() && m_session.project().lens.has_value();
  const std::map<int, QPointF> at = marker_positions(m_session.markers_at(m_slider->value(), undistorted));
  // Points not on this frame have no place in the rings: they go first.
  std::vector<std::pair<double, int>> ring;
  if (!m_growCenter.has_value()) {
    QPointF sum(0.0, 0.0);
    int count = 0;
    for (const int id : selected) {
      if (const auto it = at.find(id); it != at.end()) {
        sum += it->second;
        ++count;
      }
    }
    if (count == 0) {
      statusLine(tr("None of the selected points is on this frame"));
      return;
    }
    m_growCenter = sum / static_cast<double>(count);
  }
  const QPointF centre = *m_growCenter;
  for (const int id : selected) {
    if (const auto it = at.find(id); it != at.end()) {
      ring.emplace_back(std::hypot(it->second.x() - centre.x(), it->second.y() - centre.y()), id);
    }
  }
  if (ring.empty()) {
    statusLine(tr("None of the selected points is on this frame"));
    return;
  }
  std::sort(ring.begin(), ring.end());
  const double step = 25.0 * std::max(1.0, m_session.project().camera.image_width / 1920.0);
  const bool offFrame = ring.size() < selected.size();
  // Drop everything beyond the outermost ring (at least the farthest point), never the one nearest the centre.
  const double keep_within = offFrame ? ring.back().first : std::min(ring.back().first - step, ring[ring.size() - 2].first);
  std::vector<int> ids;
  for (std::size_t i = 0; i < ring.size(); ++i) {
    if (i == 0 || ring[i].first <= keep_within) {
      ids.push_back(ring[i].second);
    }
  }
  m_growRadius = 0.0;
  for (const int id : ids) {
    const QPointF& p = at.at(id);
    m_growRadius = std::max(m_growRadius, std::hypot(p.x() - centre.x(), p.y() - centre.y()));
  }
  const int primary = std::find(ids.begin(), ids.end(), m_tracks->selectedId()) != ids.end() ? m_tracks->selectedId()
                                                                                              : ring.front().second;
  m_growing = true;
  m_tracks->setSelection(ids, primary);
  m_growing = false;
  statusLine(ids.size() == 1 ? tr("1 point selected: the one at the centre")
                             : tr("%1 points selected, within %2 px of the centre").arg(ids.size()).arg(m_growRadius, 0, 'f', 0));
}

void MainWindow::changeUnits(const QString& unit) {
  const QString was = QString::fromStdString(m_session.units());
  if (unit == was) {
    return;
  }
  bool convert = true;
  if (!m_session.project().points.empty() || !m_session.dummies().empty()) {
    QMessageBox ask(this);
    ask.setWindowTitle(tr("Scene units"));
    ask.setText(tr("Change the scene units from %1 to %2.").arg(was, unit));
    ask.setInformativeText(tr("Convert keeps real sizes (2 m becomes 200 cm: the world is scaled). Rename only calls the "
                              "numbers as they are the new unit (use it when the solve was scaled in the wrong unit)."));
    QPushButton* conv = ask.addButton(tr("Convert"), QMessageBox::AcceptRole);
    QPushButton* rename = ask.addButton(tr("Rename only"), QMessageBox::ActionRole);
    ask.addButton(QMessageBox::Cancel);
    ask.setDefaultButton(conv);
    ask.exec();
    if (ask.clickedButton() != conv && ask.clickedButton() != rename) {
      m_solvePanel->setUnits(was);
      return;
    }
    convert = ask.clickedButton() == conv;
  }
  const auto done = m_session.set_units(unit.toStdString(), convert);
  statusLine(done.ok() ? (convert ? tr("scene units are %1; the world was converted").arg(unit)
                                  : tr("scene units are %1 (renamed; nothing was scaled)").arg(unit))
                       : QString::fromStdString(done.error().message));
  refreshPanels();
  refresh3D();
  refreshProxyList();
}

void MainWindow::projectSettingsDialog() {
  QDialog dialog(this);
  dialog.setWindowTitle(tr("Project settings"));
  auto* form = new QFormLayout(&dialog);
  auto* units = new QComboBox(&dialog);
  for (const auto unit : librecam::kSceneUnits) {
    units->addItem(QString::fromLatin1(unit.data(), static_cast<qsizetype>(unit.size())));
  }
  units->setCurrentText(QString::fromStdString(m_session.units()));
  units->setToolTip(tr("One world unit is one of these. Proxy sizes, the ground and the exports read in them; USD "
                       "files carry the matching metersPerUnit."));
  form->addRow(tr("Scene units"), units);
  auto* note = new QLabel(tr("Metres unless chosen. Also in the Solve panel."), &dialog);
  note->setProperty("role", "caption");
  form->addRow(note);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  form->addRow(buttons);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  if (dialog.exec() == QDialog::Accepted) {
    changeUnits(units->currentText());
  }
}

void MainWindow::clearAutotrackRegions() {
  m_session.set_autotrack_region({});
  m_view->setRegionOutline({});
  m_view->setMoreRegionOutlines({});
  refreshCandidates();
  statusLine(tr("auto-track works over the whole plate"));
}

void MainWindow::onRegionToolClicked(double x, double y) {
  if (m_session.autotrack_region().size() < 3) {
    return;  // no region drawn: nothing to clear
  }
  const auto inside = [&](const std::vector<librecam::Vec2>& outline) {
    std::vector<Point2> polygon;
    polygon.reserve(outline.size());
    for (const librecam::Vec2& v : outline) {
      polygon.push_back({v.x(), v.y()});
    }
    return outline.size() >= 3 && point_in_polygon(polygon, {x, y});
  };
  if (inside(m_session.autotrack_region())) {
    return;
  }
  for (const auto& more : m_session.autotrack_more_regions()) {
    if (inside(more)) {
      return;
    }
  }
  clearAutotrackRegions();  // a click outside every region with a region tool clears them
}

MainWindow::~MainWindow() {
  if (m_worker != nullptr) {
    m_cancel = true;
    m_worker->wait();
  }
  stopDiskFill();
}

QString MainWindow::title() const {
  return windowTitle();
}

void MainWindow::fillDisplayChoices() {
  for (const std::string& n : m_display.input_spaces()) {
    m_inputCombo->addItem(QString::fromStdString(n));
  }
  for (const std::string& d : m_display.displays()) {
    m_displayCombo->addItem(QString::fromStdString(d));
  }
  m_displayCombo->setCurrentText(QString::fromStdString(m_display.default_display()));
  for (const std::string& v : m_display.views(m_display.default_display())) {
    m_viewCombo->addItem(QString::fromStdString(v));
  }
  m_viewCombo->setCurrentText(QString::fromStdString(m_display.default_view(m_display.default_display())));
  m_inputCombo->setCurrentText(QString::fromStdString(m_display.default_input_space()));
  m_displaySettings.input_space = m_display.default_input_space();
  m_displaySettings.display = m_display.default_display();
  m_displaySettings.view = m_display.default_view(m_display.default_display());
}

void MainWindow::displayChanged() {
  m_displaySettings.input_space = m_inputCombo->currentText().toStdString();
  m_displaySettings.display = m_displayCombo->currentText().toStdString();
  m_displaySettings.view = m_viewCombo->currentText().toStdString();
  m_displaySettings.exposure_stops = m_exposure->value();
  static constexpr DisplayChannel kChannels[] = {DisplayChannel::kWeights, DisplayChannel::kLuma, DisplayChannel::kRed,
                                                 DisplayChannel::kGreen, DisplayChannel::kBlue};
  // The channel is picked on the shown picture (R, G, B, Y), not in the cached frames: changing it recaches nothing.
  m_displaySettings.channel = kChannels[0];
  startPrefetch();
  showFrame(m_slider->value());
}

bool MainWindow::openSequence(const QString& spec, std::optional<std::pair<int, int>> frameRange,
                              const QString& inputSpace, bool keepProject) {
  if (m_busy) {
    return false;
  }
  m_prefetch->stop();  // the worker reads the session; settle it before the session changes
  const std::filesystem::path before = m_session.sequence_spec();
  const auto opened = keepProject ? m_session.attach_sequence(spec.toStdString(), frameRange)
                                  : m_session.open_sequence(spec.toStdString(), frameRange);
  if (!opened.ok()) {
    note("sequence.open", {{"ok", false}, {"keep_project", keepProject}});
    statusLine(QString::fromStdString(opened.error().message));
    return false;
  }
  note("sequence.open", {{"ok", true},
                         {"keep_project", keepProject},
                         {"width", m_session.project().camera.image_width},
                         {"height", m_session.project().camera.image_height},
                         {"frames", m_session.last_frame() - m_session.first_frame() + 1},
                         {"format", m_session.sequence_spec().extension().string()}});
  if (m_session.sequence_spec() != before) {
    m_store.clear();  // another plate: the frames held are not its frames
  }
  if (!keepProject) {
    // A new project starts with the overscan set in Edit > Preferences (Automatic unless one was chosen).
    QSettings saved;
    const int mode = saved.value("defaults/overscanMode", 0).toInt();
    if (mode == 1 || mode == 2) {
      librecam::OverscanSpec spec;
      spec.mode = mode == 1 ? librecam::OverscanMode::kPixels : librecam::OverscanMode::kPercent;
      spec.amount = saved.value(mode == 1 ? "defaults/overscanPixels" : "defaults/overscanPercent", mode == 1 ? 64.0 : 10.0)
                        .toDouble();
      m_session.set_overscan_spec(spec);
    }
  }
  m_valueUndo->clear();  // the boxes show another shot's values now
  m_slider->setRange(m_session.first_frame(), m_session.last_frame());
  m_slider->setEnabled(true);
  m_timeline->setRange(m_session.first_frame(), m_session.last_frame());
  for (QAction* a : {m_trackAction, m_runAction, m_rangeAction}) {
    a->setEnabled(true);
  }
  m_extendAction->setEnabled(false);
  m_solveAction->setEnabled(false);
  applyAutotrackSettings();  // sizes follow the image: a 4K plate is not tracked with HD windows
  if (m_playTimer->isActive()) {
    stopPlay();
  }
  m_in = m_out = -1;  // the range, region and selection belonged to the sequence that was open
  m_timeline->setWorkRange(std::nullopt);
  m_view->setRegionOutline({});
  if (keepProject) {
    // The project came back with its work range and auto-track region: show them.
    if (const auto range = m_session.track_range()) {
      m_in = range->first;
      m_out = range->last;
      m_timeline->setWorkRange(std::make_pair(range->first, range->last));
    }
    std::vector<QPointF> outline;
    for (const librecam::Vec2& p : m_session.autotrack_region()) {
      outline.emplace_back(p.x(), p.y());
    }
    m_view->setRegionOutline(outline);
    showRegions();
  } else {
    m_projectPath.clear();  // a new shot is not the project that was open: Save asks for a name
    m_backedUp = false;
  }
  m_selectedSet.clear();
  m_view->setSelectedSet({});
  // The colour space the files name for themselves; else float image files hold linear light and everything else is
  // sRGB encoded. The load dialog's choice wins when it names a space this build offers.
  std::string input = holds_linear_light(m_session.frame_path(m_session.first_frame()))
                          ? m_display.linear_input_space()
                          : m_display.default_input_space();
  std::string named;
  if (const auto first = m_session.frame(m_session.first_frame()); first.ok()) {
    named = m_display.input_space_for_interop(interop_id_of(first.value()->metadata));
    if (!named.empty()) {
      input = named;
    }
  }
  if (!inputSpace.isEmpty() && m_inputCombo->findText(inputSpace) >= 0) {
    input = inputSpace.toStdString();
  }
  m_inputCombo->setCurrentText(QString::fromStdString(input));
  m_displaySettings.input_space = input;
  if (!named.empty() && input != named) {
    // Kept as chosen (a project's saved choice, or the load dialog's), but said: the files name another space.
    QTimer::singleShot(0, this, [this, input, named] {
      statusLine(tr("The plate is read as %1, but its files say they are %2: change Input on the toolbar if that is "
                    "right").arg(QString::fromStdString(input), QString::fromStdString(named)));
    });
  }
  startPrefetch();  // caching begins at once, on ingest, ahead of the playhead
  m_slider->setValue(m_session.first_frame());
  showFrame(m_session.first_frame());
  refreshPanels();
  QString opened_message = tr("%1 frames, %2 x %3, shown as %4")
                               .arg(m_session.last_frame() - m_session.first_frame() + 1)
                               .arg(m_session.project().camera.image_width)
                               .arg(m_session.project().camera.image_height)
                               .arg(QString::fromStdString(m_display.describe(m_displaySettings)));
  if (!keepProject) {
    // An anamorphic plate is part of the workflow from here: the file's own pixel aspect sets the squeeze; without
    // one, the solve looks for it in the tracks, and a wide plate gets a hint.
    const librecam::Session::SqueezeEntry squeeze = m_session.squeeze();
    m_solvePanel->setSqueeze(squeeze.value, QString::fromStdString(squeeze.source));
    const int width = m_session.project().camera.image_width;
    const int height = m_session.project().camera.image_height;
    if (squeeze.source == "metadata") {
      opened_message += tr("  |  anamorphic: the plate's pixel aspect is %1, so it is treated as a %1x squeeze (Solve panel)")
                            .arg(squeeze.value, 0, 'g', 4);
    } else if (height > 0 && static_cast<double>(width) / height >= 1.9) {
      opened_message += tr("  |  if this plate is anamorphic, set its squeeze in the Solve panel (or the solve will look for it)");
    }
  }
  if (!keepProject && m_session.camera_entry().sensor_width_mm <= 0.0) {
    // A phone or stills camera writes its focal length and the 35 mm equivalent: the sensor size follows.
    const auto clip = librecam::read_clip_camera_metadata(m_session.frame_path(m_session.first_frame()));
    if (clip.ok() && clip.value().has_focal_pair()) {
      opened_message += QStringLiteral("  |  ") + applyClipCamera(clip.value());
    }
  }
  statusLine(opened_message);
  if (!keepProject) {
    markSaved();  // a shot just opened has nothing to save yet
  }
  return true;
}

QString MainWindow::applyClipCamera(const librecam::ClipCameraMetadata& clip) {
  const int width = m_session.project().camera.image_width;
  const int height = m_session.project().camera.image_height;
  const auto fb = clip.filmback(width, height);
  if (!fb) {
    return tr("the clip gives no focal length with its 35 mm equivalent, so no sensor size follows from it");
  }
  m_solvePanel->setSensorMm(fb->width_mm(), fb->height_mm());
  m_solvePanel->setFocalMm(*clip.focal_length_mm, true);  // a starting value the solve may refine
  pushCameraEntry();
  const QString camera = QString::fromStdString(clip.model.value_or(clip.make.value_or(std::string())));
  return tr("%1sensor %2 x %3 mm from the clip's %4 (focal %5 mm, %6 mm equivalent): an estimate, in the Solve panel")
      .arg(camera.isEmpty() ? QString() : camera + QStringLiteral(": "))
      .arg(fb->width_mm(), 0, 'f', 2)
      .arg(fb->height_mm(), 0, 'f', 2)
      .arg(QString::fromStdString(clip.read_from))
      .arg(*clip.focal_length_mm, 0, 'g', 4)
      .arg(*clip.focal_length_35mm_equivalent, 0, 'g', 4);
}

void MainWindow::readClipCamera() {
  if (!m_session.has_sequence()) {
    statusLine(tr("Open the frames first: the sensor size is for the picture they hold"));
    return;
  }
  const QString path = QFileDialog::getOpenFileName(
      this, tr("Read the camera from the original clip or a still from the same camera and lens"),
      QFileInfo(QString::fromStdWString(m_session.sequence_spec().wstring())).absolutePath(),
      tr("Clips and photos (*.mov *.mp4 *.m4v *.jpg *.jpeg *.heic *.dng *.tif *.tiff *.cr2 *.cr3 *.nef *.arw);;All files (*)"));
  if (path.isEmpty()) {
    return;
  }
  const auto clip = librecam::read_clip_camera_metadata(std::filesystem::path(path.toStdWString()));
  if (!clip.ok()) {
    statusLine(QString::fromStdString(clip.error().message));
    return;
  }
  statusLine(applyClipCamera(clip.value()));
}

namespace {

// A QImage over a cached frame's pixels without copying them; the image keeps the frame alive.
// One channel of a shown picture as grey (1 luma, 2 red, 3 green, 4 blue), on the display's values, so a cached frame
// needs no new render; 0 is the picture as it is.
QImage channel_view(const QImage& image, int channel) {
  if (channel <= 0 || channel > 4 || image.isNull()) {
    return image;
  }
  QImage out = image.convertToFormat(QImage::Format_RGBA8888);
  out.detach();
  for (int y = 0; y < out.height(); ++y) {
    uchar* p = out.scanLine(y);
    for (int x = 0; x < out.width(); ++x, p += 4) {
      const int v = channel == 2 ? p[0] : channel == 3 ? p[1] : channel == 4 ? p[2] : (p[0] * 54 + p[1] * 183 + p[2] * 19) >> 8;
      p[0] = p[1] = p[2] = static_cast<uchar>(v);
    }
  }
  return out;
}

QImage image_of(const std::shared_ptr<const DisplayFrame>& frame) {
  auto* keep = new std::shared_ptr<const DisplayFrame>(frame);
  return QImage(
      frame->rgba.data(), frame->width, frame->height, frame->width * 4, QImage::Format_RGBA8888,
      [](void* p) { delete static_cast<std::shared_ptr<const DisplayFrame>*>(p); }, keep);
}

}  // namespace

MainWindow::AltView MainWindow::altView() const {
  AltView alt;
  alt.on = m_altActive;
  alt.gain = m_workflow->imageLevels().gain;
  alt.offset = m_altImage == 4 ? 0.5 : m_altImage == 5 ? 0.0 : -1.0;
  return alt;
}

std::shared_ptr<const DisplayFrame> MainWindow::renderFrame(int frame, const DisplaySettings& settings,
                                                            const AltView& alt) const {
  auto out = std::make_shared<DisplayFrame>();
  if (!alt.on) {
    const auto image = m_session.frame(frame);
    if (!image.ok()) {
      return nullptr;
    }
    out->width = image.value()->width;
    out->height = image.value()->height;
    {
      // Mean brightness of a sample of the frame, kept to look for flicker (see assessShot).
      const std::vector<float>& px = image.value()->rgba;
      double sum = 0.0;
      std::size_t n = 0;
      for (std::size_t i = 0; i + 3 < px.size(); i += 4 * 61) {
        sum += 0.2126 * px[i] + 0.7152 * px[i + 1] + 0.0722 * px[i + 2];
        ++n;
      }
      const std::lock_guard<std::mutex> lock(m_lumaMutex);
      m_lumaOfFrame[frame] = n > 0 ? static_cast<float>(sum / static_cast<double>(n)) : 0.0F;
    }
    return m_display.render(image.value()->rgba.data(), out->width, out->height, settings, out->rgba) ? out : nullptr;
  }
  const auto picture = m_session.tracking_view(frame);
  if (!picture.ok() || picture.value().pixels.empty()) {
    return nullptr;
  }
  const librecam::track::GrayImage& gray = picture.value();
  out->width = gray.width;
  out->height = gray.height;
  const std::size_t count = gray.pixels.size();
  if (alt.offset >= 0.0) {
    // A band-pass or an edge picture is tiny numbers about zero: gained up, and shown as it is.
    out->rgba.resize(4 * count);
    for (std::size_t i = 0; i < count; ++i) {
      const float v = std::clamp(static_cast<float>(alt.offset) + gray.pixels[i] * static_cast<float>(alt.gain), 0.0F, 1.0F);
      const auto byte = static_cast<std::uint8_t>(v * 255.0F + 0.5F);
      out->rgba[4 * i] = out->rgba[4 * i + 1] = out->rgba[4 * i + 2] = byte;
      out->rgba[4 * i + 3] = 255;
    }
    return out;
  }
  // A grey picture of the plate's own values: through the same colour pipeline as the plate.
  std::vector<float> grey(4 * count);
  for (std::size_t i = 0; i < count; ++i) {
    grey[4 * i] = grey[4 * i + 1] = grey[4 * i + 2] = gray.pixels[i];
    grey[4 * i + 3] = 1.0F;
  }
  return m_display.render(grey.data(), out->width, out->height, settings, out->rgba) ? out : nullptr;
}

std::string MainWindow::lookKey(bool undistorted) const {
  if (undistorted) {
    return "undistorted";  // not cached (no renderer); its own look so the plate's frames are not shown for it
  }
  const AltView alt = altView();
  std::ostringstream key;
  key << m_displaySettings.input_space << '|' << m_displaySettings.display << '|' << m_displaySettings.view << '|'
      << m_displaySettings.exposure_stops << '|' << static_cast<int>(m_displaySettings.channel);
  if (alt.on) {
    key << "|alt|" << alt.gain << '|' << alt.offset << '|' << m_session.tracking_image().cache_key();
  }
  return key.str();
}

void MainWindow::clearCacheDialog() {
  if (m_busy) {
    statusLine(tr("Not while a step is running"));
    return;
  }
  constexpr double kGiB = 1024.0 * 1024.0 * 1024.0;
  if (qcUndistortShown()) {
    // The Camera view shows the undistorted plate: that is what is cleared (the plate's frames and the disk cache
    // stay).
    const auto sure = QMessageBox::question(
        this, tr("Clear the undistorted frames"),
        tr("Drop the undistorted frames held in memory (%1 GB)?\n\nThe plate's frames and the disk cache are kept; "
           "undistorted frames are made or read again as they are next needed.")
            .arg(static_cast<double>(m_undistortStore.bytes()) / kGiB, 0, 'f', 1),
        QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
    if (sure != QMessageBox::Yes) {
      return;
    }
    m_undistortPrefetch->stop();
    m_undistortStore.clear();
    m_undistortCache.clear();
    m_undistortLook.clear();
    m_undistortRunning = false;
    updateCacheLabel();
    statusLine(tr("undistorted frames cleared from memory; they are cached again as they are next used"));
    showFrame(m_slider->value());
    return;
  }
  const auto answer = QMessageBox::question(
      this, tr("Clear the frame cache"),
      tr("Drop every cached frame (%1 GB) and the frames the tracker holds?\n\nNothing else is lost; frames "
         "are read again from disk as they are next needed, which is slower until they are cached again.")
          .arg(static_cast<double>(m_store.bytes()) / kGiB, 0, 'f', 1),
      QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
  if (answer != QMessageBox::Yes) {
    return;
  }
  m_prefetch->stop();
  m_store.clear();
  (void)m_session.clear_tracking_cache();  // not busy (checked above), so it is not refused
  m_cachePaused = true;  // refilled from the next thing the user does, not straight away
  updateCacheLabel();
  statusLine(tr("frame cache cleared; frames are cached again as they are next used"));
}

void MainWindow::startPrefetch() {
  if (!m_session.has_sequence()) {
    return;
  }
  m_cachePaused = false;
  const bool undistorted = m_undistortAction->isChecked() && m_session.project().lens.has_value();
  FramePrefetcher::Renderer renderer;
  if (!undistorted) {
    // A snapshot of how frames look now: the reader never sees settings change under it (a change
    // stops it and starts it again).
    const DisplaySettings settings = m_displaySettings;
    const AltView alt = altView();
    renderer = [this, settings, alt](int f) -> std::shared_ptr<const DisplayFrame> {
      return renderFrame(f, settings, alt);
    };
  }
  m_prefetch->configure(m_session.first_frame(), m_session.last_frame(), std::move(renderer),
                        m_slider->value(), lookKey(undistorted));
  updateCacheLabel();
}

void MainWindow::assessShot() {
  // Flicker: how far each frame's mean brightness sits off the line through its neighbours' (the
  // second difference), against the brightness itself. A slow fade is not flicker; a jittering
  // exposure is, and grain, flicker and passing highlights are what robust matching is for.
  std::vector<float> means;
  {
    const std::lock_guard<std::mutex> lock(m_lumaMutex);
    int previous = std::numeric_limits<int>::min();
    for (const auto& [frame, mean] : m_lumaOfFrame) {
      if (previous != std::numeric_limits<int>::min() && frame != previous + 1) {
        break;  // only a run of neighbouring frames can be judged
      }
      means.push_back(mean);
      previous = frame;
    }
  }
  if (means.size() < 12) {
    return;
  }
  std::vector<double> bumps;
  double level = 0.0;
  for (std::size_t i = 1; i + 1 < means.size(); ++i) {
    bumps.push_back(std::abs(static_cast<double>(means[i - 1]) - 2.0 * means[i] + means[i + 1]));
    level += means[i];
  }
  level /= static_cast<double>(bumps.size());
  std::nth_element(bumps.begin(), bumps.begin() + static_cast<std::ptrdiff_t>(bumps.size() / 2), bumps.end());
  const double flicker = level > 1e-6 ? bumps[bumps.size() / 2] / level : 0.0;
  const bool recommended = flicker > 0.01;  // a one percent wobble of the exposure, frame to frame
  m_workflow->setRobustRecommended(recommended);
  if (recommended && !m_robustChosen && !m_robust) {
    m_robust = true;
    m_workflow->setMatching(m_robust, m_blurAware, m_bestPicture);
    applyTrackingOptions();
    statusLine(tr("this plate's brightness flickers (%1 % frame to frame): robust matching switched on, "
                              "under Advanced")
                               .arg(flicker * 100.0, 0, 'f', 1));
  }
}

void MainWindow::applyTrackingOptions() {
  librecam::TrackingOptions o = m_session.tracking_options();
  o.robust = m_robust;
  o.blur_aware = m_blurAware;
  o.best_picture = m_bestPicture;
  m_session.set_tracking_options(o);
}

void MainWindow::updateCacheLabel() {
  if (!m_session.has_sequence()) {
    m_cacheLabel->clear();
    return;
  }
  // Red while frames are being cached (plate, undistorted plate or the disk cache), so it is plain that work is going
  // on in the background; the usual colour once it has stopped.
  const bool caching = (qcUndistortShown() ? m_undistortPrefetch->active() : m_prefetch->active()) || m_diskFillRunning;
  m_cacheLabel->setStyleSheet(caching ? QStringLiteral("color: #e53935;") : QString());
  const std::size_t total = static_cast<std::size_t>(m_session.last_frame() - m_session.first_frame() + 1);
  constexpr double kGiB = 1024.0 * 1024.0 * 1024.0;
  if (qcUndistortShown()) {
    // The Camera view shows the undistorted plate: its own frames in memory.
    m_cacheLabel->setText(tr("undistorted: cached %1 / %2 frames (%3 of %4 GB); plate: %5 frames")
                              .arg(m_undistortStore.held())
                              .arg(total)
                              .arg(static_cast<double>(m_undistortStore.bytes()) / kGiB, 0, 'f', 1)
                              .arg(static_cast<double>(m_undistortStore.budget()) / kGiB, 0, 'f', 0)
                              .arg(m_store.held()));
    m_timeline->setCachedFrames(m_undistortStore.held_frames());
    return;
  }
  QString text = tr("cached %1 / %2 frames (%3 of %4 GB)")
                     .arg(m_store.held())
                     .arg(total)
                     .arg(static_cast<double>(m_store.bytes()) / kGiB, 0, 'f', 1)
                     .arg(static_cast<double>(m_store.budget()) / kGiB, 0, 'f', 0);
  if (!m_store.primary_in_use() && m_store.primary_held() > 0) {
    text += tr(" in this look; %1 plate frames kept").arg(m_store.primary_held());
  }
  m_cacheLabel->setText(text);
  m_timeline->setCachedFrames(m_store.held_frames());
}

// The picture of a frame as the viewer shows it: from the cache when it is there, otherwise made now and
// kept for the next visit. Null with `problem` set when it cannot be shown.
QImage MainWindow::plateImage(int frame, bool undistorted, QString* problem, bool withOverscan) {
  if (!undistorted) {
    if (const auto cached = m_store.get(frame)) {
      return image_of(cached);  // already decoded and colour managed
    }
    if (m_altActive) {
      // What the tracker sees is not in the cache yet: make it now, and keep it for the next visit.
      if (const auto made = renderFrame(frame, m_displaySettings, altView())) {
        m_store.put(frame, m_store.generation(), made, frame);
        return image_of(made);
      }
    }
  }
  // Undistorted for the eye only: from the display cache (it may be lossy). Tracking and the solve read the plate.
  const auto image =
      undistorted ? m_session.undistorted_for_display(frame, withOverscan) : m_session.frame_view(frame, false);
  if (!image.ok()) {
    *problem = QString::fromStdString(image.error().message);
    return {};
  }
  auto made = std::make_shared<DisplayFrame>();
  made->width = image.value()->width;
  made->height = image.value()->height;
  if (!m_display.render(image.value()->rgba.data(), made->width, made->height, m_displaySettings, made->rgba)) {
    *problem = tr("cannot show the plate through %1: pick another input or display")
                   .arg(QString::fromStdString(m_display.describe(m_displaySettings)));
    return {};
  }
  if (!undistorted) {
    m_store.put(frame, m_store.generation(), made, frame);  // the next visit to this frame is free
  }
  return image_of(made);
}

namespace {
// An RGBA8 picture at another size (smooth), as a display frame. Safe off the GUI thread.
std::shared_ptr<const DisplayFrame> sized_frame(const unsigned char* rgba, int width, int height, int stride,
                                                int out_w, int out_h) {
  const QImage source(rgba, width, height, stride, QImage::Format_RGBA8888);
  const QImage sized = (width == out_w && height == out_h)
                           ? source
                           : source.scaled(out_w, out_h, Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
  const QImage rgba8 = sized.convertToFormat(QImage::Format_RGBA8888);
  auto out = std::make_shared<DisplayFrame>();
  out->width = rgba8.width();
  out->height = rgba8.height();
  out->rgba.resize(static_cast<std::size_t>(out->width) * out->height * 4);
  for (int y = 0; y < out->height; ++y) {
    std::memcpy(out->rgba.data() + static_cast<std::size_t>(y) * out->width * 4, rgba8.constScanLine(y),
                static_cast<std::size_t>(out->width) * 4);
  }
  return out;
}
}  // namespace

MainWindow::SceneUndistort MainWindow::sceneUndistort() const {
  SceneUndistort t;
  const librecam::CameraDef& cam = m_session.project().camera;
  t.plateW = static_cast<int>(cam.image_width);
  t.plateH = static_cast<int>(cam.image_height);
  if (t.plateW <= 0 || t.plateH <= 0) {
    return t;
  }
  // The plate and the project's overscan around it (what the undistorted plate written for comp holds).
  t.margins = m_session.undistort_overscan();
  const int fullW = t.plateW + t.margins.left + t.margins.right;
  const int fullH = t.plateH + t.margins.top + t.margins.bottom;
  // Made at what the view can show (twice its size, for zooming in), rounded so a small resize keeps the frames.
  const double dpr = m_scene->devicePixelRatioF();
  const int want = static_cast<int>(std::ceil(2.0 * dpr * std::max(m_scene->width(), m_scene->height()) / 256.0)) * 256;
  const double shrink = std::min(1.0, static_cast<double>(want) / std::max(fullW, fullH));
  t.outW = std::max(1, static_cast<int>(std::lround(fullW * shrink)));
  t.outH = std::max(1, static_cast<int>(std::lround(fullH * shrink)));
  t.key = m_session.undistort_key() + "|" + std::to_string(m_store.generation()) + "|" +
          std::to_string(m_altActive ? m_altImage : -1);
  return t;
}

bool MainWindow::qcUndistortShown() const {
  return m_session.has_sequence() && m_session.project().lens.has_value() && m_qcUndistortAction != nullptr &&
         m_qcUndistortAction->isChecked() && m_scene != nullptr && m_scene->isVisible() &&
         m_scene->view() == SceneView::View::kCamera && !m_undistortAction->isChecked();
}

void MainWindow::syncUndistortPrefetch() {
  if (!m_undistortPrefetch || !m_session.has_sequence()) {
    return;
  }
  const int current = m_slider->value();
  if (!qcUndistortShown()) {
    if (m_undistortRunning) {
      // Not shown: the worker rests; the frames it made stay, ready when the view comes back.
      m_undistortPrefetch->configure(m_session.first_frame(), m_session.last_frame(), {}, current, m_undistortLook);
      m_undistortRunning = false;
      updateCacheLabel();
    }
    return;
  }
  const SceneUndistort t = sceneUndistort();
  if (t.plateW <= 0) {
    return;
  }
  m_undistortCache.prepare(t.key, t.plateW, t.plateH, t.outW, t.outH, m_session.pixel_distortion(), t.margins.left,
                           t.margins.top, t.margins.right, t.margins.bottom);
  const bool disk = m_session.undistort_disk_cache().has_value();
  const std::string look = t.key + "|" + lookKey(false) + "|" + std::to_string(t.outW) + "x" +
                           std::to_string(t.outH) + (disk ? "|disk" : "");
  if (look == m_undistortLook && m_undistortRunning) {
    m_undistortPrefetch->setCurrent(current);
    return;
  }
  if (look != m_undistortLook) {
    // Another lens, overscan, size or look: the frames held are not this picture any more.
    m_undistortPrefetch->stop();
    m_undistortStore.clear();
  }
  // Runs on the worker: the disk cache's frame when it holds it (read only, never written from here), else the
  // plate's display frame (from memory when it is there) warped through the lens map.
  const DisplaySettings settings = m_displaySettings;
  const AltView alt = altView();
  FramePrefetcher::Renderer renderer = [this, t, settings, alt, disk](int f) -> std::shared_ptr<const DisplayFrame> {
    if (disk) {
      if (const auto straight = m_session.undistort_cache_read(f)) {
        std::vector<unsigned char> rgba;
        if (m_display.render(straight->rgba.data(), straight->width, straight->height, settings, rgba)) {
          return sized_frame(rgba.data(), straight->width, straight->height, straight->width * 4, t.outW, t.outH);
        }
      }
    }
    std::shared_ptr<const DisplayFrame> plate = m_store.get(f);
    if (!plate) {
      plate = renderFrame(f, settings, alt);
    }
    if (!plate) {
      return nullptr;
    }
    return m_undistortCache.make(f, plate->rgba.data(), plate->width, plate->height, plate->width * 4, f, false);
  };
  m_undistortPrefetch->configure(m_session.first_frame(), m_session.last_frame(), std::move(renderer), current, look);
  m_undistortLook = look;
  m_undistortRunning = true;
  updateCacheLabel();
}

QImage MainWindow::undistortedForScene(int frame, const QImage& plate) {
  if (plate.isNull()) {
    return {};
  }
  syncUndistortPrefetch();  // the map and the frames' look are this view's
  const SceneUndistort t = sceneUndistort();
  if (t.plateW <= 0) {
    return {};
  }
  if (auto held = m_undistortStore.get(frame)) {
    return image_of(held);
  }
  std::shared_ptr<const DisplayFrame> made;
  // With the disk cache on, the session reads the frame back (or undistorts and writes it the first time).
  if (m_session.undistort_disk_cache()) {
    const bool wasOnDisk = m_session.undistort_cached(frame);
    QString problem;
    const QImage straight = plateImage(frame, true, &problem, true);
    if (!straight.isNull()) {
      if (!wasOnDisk) {
        updateDiskCacheStatus();
      }
      const QImage rgba = straight.convertToFormat(QImage::Format_RGBA8888);
      made = sized_frame(rgba.constBits(), rgba.width(), rgba.height(), static_cast<int>(rgba.bytesPerLine()), t.outW,
                         t.outH);
    }
  }
  if (!made) {
    const QImage rgba =
        plate.format() == QImage::Format_RGBA8888 ? plate : plate.convertToFormat(QImage::Format_RGBA8888);
    made = m_undistortCache.make(frame, rgba.constBits(), rgba.width(), rgba.height(),
                                 static_cast<int>(rgba.bytesPerLine()), frame, false);
  }
  if (!made) {
    return {};
  }
  m_undistortStore.put(frame, m_undistortStore.generation(), made, frame);  // the next visit is from memory
  return image_of(made);
}

void MainWindow::applyDiskCache() {
  if (m_distortionPanel->diskCacheOn()) {
    librecam::Session::UndistortDiskCache cache;
    cache.folder = std::filesystem::path(m_distortionPanel->diskCacheFolder().toStdWString());
    cache.compression = m_distortionPanel->diskCacheCompression().toStdString();
    m_session.set_undistort_disk_cache(cache);
  } else {
    m_session.set_undistort_disk_cache(std::nullopt);
  }
  updateDiskCacheStatus();
}

void MainWindow::updateDiskCacheStatus() {
  if (!m_session.undistort_disk_cache()) {
    m_distortionPanel->setDiskCacheStatus(tr("Off: QC undistorts each frame in memory (kept while there is room)."));
    return;
  }
  // A fill writing for another lens or overscan than the one now is stopped: its frames would be out of date.
  if (m_diskFillRunning && m_diskFillKey != m_session.undistort_key()) {
    stopDiskFill();
  }
  const auto [frames, bytes] = m_session.undistort_disk_usage();
  const auto state = m_session.undistort_disk_state();
  QString text = tr("%1 frames on disk, %2 GB, in %3")
                     .arg(frames)
                     .arg(static_cast<double>(bytes) / (1024.0 * 1024.0 * 1024.0), 0, 'f', 2)
                     .arg(QDir::toNativeSeparators(m_distortionPanel->diskCacheFolder()));
  // Out of date only once the distortion has been adjusted in this project and the frames on disk are this plate's:
  // a first look at a shot, or a folder holding another shot's frames, is not a stale cache of this project.
  if (frames > 0 && !state.current && state.this_plate && m_session.distortion_adjusted()) {
    text = tr("OUT OF DATE: made with an earlier distortion solve. Cache every frame now to replace them (frames are "
              "also replaced one by one as they are shown). ") + text;
    // Asked once for each lens: a new solve that changes the lens asks again.
    const QString key = QString::fromStdString(m_session.undistort_key());
    if (!m_diskFillRunning && key != m_staleCachePrompted) {
      m_staleCachePrompted = key;
      auto* ask = new QMessageBox(QMessageBox::Warning, tr("Undistorted plate cache out of date"),
                                  tr("The undistorted frames on disk were made with an earlier distortion solve, so they "
                                     "no longer match the lens.\n\nRecache every frame now?"),
                                  QMessageBox::Yes | QMessageBox::No, this);
      ask->setAttribute(Qt::WA_DeleteOnClose);
      connect(ask, &QMessageBox::finished, this, [this](int answer) {
        if (answer == QMessageBox::Yes) {
          fillDiskCache();
        }
      });
      ask->open();
    }
  }
  m_distortionPanel->setDiskCacheStatus(text);
}

void MainWindow::fillDiskCache() {
  if (m_diskFillRunning || !m_session.has_sequence()) {
    return;
  }
  if (!m_session.undistort_disk_cache()) {
    statusLine(tr("Choose a folder for the undistorted plate cache on the Distortion page first"));
    m_distortionDock->show();
    m_distortionDock->raise();
    return;
  }
  auto plan = m_session.undistort_cache_plan();
  if (!plan.ok()) {
    statusLine(QString::fromStdString(plan.error().message));
    return;
  }
  if (m_diskFill.joinable()) {
    m_diskFill.join();  // the last fill's thread, finished
  }
  // In the background: nothing waits for it, and the Camera view shows each undistorted frame as it lands.
  m_diskFillCancel = false;
  m_diskFillRunning = true;
  m_diskFillKey = plan.value().key;
  m_diskFillDone = 0;
  m_diskFillTotal = plan.value().last - plan.value().first + 1;
  const int run = ++m_diskFillRun;
  m_diskFillLabel->setText(tr("Caching undistorted frames to disk..."));
  m_diskFillLabel->setVisible(true);
  m_diskFillCancelButton->setVisible(true);
  updateCacheLabel();
  note("diskcache.start", {{"frames", m_diskFillTotal}});
  m_diskFill = std::thread([this, run, plan = std::move(plan.value())] {
    const auto written = m_session.fill_undistort_disk_cache(
        plan,
        [this, run](int frame, int done, int total) {
          QMetaObject::invokeMethod(
              this,
              [this, run, frame, done, total] {
                if (run != m_diskFillRun || !m_diskFillRunning) {
                  return;
                }
                m_diskFillDone = done;
                m_diskFillTotal = total;
                m_diskFillLabel->setText(tr("Caching undistorted frames to disk: %1 / %2 (frame %3)")
                                             .arg(done)
                                             .arg(total)
                                             .arg(frame));
                if (frame == m_slider->value() && qcUndistortShown()) {
                  showFrame(frame);  // live: the frame on screen is the one just cached
                }
              },
              Qt::QueuedConnection);
        },
        &m_diskFillCancel);
    const bool ok = written.ok();
    const QString message = ok ? tr("%1 undistorted frames written to the disk cache").arg(written.value())
                            : librecam::is_cancelled(written.error())
                                ? tr("Undistorted disk cache stopped; the frames written are kept")
                                : QString::fromStdString(written.error().message);
    QMetaObject::invokeMethod(
        this,
        [this, run, message] {
          if (run != m_diskFillRun) {
            return;
          }
          m_diskFillRunning = false;
          m_diskFillLabel->setVisible(false);
          m_diskFillCancelButton->setVisible(false);
          statusLine(message);
          updateDiskCacheStatus();
          updateCacheLabel();
        },
        Qt::QueuedConnection);
  });
}

void MainWindow::stopDiskFill() {
  if (!m_diskFill.joinable()) {
    return;
  }
  m_diskFillCancel = true;
  m_diskFill.join();
  if (m_diskFillRunning) {
    m_diskFillRunning = false;
    ++m_diskFillRun;  // its queued messages are for a fill that is over
    if (m_diskFillLabel != nullptr) {
      m_diskFillLabel->setVisible(false);
      m_diskFillCancelButton->setVisible(false);
    }
  }
}

void MainWindow::clearDiskCache() {
  if (m_busy) {
    return;
  }
  stopDiskFill();
  std::uint64_t bytes = 0;
  const int removed = m_session.clear_undistort_disk_cache(&bytes);
  m_undistortCache.clear();
  statusLine(tr("%1 cached frames removed (%2 GB)").arg(removed).arg(static_cast<double>(bytes) / (1024.0 * 1024.0 * 1024.0), 0, 'f', 2));
  updateDiskCacheStatus();
}

QImage MainWindow::depthOverlaid(const QImage& plate, int frame) {
  if (m_depthAction == nullptr || !m_depthAction->isChecked() || m_session.depth_pass() == nullptr) {
    return plate;
  }
  const auto map = m_session.depth_frame(frame);
  if (!map.ok() || map.value()->valid_count == 0) {
    return plate;  // no depth for this frame: the plate as it is
  }
  const librecam::DepthMap& d = *map.value();
  // The ramp spans the middle of the values (2nd to 98th percentile) so a few far outliers do not flatten it.
  std::vector<float> sorted;
  sorted.reserve(d.valid_count);
  for (std::size_t i = 0; i < d.value.size(); ++i) {
    if (d.valid[i] != 0) {
      sorted.push_back(d.value[i]);
    }
  }
  std::sort(sorted.begin(), sorted.end());
  const float lo = sorted[sorted.size() * 2 / 100];
  const float hi = sorted[std::min(sorted.size() - 1, sorted.size() * 98 / 100)];
  const bool nearIsLarge = m_session.depth_pass()->spec().meaning == librecam::DepthMeaning::kInverse;
  QImage out = plate.convertToFormat(QImage::Format_ARGB32);
  const int w = out.width();
  const int h = out.height();
  const double span = std::max(1e-9, static_cast<double>(hi - lo));
  for (int y = 0; y < h; ++y) {
    auto* row = reinterpret_cast<QRgb*>(out.scanLine(y));
    for (int x = 0; x < w; ++x) {
      float v = 0.0F;
      if (!d.sample((x + 0.5) * m_session.project().camera.image_width / w, (y + 0.5) * m_session.project().camera.image_height / h,
                    m_session.project().camera.image_width, m_session.project().camera.image_height, v)) {
        continue;  // no depth here: the plate shows through
      }
      double t = std::clamp((static_cast<double>(v) - lo) / span, 0.0, 1.0);
      if (nearIsLarge) {
        t = 1.0 - t;
      }
      const QColor c = QColor::fromHsvF(0.72 * t, 0.85, 1.0);  // red (near) to blue (far)
      const QColor p = QColor::fromRgb(row[x]);
      row[x] = qRgb((p.red() + c.red()) / 2, (p.green() + c.green()) / 2, (p.blue() + c.blue()) / 2);
    }
  }
  return out;
}

void MainWindow::depthPassDialog() {
  if (!m_session.has_sequence() || m_busy) {
    statusLine(tr("Open the plate first"));
    return;
  }
  QDialog dialog(this);
  dialog.setWindowTitle(tr("Depth pass beside the plate"));
  auto* form = new QFormLayout(&dialog);
  form->addRow(new QLabel(tr("Bring your own depth images, however you made them. LibreCam only reads them (never writes to\n"
                             "them), shows them as a cue and treats everything from them as an estimate. The licence of\n"
                             "whatever made them is yours to check."),
                          &dialog));
  auto* path = new QLineEdit(&dialog);
  path->setPlaceholderText(tr("a folder, a pattern like depth.####.exr, or one file of the run"));
  auto* browse = new QPushButton(tr("File..."), &dialog);
  auto* folder = new QPushButton(tr("Folder..."), &dialog);
  auto* pathRow = new QHBoxLayout();
  pathRow->addWidget(path, 1);
  pathRow->addWidget(browse);
  pathRow->addWidget(folder);
  form->addRow(tr("Depth images"), pathRow);
  connect(browse, &QPushButton::clicked, &dialog, [&] {
    const QString f = QFileDialog::getOpenFileName(&dialog, tr("One file of the depth pass"));
    if (!f.isEmpty()) {
      path->setText(f);
    }
  });
  connect(folder, &QPushButton::clicked, &dialog, [&] {
    const QString f = QFileDialog::getExistingDirectory(&dialog, tr("Folder of the depth pass"));
    if (!f.isEmpty()) {
      path->setText(f);
    }
  });
  auto* meaning = new QComboBox(&dialog);
  // -1: worked out from how the pass fits the solve (a depth model's output is often inverse and relative).
  meaning->addItem(tr("Automatic: work it out from the solve (any kind, depth models too)"), -1);
  meaning->addItem(tr("Depth along the optical axis (Z)"), static_cast<int>(librecam::DepthMeaning::kZ));
  meaning->addItem(tr("Distance along each pixel's ray"), static_cast<int>(librecam::DepthMeaning::kRayDistance));
  meaning->addItem(tr("Inverse depth or disparity (bigger is nearer)"), static_cast<int>(librecam::DepthMeaning::kInverse));
  meaning->addItem(tr("Relative depth, scale and shift unknown"), static_cast<int>(librecam::DepthMeaning::kRelative));
  meaning->setToolTip(tr("Automatic tries every kind against the solve and keeps the simplest that fits. Depth models "
                         "(relative or inverse depth, often 0 to 1) work: only the points' relative spacing is used, "
                         "each frame's flicker averaged with its neighbours. A pass smaller than the plate, the same "
                         "shape, is upscaled as it is read."));
  form->addRow(tr("The numbers are"), meaning);
  auto* unit = new QComboBox(&dialog);
  unit->addItem(tr("metres"), 1.0);
  unit->addItem(tr("centimetres"), 0.01);
  unit->addItem(tr("millimetres"), 0.001);
  unit->addItem(tr("feet"), 0.3048);
  unit->setToolTip(tr("What one unit of the file is, for depth and ray distance. Scene units that are not metres: pick "
                      "the nearest and fix the scale later from a survey or a known distance."));
  form->addRow(tr("Unit"), unit);
  auto* invalid = new QLineEdit(&dialog);
  invalid->setPlaceholderText(tr("none (zero, NaN and infinity are always empty)"));
  form->addRow(tr("Value meaning \"no depth\""), invalid);
  auto* far = new QLineEdit(&dialog);
  far->setPlaceholderText(tr("none; in the file's unit, for the sky"));
  form->addRow(tr("Nothing beyond"), far);
  auto* offset = new QSpinBox(&dialog);
  offset->setRange(-100000, 100000);
  offset->setToolTip(tr("Plate frame + this = the depth file's frame number."));
  form->addRow(tr("Frame offset"), offset);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  form->addRow(buttons);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  if (const auto existing = m_session.depth_pass_spec()) {  // start from what is set
    path->setText(QString::fromStdString(existing->path));
    meaning->setCurrentIndex(existing->detect ? 0 : std::max(0, meaning->findData(static_cast<int>(existing->meaning))));
    offset->setValue(existing->frame_offset);
    if (existing->invalid_value) {
      invalid->setText(QString::number(*existing->invalid_value));
    }
    if (existing->far_cutoff) {
      far->setText(QString::number(*existing->far_cutoff));
    }
    for (int i = 0; i < unit->count(); ++i) {
      if (std::abs(unit->itemData(i).toDouble() - existing->unit_in_metres) < 1e-9) {
        unit->setCurrentIndex(i);
      }
    }
  }
  if (dialog.exec() != QDialog::Accepted) {
    return;
  }
  librecam::DepthPassSpec spec;
  spec.path = path->text().trimmed().toStdString();
  if (meaning->currentData().toInt() < 0) {
    spec.detect = true;  // spec.meaning stays Z: only the starting guess
  } else {
    spec.meaning = static_cast<librecam::DepthMeaning>(meaning->currentData().toInt());
  }
  spec.unit_in_metres = unit->currentData().toDouble();
  spec.frame_offset = offset->value();
  bool ok = false;
  if (const double v = invalid->text().toDouble(&ok); ok) {
    spec.invalid_value = v;
  }
  if (const double v = far->text().toDouble(&ok); ok) {
    spec.far_cutoff = v;
  }
  const auto done = m_session.set_depth_pass(spec);
  if (!done.ok()) {
    statusLine(QString::fromStdString(done.error().message));
    return;
  }
  const auto* pass = m_session.depth_pass();
  const bool covers = pass->has_frame(m_session.first_frame()) && pass->has_frame(m_session.last_frame());
  statusLine(covers ? tr("depth pass loaded; View > Depth pass on the plate shows it")
                    : tr("depth pass loaded, but it does not cover every plate frame (%1 to %2 of the plate): check the "
                         "frame offset")
                          .arg(pass->first_plate_frame())
                          .arg(pass->last_plate_frame()));
  m_removeDepthAction->setEnabled(true);
  m_depthAction->setChecked(true);
  showFrame(m_slider->value());
}

void MainWindow::scaleSourcesDialog() {
  if (!m_session.has_sequence() || m_busy) {
    statusLine(tr("Open the plate first"));
    return;
  }
  const double plateW = m_session.project().camera.image_width;
  const double plateH = m_session.project().camera.image_height;
  QDialog dialog(this);
  dialog.setWindowTitle(tr("Where the scale could come from"));
  auto* form = new QFormLayout(&dialog);
  form->addRow(new QLabel(tr("The solve's size is arbitrary until something fixes it. This lists what could, side by side.\n"
                             "A measured distance (Point > marked distances, or survey points) is the strongest. If you know\n"
                             "how far the plane of focus was from the camera, give it here with the part of the plate that\n"
                             "is sharp on the current frame. Nothing is rescaled by this; it is a report."),
                          &dialog));
  const auto saved = m_session.focal_plane();
  auto* distance = new QDoubleSpinBox(&dialog);
  distance->setRange(0.0, 100000.0);
  distance->setDecimals(3);
  distance->setSuffix(tr(" m"));
  distance->setSpecialValueText(tr("not given"));
  distance->setValue(saved ? saved->focus_distance_m : 0.0);
  form->addRow(tr("Focus distance (camera to the sharp plane, along the lens axis)"), distance);
  auto* tolerance = new QDoubleSpinBox(&dialog);
  tolerance->setRange(0.5, 100.0);
  tolerance->setDecimals(1);
  tolerance->setSuffix(tr(" %"));
  tolerance->setValue(saved ? saved->tolerance * 100.0 : 5.0);
  form->addRow(tr("How sure (depth of field, how well the number is known)"), tolerance);
  const auto percentBox = [&](double value) {
    auto* b = new QDoubleSpinBox(&dialog);
    b->setRange(0.0, 100.0);
    b->setDecimals(0);
    b->setSuffix(tr(" %"));
    b->setValue(value);
    return b;
  };
  auto* left = percentBox(saved ? saved->x0 / plateW * 100.0 : 30.0);
  auto* top = percentBox(saved ? saved->y0 / plateH * 100.0 : 30.0);
  auto* right = percentBox(saved ? saved->x1 / plateW * 100.0 : 70.0);
  auto* bottom = percentBox(saved ? saved->y1 / plateH * 100.0 : 70.0);
  auto* region = new QHBoxLayout();
  for (const auto& [label, box] : std::initializer_list<std::pair<QString, QDoubleSpinBox*>>{
           {tr("left"), left}, {tr("top"), top}, {tr("right"), right}, {tr("bottom"), bottom}}) {
    region->addWidget(new QLabel(label, &dialog));
    region->addWidget(box);
  }
  form->addRow(tr("Sharp region on this frame, % of the plate"), region);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  buttons->button(QDialogButtonBox::Ok)->setText(tr("Show the report"));
  form->addRow(buttons);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  if (dialog.exec() != QDialog::Accepted) {
    return;
  }
  if (distance->value() > 0.0) {
    librecam::FocalPlaneInput in;
    in.frame = m_slider->value();
    in.x0 = left->value() / 100.0 * plateW;
    in.y0 = top->value() / 100.0 * plateH;
    in.x1 = right->value() / 100.0 * plateW;
    in.y1 = bottom->value() / 100.0 * plateH;
    in.focus_distance_m = distance->value();
    in.tolerance = tolerance->value() / 100.0;
    m_session.set_focal_plane(in);
  } else {
    m_session.clear_focal_plane();
  }
  const librecam::ScaleReport report = m_session.scale_report();
  QString text = tr("Estimate only: the world was not rescaled.\n");
  QString details;
  for (const auto& s : report.sources) {
    details += QString::fromLatin1(librecam::scale_source_name(s.kind)) + ": ";
    if (s.available) {
      details += tr("%1 m per unit, about %2 % uncertain, %3. %4\n")
                     .arg(s.metres_per_unit, 0, 'g', 4)
                     .arg(s.relative_uncertainty * 100.0, 0, 'f', 1)
                     .arg(s.measured ? tr("measured") : tr("estimated"))
                     .arg(QString::fromStdString(s.basis));
    } else {
      details += tr("not available: %1\n").arg(QString::fromStdString(s.unavailable_reason));
    }
  }
  if (report.best >= 0) {
    const auto& b = report.sources[static_cast<std::size_t>(report.best)];
    text += tr("\nUsed by default: %1 (%2 m per unit, %3).")
                .arg(QString::fromLatin1(librecam::scale_source_name(b.kind)))
                .arg(b.metres_per_unit, 0, 'g', 4)
                .arg(b.measured ? tr("measured") : tr("estimated"));
  }
  for (const auto& f : report.findings) {
    text += "\n- " + QString::fromStdString(f);
  }
  std::fprintf(stderr, "scale sources (estimated):\n%s\n", details.toLocal8Bit().constData());
  statusLine(tr("scale sources listed"));
  QMessageBox box(QMessageBox::Information, tr("Where the scale could come from"), text, QMessageBox::Ok, this);
  box.setDetailedText(details);
  box.exec();
}

void MainWindow::roughSceneFromDepth() {
  if (m_busy) {
    return;
  }
  const auto aligned = m_session.align_depth_pass();
  if (!aligned.ok()) {
    statusLine(QString::fromStdString(aligned.error().message));
    QMessageBox::information(this, tr("Rough scene from the depth pass"),
                             tr("%1\n\nLoad a depth pass and solve first.").arg(QString::fromStdString(aligned.error().message)));
    return;
  }
  const QString folder = QFileDialog::getExistingDirectory(this, tr("Folder for the rough scene (a new file is made in it)"));
  if (folder.isEmpty()) {
    return;
  }
  const librecam::Project& project = m_session.project();
  QGuiApplication::setOverrideCursor(Qt::WaitCursor);
  const auto built = m_session.build_depth_scene();  // through the lens; also shown in the 3D view
  QGuiApplication::restoreOverrideCursor();
  if (!built.ok()) {
    statusLine(QString::fromStdString(built.error().message));
    QMessageBox::warning(this, tr("Rough scene from the depth pass"), QString::fromStdString(built.error().message));
    return;
  }
  const librecam::FusedCloud& cloud = built.value().cloud;
  const librecam::GroundEstimate& ground = built.value().ground;
  const librecam::ScaleReport scales = m_session.scale_report();
  double metresPerUnit = 0.0;
  QString scaleLine = tr("Size: in solve units (no scale source is available).");
  if (scales.best >= 0) {
    const auto& best = scales.sources[static_cast<std::size_t>(scales.best)];
    const auto ask = QMessageBox::question(
        this, tr("Rough scene from the depth pass"),
        tr("Write the scene in metres, using the %1 (%2 m per solve unit, about %3 % uncertain, %4)?\n\n"
           "Yes writes metres. No keeps the solve's own units.")
            .arg(QString::fromLatin1(librecam::scale_source_name(best.kind)))
            .arg(best.metres_per_unit, 0, 'g', 4)
            .arg(best.relative_uncertainty * 100.0, 0, 'f', 0)
            .arg(best.measured ? tr("measured") : tr("estimated")),
        QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
    if (ask == QMessageBox::Yes) {
      metresPerUnit = best.metres_per_unit;
      scaleLine = tr("Size: metres, from the %1 (%2).")
                      .arg(QString::fromLatin1(librecam::scale_source_name(best.kind)),
                           best.measured ? tr("measured") : tr("estimated"));
    } else {
      scaleLine = tr("Size: the solve's own units.");
    }
  }
  const auto written = librecam::write_exported(folder.toStdString(), {librecam::fused_cloud_ply(cloud, metresPerUnit, "depth_scene.ply")});
  if (!written.ok()) {
    statusLine(QString::fromStdString(written.error().message));
    QMessageBox::warning(this, tr("Rough scene from the depth pass"), QString::fromStdString(written.error().message));
    return;
  }
  QString text = tr("Estimate only: a rough set, not a measurement. Written to %1/depth_scene.ply.\n\n"
                    "%2 points from %3 frames (%4 frames skipped), voxel %5 solve units.\n"
                    "%6 voxels were dropped for being seen in too few frames; %7 depth-edge pixels were left out.\n%8")
                      .arg(folder)
                      .arg(cloud.points.size())
                      .arg(cloud.frames_used)
                      .arg(cloud.frames_skipped)
                      .arg(cloud.voxel, 0, 'g', 3)
                      .arg(cloud.voxels_dropped)
                      .arg(cloud.edge_pixels_skipped)
                      .arg(scaleLine);
  if (ground.found) {
    text += tr("\n\nGround guess: %1 % of the points lie on one flat surface, tilted %2 degrees from the way the cameras are held. %3")
                .arg(ground.inlier_fraction * 100.0, 0, 'f', 0)
                .arg(ground.tilt_from_camera_up_degrees, 0, 'f', 1)
                .arg(QString::fromStdString(ground.note));
  } else {
    text += tr("\n\nNo ground found: %1").arg(QString::fromStdString(ground.note));
  }
  statusLine(tr("rough scene written: %1 points").arg(cloud.points.size()));
  QMessageBox::information(this, tr("Rough scene from the depth pass"), text);
}

void MainWindow::depthAlignReport() {
  const auto result = m_session.align_depth_pass();
  if (!result.ok()) {
    statusLine(QString::fromStdString(result.error().message));
    QMessageBox::information(this, tr("Depth pass against the solve"), QString::fromStdString(result.error().message));
    return;
  }
  const librecam::DepthAlignment& a = result.value();
  QString summary = tr("Estimate only: nothing in the solve was changed.\n\n%1 of %2 frames fit the solve.")
                        .arg(a.frames_ok)
                        .arg(a.frames.size());
  if (a.frames_ok > 0) {
    summary += tr("\nTypical scale (pass value per solve unit): %1\nWander over the shot: about %2 %")
                   .arg(a.median_scale, 0, 'g', 4)
                   .arg(a.scale_spread * 100.0, 0, 'f', 1);
  }
  if (a.likely_meaning) {
    summary += tr("\nLikely meaning: %1").arg(QString::fromLatin1(librecam::depth_meaning_name(*a.likely_meaning)));
  }
  if (a.findings.empty()) {
    summary += tr("\n\nNothing stands out.");
  } else {
    summary += tr("\n");
    for (const auto& f : a.findings) {
      summary += "\n- " + QString::fromStdString(f);
    }
  }
  QString perFrame;
  for (const auto& f : a.frames) {
    perFrame += tr("frame %1: ").arg(f.frame);
    if (f.fit.ok) {
      perFrame += tr("scale %1, mismatch %2 %, %3 of %4 points%5\n")
                      .arg(f.fit.scale, 0, 'g', 4)
                      .arg(f.fit.relative_residual * 100.0, 0, 'f', 1)
                      .arg(f.fit.inliers)
                      .arg(f.fit.samples)
                      .arg(f.scale_jump ? tr(" (scale jumps here)") : QString());
    } else {
      perFrame += QString::fromStdString(f.fit.note) + "\n";
    }
  }
  if (const auto cues = m_session.depth_track_cues(a); cues.ok()) {
    const librecam::DepthTrackCues& c = cues.value();
    summary += tr("\n\nTracks (%1 judged): %2 disagree with the pass, %3 look like they move against the scene. "
                  "These are cues only; no track was changed or disabled.")
                   .arg(c.tracks.size())
                   .arg(c.disagreeing)
                   .arg(c.moving_like);
    perFrame += tr("\nTracks flagged by the pass (mismatch over %1 %):\n").arg(c.threshold * 100.0, 0, 'f', 0);
    for (const auto& t : c.tracks) {
      if (t.disagrees || t.moving_like) {
        perFrame += tr("track %1: %2\n").arg(t.track_id).arg(QString::fromStdString(t.note));
      }
    }
  }
  std::fprintf(stderr, "depth pass alignment (estimated):\n%s\n", perFrame.toLocal8Bit().constData());
  statusLine(tr("depth pass checked against the solve: %1 of %2 frames fit").arg(a.frames_ok).arg(a.frames.size()));
  QMessageBox box(QMessageBox::Information, tr("Depth pass against the solve"), summary, QMessageBox::Ok, this);
  box.setDetailedText(perFrame);
  box.exec();
}

void MainWindow::showFrame(int frame) {
  if (!m_session.has_sequence()) {
    return;
  }
  const bool undistorted = m_undistortAction->isChecked() && m_session.project().lens.has_value();
  QString problem;
  const QImage shown = plateImage(frame, undistorted, &problem);
  if (shown.isNull()) {
    statusLine(problem);
    return;
  }
  m_view->setImage(depthOverlaid(channel_view(shown, m_channelCombo->currentIndex()), frame));
  m_view->roto().setShapes(m_session.roto_masks(), frame);  // the masks as they are on this frame
  refreshMocap(frame);  // the aligned mocap skeleton, when there is one
  {
    // The 3D view's Camera view can show this frame behind the points, through the solved camera. It draws a
    // pinhole camera, so the plate behind it is the undistorted one: on the distorted plate the ground and proxies
    // would slide against the picture wherever the lens bends it.
    const librecam::CameraDef& cam = m_session.project().camera;
    syncUndistortPrefetch();  // follows the playhead when shown, rests when not
    QImage behind = shown;
    bool behindUndistorted = undistorted;
    const bool lens = m_session.project().lens.has_value();
    if (!undistorted && lens && m_scene->isVisible() && m_scene->view() == SceneView::View::kCamera &&
        m_qcUndistortAction != nullptr && m_qcUndistortAction->isChecked()) {
      const QImage straight = undistortedForScene(frame, shown);
      if (!straight.isNull()) {
        behind = straight;
        behindUndistorted = true;
      }
    }
    // On the plate as shot, the overlay is drawn through the lens so it sits on it; on an undistorted plate it is a
    // pinhole camera.
    if (lens && !behindUndistorted) {
      const double s = cam.image_width > 0 ? static_cast<double>(behind.width()) / cam.image_width : 1.0;
      m_scene->setPlateDistortion([d = m_session.pixel_distortion(), s](double x, double y, double& dx, double& dy) {
        double px = 0.0;
        double py = 0.0;
        if (!d || !d((x + 0.5) / s - 0.5, (y + 0.5) / s - 0.5, px, py)) {
          return false;
        }
        dx = (px + 0.5) * s - 0.5;
        dy = (py + 0.5) * s - 0.5;
        return true;
      });
    } else {
      m_scene->setPlateDistortion({});
    }
    // The QC undistorted plate carries the project's overscan around the plate's frame; the 2D view's does not.
    const librecam::Overscan o = behindUndistorted && !undistorted ? m_session.undistort_overscan()
                                                                   : librecam::Overscan{};
    const double fullW = static_cast<double>(cam.image_width) + o.left + o.right;
    const double scale = fullW > 0.0 ? behind.width() / fullW : 1.0;
    // The lens centre in the shown image's pixel-index units (pixel i centred on i), whatever its size.
    m_scenePlateMap = {.valid = true, .undistorted = behindUndistorted, .left = static_cast<double>(o.left),
                       .top = static_cast<double>(o.top), .scale = scale};
    m_scene->setBackground(channel_view(behind, m_channelCombo->currentIndex()), cam.fx * scale,
                           (cam.cx + o.left + 0.5) * scale - 0.5,
                           (cam.cy + o.top + 0.5) * scale - 0.5, cam.fy * scale);
    m_scene->setCameraFrame(o.none() ? QRectF()
                                     : QRectF(o.left * scale, o.top * scale, cam.image_width * scale,
                                              cam.image_height * scale));
    if (o.none()) {
      if (!m_outlineKey.empty()) {
        m_scene->setPlateOutline({});
        m_outlineKey.clear();
      }
    } else {
      // The plate's edge taken out of the lens: where its real pixels end in the undistorted picture.
      const std::string outlineKey = m_session.undistort_key() + "|" + std::to_string(scale);
      if (outlineKey != m_outlineKey) {
        m_outlineKey = outlineKey;
        const double w = cam.image_width;
        const double h = cam.image_height;
        constexpr int kSteps = 48;
        QPolygonF outline;
        const auto add = [&](double x, double y) {
          const librecam::Vec2 u = m_session.undistort_point(librecam::Vec2(x, y));
          outline << QPointF((u.x() + 0.5 + o.left) * scale, (u.y() + 0.5 + o.top) * scale);
        };
        for (int i = 0; i < kSteps; ++i) add(-0.5 + w * i / kSteps, -0.5);
        for (int i = 0; i < kSteps; ++i) add(w - 0.5, -0.5 + h * i / kSteps);
        for (int i = 0; i < kSteps; ++i) add(w - 0.5 - w * i / kSteps, h - 0.5);
        for (int i = 0; i < kSteps; ++i) add(-0.5, h - 0.5 - h * i / kSteps);
        m_scene->setPlateOutline(outline);
      }
    }
    updateScenePaths(frame);
  }
  m_view->setFrameLabel(frame);
  refreshRegions();
  if (m_prefetch) {
    if (m_cachePaused) {
      startPrefetch();  // the first thing done after Clear cache starts caching again
    } else {
      m_prefetch->setCurrent(frame);
    }
  }
  m_view->setMarkers(m_session.markers_at(frame, undistorted));
  pushGroups();
  pushUntrackable();
  if (m_namesAction != nullptr && m_namesAction->isChecked()) {
    std::map<int, QString> names;
    for (const librecam::Tracker& t : m_session.project().trackers) {
      names[t.id] = QString::fromStdString(t.name);
    }
    m_view->setNames(std::move(names), true);
  } else {
    m_view->setNames({}, false);
  }
  std::vector<std::pair<QPointF, QPointF>> proxyLines;
  if (m_proxiesAction != nullptr && m_proxiesAction->isChecked()) {
    for (const auto& [a, b] : m_session.proxy_lines_at(frame, undistorted)) {
      proxyLines.emplace_back(QPointF(a.x(), a.y()), QPointF(b.x(), b.y()));
    }
  }
  m_view->setProxyLines(std::move(proxyLines));
  std::vector<std::pair<QPointF, QPointF>> ellipses;
  if (m_uncertaintyAction != nullptr && m_uncertaintyAction->isChecked()) {
    for (const auto& [a, b] : m_session.uncertainty_lines_at(frame, undistorted, 2.0)) {
      ellipses.emplace_back(QPointF(a.x(), a.y()), QPointF(b.x(), b.y()));
    }
  }
  m_view->setOverlayLayer(QStringLiteral("uncertainty"), std::move(ellipses), QColor(90, 160, 255, 200), 1.0);
  showCandidates(frame);
  m_view->setEditable(!m_busy && !undistorted && trackingAllowed());
  m_scene->setCurrentFrame(frame);
  m_timeline->setCurrent(frame);
  updatePaths(frame);
  updateQualityStrip();
  m_frameLabel->setText(tr("Frame %1 / %2").arg(frame).arg(m_session.last_frame()));
  static const char* const kImageNames[8] = {"Luma", "Red", "Green", "Blue", "Band-pass", "Edges", "Y", "Desaturated"};
  m_view->setBadges(m_altActive && m_altImage >= 0 && m_altImage <= 7
                        ? tr("Tracking image: %1").arg(tr(kImageNames[m_altImage]))
                        : m_channelCombo->currentText(),
                    tr("%1 x %2").arg(m_session.project().camera.image_width).arg(m_session.project().camera.image_height));
}

bool MainWindow::confirmDelete(int count) {
  if (m_session.project().poses.empty() && count < 3) {
    return true;  // a couple of points, nothing solved: Ctrl+Z is enough
  }
  if (m_session.project().poses.empty()) {
    const auto answer = QMessageBox::question(
        this, tr("Delete points"), tr("Delete %1 points?\n\nCtrl+Z brings them back.").arg(count),
        QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
    return answer == QMessageBox::Yes;
  }
  const auto answer = QMessageBox::question(
      this, tr("Delete tracks"),
      tr("Delete %1 track(s)?\n\nThe camera was solved with them. Deleting makes the solve out of date; Ctrl+Z "
         "brings them back, without their 3D points until the next solve (switch them off instead to keep "
         "them, out of the next solve).")
          .arg(count),
      QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
  return answer == QMessageBox::Yes;
}

void MainWindow::deleteTracker(int id) {
  if (m_busy || id < 0 || !confirmDelete(1)) {
    return;
  }
  const auto removed = m_session.remove_tracker(id);
  statusLine(removed.ok() ? tr("tracker deleted; solve again to use the rest")
                                      : QString::fromStdString(removed.error().message));
  showFrame(m_slider->value());
  refreshPanels();
}

void MainWindow::refreshRegions() {
  const int id = m_tracks->selectedId();
  const librecam::Tracker* t = id >= 0 ? m_session.tracker(id) : nullptr;
  syncModeActions();
  m_view->setBoxesVisible(m_boxMode != 2);
  {
    std::vector<PlateView::OtherBox> others;
    if (m_boxMode == 1 && m_session.has_sequence()) {
      const int at = m_slider->value();
      for (const librecam::Tracker& other : m_session.project().trackers) {
        if (other.id == id) {
          continue;
        }
        const auto sample = other.sample(at);
        if (!sample.has_value() || !other.usable(at)) {
          continue;
        }
        const librecam::TrackerRegion p = other.pattern_at(at);
        const librecam::TrackerRegion s = other.search_at(at);
        others.push_back({QPointF(sample->position.x(), sample->position.y()), p.half_width, p.half_height, s.half_width,
                          s.half_height, QPointF(p.offset_x, p.offset_y), QPointF(s.offset_x, s.offset_y)});
      }
    }
    m_view->setOtherBoxes(std::move(others));
  }
  if (t == nullptr) {
    m_view->clearRegions();
    return;
  }
  const int frame = m_slider->value();
  const librecam::TrackerRegion pattern = t->pattern_at(frame);
  const librecam::TrackerRegion search = t->search_at(frame);
  m_view->setSelectedRegions(id, pattern.half_width, pattern.half_height, search.half_width, search.half_height,
                             pattern.offset_x, pattern.offset_y, search.offset_x, search.offset_y);
}

void MainWindow::syncModeActions() {
  const int id = m_tracks->selectedId();
  const librecam::Tracker* t = id >= 0 ? m_session.tracker(id) : nullptr;
  const librecam::TrackerMode modes[3] = {librecam::TrackerMode::kPattern, librecam::TrackerMode::kMarker,
                                          librecam::TrackerMode::kCorner};
  int type = -1;
  for (int i = 0; i < 3; ++i) {
    const QSignalBlocker block(m_modeActions[i]);
    m_modeActions[i]->setChecked(t != nullptr && t->mode == modes[i]);
    if (t != nullptr && t->mode == modes[i]) {
      type = i;
    }
  }
  if (m_workflow != nullptr) {
    m_workflow->setTrackerType(type);
  }
}

void MainWindow::applyAutotrackSettings() {
  if (!m_session.has_sequence()) {
    return;
  }
  const librecam::CameraDef& camera = m_session.project().camera;
  const int scale = m_settings.image_scale;  // the detection size menu keeps its choice
  m_settings = librecam::track::autotrack_settings_for(camera.image_width, camera.image_height, m_target);
  m_settings.image_scale = scale;
  m_settings.sensitivity = m_sensitivity;
  if (m_spacing > 0.0) {
    m_settings.min_distance_px = m_spacing;
  }
  if (m_topUpUnder > 0) {
    m_settings.min_active = std::min(m_topUpUnder, m_settings.max_active);
  }
  m_settings.min_track_length = std::max(2, m_minTrackLength);
  m_settings.search_interval = std::max(1, m_searchInterval);
}

void MainWindow::updateAutotrackPreview() {
  if (!m_workflow->previewEnabled() || !m_session.has_sequence()) {
    m_view->setPreviewPoints({});
    m_workflow->setPreviewText(QString());
    return;
  }
  if (m_busy) {
    return;  // the job owns the frames while it runs; the preview comes back when it ends
  }
  const int frame = m_slider->value();
  QApplication::setOverrideCursor(Qt::WaitCursor);
  const auto found = m_session.preview_features(frame, m_settings);
  QApplication::restoreOverrideCursor();
  if (!found.ok()) {
    m_view->setPreviewPoints({});
    m_workflow->setPreviewText(QString::fromStdString(found.error().message));
    return;
  }
  std::vector<QPointF> points;
  points.reserve(found.value().size());
  for (const librecam::Vec2& p : found.value()) {
    points.emplace_back(p.x(), p.y());
  }
  m_view->setPreviewPoints(std::move(points));
  m_workflow->setPreviewText(tr("%1 features would start on frame %2 (target %3, at least %4 px apart)")
                                 .arg(found.value().size())
                                 .arg(frame)
                                 .arg(m_target)
                                 .arg(m_settings.min_distance_px, 0, 'f', 0));
}

void MainWindow::autotrackDialog() {
  // The auto-track settings live under Advanced in the left column now, rolled up with the rest.
  m_leftDock->show();
  m_workflow->showAdvanced();
  if (m_session.has_sequence()) {
    updateAutotrackPreview();
  }
}

void MainWindow::showPlaying(int direction) {
  m_playAction->setChecked(direction > 0);
  if (m_playBackAction != nullptr) {
    m_playBackAction->setChecked(direction < 0);
  }
}

void MainWindow::stopPlay() {
  m_playTimer->stop();
  m_playStarted = 0;
  showPlaying(0);
}

void MainWindow::togglePlay(int direction) {
  if (!m_session.has_sequence()) {
    showPlaying(0);
    return;
  }
  if (m_playTimer->isActive()) {
    if (m_playStarted == direction) {
      stopPlay();  // the same button again pauses
      return;
    }
    m_playDirection = direction;  // the other button turns round without stopping
    m_playStarted = direction;
    showPlaying(direction);
    return;
  }
  m_playWait = 0;
  m_playDirection = direction;
  m_playStarted = direction;
  m_playTimer->start();
  showPlaying(direction);
}

void MainWindow::playTick() {
  if (!m_session.has_sequence()) {
    stopPlay();
    return;
  }
  const int lo = m_in >= 0 ? m_in : m_session.first_frame();
  const int hi = m_out >= 0 ? m_out : m_session.last_frame();
  const int now = m_slider->value();
  const int mode = m_playMode != nullptr ? m_playMode->currentIndex() : 0;  // 0 loop, 1 once, 2 ping-pong
  int next = now + m_playDirection;
  if (next > hi || next < lo) {
    if (mode == 1) {
      stopPlay();  // once: stop at the end
      return;
    }
    if (mode == 2 && hi > lo) {
      m_playDirection = -m_playDirection;  // ping-pong: turn round at the end
      next = std::clamp(now + m_playDirection, lo, hi);
    } else {
      next = m_playDirection > 0 ? lo : hi;  // loop over the work range
    }
  }
  const bool undistorted = m_undistortAction->isChecked() && m_session.project().lens.has_value();
  // The cache is filling ahead of the playhead; give it a moment to deliver the next frame rather
  // than stalling the picture on a slow synchronous decode, but not forever.
  if (!undistorted && !m_store.has(next) && m_playWait < 48) {
    ++m_playWait;
    return;
  }
  if (qcUndistortShown() && !m_undistortStore.has(next) && m_playWait < 48) {
    m_undistortPrefetch->setCurrent(next);
    ++m_playWait;
    return;
  }
  m_playWait = 0;
  m_slider->setValue(next);
}

void MainWindow::syncRangeSpins() {
  if (m_inSpin == nullptr || !m_session.has_sequence()) {
    return;
  }
  // The range boxes show the range, without answering to being set.
  const QSignalBlocker a(m_inSpin);
  const QSignalBlocker b(m_outSpin);
  m_inSpin->setRange(m_session.first_frame() - 1, m_session.last_frame());
  m_outSpin->setRange(m_session.first_frame() - 1, m_session.last_frame());
  m_inSpin->setValue(m_in >= 0 ? m_in : m_inSpin->minimum());
  m_outSpin->setValue(m_out >= 0 ? m_out : m_outSpin->minimum());
}

void MainWindow::applyWorkRange() {
  if (!m_session.has_sequence()) {
    return;
  }
  syncRangeSpins();
  if (m_in < 0 && m_out < 0) {
    m_session.set_track_range(std::nullopt);
    m_timeline->setWorkRange(std::nullopt);
    statusLine(tr("work range cleared: tracking covers the whole sequence"));
    return;
  }
  const int lo = m_in >= 0 ? m_in : m_session.first_frame();
  const int hi = m_out >= 0 ? m_out : m_session.last_frame();
  if (hi < lo) {
    statusLine(tr("out is before in: move one of them"));
    return;
  }
  m_session.set_track_range(librecam::FrameRange{lo, hi});
  m_timeline->setWorkRange(std::make_pair(lo, hi));
  statusLine(tr("work range %1 to %2: Track (T) works only on these frames").arg(lo).arg(hi));
}

void MainWindow::applyTrackingImage() {
  if (!m_session.has_sequence()) {
    statusLine(tr("Open a sequence first"));
    return;
  }
  // Sizes that are right for HD scale with the width, as the auto-track sizes do.
  const double scale = std::max(1.0, m_session.project().camera.image_width / 1920.0);
  librecam::ProxySpec spec;
  QString name = tr("the normal picture (luma)");
  if (m_altActive) {
    const WorkflowPanel::ImageLevels levels = m_workflow->imageLevels();
    spec.black = levels.black;
    spec.white = levels.white == levels.black ? levels.black + 1e-6 : levels.white;
    spec.gamma = levels.gamma;
    spec.contrast = levels.contrast;
    switch (m_altImage) {
      case 1:
        spec.mix = librecam::MixKind::kRed;
        name = tr("the red channel");
        break;
      case 2:
        spec.mix = librecam::MixKind::kGreen;
        name = tr("the green channel");
        break;
      case 3:
        spec.mix = librecam::MixKind::kBlue;
        name = tr("the blue channel");
        break;
      case 4:
        spec.filter = librecam::FilterKind::kBandPass;
        spec.low_sigma_px = levels.soften * scale;
        spec.high_sigma_px = std::max(levels.blur, levels.soften + 0.25) * scale;
        name = tr("a band-pass");
        break;
      case 5:
        spec.filter = librecam::FilterKind::kEdge;
        spec.low_sigma_px = std::max(0.25, levels.blur * 0.375) * scale;
        name = tr("edges");
        break;
      case 6: {
        // Luminance in linear light: the plate is brought to scene-linear first, then weighted.
        const std::string input = m_inputCombo->currentText().toStdString();
        const std::string linear = m_display.linear_input_space();
        if (!input.empty() && !linear.empty() && input != linear) {
          spec.input_space = input;
          spec.working_space = linear;
        }
        name = tr("Y (linear-light luminance)");
        break;
      }
      case 7:
        spec.mix = librecam::MixKind::kHslLightness;
        name = tr("the desaturated picture");
        break;
      default:
        break;
    }
  }
  // The background reader must not be inside the old picture while the session switches to the new one.
  m_prefetch->stop();
  const auto done = m_session.set_tracking_image(spec);
  if (!done.ok()) {
    statusLine(QString::fromStdString(done.error().message));
    startPrefetch();
    return;
  }
  statusLine(m_altActive ? tr("tracking on %1, and the plate shows what the tracker sees (F flips back): "
                                          "Shift+T follows the selected points with it, T auto-tracks")
                                           .arg(name)
                                     : tr("tracking on the normal picture"));
  startPrefetch();
  showFrame(m_slider->value());  // the plate shows the tracking image while it is switched on
  if (m_workflow->previewEnabled()) {
    m_previewTimer->start();  // the preview shows what the tracker would pick on this picture
  }
}

void MainWindow::showRegions() {
  std::vector<std::vector<QPointF>> more;
  for (const std::vector<librecam::Vec2>& r : m_session.autotrack_more_regions()) {
    std::vector<QPointF> outline;
    for (const librecam::Vec2& p : r) {
      outline.emplace_back(p.x(), p.y());
    }
    more.push_back(std::move(outline));
  }
  m_view->setMoreRegionOutlines(std::move(more));
}

void MainWindow::onShapeDrawn(PlateTool tool, const std::vector<QPointF>& outline, bool additive) {
  if (!m_session.has_sequence() || outline.size() < 3) {
    return;
  }
  if (tool == PlateTool::kMarqueeRegion || tool == PlateTool::kLassoRegion) {
    std::vector<librecam::Vec2> region;
    region.reserve(outline.size());
    for (const QPointF& p : outline) {
      region.emplace_back(p.x(), p.y());
    }
    if (additive && !m_session.autotrack_region().empty()) {
      m_session.add_autotrack_region(std::move(region));  // Shift: another region besides the ones drawn
    } else {
      m_session.set_autotrack_region(std::move(region), m_slider->value());
      m_view->setRegionOutline(outline);
    }
    showRegions();
    statusLine(tr("auto-track (T) will start features only inside the region(s), on frame %1, and follow "
                              "them both ways (draw with Shift to add another; Clear region to undo)")
                               .arg(m_slider->value()));
    refreshCandidates();
    if (m_workflow->previewEnabled()) {
      m_previewTimer->start();
    }
    return;
  }
  std::vector<Point2> polygon;
  polygon.reserve(outline.size());
  for (const QPointF& p : outline) {
    polygon.push_back({p.x(), p.y()});
  }
  const bool undistorted = m_undistortAction->isChecked() && m_session.project().lens.has_value();
  std::vector<int> ids = additive ? m_tracks->selectedIds() : std::vector<int>();
  for (const librecam::Marker& m : m_session.markers_at(m_slider->value(), undistorted)) {
    if (point_in_polygon(polygon, {m.x, m.y}) && std::find(ids.begin(), ids.end(), m.track_id) == ids.end()) {
      ids.push_back(m.track_id);
    }
  }
  m_tracks->setSelection(ids, ids.empty() ? -1 : ids.back());
  // Candidates shown for a region are picked with the same marquee and lasso.
  std::size_t picked = 0;
  if (!m_candidates.empty() && m_view->previewShown()) {
    if (!additive) {
      m_candidateSel.clear();
    }
    for (std::size_t i = 0; i < m_candidates.size(); ++i) {
      if (point_in_polygon(polygon, {m_candidates[i].x(), m_candidates[i].y()})) {
        m_candidateSel.insert(static_cast<int>(i));
      }
    }
    picked = m_candidateSel.size();
    m_view->setPreviewSelected(m_candidateSel);
    m_deleteAction->setEnabled(picked > 0 || !ids.empty());
  }
  statusLine(picked > 0 ? tr("%1 region points picked: Delete takes them out of what auto-track starts")
                                          .arg(picked)
                                    : tr("%1 points selected (right click for what to do; Delete removes them, I shows only them)")
                                          .arg(ids.size()));
}

void MainWindow::refreshCandidates() {
  m_candidates.clear();
  m_candidateSel.clear();
  if (m_session.has_sequence() && m_session.autotrack_region_frame() >= 0) {
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const auto found = m_session.preview_features(m_session.autotrack_region_frame(), m_settings);
    QApplication::restoreOverrideCursor();
    if (found.ok()) {
      for (const librecam::Vec2& p : found.value()) {
        m_candidates.emplace_back(p.x(), p.y());
      }
      statusLine(tr("%1 points would start inside the region, on frame %2. Click or marquee them (Select "
                                "tool) and press Delete to take some out; T tracks the rest.")
                                 .arg(m_candidates.size())
                                 .arg(m_session.autotrack_region_frame()));
    } else {
      statusLine(QString::fromStdString(found.error().message));
    }
  }
  m_view->setPreviewSelected({});
  showCandidates(m_slider->value());
}

void MainWindow::showCandidates(int frame) {
  const bool here = !m_candidates.empty() && m_session.autotrack_region_frame() == frame && !m_busy;
  m_view->setPreviewPoints(here ? m_candidates : std::vector<QPointF>());
  m_view->setPreviewSelected(here ? m_candidateSel : std::set<int>());
}

void MainWindow::deleteSelected() {
  if (!m_candidateSel.empty() && m_view->previewShown() && selection().empty()) {
    // Candidates picked on a region: taken out of what auto-track starts, then the rest is shown again.
    std::vector<librecam::Vec2> spots;
    for (const int i : m_candidateSel) {
      spots.emplace_back(m_candidates[static_cast<std::size_t>(i)].x(), m_candidates[static_cast<std::size_t>(i)].y());
    }
    m_session.block_autotrack_points(spots);
    refreshCandidates();
    return;
  }
  const std::vector<int> ids = selection();
  if (ids.empty() || m_busy || !confirmDelete(static_cast<int>(ids.size()))) {
    return;
  }
  m_tracks->setSelection({});
  m_session.begin_edit_group();
  for (const int id : ids) {
    (void)m_session.remove_tracker(id);
  }
  m_session.end_edit_group();
  statusLine(tr("%1 point(s) deleted; Ctrl+Z brings them back; solve again to use the rest").arg(ids.size()));
  showFrame(m_slider->value());
  refreshPanels();
}

void MainWindow::setSelectedMode(librecam::TrackerMode mode) {
  const int id = m_tracks->selectedId();
  if (id < 0 || m_busy || m_session.tracker(id) == nullptr) {
    statusLine(tr("Select a tracker first (click its marker or its row)"));
    syncModeActions();
    return;
  }
  const auto done = m_session.set_tracker_mode(id, mode);
  const QString name = mode == librecam::TrackerMode::kPattern ? tr("pattern")
                       : mode == librecam::TrackerMode::kMarker ? tr("blob (marker)")
                                                                : tr("corner");
  statusLine(done.ok() ? tr("tracker %1 is now a %2 tracker: Grab (G) to re-lock here, then Track Selected Again "
                                        "(Shift+T) to follow on with it")
                                         .arg(id)
                                         .arg(name)
                                   : QString::fromStdString(done.error().message));
  syncModeActions();
  refreshPanels();
}

void MainWindow::grabSelected() {
  const int id = m_tracks->selectedId();
  if (id < 0 || m_busy || m_session.tracker(id) == nullptr) {
    statusLine(tr("Select a tracker first (click its marker or its row)"));
    return;
  }
  const int frame = m_slider->value();
  const auto grabbed = m_session.grab(id, frame);
  if (!grabbed.ok()) {
    statusLine(QString::fromStdString(grabbed.error().message));
    return;
  }
  const librecam::GrabReport& g = grabbed.value();
  const double moved = (g.position - g.moved_from).norm();
  if (g.snapped) {
    statusLine(tr("tracker %1 re-locked on the %2 (moved %3 px) and keyed on frame %4")
                               .arg(id)
                               .arg(g.mode == librecam::TrackerMode::kMarker ? tr("blob") : tr("corner"))
                               .arg(moved, 0, 'f', 2)
                               .arg(frame));
  } else if (g.mode == librecam::TrackerMode::kPattern) {
    statusLine(tr("tracker %1 re-grabbed here: frame %2 is a key and the pattern is taken from it")
                               .arg(id)
                               .arg(frame));
  } else {
    statusLine(tr("tracker %1: no %2 found inside its search box, so its position is kept as a key on frame %3")
                               .arg(id)
                               .arg(g.mode == librecam::TrackerMode::kMarker ? tr("blob") : tr("corner"))
                               .arg(frame));
  }
  showFrame(frame);
  refreshPanels();
  updateTimeline();
}

void MainWindow::onTrackSelected(int id) {
  m_view->setSelected(id);
  refreshRegions();
  updateTimeline();
  m_retrackAction->setEnabled(!m_busy && id >= 0 && trackingAllowed());
  m_fillDeadAction->setEnabled(!m_busy && id >= 0 && trackingAllowed());
}

void MainWindow::editPickedFrames(const std::vector<int>& frames, EditKind kind) {
  const std::vector<int> ids = selection();
  if (m_busy || ids.empty() || frames.empty()) {
    statusLine(ids.empty() ? tr("Select the points to edit first") : tr("Pick frames in the strip first"));
    return;
  }
  const int lo = *std::min_element(frames.begin(), frames.end());
  const int hi = *std::max_element(frames.begin(), frames.end());
  if (kind == EditKind::kSplit) {
    if (ids.size() != 1) {
      statusLine(tr("Select one point to split"));
      return;
    }
    const auto split = m_session.split_track(ids.front(), librecam::FrameRange{lo, hi});
    refreshPanels();
    showFrame(m_slider->value());
    if (split.ok()) {
      m_tracks->select(split.value());
      statusLine(tr("frames %1 to %2 are point %3 now; Ctrl+Z puts them back").arg(lo).arg(hi).arg(split.value()));
    } else {
      statusLine(QString::fromStdString(split.error().message));
    }
    return;
  }
  if (kind == EditKind::kFill) {
    const auto filled = m_session.fill_tracks(ids, librecam::FrameRange{lo, hi});
    refreshPanels();
    showFrame(m_slider->value());
    statusLine(filled.ok() && filled.value() > 0
                               ? tr("%1 frame(s) filled from the keys; Ctrl+Z undoes it").arg(filled.value())
                               : tr("nothing to fill: the picked frames need keys on both sides"));
    return;
  }
  int changed = 0;
  QString problem;
  m_session.begin_edit_group();
  for (const int id : ids) {
    if (kind == EditKind::kDeleteKeys) {
      const auto done = m_session.remove_tracker_keys(id, frames);
      if (done.ok()) {
        changed += done.value();
      } else if (problem.isEmpty()) {
        problem = QString::fromStdString(done.error().message);
      }
    } else {
      const auto done = m_session.set_frames_enabled_at(id, frames, kind == EditKind::kSwitchOn);
      if (done.ok()) {
        ++changed;
      } else if (problem.isEmpty()) {
        problem = QString::fromStdString(done.error().message);
      }
    }
  }
  m_session.end_edit_group();
  refreshPanels();
  showFrame(m_slider->value());
  if (kind == EditKind::kDeleteKeys) {
    statusLine(problem.isEmpty() ? tr("deleted %1 key(s) on %2 frame(s) of %3 point(s); Ctrl+Z undoes it")
                                                   .arg(changed).arg(frames.size()).arg(ids.size())
                                             : problem);
  } else {
    statusLine(problem.isEmpty() ? tr("%1 %2 frame(s) of %3 point(s); Ctrl+Z undoes it")
                                                   .arg(kind == EditKind::kSwitchOn ? tr("switched on") : tr("switched off"))
                                                   .arg(frames.size()).arg(ids.size())
                                             : problem);
  }
}

void MainWindow::undoOrRedo(bool redo) {
  if (m_busy) {
    return;
  }
  // A parameter box changed after the newest point edit is taken back first; otherwise the point edit is.
  bool done = false;
  if (redo) {
    done = m_session.can_redo() ? m_session.redo_edit() : m_valueUndo->redo();
  } else {
    done = (m_valueUndo->canUndo() && m_valueUndo->newestStep() >= m_session.undo_top_step()) ? m_valueUndo->undo()
                                                                                              : m_session.undo_edit();
    if (!done) {
      done = m_valueUndo->undo();
    }
  }
  statusLine(done ? (redo ? tr("redone") : tr("undone")) : (redo ? tr("nothing to redo") : tr("nothing to undo")));
  // A point an undo or redo took away may still be selected.
  std::vector<int> still;
  for (const int id : selection()) {
    for (const librecam::TrackRow& r : m_session.track_rows()) {
      if (r.id == id) {
        still.push_back(id);
        break;
      }
    }
  }
  if (still.size() != selection().size()) {
    m_tracks->setSelection(still, still.empty() ? -1 : still.front());
  }
  showFrame(m_slider->value());
  refreshPanels();
  updateTimeline();
}

void MainWindow::mergeSelected() {
  std::vector<int> ids = selection();
  if (m_busy || ids.size() < 2) {
    statusLine(tr("Select two or more points to merge"));
    return;
  }
  // The point picked last is the one that is kept, and wins frames both cover.
  const int primary = m_tracks->selectedId();
  if (const auto it = std::find(ids.begin(), ids.end(), primary); it != ids.end()) {
    std::rotate(ids.begin(), it, it + 1);
  }
  const auto merged = m_session.merge_tracks(ids);
  if (!merged.ok()) {
    statusLine(QString::fromStdString(merged.error().message));
    return;
  }
  m_tracks->setSelection({merged.value()}, merged.value());
  statusLine(tr("%1 points merged into point %2; Ctrl+Z separates them again").arg(ids.size()).arg(merged.value()));
  showFrame(m_slider->value());
  refreshPanels();
  updateTimeline();
}

void MainWindow::swapSelected() {
  const std::vector<int> ids = selection();
  if (m_busy || ids.size() != 2) {
    statusLine(tr("Select exactly two points to swap their curves"));
    return;
  }
  const auto done = m_session.swap_tracks(ids[0], ids[1]);
  statusLine(done.ok() ? tr("the curves of points %1 and %2 are swapped").arg(ids[0]).arg(ids[1])
                                   : QString::fromStdString(done.error().message));
  showFrame(m_slider->value());
  refreshPanels();
  updateTimeline();
}

void MainWindow::shiftSelectedDialog() {
  const std::vector<int> ids = selection();
  if (m_busy || ids.empty()) {
    statusLine(tr("Select the points to shift first"));
    return;
  }
  bool accepted = false;
  const int span = m_session.last_frame() - m_session.first_frame();
  const int delta = QInputDialog::getInt(this, tr("Shift curves in time"),
                                         tr("Move the positions of %1 point(s) by this many frames "
                                            "(negative is earlier). Positions that land outside the shot are dropped.")
                                             .arg(ids.size()),
                                         0, -span, span, 1, &accepted);
  if (!accepted || delta == 0) {
    return;
  }
  const auto done = m_session.shift_tracks(ids, delta);
  statusLine(done.ok() ? tr("%1 point(s) moved %2 frame(s); Ctrl+Z undoes it").arg(ids.size()).arg(delta)
                                   : QString::fromStdString(done.error().message));
  showFrame(m_slider->value());
  refreshPanels();
  updateTimeline();
}

void MainWindow::splitSelectedFromHere() {
  const std::vector<int> ids = selection();
  if (m_busy || ids.size() != 1) {
    statusLine(tr("Select one point to split"));
    return;
  }
  editPickedFrames({m_slider->value(), m_session.last_frame()}, EditKind::kSplit);
}

void MainWindow::fillSelected() {
  const std::vector<int> ids = selection();
  if (m_busy || ids.empty()) {
    statusLine(tr("Select the points to fill first"));
    return;
  }
  const int lo = m_in >= 0 ? m_in : m_session.first_frame();
  const int hi = m_out >= 0 ? m_out : m_session.last_frame();
  editPickedFrames({lo, hi}, EditKind::kFill);
}

void MainWindow::copyBoxesToKeys() {
  const std::vector<int> ids = selection();
  if (m_busy || ids.empty()) {
    statusLine(tr("Select the points first"));
    return;
  }
  m_session.begin_edit_group();
  for (const int id : ids) {
    (void)m_session.copy_boxes_to_all_keys(id, m_slider->value());
  }
  m_session.end_edit_group();
  statusLine(tr("Boxes copied to every key of %1 point(s)").arg(ids.size()));
  refreshPanels();
}

void MainWindow::clearCurveSelected() {
  const std::vector<int> ids = selection();
  if (m_busy || ids.empty()) {
    statusLine(tr("Select the points to clear first"));
    return;
  }
  m_session.begin_edit_group();
  for (const int id : ids) {
    (void)m_session.clear_track_curve(id);
  }
  m_session.end_edit_group();
  statusLine(tr("%1 point(s) cleared; place keys and track again, or Ctrl+Z").arg(ids.size()));
  showFrame(m_slider->value());
  refreshPanels();
  updateTimeline();
}

void MainWindow::exportTracksDialog() {
  if (!m_session.has_sequence() || (m_session.project().trackers.empty() && m_session.project().tracks.empty())) {
    statusLine(tr("There are no points to export yet"));
    return;
  }
  QDialog dialog(this);
  dialog.setWindowTitle(tr("Export tracks or points"));
  auto* form = new QFormLayout(&dialog);
  auto* what = new QComboBox(&dialog);
  // 2D tracks first (TrackFormat order), then 3D points (PointFormat order).
  what->addItems({tr("2D tracks: CSV, one row per point and frame"), tr("2D tracks: CSV, one row per frame"),
                  tr("2D tracks: TSV"), tr("2D tracks: JSON"), tr("2D tracks: text, one file per point"),
                  tr("2D tracks: compositor text (bottom-left origin)"), tr("3D points: CSV"),
                  tr("3D points: JSON"), tr("3D points: PLY"), tr("3D points: XYZ"), tr("3D points: OBJ")});
  form->addRow(tr("Write"), what);
  auto* coords = new QComboBox(&dialog);
  coords->addItems({tr("Centre of the top-left pixel is 0,0 (as LibreCam)"), tr("Top-left corner of the image is 0,0"),
                    tr("Bottom-left corner is 0,0, y up (compositors)")});
  form->addRow(tr("2D positions"), coords);
  auto* selected = new QCheckBox(tr("Only the selected points"), &dialog);
  selected->setChecked(!selection().empty());
  selected->setEnabled(!selection().empty());
  form->addRow(selected);
  auto* lost = new QCheckBox(tr("Include lost and switched-off frames"), &dialog);
  form->addRow(lost);
  auto* range = new QCheckBox(tr("Only the work range"), &dialog);
  range->setEnabled(m_in >= 0 || m_out >= 0);
  form->addRow(range);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  form->addRow(buttons);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  connect(what, &QComboBox::currentIndexChanged, coords, [coords](int i) { coords->setEnabled(i < 5); });
  if (dialog.exec() != QDialog::Accepted) {
    return;
  }
  const QString dir = QFileDialog::getExistingDirectory(this, tr("Write the tracks into folder"));
  if (dir.isEmpty()) {
    return;
  }
  exportTracks(dir, what->currentIndex(), coords->currentIndex(), selected->isChecked(), lost->isChecked(),
               range->isChecked());
}

void MainWindow::exportTracks(const QString& dir, int what, int coordinates, bool selectedOnly, bool includeLost,
                              bool workRange) {
  if (!m_session.has_sequence() || (m_session.project().trackers.empty() && m_session.project().tracks.empty())) {
    statusLine(tr("There are no points to export yet"));
    return;
  }
  librecam::ExportOptions options;
  if (selectedOnly) {
    options.ids = selection();
    if (options.ids.empty()) {
      statusLine(tr("Nothing is selected: select points, or untick \"Only the selected points\""));
      return;
    }
  }
  options.coordinates = static_cast<librecam::ExportCoordinates>(coordinates);
  options.include_invalid = includeLost;
  options.include_disabled = includeLost;
  if (workRange && (m_in >= 0 || m_out >= 0)) {
    options.frames = librecam::FrameRange{m_in >= 0 ? m_in : m_session.first_frame(),
                                          m_out >= 0 ? m_out : m_session.last_frame()};
  }
  const librecam::Project& project = m_session.project();
  std::vector<librecam::ExportedFile> files;
  QString problem;
  if (what < 6) {
    const auto made = librecam::export_tracks(project, static_cast<librecam::TrackFormat>(what), options);
    if (made.ok()) {
      files = made.value();
    } else {
      problem = QString::fromStdString(made.error().message);
    }
  } else {
    const auto made = librecam::export_points(project, static_cast<librecam::PointFormat>(what - 6), options);
    if (made.ok()) {
      files.push_back(made.value());
    } else {
      problem = QString::fromStdString(made.error().message);
    }
  }
  if (problem.isEmpty()) {
    if (const auto written = librecam::write_exported(dir.toStdString(), files); !written.ok()) {
      problem = QString::fromStdString(written.error().message);
    }
  }
  statusLine(problem.isEmpty() ? tr("%1 file(s) written to %2").arg(files.size()).arg(dir) : problem);
}

void MainWindow::importTracksDialog() {
  if (!m_session.has_sequence() || m_busy) {
    statusLine(tr("Open the sequence the tracks belong to first"));
    return;
  }
  const QString file = QFileDialog::getOpenFileName(this, tr("Import 2D tracks"), QString(),
                                                    tr("Track files (*.csv *.tsv *.json *.txt *.ascii);;All files (*)"));
  if (file.isEmpty()) {
    return;
  }
  bool accepted = false;
  const QStringList conventions = {tr("Centre of the top-left pixel is 0,0 (as LibreCam)"),
                                   tr("Top-left corner of the image is 0,0"),
                                   tr("Bottom-left corner is 0,0, y up (compositors)")};
  const QString chosen = QInputDialog::getItem(this, tr("Import 2D tracks"),
                                               tr("Where positions are measured from, if the file does not say:"),
                                               conventions, 0, false, &accepted);
  if (!accepted) {
    return;
  }
  const auto ids = m_session.import_tracks(file.toStdString(),
                                           static_cast<librecam::ExportCoordinates>(conventions.indexOf(chosen)));
  if (!ids.ok()) {
    statusLine(QString::fromStdString(ids.error().message));
    return;
  }
  m_tracks->setSelection(ids.value(), ids.value().front());
  statusLine(tr("%1 point(s) imported; Ctrl+Z takes them out again").arg(ids.value().size()));
  showFrame(m_slider->value());
  refreshPanels();
  updateTimeline();
}

void MainWindow::cycleMarkerColours(int step) {
  struct Pair {
    const char* name;
    QColor tracked;
    QColor solved;
  };
  static const Pair pairs[] = {{"blue and green", QColor(140, 195, 255), QColor(110, 225, 170)},
                               {"yellow and orange", QColor(255, 235, 60), QColor(255, 150, 40)},
                               {"magenta and yellow", QColor(255, 80, 220), QColor(255, 235, 60)},
                               {"red and white", QColor(255, 70, 70), QColor(255, 255, 255)},
                               {"cyan and lime", QColor(60, 235, 255), QColor(160, 255, 60)},
                               {"white and orange", QColor(255, 255, 255), QColor(255, 150, 40)}};
  constexpr int kCount = static_cast<int>(sizeof(pairs) / sizeof(pairs[0]));
  m_markerColours = ((m_markerColours + step) % kCount + kCount) % kCount;
  const Pair& p = pairs[m_markerColours];
  m_view->setMarkerColours(p.tracked, p.solved);
  QSettings().setValue("view/markerColours", m_markerColours);
  statusLine(tr("marker colours: %1 (tracked, then solved); Shift+C for the next").arg(tr(p.name)));
}

void MainWindow::updateTrackContext() {
  const PlateTool tool = m_view->tool();
  const bool areaTool = tool == PlateTool::kMarqueeRegion || tool == PlateTool::kLassoRegion;
  // One point's settings while points are being placed or one is picked; auto-track and area settings
  // for the region tools and when nothing is picked (T auto-tracks).
  m_workflow->setContext(!areaTool && (tool == PlateTool::kAdd || !selection().empty()));
}

void MainWindow::updateTimeline() {
  updateTrackContext();
  const int id = m_tracks->selectedId();
  if (id < 0) {
    m_timeline->setData(std::nullopt);
    return;
  }
  TimelineData data;
  data.name = tr("#%1").arg(id);
  if (const librecam::Tracker* t = m_session.tracker(id)) {
    data.name = tr("#%1 %2").arg(id).arg(QString::fromStdString(t->name));
    for (const auto& [frame, sample] : t->samples()) {
      data.states[frame] = sample.state;
      if (sample.state == librecam::TrackerState::kInvalid && t->is_outdated(frame)) {
        data.outdated.insert(frame);
      }
    }
    data.disabled = t->disabled();
  } else {
    for (const librecam::Track& track : m_session.project().tracks) {
      if (track.id == id) {
        for (const librecam::Observation& o : track.observations) {
          data.states[o.frame] = librecam::TrackerState::kTracked;
        }
      }
    }
  }
  m_timeline->setData(std::move(data));
}

bool MainWindow::selectTrack(int id) {
  if (id == 0) {
    int length = -1;
    for (const librecam::TrackRow& r : m_session.track_rows()) {
      if (r.length > length) {
        length = r.length;
        id = r.id;
      }
    }
  }
  m_tracks->select(id);
  return m_tracks->selectedId() == id && id > 0;
}

bool MainWindow::nudgeSelected(double dx, double dy) {
  const int id = m_tracks->selectedId();
  if (m_busy || id < 0) {
    return false;
  }
  for (const librecam::Marker& m : m_session.markers_at(m_slider->value())) {
    if (m.track_id == id) {
      onMarkerMoved(id, m.x + dx, m.y + dy);
      return true;
    }
  }
  statusLine(tr("track %1 has no marker on this frame").arg(id));
  return false;
}

void MainWindow::onMarkerMoved(int id, double x, double y) {
  if (m_busy) {
    return;
  }
  const int frame = m_slider->value();
  const auto moved = m_session.set_tracker_position(id, frame, librecam::Vec2(x, y));
  statusLine(moved.ok() ? tr("track %1 key on frame %2 at %3, %4; Track Again (Shift+T) follows it, Ctrl+Z undoes")
                                          .arg(id)
                                          .arg(frame)
                                          .arg(x, 0, 'f', 3)
                                          .arg(y, 0, 'f', 3)
                                    : QString::fromStdString(moved.error().message));
  showFrame(frame);
  refreshPanels();
}

void MainWindow::retrackSelected() {
  trackSelected(librecam::track::TrackDirection::kBoth);
}

void MainWindow::fillDeadFrames() {
  const std::vector<int> ids = selection();
  if (ids.empty()) {
    statusLine(tr("Select a point first (click it, or its row in the list)"));
    return;
  }
  startJob([this, ids](const librecam::Session::Progress&) -> JobResult {
    const auto filled = m_session.fill_dead_frames(ids);
    if (!filled.ok()) {
      return {false, QString::fromStdString(filled.error().message)};
    }
    const librecam::Session::FillSummary& f = filled.value();
    if (f.points == 0) {
      return {true, tr("no dead frames between good ones on the selected points")};
    }
    QString text = tr("mended %1 dead frame(s)").arg(f.filled);
    if (f.left > 0) {
      text += tr("; %1 left dead (the frames either side did not find the same place: key them by hand)").arg(f.left);
    }
    return {true, text};
  });
}

void MainWindow::markCoplanar() {
  const std::vector<int> ids = m_tracks->selectedIds();
  const auto added = m_session.add_coplanar_group(ids);
  if (!added.ok()) {
    statusLine(QString::fromStdString(added.error().message));
    return;
  }
  const auto groups = m_session.coplanar_groups();
  pushGroups();
  statusLine(tr("%1 points marked as coplanar (group %2 of %3); Solve or Refine to use it")
                 .arg(groups.empty() ? 0 : static_cast<int>(groups.back().size()))
                 .arg(groups.size())
                 .arg(groups.size()));
}

void MainWindow::pushUntrackable() {
  std::vector<std::pair<int, int>> sections;
  for (const librecam::FrameSpan& s : m_session.untrackable_sections()) {
    sections.emplace_back(s.first, s.last);
  }
  m_timeline->setUntrackable(std::move(sections), m_untrackablePending);
}

void MainWindow::untrackableStart() {
  if (!m_session.has_sequence()) {
    return;
  }
  m_untrackablePending = m_slider->value();
  pushUntrackable();
  statusLine(tr("Untrackable section starts on frame %1: go to its last frame and mark the end").arg(*m_untrackablePending));
}

void MainWindow::untrackableEnd() {
  if (!m_session.has_sequence()) {
    return;
  }
  if (!m_untrackablePending) {
    statusLine(tr("Mark where the untrackable section starts first"));
    return;
  }
  const int first = *m_untrackablePending;
  const int last = m_slider->value();
  const auto added = m_session.add_untrackable_section(first, last);
  if (!added.ok()) {
    statusLine(QString::fromStdString(added.error().message));
    return;
  }
  m_untrackablePending.reset();
  pushUntrackable();
  refreshPanels();
  statusLine(tr("Frames %1-%2 are untrackable: solve again. They are left out and the camera is filled in from either side")
                 .arg(std::min(first, last))
                 .arg(std::max(first, last)));
}

void MainWindow::untrackableRemove() {
  const int frame = m_slider->value();
  if (m_untrackablePending && *m_untrackablePending == frame) {
    m_untrackablePending.reset();  // a start marked by mistake
    pushUntrackable();
    statusLine(tr("Untrackable start taken back"));
    return;
  }
  if (!m_session.remove_untrackable_section_at(frame)) {
    statusLine(tr("There is no untrackable section on frame %1").arg(frame));
    return;
  }
  pushUntrackable();
  refreshPanels();
  statusLine(tr("Untrackable section removed: solve again to use those frames"));
}

void MainWindow::untrackableClear() {
  m_untrackablePending.reset();
  const int n = m_session.clear_untrackable_sections();
  pushUntrackable();
  refreshPanels();
  statusLine(n > 0 ? tr("%1 untrackable sections cleared: solve again").arg(n) : tr("There are no untrackable sections"));
}

void MainWindow::attachGroupStyleMenu(QToolBar* bar) {
  if (auto* button = qobject_cast<QToolButton*>(bar->widgetForAction(m_groupsAction)); button != nullptr) {
    button->setMenu(m_groupStyleMenu);
    button->setPopupMode(QToolButton::DelayedPopup);  // a click toggles; press and hold for the style
    button->setToolTip(tr("Show or hide the coplanar groups' outlines. Press and hold for the style: dotted, dashed or "
                          "solid, thicker lines, one outline per group or a ring round each point."));
  }
}

void MainWindow::pushGroups() {
  const bool show = m_groupsAction != nullptr && m_groupsAction->isChecked();
  std::vector<std::vector<int>> groups;
  try {
    groups = m_session.coplanar_groups();
  } catch (const nlohmann::json::exception&) {
    groups.clear();  // unreadable saved groups: nothing to outline
  }
  m_view->setGroups(groups, show, m_groupStyle);
  if (m_scene != nullptr) {
    m_scene->setGroups(std::move(groups), show, m_groupStyle);
  }
}

void MainWindow::clearCoplanar() {
  int removed = 0;
  while (m_session.remove_coplanar_group(0)) {
    ++removed;
  }
  pushGroups();
  statusLine(removed > 0 ? tr("%1 coplanar groups cleared; Solve or Refine again").arg(removed)
                         : tr("There are no coplanar groups"));
}

std::vector<int> MainWindow::selection() const {
  return m_tracks->selectedIds();
}

void MainWindow::trackSelected(librecam::track::TrackDirection direction) {
  const std::vector<int> ids = selection();
  if (ids.empty()) {
    statusLine(tr("Select a point first (click it, or its row in the list)"));
    return;
  }
  const int playhead = m_slider->value();
  startJob([this, ids, direction, playhead](const librecam::Session::Progress& progress) -> JobResult {
    int frames = 0;
    int frozen = 0;
    QStringList closures;
    for (std::size_t i = 0; i < ids.size(); ++i) {
      const librecam::Session::Progress share = [&](const std::string& stage, double f) {
        progress(stage, (static_cast<double>(i) + f) / static_cast<double>(ids.size()));
      };
      if (m_session.track_frozen(ids[i])) {
        ++frozen;  // set not to be tracked: left exactly as it is
        continue;
      }
      // From the playhead, to the next key in that direction: the keys on both sides stay as they are and
      // nothing outside that stretch is tracked again. A point with no position on the playhead is
      // followed from its last key (or first, going back) as before.
      const librecam::Tracker* tracker = m_session.tracker(ids[i]);
      const auto here = tracker != nullptr ? tracker->sample(playhead) : std::nullopt;
      if (direction != librecam::track::TrackDirection::kBoth && here.has_value() &&
          here->state != librecam::TrackerState::kInvalid) {
        const auto span = m_session.track_from(ids[i], playhead, direction == librecam::track::TrackDirection::kForward, share,
                                               &m_cancel);
        if (!span.ok()) {
          return {false, librecam::is_cancelled(span.error()) ? cancelledText()
                                                              : QString::fromStdString(span.error().message)};
        }
        frames += span.value().tracked;
        if (span.value().reached_key && span.value().closure_px >= 0.0) {
          closures << tr("arrived %1 px from the key on frame %2").arg(span.value().closure_px, 0, 'f', 2).arg(span.value().next_key);
        }
        if (m_cancel) {
          return {true, tr("stopped: %1 frames followed and kept").arg(frames)};
        }
        continue;
      }
      const auto tracked = m_session.retrack(ids[i], share, &m_cancel, direction);
      if (!tracked.ok()) {
        return {false, librecam::is_cancelled(tracked.error()) ? cancelledText()
                                                                : QString::fromStdString(tracked.error().message)};
      }
      frames += tracked.value();
      if (m_cancel) {
        // Stop keeps the frames followed so far: the track was being watched and was good up to here.
        return {true, tr("stopped: %1 frames followed and kept (Grab with G and track on from a good frame)").arg(frames)};
      }
    }
    const QString skipped = frozen > 0 ? tr(" (%1 set not to be tracked, left as they are)").arg(frozen) : QString();
    return {true, (closures.isEmpty() ? tr("%1 point(s) followed through %2 frames").arg(ids.size() - static_cast<std::size_t>(frozen)).arg(frames)
                                     : tr("%1 point(s) followed through %2 frames; %3").arg(ids.size() - static_cast<std::size_t>(frozen)).arg(frames).arg(closures.join(QStringLiteral("; ")))) + skipped};
  });
}

void MainWindow::stepTrack(bool forward) {
  if (m_busy || !m_session.has_sequence()) {
    return;
  }
  const std::vector<int> ids = selection();
  if (ids.empty()) {
    statusLine(tr("Select a point first (click it, or its row in the list)"));
    return;
  }
  const int frame = m_slider->value();
  int moved = 0;
  QString problem;
  {
    QApplication::setOverrideCursor(Qt::WaitCursor);  // the first step onto a frame reads it from disk
    for (const int id : ids) {
      const auto stepped = m_session.step_tracker(id, frame, forward);
      if (stepped.ok()) {
        ++moved;
      } else if (problem.isEmpty()) {
        problem = QString::fromStdString(stepped.error().message);
      }
    }
    QApplication::restoreOverrideCursor();
  }
  if (moved == 0) {
    statusLine(problem);
    return;
  }
  stepFrames(forward ? 1 : -1);  // the slider shows the new frame, and the view follows when asked to
  refreshPanels();
  statusLine(problem.isEmpty() ? tr("stepped to frame %1").arg(m_slider->value())
                                           : tr("stepped to frame %1; %2").arg(m_slider->value()).arg(problem));
}

void MainWindow::clearSelectedRange(bool forward) {
  const std::vector<int> ids = selection();
  if (ids.empty() || m_busy || !m_session.has_sequence()) {
    statusLine(tr("Select a point first"));
    return;
  }
  const int frame = m_slider->value();
  QStringList problems;
  for (const int id : ids) {
    const auto done = m_session.clear_tracker_range(id, frame, forward);
    if (!done.ok()) {
      problems << QString::fromStdString(done.error().message);
    }
  }
  statusLine(problems.isEmpty()
                             ? tr("cleared %1 frame %2: it is a key now; %3 tracks on from here")
                                   .arg(forward ? tr("after") : tr("before"))
                                   .arg(frame)
                                   .arg(forward ? tr("Alt+Right") : tr("Alt+Left"))
                             : problems.first());
  showFrame(frame);
  refreshPanels();
}

void MainWindow::toggleSelectedBoundary(bool start) {
  const std::vector<int> ids = selection();
  if (ids.empty() || m_busy || !m_session.has_sequence()) {
    statusLine(tr("Select a point first"));
    return;
  }
  const int frame = m_slider->value();
  QStringList problems;
  int changed = 0;
  for (const int id : ids) {
    const librecam::Tracker* t = m_session.tracker(id);
    bool here = false;  // already the end (start) on this frame: the press takes it away
    if (t != nullptr) {
      if (const auto s = t->sample(frame)) {
        here = s->state == (start ? librecam::TrackerState::kStart : librecam::TrackerState::kEnd);
      }
    }
    const auto done = start ? m_session.set_tracker_start(id, frame, !here) : m_session.set_tracker_end(id, frame, !here);
    if (done.ok()) {
      ++changed;
    } else {
      problems << QString::fromStdString(done.error().message);
    }
  }
  statusLine(changed > 0 ? tr("%1 point(s): %2 changed on frame %3").arg(changed).arg(start ? tr("start") : tr("end")).arg(frame)
                                     : problems.first());
  showFrame(frame);
  refreshPanels();
}

void MainWindow::toggleSelectedActive() {
  const std::vector<int> ids = selection();
  if (ids.empty() || m_busy || !m_session.has_sequence()) {
    statusLine(tr("Select a point first"));
    return;
  }
  std::map<int, double> weight;
  for (const librecam::TrackRow& r : m_session.track_rows()) {
    weight[r.id] = r.weight;
  }
  // If any selected point is on, the press switches them all off; otherwise it brings them back.
  const bool any_on = std::any_of(ids.begin(), ids.end(), [&](int id) { return weight[id] > 0.0; });
  int changed = 0;
  for (const int id : ids) {
    if (any_on) {
      if (weight[id] > 0.0) {
        m_savedWeights[id] = weight[id];
        changed += m_session.set_track_weight(id, 0.0).ok() ? 1 : 0;
      }
    } else {
      // Back on is the user's decision: every frame back on too, and the checks leave it alone.
      const auto saved = m_savedWeights.find(id);
      changed += m_session.accept_track(id, saved != m_savedWeights.end() ? saved->second : 1.0).ok() ? 1 : 0;
    }
  }
  statusLine(tr("%1 point(s) switched %2 in the solve; solve again (S) to use it")
                             .arg(changed)
                             .arg(any_on ? tr("off") : tr("on")));
  showFrame(m_slider->value());
  refreshPanels();
}

void MainWindow::setActiveKey(bool active) {
  const std::vector<int> ids = selection();
  if (ids.empty() || m_busy || !m_session.has_sequence()) {
    statusLine(tr("Select a point first"));
    return;
  }
  const int frame = m_slider->value();
  QStringList problems;
  for (const int id : ids) {
    const auto done = m_session.set_active_from(id, frame, active);
    if (!done.ok()) {
      problems << QString::fromStdString(done.error().message);
    }
  }
  statusLine(problems.isEmpty()
                             ? tr("%1 from frame %2: %3 point(s); solve again (S) to use it")
                                   .arg(active ? tr("reactivated") : tr("deactivated"))
                                   .arg(frame)
                                   .arg(ids.size())
                             : problems.first());
  showFrame(frame);
  refreshPanels();
}

void MainWindow::acceptSelected() {
  const std::vector<int> ids = selection();
  if (ids.empty() || m_busy || !m_session.has_sequence()) {
    statusLine(tr("Select a point first"));
    return;
  }
  int done = 0;
  for (const int id : ids) {
    const auto saved = m_savedWeights.find(id);
    done += m_session.accept_track(id, saved != m_savedWeights.end() ? saved->second : 1.0).ok() ? 1 : 0;
  }
  statusLine(tr("%1 point(s) accepted: switched back on, every frame on, not judged again; "
                            "solve again (S) to use them")
                             .arg(done));
  showFrame(m_slider->value());
  refreshPanels();
}

void MainWindow::applyPointFilter() {
  m_tracks->setFilter(m_pointFilter);
  updateGroups(m_lastRows);  // the viewer's hidden set follows
}

void MainWindow::setSelectedFrames(int which) {
  const std::vector<int> ids = selection();
  if (ids.empty() || m_busy || !m_session.has_sequence()) {
    statusLine(tr("Select a point first"));
    return;
  }
  const int frame = m_slider->value();
  const int lo = m_session.first_frame();
  const int hi = m_session.last_frame();
  const librecam::FrameRange range = which == 0   ? librecam::FrameRange{frame, frame}
                                     : which == 1 ? librecam::FrameRange{frame, hi}
                                     : which == 2 ? librecam::FrameRange{lo, frame}
                                                  : librecam::FrameRange{lo, hi};
  m_session.begin_edit_group();  // every point at once: one undo
  for (const int id : ids) {
    (void)m_session.set_frames_enabled(id, range, which == 3);
  }
  m_session.end_edit_group();
  statusLine(which == 3 ? tr("every frame of %1 point(s) is back in the solve; solve again (S)").arg(ids.size())
                                    : tr("frames %1 to %2 of %3 point(s) are out of the solve; solve again (S)")
                                          .arg(range.first)
                                          .arg(range.last)
                                          .arg(ids.size()));
  showFrame(frame);
  refreshPanels();
}

void MainWindow::jumpToKey(bool next) {
  const int id = m_tracks->selectedId();
  const librecam::Tracker* t = id >= 0 ? m_session.tracker(id) : nullptr;
  if (t == nullptr) {
    statusLine(tr("Select a point with keys first"));
    return;
  }
  const int now = m_slider->value();
  int target = -1;
  for (const auto& [frame, sample] : t->samples()) {
    const bool key = sample.state == librecam::TrackerState::kStart || sample.state == librecam::TrackerState::kUserKey ||
                     sample.state == librecam::TrackerState::kEnd;
    if (!key) {
      continue;
    }
    if (next && frame > now) {
      target = frame;
      break;
    }
    if (!next && frame < now) {
      target = frame;  // the last one before now
    }
  }
  if (target < 0) {
    statusLine(next ? tr("no later key") : tr("no earlier key"));
    return;
  }
  m_slider->setValue(target);
}

void MainWindow::stepFrames(int delta) {
  if (!m_session.has_sequence()) {
    return;
  }
  m_slider->setValue(std::clamp(m_slider->value() + delta, m_slider->minimum(), m_slider->maximum()));
}

void MainWindow::addTrackerAt(double x, double y) {
  if (m_busy || !m_session.has_sequence()) {
    return;
  }
  const auto added = m_session.add_tracker(m_slider->value(), x, y);
  statusLine(added.ok() ? tr("point %1 placed: Alt+Right tracks it forward, Alt+Left backward, Shift+T both ways")
                                          .arg(added.value())
                                    : QString::fromStdString(added.error().message));
  showFrame(m_slider->value());
  refreshPanels();
  if (added.ok()) {
    m_tracks->select(added.value());
  }
}

void MainWindow::showPointMenu(const QPoint& global, int hit, std::optional<QPointF> image) {
  if (!m_session.has_sequence()) {
    return;
  }
  if (hit >= 0) {
    const std::vector<int> ids = selection();
    if (std::find(ids.begin(), ids.end(), hit) == ids.end()) {
      m_tracks->select(hit);  // right click on a point outside the selection picks just that one
    }
  }
  QMenu menu(this);
  const auto commonSections = [this, &menu] {
    menu.addSeparator();
    QMenu* tools = menu.addMenu(tr("Tool"));
    for (QAction* a : m_toolActions) {
      tools->addAction(a);
    }
    tools->addAction(m_isolateAction);
    QMenu* tracking = menu.addMenu(tr("Track"));
    tracking->addAction(m_trackAction);
    tracking->addAction(m_runAction);
    tracking->addAction(m_solveAction);
    tracking->addAction(m_extendAction);
    tracking->addAction(m_recoverAction);
    tracking->addAction(m_movingAction);
    tracking->addAction(m_cancelAction);
    QMenu* range = menu.addMenu(tr("Work range"));
    range->addAction(tr("Set in here  ["), [this] {
      m_in = m_slider->value();
      applyWorkRange();
    });
    range->addAction(tr("Set out here  ]"), [this] {
      m_out = m_slider->value();
      applyWorkRange();
    });
    range->addAction(tr("Clear the range"), [this] {
      m_in = m_out = -1;
      applyWorkRange();
    });
    QMenu* picture = menu.addMenu(tr("Tracking image"));
    picture->addAction(m_altToggle);
    picture->addSeparator();
    for (QAction* a : m_imageActions) {
      picture->addAction(a);
    }
    QMenu* show = menu.addMenu(tr("Show"));
    show->addAction(m_pathsAction);
    show->addAction(m_pathsAllAction);
    show->addAction(m_watchAction);
    show->addAction(m_groupsAction);
    show->addMenu(m_groupStyleMenu);
    show->addAction(m_followAction);
    menu.addAction(m_undoAction);
    menu.addAction(m_redoAction);
  };
  if (selection().empty()) {
    if (image.has_value()) {
      menu.addAction(tr("Add a point here"), [this, at = *image] { addTrackerAt(at.x(), at.y()); });
    }
    menu.addAction(tr("Select all points"), [this] {
      std::vector<int> ids;
      for (const librecam::TrackRow& r : m_session.track_rows()) {
        ids.push_back(r.id);
      }
      m_tracks->setSelection(ids, ids.empty() ? -1 : ids.front());
    });
    commonSections();
  } else {
    const std::size_t n = selection().size();
    menu.addSection(n == 1 ? tr("Point %1").arg(m_tracks->selectedId()) : tr("%1 points").arg(n));
    menu.addAction(m_trackFwdAction);
    menu.addAction(m_trackBackAction);
    menu.addAction(m_retrackAction);
    menu.addAction(m_fillDeadAction);
    menu.addSeparator();
    menu.addAction(m_clearFwdAction);
    menu.addAction(m_clearBackAction);
    menu.addAction(m_deleteKeyAction);
    menu.addAction(m_endAction);
    menu.addAction(m_startAction);
    menu.addSeparator();
    menu.addAction(m_activeAction);
    menu.addAction(m_deactivateFromAction);
    menu.addAction(m_reactivateFromAction);
    menu.addAction(m_acceptAction);
    QMenu* frames = menu.addMenu(tr("Frames in the solve"));
    for (QAction* a : m_frameActions) {
      frames->addAction(a);
    }
    menu.addMenu(m_curvesMenu);
    menu.addSeparator();
    QMenu* group = menu.addMenu(tr("Group"));
    group->addAction(tr("New group..."), [this] { assignGroup(0); });
    for (const GroupDef& d : m_groups) {
      group->addAction(tr("Move to %1").arg(d.name), [this, id = d.id] { assignGroup(id); });
    }
    group->addAction(tr("Take out of its group"), [this] { assignGroup(-1); });
    menu.addSeparator();
    menu.addAction(m_grabAction);
    {
      const std::vector<int> picked = selection();
      menu.addAction(tr("Colour of these points..."), [this, picked] {
        const QColor chosen = QColorDialog::getColor(Qt::white, this, tr("Colour of the selected points"));
        if (!chosen.isValid()) {
          return;
        }
        for (const int id : picked) {
          (void)m_session.set_track_colour(id, chosen.name().toStdString());
        }
        updateGroups(m_lastRows);
      });
      menu.addAction(tr("Hide these points"), [this, picked] {
        m_hiddenPoints.insert(picked.begin(), picked.end());
        updateGroups(m_lastRows);
      });
      if (!m_hiddenPoints.empty()) {
        menu.addAction(tr("Show all points"), [this] {
          m_hiddenPoints.clear();
          updateGroups(m_lastRows);
        });
      }
      menu.addAction(tr("Back to the shared colours"), [this, picked] {
        for (const int id : picked) {
          (void)m_session.set_track_colour(id, std::string());
        }
        updateGroups(m_lastRows);
      });
    }
    {
      // Object groups: points on something that moves by itself are kept out of the camera solve and solved as a
      // rigid body against the solved camera.
      const std::vector<int> picked = selection();
      QMenu* objects = menu.addMenu(tr("Object group"));
      const auto assign = [this, picked](int group) {
        const auto done = m_session.assign_point_group(picked, group);
        statusLine(done.ok() ? (group == 0 ? tr("%1 point(s) back in the camera's scene; solve again").arg(picked.size())
                                           : tr("%1 point(s) in the object group; solve again to place the object").arg(picked.size()))
                             : QString::fromStdString(done.error().message));
        refreshPanels();
      };
      objects->addAction(tr("The camera's scene (not an object)"), [assign] { assign(0); });
      for (const librecam::Session::PointGroup& g : m_session.point_groups()) {
        objects->addAction(QString::fromStdString(g.name), [assign, id = g.id] { assign(id); });
      }
      objects->addSeparator();
      objects->addAction(tr("New object group..."), [this, assign] {
        bool accepted = false;
        const QString name = QInputDialog::getText(this, tr("New object group"), tr("Name of the moving object:"),
                                                   QLineEdit::Normal, QString(), &accepted).trimmed();
        if (!accepted || name.isEmpty()) {
          return;
        }
        const auto made = m_session.add_point_group(name.toStdString());
        if (!made.ok()) {
          statusLine(QString::fromStdString(made.error().message));
          return;
        }
        assign(made.value());
      });
    }
    {
      const std::vector<int> picked = selection();
      const bool allFrozen = !picked.empty() && std::all_of(picked.begin(), picked.end(), [this](int id) { return m_session.track_frozen(id); });
      QAction* freeze = menu.addAction(tr("Do not track these points"));
      freeze->setCheckable(true);
      freeze->setChecked(allFrozen);
      freeze->setToolTip(tr("Tracking leaves them exactly as they are; they still solve"));
      connect(freeze, &QAction::toggled, this, [this, picked](bool on) {
        for (const int id : picked) {
          (void)m_session.set_track_frozen(id, on);
        }
        statusLine(on ? tr("%1 point(s) will not be tracked again").arg(picked.size()) : tr("%1 point(s) can be tracked again").arg(picked.size()));
      });
    }
    if (selection().size() == 1) {
      menu.addAction(tr("Use this point's boxes for new points"), [this] {
        const auto done = m_session.use_boxes_for_new_points(m_tracks->selectedId(), m_slider->value());
        statusLine(done.ok() ? tr("new points will get these pattern and search boxes")
                                         : QString::fromStdString(done.error().message));
      });
    }
    QMenu* kind = menu.addMenu(tr("Tracker type"));
    for (QAction* a : m_modeActions) {
      kind->addAction(a);
    }
    menu.addSeparator();
    menu.addAction(m_isolateAction);
    menu.addAction(m_deleteAction);
    menu.addAction(m_deselectAction);
    commonSections();
  }
  menu.exec(global);
}

void MainWindow::onSelectionChanged(const QList<int>& ids) {
  if (!m_growing) {
    m_growCenter.reset();  // a new selection: the next grow or shrink starts from its centre
  }
  m_selectedSet = std::set<int>(ids.begin(), ids.end());
  m_view->setSelectedSet(m_selectedSet);
  m_scene->setSelectedTracks(m_selectedSet);
  std::set<int> active;
  for (const int id : ids) {
    if (const auto it = m_rowGroup.find(id); it != m_rowGroup.end()) {
      active.insert(it->second);
    }
  }
  m_timeline->setActiveGroups(std::move(active));
  m_timeline->setSelectedTracks(m_selectedSet);
  updatePointActions();
  updatePaths(m_slider->value());
  updateQualityStrip();
  // The right-hand panel follows the selection: picking a point shows its inspector.
  if (!ids.isEmpty() && (m_workspace == 0 || m_workspace == 3) && m_tracksDock != nullptr) {
    m_tracksDock->raise();
  }
}

void MainWindow::updatePointActions() {
  const bool on = !m_busy && m_session.has_sequence() && !m_tracks->selectedIds().empty();
  for (QAction* a : m_pointActions) {
    a->setEnabled(on);
  }
  if (m_deleteAction != nullptr) {
    m_deleteAction->setEnabled(!m_busy && m_session.has_sequence() && !m_tracks->selectedIds().empty());
  }
  refreshToolAvailability();
}

void MainWindow::refresh3D() {
  m_scene->setScene(m_session.scene());
  m_scene->setSelectedTracks(m_selectedSet);
  refreshProxyList();
}

QString MainWindow::selectedProxy() const {
  return m_proxyCombo != nullptr && m_proxyCombo->currentIndex() > 0 ? m_proxyCombo->currentText() : QString();
}

std::optional<librecam::ManipState> MainWindow::proxyManipState() const {
  const std::string name = selectedProxy().toStdString();
  if (name.empty()) {
    return std::nullopt;
  }
  const auto base = m_session.proxy_base(name);
  const auto turn = m_session.proxy_rotation_degrees(name);
  if (!base || !turn) {
    return std::nullopt;
  }
  librecam::ManipState state{.origin = *base, .rotation = librecam::manip_rotation_from_xyz(*turn)};
  for (const librecam::Dummy& d : m_session.dummies()) {
    if (d.name == name) {
      state.size = d.size;
    }
  }
  return state;
}

void MainWindow::applyManipulator(const librecam::ManipState& state, librecam::ManipMode mode, bool finished) {
  const std::string name = selectedProxy().toStdString();
  if (name.empty() || m_busy) {
    return;
  }
  librecam::Status done = librecam::ok_status();
  switch (mode) {
    case librecam::ManipMode::kMove:
      done = m_session.move_proxy(name, state.origin);
      break;
    case librecam::ManipMode::kRotate:
      done = m_session.set_proxy_rotation(name, librecam::manip_xyz_degrees(state.rotation));
      break;
    case librecam::ManipMode::kScale:
      done = m_session.set_proxy_size(name, state.size);
      break;
  }
  if (!done.ok()) {
    statusLine(QString::fromStdString(done.error().message));
    return;
  }
  // While dragging only the drawing follows; the lists and the plate overlay catch up on the release.
  m_scene->setScene(m_session.scene());
  if (finished) {
    refresh3D();
    showFrame(m_slider->value());
  }
}

void MainWindow::refreshProxyList() {
  if (m_proxyCombo == nullptr) {
    return;
  }
  const QString keep = selectedProxy();
  m_updatingProxy = true;
  m_proxyCombo->clear();
  m_proxyCombo->addItem(tr("None"));  // nothing picked: the size boxes, Place and Delete do nothing
  for (const librecam::Dummy& d : m_session.dummies()) {
    m_proxyCombo->addItem(QString::fromStdString(d.name));
  }
  const int at = keep.isEmpty() ? -1 : m_proxyCombo->findText(keep);
  m_proxyCombo->setCurrentIndex(at > 0 ? at : 0);
  if (m_scene != nullptr) {
    m_scene->setSelectedProxy(selectedProxy());
    m_scene->setManipTarget(proxyManipState());
  }
  // The size shown is the selected proxy's height (a mesh's overall scale).
  double shown = 1.0;
  bool any = false;
  for (const librecam::Dummy& d : m_session.dummies()) {
    if (QString::fromStdString(d.name) == selectedProxy()) {
      shown = d.size.y();
      any = true;
    }
  }
  m_proxySize->setValue(shown);
  m_proxySize->setEnabled(any);
  for (const librecam::Dummy& d : m_session.dummies()) {
    if (QString::fromStdString(d.name) == selectedProxy()) {
      m_proxyW->setValue(d.size.x());
      m_proxyH->setValue(d.size.y());
      m_proxyD->setValue(d.size.z());
    }
  }
  for (QDoubleSpinBox* b : {m_proxyW, m_proxyH, m_proxyD}) {
    b->setEnabled(any);
  }
  // Every size and distance box reads in the scene units.
  const QString unit = QStringLiteral(" ") + QString::fromStdString(m_session.units());
  for (QDoubleSpinBox* b : m_unitBoxes) {
    b->setSuffix(unit);
  }
  m_updatingProxy = false;
}

void MainWindow::addProxy(const QString& kind) {
  if (m_session.project().points.empty()) {
    statusLine(tr("Solve the shot first: proxies stand on solved points"));
    return;
  }
  // On the selected point; with none selected, on the point nearest the middle of the picture, so it is seen.
  int id = m_tracks->selectedId();
  if (id < 0) {
    id = m_session.point_in_view(m_slider->value());
  }
  const double s = m_session.suggested_proxy_size();
  const auto added = m_session.add_proxy(kind.toStdString(), id, librecam::Vec3(s, s, s));
  if (!added.ok()) {
    statusLine(QString::fromStdString(added.error().message));
    return;
  }
  refresh3D();
  m_proxyCombo->setCurrentText(QString::fromStdString(added.value()));
  refreshProxyList();
  statusLine(tr("%1 added %2; set its size in the QC bar")
                             .arg(QString::fromStdString(added.value()), id >= 0 ? tr("on point %1").arg(id) : tr("on the origin")));
}

void MainWindow::importProxy() {
  if (m_session.project().points.empty()) {
    statusLine(tr("Solve the shot first: proxies stand on solved points"));
    return;
  }
  const QString path = QFileDialog::getOpenFileName(this, tr("Import proxy geometry"), {},
                                                    tr("Geometry (*.obj *.ply *.fbx *.abc);;All files (*)"));
  if (path.isEmpty()) {
    return;
  }
  const auto added = m_session.import_proxy(std::filesystem::path(path.toStdWString()), m_tracks->selectedId());
  if (!added.ok()) {
    statusLine(QString::fromStdString(added.error().message));
    return;
  }
  refresh3D();
  m_proxyCombo->setCurrentText(QString::fromStdString(added.value()));
  refreshProxyList();
  statusLine(tr("%1 imported from %2; set its scale in the QC bar").arg(QString::fromStdString(added.value()), path));
}

void MainWindow::buildQcBar() {
  addToolBarBreak();
  auto* bar = addToolBar(tr("QC/Refine"));
  bar->setObjectName(QStringLiteral("qcbar"));
  bar->setMovable(false);
  bar->setFloatable(false);
  bar->setToolButtonStyle(Qt::ToolButtonTextOnly);
  m_qcBar = bar;
  bar->addAction(tr("Coplanar"), this, [this] { markCoplanar(); })
      ->setToolTip(tr("Mark the selected points as lying on one plane; Refine then pulls them onto it (Point menu)."));
  bar->addAction(m_groupsAction);
  attachGroupStyleMenu(bar);
  if (m_followAction != nullptr) {
    bar->addAction(m_followAction);  // through the camera: the selection held at the centre while playing
  }
  bar->addSeparator();
  bar->addWidget(new QLabel(tr(" Proxies "), bar));
  const auto adder = [this, bar](const QString& text, const QString& tip, const QString& kind) {
    QAction* a = bar->addAction(text, this, [this, kind] { addProxy(kind); });
    a->setToolTip(tip);
  };
  adder(tr("Box"), tr("Add a box standing on the selected point (or the origin)"), QStringLiteral("box"));
  adder(tr("Cone"), tr("Add a cone, point down on the selected point, circle up"), QStringLiteral("cone"));
  adder(tr("Cylinder"), tr("Add a cylinder standing on the selected point"), QStringLiteral("cylinder"));
  adder(tr("Sphere"), tr("Add a sphere sitting on the selected point"), QStringLiteral("sphere"));
  adder(tr("Locator"), tr("Add an axis locator at the selected point"), QStringLiteral("locator"));
  bar->addAction(tr("Import..."), this, [this] { importProxy(); })
      ->setToolTip(tr("Bring in OBJ, FBX or Alembic geometry; it stands on the selected point. Large or odd files are on you."));
  bar->addSeparator();
  // The plate behind the Camera view with the lens taken out (on: it lines up with the pinhole camera drawn over it,
  // from the undistortion cache) or as shot (off: to see the raw plate; lines then sit off it where the lens bends).
  {
    QAction* path = bar->addAction(tr("Path"));
    path->setCheckable(true);
    path->setChecked(QSettings().value("qc/showPath", true).toBool());
    path->setToolTip(tr("Show the camera path and the small cameras along it in the 3D view."));
    m_scene->setShowPath(path->isChecked());
    connect(path, &QAction::toggled, this, [this](bool on) {
      QSettings().setValue("qc/showPath", on);
      m_scene->setShowPath(on);
    });
  }
  m_qcUndistortAction = new QAction(tr("Undistort"), this);
  m_scene->addViewToggle(m_qcUndistortAction);  // beside Plate, Ground, Proxies in the view's own row
  m_qcUndistortAction->setCheckable(true);
  m_qcUndistortAction->setChecked(QSettings().value("qc/undistortPlate", false).toBool());
  m_qcUndistortAction->setToolTip(tr("Camera view: off, the plate as shot with the 3D overlay drawn through the lens; "
                                     "on, the plate with the lens taken out and a straight (pinhole) overlay. Undistorting "
                                     "live is slow: set a disk cache on the Distortion page and it is read instead."));
  connect(m_qcUndistortAction, &QAction::toggled, this, [this](bool on) {
    QSettings().setValue("qc/undistortPlate", on);
    showFrame(m_slider->value());
    if (!on) {
      statusLine(tr("Camera view: the plate as shot, the overlay drawn through the lens"));
      return;
    }
    const auto state = m_session.undistort_disk_state();
    if (m_session.undistort_disk_cache() && state.frames > 0 && state.current) {
      statusLine(tr("Camera view: the undistorted plate, read from the disk cache (%1 frames)").arg(state.frames));
      return;
    }
    statusLine(tr("Camera view: undistorting live, which is slow. Set a disk cache on the Distortion page and Cache "
                  "every frame now: it is then read instead"));
    if (!QSettings().value("qc/liveUndistortWarned", false).toBool()) {
      QSettings().setValue("qc/liveUndistortWarned", true);
      auto* ask = new QMessageBox(QMessageBox::Information, tr("Live undistort is slow"),
                                  tr("Each frame is undistorted as it is shown, which is slow for playback. Writing the "
                                     "undistorted plate to a disk cache once makes it quick (it is read automatically "
                                     "from then on).\n\nOpen the Distortion page to set the cache up?"),
                                  QMessageBox::Yes | QMessageBox::No, this);
      ask->setAttribute(Qt::WA_DeleteOnClose);
      connect(ask, &QMessageBox::finished, this, [this](int answer) {
        if (answer == QMessageBox::Yes) {
          m_distortionDock->show();
          m_distortionDock->raise();
        }
      });
      ask->open();
    }
  });
  bar->addSeparator();
  m_proxyCombo = new QComboBox(bar);
  m_proxyCombo->setMinimumContentsLength(10);
  m_proxyCombo->setToolTip(tr("The proxy the size box and Delete work on"));
  bar->addWidget(m_proxyCombo);
  m_proxySize = new QDoubleSpinBox(bar);
  m_proxySize->setRange(0.0001, 1.0e9);
  m_proxySize->setDecimals(4);
  m_proxySize->setSingleStep(0.1);
  m_proxySize->setPrefix(tr("Size "));
  m_proxySize->setKeyboardTracking(false);
  m_proxySize->setToolTip(tr("The selected proxy's height; changing it scales the proxy about its base, so it keeps standing where it is."));
  bar->addWidget(m_proxySize);
  connect(m_proxySize, &QDoubleSpinBox::valueChanged, this, [this](double now) {
    if (m_updatingProxy || selectedProxy().isEmpty()) {
      return;
    }
    double was = 0.0;
    for (const librecam::Dummy& d : m_session.dummies()) {
      if (QString::fromStdString(d.name) == selectedProxy()) {
        was = d.size.y();
      }
    }
    if (was > 0.0 && now > 0.0) {
      (void)m_session.scale_proxy(selectedProxy().toStdString(), now / was);
      refresh3D();
    }
  });
  m_unitBoxes.push_back(m_proxySize);
  // The proxy's size on each of its own axes, in scene units, and a scale by any factor: all about its base.
  {
    auto* sizeButton = new QToolButton(bar);
    sizeButton->setText(tr("W x H x D"));
    sizeButton->setPopupMode(QToolButton::InstantPopup);
    sizeButton->setToolTip(tr("Size the selected proxy on each axis, in scene units, or scale it by a factor; it keeps "
                              "standing on its base"));
    auto* menu = new QMenu(sizeButton);
    auto* panel = new QWidget(menu);
    auto* form = new QFormLayout(panel);
    const auto sizeBox = [this, panel] {
      auto* b = new QDoubleSpinBox(panel);
      b->setRange(0.0001, 1.0e9);
      b->setDecimals(4);
      b->setSingleStep(0.1);
      b->setKeyboardTracking(false);
      m_unitBoxes.push_back(b);
      return b;
    };
    m_proxyW = sizeBox();
    m_proxyH = sizeBox();
    m_proxyD = sizeBox();
    form->addRow(tr("Width (X)"), m_proxyW);
    form->addRow(tr("Height (Y)"), m_proxyH);
    form->addRow(tr("Depth (Z)"), m_proxyD);
    const auto sized = [this] {
      if (m_updatingProxy || selectedProxy().isEmpty()) {
        return;
      }
      const auto done = m_session.set_proxy_size(selectedProxy().toStdString(),
                                                 librecam::Vec3(m_proxyW->value(), m_proxyH->value(), m_proxyD->value()));
      if (!done.ok()) {
        statusLine(QString::fromStdString(done.error().message));
      }
      refresh3D();
      refreshProxyList();
      showFrame(m_slider->value());
    };
    for (QDoubleSpinBox* b : {m_proxyW, m_proxyH, m_proxyD}) {
      connect(b, &QDoubleSpinBox::valueChanged, this, sized);
    }
    auto* factor = new QDoubleSpinBox(panel);
    factor->setRange(0.0001, 10000.0);
    factor->setDecimals(4);
    factor->setValue(2.0);
    factor->setPrefix(QStringLiteral("x "));
    auto* scaleBy = new QPushButton(tr("Scale by this"), panel);
    auto* scaleRow = new QHBoxLayout();
    scaleRow->addWidget(factor, 1);
    scaleRow->addWidget(scaleBy);
    form->addRow(tr("Scale"), scaleRow);
    connect(scaleBy, &QPushButton::clicked, this, [this, factor] {
      if (selectedProxy().isEmpty()) {
        return;
      }
      const auto done = m_session.scale_proxy(selectedProxy().toStdString(), factor->value());
      if (!done.ok()) {
        statusLine(QString::fromStdString(done.error().message));
      }
      refresh3D();
      refreshProxyList();
      showFrame(m_slider->value());
    });
    auto* action = new QWidgetAction(menu);
    action->setDefaultWidget(panel);
    menu->addAction(action);
    sizeButton->setMenu(menu);
    bar->addWidget(sizeButton);
  }
  {
    // Where the selected proxy stands, typed.
    auto* place = new QToolButton(bar);
    place->setText(tr("Place"));
    place->setPopupMode(QToolButton::InstantPopup);
    place->setToolTip(tr("Type where the selected proxy's base stands (world X, Y, Z) and how it is turned (rotations "
                         "about X, then Y, then Z, in degrees, about its base)"));
    auto* placeMenu = new QMenu(place);
    auto* box = new QWidget(placeMenu);
    auto* form = new QFormLayout(box);
    QDoubleSpinBox* at[6];
    for (int i = 0; i < 6; ++i) {
      at[i] = new QDoubleSpinBox(box);
      at[i]->setRange(i < 3 ? -1.0e9 : -360.0, i < 3 ? 1.0e9 : 360.0);
      at[i]->setDecimals(i < 3 ? 4 : 3);
      at[i]->setSingleStep(i < 3 ? 0.1 : 1.0);
      if (i >= 3) {
        at[i]->setSuffix(tr(" deg"));
      }
      form->addRow(i < 3 ? QString(QChar('X' + i)) : tr("Rotate %1").arg(QChar('X' + i - 3)), at[i]);
    }
    auto* apply = new QPushButton(tr("Move and turn"), box);
    form->addRow(apply);
    auto* widgetAction = new QWidgetAction(placeMenu);
    widgetAction->setDefaultWidget(box);
    placeMenu->addAction(widgetAction);
    place->setMenu(placeMenu);
    connect(placeMenu, &QMenu::aboutToShow, this, [this, at] {
      if (const auto base = m_session.proxy_base(selectedProxy().toStdString())) {
        for (int i = 0; i < 3; ++i) {
          at[i]->setValue((*base)(i));
        }
      }
      if (const auto turn = m_session.proxy_rotation_degrees(selectedProxy().toStdString())) {
        for (int i = 0; i < 3; ++i) {
          at[i + 3]->setValue((*turn)(i));
        }
      }
    });
    connect(apply, &QPushButton::clicked, this, [this, at, placeMenu] {
      if (selectedProxy().isEmpty()) {
        return;
      }
      (void)m_session.set_proxy_rotation(selectedProxy().toStdString(),
                                         librecam::Vec3(at[3]->value(), at[4]->value(), at[5]->value()));
      (void)m_session.move_proxy(selectedProxy().toStdString(),
                                 librecam::Vec3(at[0]->value(), at[1]->value(), at[2]->value()));
      refresh3D();
      placeMenu->close();
    });
    bar->addWidget(place);
  }
  {
    // The transform manipulator on the selected proxy (in the view: Q off, W move, E rotate, R scale).
    auto* modes = new QActionGroup(bar);
    modes->setExclusionPolicy(QActionGroup::ExclusionPolicy::ExclusiveOptional);
    std::array<QAction*, 3> modeActions{};
    const std::array<std::pair<QString, QString>, 3> names = {
        std::pair{tr("Move"), tr("Drag the selected proxy along an axis or in the screen's plane (W in the view)")},
        std::pair{tr("Rotate"), tr("Turn the selected proxy about an axis or the line of sight (E in the view)")},
        std::pair{tr("Scale"), tr("Size the selected proxy along its own axes, or all together from the centre (R in "
                                  "the view)")}};
    for (int i = 0; i < 3; ++i) {
      QAction* a = bar->addAction(names[i].first);
      a->setCheckable(true);
      a->setToolTip(names[i].second);
      modes->addAction(a);
      modeActions[i] = a;
      connect(a, &QAction::toggled, this, [this, i, a](bool on) {
        if (on) {
          m_scene->setManipMode(static_cast<librecam::ManipMode>(i));
        } else if (m_scene->manipMode() == static_cast<librecam::ManipMode>(i)) {
          m_scene->setManipMode(std::nullopt);
        }
        (void)a;
      });
    }
    connect(m_scene, &SceneView::manipModeChanged, this, [modeActions](int mode) {
      for (int i = 0; i < 3; ++i) {
        const QSignalBlocker quiet(modeActions[i]);
        modeActions[i]->setChecked(i == mode);
      }
    });
    auto* space = new QComboBox(bar);
    space->addItem(tr("World"), static_cast<int>(librecam::ManipSpace::kWorld));
    space->addItem(tr("Local"), static_cast<int>(librecam::ManipSpace::kLocal));
    space->addItem(tr("View"), static_cast<int>(librecam::ManipSpace::kView));
    space->setToolTip(tr("The axes the handles move and turn along: the world's, the proxy's own, or the view's "
                         "(scale is always along the proxy's own axes)"));
    space->setCurrentIndex(std::clamp(QSettings().value("qc/manipSpace", 0).toInt(), 0, 2));
    m_scene->setManipSpace(static_cast<librecam::ManipSpace>(space->currentData().toInt()));
    connect(space, &QComboBox::currentIndexChanged, this, [this, space](int) {
      m_scene->setManipSpace(static_cast<librecam::ManipSpace>(space->currentData().toInt()));
      QSettings().setValue("qc/manipSpace", space->currentIndex());
    });
    bar->addWidget(space);
    auto* snap = new QCheckBox(tr("Snap"), bar);
    snap->setToolTip(tr("Move in steps of a tenth of a scene unit, turn in 15 degree steps, scale in steps of 0.1 "
                        "(Ctrl while dragging does the opposite)"));
    snap->setChecked(QSettings().value("qc/manipSnap", false).toBool());
    const auto snapSteps = [this] {
      const double step = std::max(1e-6, 0.5 * m_session.suggested_proxy_size());
      return librecam::ManipSnap{.move = std::pow(10.0, std::round(std::log10(step))), .degrees = 15.0, .scale = 0.1};
    };
    m_scene->setManipSnap(snapSteps(), snap->isChecked());
    connect(snap, &QCheckBox::toggled, this, [this, snapSteps](bool on) {
      m_scene->setManipSnap(snapSteps(), on);
      QSettings().setValue("qc/manipSnap", on);
    });
    bar->addWidget(snap);
    connect(m_scene, &SceneView::manipulated, this,
            [this](const librecam::ManipState& state, librecam::ManipMode mode, bool finished) {
              applyManipulator(state, mode, finished);
            });
  }
  bar->addAction(tr("Delete"), this, [this] {
    if (!selectedProxy().isEmpty()) {
      (void)m_session.remove_dummy(selectedProxy().toStdString());
      refresh3D();
    }
  })->setToolTip(tr("Delete the selected proxy"));
  bar->addSeparator();

  // How proxies are drawn.
  bar->addWidget(new QLabel(tr(" Show "), bar));
  auto* styles = new QActionGroup(bar);
  const SceneView::ProxyStyle chosen =
      static_cast<SceneView::ProxyStyle>(QSettings().value("qc/style", static_cast<int>(SceneView::ProxyStyle::kTransparent)).toInt());
  for (const auto& [text, style] : {std::pair<QString, SceneView::ProxyStyle>{tr("Wire"), SceneView::ProxyStyle::kWire},
                                    std::pair<QString, SceneView::ProxyStyle>{tr("Transparent"), SceneView::ProxyStyle::kTransparent},
                                    std::pair<QString, SceneView::ProxyStyle>{tr("Solid"), SceneView::ProxyStyle::kSolid}}) {
    QAction* a = bar->addAction(text, this, [this, style = style] {
      m_scene->setProxyStyle(style);
      QSettings().setValue("qc/style", static_cast<int>(style));
    });
    a->setCheckable(true);
    a->setChecked(chosen == style);
    styles->addAction(a);
  }
  m_scene->setProxyStyle(chosen);
  bar->addSeparator();

  // Which way is up, at once.
  // Up: when the solve comes out the wrong way up, one click turns the world (cameras, points, proxies) so the
  // right direction is up, and what is exported follows.
  {
    auto* upButton = new QToolButton(bar);
    upButton->setText(tr("Up"));
    upButton->setPopupMode(QToolButton::InstantPopup);
    upButton->setToolTip(tr("Set which way is up: the world turns about the origin, cameras, points and proxies together, "
                            "so the ground and the exported camera follow. Undo with Edit > Undo world move."));
    auto* upMenu = new QMenu(upButton);
    const auto makeUp = [this](const librecam::Vec3& direction, const QString& what) {
      const auto done = m_session.make_up(direction);
      statusLine(done.ok() ? tr("%1 is up now; the ground and the export follow (Edit > Undo world move)").arg(what)
                           : QString::fromStdString(done.error().message));
      refreshPanels();
    };
    QAction* over = upMenu->addAction(tr("Turn the world over  (Ctrl+Shift+U)"), this, [this, makeUp] {
      makeUp(-m_session.up_direction(), tr("What was down"));
    });
    over->setShortcut(QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_U));
    addAction(over);
    upMenu->addSeparator();
    const std::pair<QString, librecam::Vec3> axes[] = {
        {tr("+X is up"), librecam::Vec3::UnitX()}, {tr("-X is up"), -librecam::Vec3::UnitX()},
        {tr("+Y is up"), librecam::Vec3::UnitY()}, {tr("-Y is up"), -librecam::Vec3::UnitY()},
        {tr("+Z is up"), librecam::Vec3::UnitZ()}, {tr("-Z is up"), -librecam::Vec3::UnitZ()}};
    for (const auto& [text, axis] : axes) {
      upMenu->addAction(text, this, [makeUp, axis = axis, text = text] { makeUp(axis, text.left(2)); });
    }
    upMenu->addSeparator();
    upMenu->addAction(tr("Up from the cameras (the way they are held)"), this, [this] {
      const auto done = m_session.up_from_cameras();
      statusLine(done.ok() ? tr("Z is now up, the way the cameras are held") : QString::fromStdString(done.error().message));
      refreshPanels();
    });
    upButton->setMenu(upMenu);
    bar->addWidget(upButton);
  }

  // The ground, and the colours.
  auto* ground = new QToolButton(bar);
  ground->setText(tr("Ground"));
  ground->setPopupMode(QToolButton::InstantPopup);
  auto* groundMenu = new QMenu(ground);
  auto* panel = new QWidget(groundMenu);
  auto* form = new QFormLayout(panel);
  auto* lines = new QSpinBox(panel);
  lines->setRange(0, 200);
  lines->setSpecialValueText(tr("auto"));
  lines->setValue(QSettings().value("qc/groundLines", 0).toInt());
  lines->setToolTip(tr("Grid lines on each side of the origin: more lines, a finer grid"));
  auto* extent = new QDoubleSpinBox(panel);
  extent->setRange(0.1, 20.0);
  extent->setSingleStep(0.25);
  extent->setValue(QSettings().value("qc/groundExtent", 1.0).toDouble());
  extent->setPrefix(QStringLiteral("x"));
  const auto grid = [this, lines, extent] {
    m_scene->setGroundGrid(lines->value(), extent->value());
    QSettings saved;
    saved.setValue("qc/groundLines", lines->value());
    saved.setValue("qc/groundExtent", extent->value());
  };
  connect(lines, &QSpinBox::valueChanged, this, grid);
  connect(extent, &QDoubleSpinBox::valueChanged, this, grid);
  grid();
  form->addRow(tr("Density (lines per side)"), lines);
  form->addRow(tr("Size"), extent);
  // The ground, live: every change moves the world at once (about the origin), so the ground is put where it
  // belongs while it is watched in the 3D view or on the plate. The boxes hold how far it has been moved since
  // they were last zeroed; each step is a world move (Edit > Undo world move).
  const auto box = [panel](double range, const QString& suffix, const QString& tip) {
    auto* b = new QDoubleSpinBox(panel);
    b->setRange(-range, range);
    b->setDecimals(3);
    b->setSingleStep(suffix == QStringLiteral(" deg") ? 0.25 : 0.01);
    b->setSuffix(suffix);
    b->setToolTip(tip);
    b->setAccelerated(true);
    return b;
  };
  const QString unit = QStringLiteral(" ") + QString::fromStdString(m_session.units());
  auto* rx = box(180.0, QStringLiteral(" deg"), tr("Tilt about the X axis: raises or lowers the far side of the ground"));
  auto* ry = box(180.0, QStringLiteral(" deg"), tr("Tilt about the Y axis: raises or lowers the right side of the ground"));
  auto* rz = box(180.0, QStringLiteral(" deg"), tr("Turn about the vertical (Z) axis"));
  auto* height = box(1.0e6, unit, tr("Raise (or lower) the ground under the scene"));
  auto* slideX = box(1.0e6, unit, tr("Slide the ground (its origin) along X"));
  auto* slideY = box(1.0e6, unit, tr("Slide the ground (its origin) along Y"));
  form->addRow(tr("Tilt X"), rx);
  form->addRow(tr("Tilt Y"), ry);
  form->addRow(tr("Turn Z"), rz);
  form->addRow(tr("Height"), height);
  form->addRow(tr("Slide X"), slideX);
  form->addRow(tr("Slide Y"), slideY);
  // The ground's offset as the boxes say it, and what was applied last: each change moves the world by the
  // difference, world' = A_new * A_old^-1 * world, with A = translate(-slide, -height) * rotate(tilts).
  struct GroundOffset {
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
    librecam::Vec3 translation = librecam::Vec3::Zero();
  };
  auto applied = std::make_shared<GroundOffset>();
  const auto offsetOf = [rx, ry, rz, height, slideX, slideY] {
    const double to_rad = std::numbers::pi / 180.0;
    GroundOffset o;
    o.rotation = (Eigen::AngleAxisd(rz->value() * to_rad, librecam::Vec3::UnitZ()) *
                  Eigen::AngleAxisd(ry->value() * to_rad, librecam::Vec3::UnitY()) *
                  Eigen::AngleAxisd(rx->value() * to_rad, librecam::Vec3::UnitX()))
                     .toRotationMatrix();
    o.translation = librecam::Vec3(-slideX->value(), -slideY->value(), -height->value());
    return o;
  };
  auto zeroing = std::make_shared<bool>(false);
  const auto live = [this, applied, offsetOf, zeroing] {
    if (*zeroing) {
      return;
    }
    const GroundOffset now = offsetOf();
    librecam::Similarity step;
    step.rotation = now.rotation * applied->rotation.transpose();
    step.translation = now.translation - step.rotation * applied->translation;
    const auto done = m_session.transform_world(step);
    if (!done.ok()) {
      statusLine(QString::fromStdString(done.error().message));
      return;
    }
    *applied = now;
    refreshPanels();
    showFrame(m_slider->value());
  };
  for (QDoubleSpinBox* b : {rx, ry, rz, height, slideX, slideY}) {
    connect(b, &QDoubleSpinBox::valueChanged, this, live);
  }
  m_unitBoxes.push_back(height);
  m_unitBoxes.push_back(slideX);
  m_unitBoxes.push_back(slideY);
  // Levelling the ground: found in the solved points, or through the points picked. Either way the boxes start
  // from zero again, since what they held was relative to the ground that was there.
  const auto zeroBoxes = [applied, zeroing, rx, ry, rz, height, slideX, slideY] {
    *zeroing = true;
    for (QDoubleSpinBox* b : {rx, ry, rz, height, slideX, slideY}) {
      b->setValue(0.0);
    }
    *applied = GroundOffset{};
    *zeroing = false;
  };
  auto* findGround = new QPushButton(tr("Find the ground"), panel);
  findGround->setToolTip(tr("Finds the largest set of solved points on one flat surface below the cameras, makes it "
                            "the ground (Z = 0, its middle the origin, Z up) and selects those points"));
  form->addRow(findGround);
  auto* throughFloor = new QCheckBox(tr("The camera passes through the ground"), panel);
  throughFloor->setToolTip(tr("Rare: a shot whose camera goes below the floor. Find the ground then also takes a flat "
                              "set of points the cameras are on both sides of (up is the side most of them are on)"));
  throughFloor->setChecked(QSettings().value("qc/groundThroughCamera", false).toBool());
  connect(throughFloor, &QCheckBox::toggled, this, [](bool on) { QSettings().setValue("qc/groundThroughCamera", on); });
  form->addRow(throughFloor);
  connect(findGround, &QPushButton::clicked, this, [this, zeroBoxes, throughFloor] {
    const auto found = m_session.find_ground(!throughFloor->isChecked());
    if (!found.ok()) {
      statusLine(QString::fromStdString(found.error().message));
      return;
    }
    zeroBoxes();
    const librecam::GroundGuess& g = found.value();
    statusLine(tr("The ground is the %1 selected points (they lie within %2 %3 of it, rms); Edit > Undo world move")
                   .arg(g.tracks.size())
                   .arg(g.rms, 0, 'g', 3)
                   .arg(QString::fromStdString(m_session.units())));
    refreshPanels();
    m_tracks->setSelection(g.tracks, g.tracks.empty() ? -1 : g.tracks.front());
    showFrame(m_slider->value());
  });
  auto* throughPoints = new QPushButton(tr("Ground through the selected points"), panel);
  throughPoints->setToolTip(tr("Three or more points on the ground: they become Z = 0, their middle the origin, Z up"));
  form->addRow(throughPoints);
  connect(throughPoints, &QPushButton::clicked, this, [this, zeroBoxes] {
    librecam::AlignmentSpec spec;
    spec.ground_tracks = m_tracks->selectedIds();
    if (spec.ground_tracks.size() < 3) {
      statusLine(tr("Select three or more solved points on the ground first"));
      return;
    }
    const auto done = m_session.align_world(spec);
    if (!done.ok()) {
      statusLine(QString::fromStdString(done.error().message));
      return;
    }
    zeroBoxes();
    statusLine(tr("The ground goes through the %1 selected points; Edit > Undo world move").arg(spec.ground_tracks.size()));
    refreshPanels();
    showFrame(m_slider->value());
  });
  auto* atPoint = new QPushButton(tr("Ground at the selected point"), panel);
  atPoint->setToolTip(tr("The world moves so the selected point is the origin, on the ground"));
  form->addRow(atPoint);
  connect(atPoint, &QPushButton::clicked, this, [this] {
    const int id = m_tracks->selectedId();
    if (id < 0) {
      statusLine(tr("Select a solved point to put the ground at"));
      return;
    }
    const auto done = m_session.set_origin_at_point(id);
    statusLine(done.ok() ? tr("The ground is at point %1").arg(id) : QString::fromStdString(done.error().message));
    refreshPanels();
    showFrame(m_slider->value());
  });
  auto* zero = new QPushButton(tr("Done: zero the boxes"), panel);
  zero->setToolTip(tr("Keep the ground where it is and start the boxes from zero again"));
  form->addRow(zero);
  connect(zero, &QPushButton::clicked, this, zeroBoxes);
  auto* action = new QWidgetAction(groundMenu);
  action->setDefaultWidget(panel);
  groundMenu->addAction(action);
  ground->setMenu(groundMenu);
  bar->addWidget(ground);

  auto* colours = new QToolButton(bar);
  colours->setText(tr("Colours"));
  colours->setPopupMode(QToolButton::InstantPopup);
  auto* colourMenu = new QMenu(colours);
  const auto pick = [this](const QString& key, const QColor& fallback, bool alpha, std::function<void(const QColor&)> apply) {
    return [this, key, fallback, alpha, apply = std::move(apply)] {
      const QColor now = QColor(QSettings().value(key, fallback.name(QColor::HexArgb)).toString());
      const QColor chosen = QColorDialog::getColor(now, this, tr("Choose a colour"),
                                                   alpha ? QColorDialog::ShowAlphaChannel : QColorDialog::ColorDialogOptions());
      if (chosen.isValid()) {
        QSettings().setValue(key, chosen.name(QColor::HexArgb));
        apply(chosen);
      }
    };
  };
  const auto stored = [](const QString& key, const QColor& fallback) {
    const QColor c(QSettings().value(key, fallback.name(QColor::HexArgb)).toString());
    return c.isValid() ? c : fallback;
  };
  const QColor wireDefault(240, 190, 70);
  const QColor surfaceDefault(90, 160, 230);
  const QColor groundDefault(140, 150, 175, 90);
  m_scene->setProxyColours(stored(QStringLiteral("qc/wire"), wireDefault), stored(QStringLiteral("qc/surface"), surfaceDefault));
  m_scene->setGroundColour(stored(QStringLiteral("qc/ground"), groundDefault));
  colourMenu->addAction(tr("Proxy wireframe..."), this, pick(QStringLiteral("qc/wire"), wireDefault, false, [this](const QColor& c) {
                          m_scene->setProxyColours(c, m_scene->proxySurfaceColour());
                        }));
  colourMenu->addAction(tr("Proxy surfaces..."), this, pick(QStringLiteral("qc/surface"), surfaceDefault, false, [this](const QColor& c) {
                          m_scene->setProxyColours(m_scene->proxyWireColour(), c);
                        }));
  colourMenu->addAction(tr("Ground lines..."), this, pick(QStringLiteral("qc/ground"), groundDefault, true, [this](const QColor& c) {
                          m_scene->setGroundColour(c);
                        }));
  colours->setMenu(colourMenu);
  bar->addWidget(colours);
  bar->setVisible(false);

  // The 3D view's right-click menu does the same.
  connect(m_scene, &SceneView::addProxyRequested, this, [this](QString kind) { addProxy(kind); });
  connect(m_scene, &SceneView::cameraViewChanged, this, [this](bool) { showFrame(m_slider->value()); },
          Qt::QueuedConnection);
  connect(m_scene, &SceneView::importProxyRequested, this, [this] { importProxy(); });
  connect(m_scene, &SceneView::flipUpRequested, this, [this] {
    // Turns the world over (cameras, points, proxies), so the export follows; a relabel alone left exports upside down.
    const auto done = m_session.make_up(-m_session.up_direction());
    statusLine(done.ok() ? tr("The world is turned over; the ground and the export follow (Edit > Undo world move)")
                         : QString::fromStdString(done.error().message));
    refreshPanels();
  });
  connect(m_scene, &SceneView::upFromCamerasRequested, this, [this] {
    (void)m_session.up_from_cameras();
    refreshPanels();
  });
  connect(m_proxyCombo, &QComboBox::currentTextChanged, this, [this] {
    if (!m_updatingProxy) {
      refreshProxyList();
    }
  });
}

void MainWindow::refreshToolAvailability() {
  const bool allowed = trackingAllowed();
  const bool open = m_session.has_sequence();
  const bool idle = open && !m_busy;
  m_trackAction->setEnabled(allowed && idle);
  m_runAction->setEnabled(allowed && idle);
  m_retrackAction->setEnabled(allowed && idle && m_tracks->selectedId() >= 0);
  m_fillDeadAction->setEnabled(allowed && idle && m_tracks->selectedId() >= 0);
  m_extendAction->setEnabled(allowed && idle && !m_session.project().trackers.empty());
  m_recoverAction->setEnabled(allowed && idle && m_session.project().poses.size() >= 2 &&
                              m_session.project().points.size() >= 4);
  m_rangeAction->setEnabled(allowed && idle);
  if (!allowed) {
    // Only the point actions that switch things on and off in the solve are left.
    for (QAction* a : m_pointActions) {
      if (m_activationActions.count(a) == 0) {
        a->setEnabled(false);
      }
    }
  }
  // Set both ways: once switched off outside Track it must come back on there, or autotracks cannot be
  // re-grabbed and repaired after a visit to Solve.
  if (m_grabAction != nullptr) {
    m_grabAction->setEnabled(allowed && idle && m_tracks->selectedId() >= 0);
  }
  // The tracking tools are not shown at all outside the Track workspace (picking and the solve stay).
  {
    const auto show = [allowed](QAction* a) {
      if (a != nullptr) {
        a->setVisible(allowed);
      }
    };
    for (QAction* a : m_pointActions) {
      if (m_activationActions.count(a) == 0) {
        a->setVisible(allowed);
      }
    }
    for (QAction* a : {m_trackAction, m_runAction, m_retrackAction, m_fillDeadAction, m_extendAction, m_recoverAction, m_rangeAction, m_grabAction,
                       m_trackBackAction, m_trackFwdAction, m_stepBackAction, m_stepFwdAction}) {
      show(a);
    }
    for (QAction* a : m_modeActions) {
      show(a);
    }
    for (QAction* a : m_toolActions) {
      const auto tool = static_cast<PlateTool>(a->data().toInt());
      const bool picks = tool == PlateTool::kSelect || tool == PlateTool::kMarqueeSelect || tool == PlateTool::kLassoSelect;
      a->setVisible(allowed || picks);
    }
    if (m_trackingBar2 != nullptr) {
      m_trackingBar2->setVisible(allowed);
    }
    if (m_trackingBar != nullptr) {
      for (QAction* a : m_trackingBar->actions()) {
        if (const auto* label = qobject_cast<QLabel*>(m_trackingBar->widgetForAction(a))) {
          a->setVisible(allowed || label->text().trimmed() == tr("Tools"));
        }
      }
    }
  }
  for (QAction* a : m_modeActions) {
    if (a != nullptr) {
      a->setEnabled(allowed);
    }
  }
  // The plate tools: picking points stays, placing them and drawing auto-track regions does not.
  for (QAction* a : m_toolActions) {
    const auto tool = static_cast<PlateTool>(a->data().toInt());
    const bool picks = tool == PlateTool::kSelect || tool == PlateTool::kMarqueeSelect || tool == PlateTool::kLassoSelect;
    a->setEnabled(allowed || picks);
  }
  if (!allowed && !m_toolActions.empty() && !m_toolActions.front()->isChecked()) {
    const auto tool = m_view->tool();
    if (tool == PlateTool::kAdd || tool == PlateTool::kMarqueeRegion || tool == PlateTool::kLassoRegion) {
      m_toolActions.front()->trigger();  // back to Select
    }
  }
  m_tracks->setTrackingEnabled(allowed);
}

void MainWindow::updateScenePaths(int frame) {
  if (m_scene == nullptr) {
    return;
  }
  if (m_pathsAction == nullptr || !m_pathsAction->isChecked() || !m_session.has_sequence() || !m_scenePlateMap.valid ||
      m_scene->view() != SceneView::View::kCamera) {
    m_scene->setPlatePaths({});
    return;
  }
  std::set<int> chosen;
  for (const int id : m_tracks->selectedIds()) {
    chosen.insert(id);
  }
  std::set<int> ids = chosen;
  if (m_pathsAllAction->isChecked()) {
    for (const librecam::Track& t : m_session.project().tracks) {
      ids.insert(t.id);
    }
    for (const librecam::Tracker& t : m_session.project().trackers) {
      ids.insert(t.id);
    }
  }
  const int span = m_pathFrames != nullptr ? m_pathFrames->value() : 20;
  const int first = span == 0 ? m_session.first_frame() : std::max(m_session.first_frame(), frame - span);
  const int last = span == 0 ? m_session.last_frame() : std::min(m_session.last_frame(), frame + span);
  const ScenePlateMap& map = m_scenePlateMap;
  std::vector<SceneView::PlatePath> paths;
  for (const int id : ids) {
    SceneView::PlatePath path;
    path.id = id;
    path.chosen = chosen.count(id) != 0;
    for (const auto& [f, p] : m_session.track_path(id, first, last, map.undistorted)) {
      // Plate pixel centres to the background's pixel edges.
      path.points.emplace_back(f, QPointF((p.x() + 0.5 + map.left) * map.scale, (p.y() + 0.5 + map.top) * map.scale));
    }
    paths.push_back(std::move(path));
  }
  m_scene->setPlatePaths(std::move(paths));
}

void MainWindow::updatePaths(int frame) {
  updateScenePaths(frame);
  if (m_pathsAction == nullptr || !m_pathsAction->isChecked() || !m_session.has_sequence()) {
    m_view->setPaths({});
    return;
  }
  std::set<int> ids;
  if (m_pathsAllAction->isChecked()) {
    for (const librecam::Track& t : m_session.project().tracks) {
      ids.insert(t.id);
    }
    for (const librecam::Tracker& t : m_session.project().trackers) {
      ids.insert(t.id);
    }
  } else {
    for (const int id : m_tracks->selectedIds()) {
      ids.insert(id);
    }
  }
  const int span = m_pathFrames != nullptr ? m_pathFrames->value() : 20;
  const int first = span == 0 ? m_session.first_frame() : std::max(m_session.first_frame(), frame - span);
  const int last = span == 0 ? m_session.last_frame() : std::min(m_session.last_frame(), frame + span);
  const bool undistorted = m_undistortAction->isChecked() && m_session.project().lens.has_value();
  std::vector<PlateView::MotionPath> paths;
  for (const int id : ids) {
    PlateView::MotionPath path;
    path.id = id;
    for (const auto& [f, p] : m_session.track_path(id, first, last, undistorted)) {
      path.points.emplace_back(f, QPointF(p.x(), p.y()));
    }
    paths.push_back(std::move(path));
  }
  m_view->setPaths(std::move(paths));
}

void MainWindow::applyWorkspace(int workspace) {
  m_workspace = workspace;
  {
    const QSignalBlocker block(m_workspaceBar);
    m_workspaceBar->setCurrentIndex(workspace);
  }
  const WorkflowPanel::Step steps[5] = {WorkflowPanel::kTrack, WorkflowPanel::kSolve, WorkflowPanel::kDistortion,
                                        WorkflowPanel::kReview, WorkflowPanel::kExport};
  m_workflow->setCurrent(steps[workspace]);
  // Track keeps the tools beside the plate; the others give that room to the plate and their own panel.
  m_leftDock->setVisible(workspace == 0);
  // The Solve card is compact beside the plate and the whole panel in the Solve workspace; Refine
  // brings the point inspector forward, which is where weights and per-track errors are.
  m_solvePanel->setCompact(workspace != 1);
  QDockWidget* front = workspace == 3 ? m_tracksDock : workspace == 2 ? m_distortionDock : m_solveDock;
  front->show();
  front->raise();
  // Refine looks at the solved scene: the 3D view takes the middle, with the plate behind it on request
  // (the Plate button, through the solved camera). Every other workspace keeps the plate in the middle
  // and the 3D view in its dock.
  const bool refine = workspace == 3;  // QC
  if (m_qcBar != nullptr) {
    m_qcBar->setVisible(refine);
  }
  if (m_scene != nullptr) {
    m_scene->setPointSizeControlVisible(refine);  // the 3D points' size, bottom right of the view
  }
  // Watching a tracking run belongs to tracking: not on Solve, Distortion or QC/Refine.
  if (m_watchAction != nullptr) {
    m_watchAction->setVisible(workspace != 1 && workspace != 2 && workspace != 3);
  }
  if (m_refineBarAction != nullptr) {
    m_refineBarAction->setVisible(workspace == 1 || workspace == 2);
  }
  // The Distortion panel is not part of tracking.
  if (workspace == 0) {
    m_distortionDock->hide();
  } else if (workspace != 4) {
    m_distortionDock->show();
  }
  // The timeline and the playbar belong to every workspace but Export, which shows only what is written out.
  m_timelineDock->setVisible(workspace != 4);
  // What the Export tab offers follows the workspace: 2D tracks in Track, the camera in Solve and QC, the lens
  // maps and plates in Distortion, everything in Export.
  m_exportPanel->setContext(workspace == 0   ? ExportPanel::Context::kTrack
                            : workspace == 2 ? ExportPanel::Context::kDistortion
                            : workspace == 4 ? ExportPanel::Context::kAll
                                             : ExportPanel::Context::kCamera);
  m_slider->show();
  for (QToolBar* bar : findChildren<QToolBar*>(QStringLiteral("transport"))) {
    bar->show();
  }
  if (refine && m_scene->parentWidget() != m_centralWidget) {
    m_sceneDock->hide();
    m_centralLayout->insertWidget(0, m_scene, 1);
    m_scene->show();
    m_view->hide();
    m_scene->setView(SceneView::View::kCamera);  // looking through the camera, where the plate lines up
  } else if (!refine && m_scene->parentWidget() == m_centralWidget) {
    m_centralLayout->removeWidget(m_scene);
    m_sceneDock->setWidget(m_scene);
    m_view->show();
  }
  // Export shows only what is written out: the Export tab gets the whole right-hand column.
  m_sceneDock->setVisible(!refine && workspace != 4);
  // Solve stays on the plate, with the solved scene drawn on it: where the camera puts every point, and
  // the proxy geometry that was added.
  if (workspace == 1) {
    if (m_projectedAction != nullptr && !m_projectedAction->isChecked()) {
      m_projectedAction->setChecked(true);
    }
    if (m_proxiesAction != nullptr && !m_proxiesAction->isChecked()) {
      m_proxiesAction->setChecked(true);
    }
  }
  const char* hints[5] = {"Track: place points, auto-track, and edit them. Alt+2 is Solve.",
                          "Solve: choose how the camera is solved, and see why it works or does not. Tracking is in the Track workspace.",
                          "Distortion: start from a rough lens, let the tracks show how it bends, and check the result against them. Solve again to use it.",
                          "QC: the 3D view with the plate behind it (Plate button). Add proxies, check which way is up, weight or switch off points, then solve again. Tracking is in the Track workspace.",
                          "Export: write the camera for your pipeline."};
  statusLine(tr(hints[workspace]));
  // The right-hand column: the Solve panel gets most of it in the Solve workspace (it is the whole panel
  // there), and the compact card gets what it needs elsewhere, the rest going to the 3D view.
  {
    const int total = m_solveDock->height() + m_sceneDock->height();
    if (total > 200 && m_sceneDock->isVisible()) {
      if (workspace == 1 || workspace == 2) {
        resizeDocks({m_solveDock, m_sceneDock}, {total * 3 / 4, total / 4}, Qt::Vertical);
      } else {
        resizeDocks({m_solveDock, m_sceneDock}, {total / 3, total - total / 3}, Qt::Vertical);
      }
    }
    if (workspace == 1) {
      resizeDocks({m_solveDock}, {480}, Qt::Horizontal);
    } else if (workspace == 2) {
      resizeDocks({m_distortionDock}, {480}, Qt::Horizontal);
    }
  }
  if (workspace == 4) {
    // Export: the Export tab in front with every section, given the room.
    m_exportDock->show();
    m_exportDock->raise();
    resizeDocks({m_exportDock}, {520}, Qt::Horizontal);
    statusLine(tr("Export: the camera, the 2D tracks and 3D points, and the lens (STMaps, undistorted plate, redistorting "
                  "a render), into one folder."));
  }
  if (workspace == 3 || workspace == 4) {
    // Where the world is looked at and written out: say so when the chosen up points against the cameras.
    if (const auto against = m_session.up_against_cameras_degrees(); against.has_value() && *against > 90.0) {
      statusLine(tr("Up points %1 deg away from the way the camera is held: exported cameras come out upside down. "
                    "QC > Up > Up from the cameras sets it again.")
                     .arg(*against, 0, 'f', 0));
    }
  }
  refreshToolAvailability();
  updatePointActions();
  if (m_session.has_sequence()) {
    showFrame(m_slider->value());  // the plate is editable only where tracking is
  }
  // After the docks have settled: lay out the middle again and keep the timeline from being squeezed away
  // (a change of workspace or of window size must not leave the playbar and timeline hidden).
  QTimer::singleShot(0, this, [this] {
    m_centralLayout->invalidate();
    m_centralLayout->activate();
    if (m_workspace == 4) {
      return;  // Export has no tracks panel
    }
    m_timelineDock->show();
    if (m_timelineDock->height() < 110) {
      resizeDocks({m_timelineDock}, {170}, Qt::Vertical);
    }
  });
}

librecam::PipelineOptions MainWindow::pipelineOptionsFor(const SolveChoices& c) {
  librecam::PipelineOptions o;
  o.self_calibrate = c.focal != 1 || c.focal_approximate;  // held: kept as given; approximate: a starting value
  o.variable_focal = c.focal == 2;
  o.remove_bad_tracks = c.remove_bad;
  o.rolling_shutter_readout = c.rolling_shutter;
  const auto preset = [](int i) {
    return i == 1 ? librecam::ParamPreset::kFineAdjust
           : i == 2 ? librecam::ParamPreset::kUnknown
                    : librecam::ParamPreset::kFixed;
  };
  o.camera.pixel_aspect = preset(c.pixel_aspect_state);
  o.camera.lens_centre = preset(c.lens_centre_state);
  o.blend.edge_px = c.blend_edge_px;
  o.blend.lifetime_frames = c.blend_lifetime_frames;
  if (c.mode > 0) {
    o.force_mode = true;
    o.mode = c.mode == 1 ? librecam::PipelineMode::kGeneral
             : c.mode == 2 ? librecam::PipelineMode::kPlanar
                           : librecam::PipelineMode::kNodal;
  }
  return o;
}

void MainWindow::updateWorkflow() {
  const bool open = m_session.has_sequence();
  const librecam::Project& project = m_session.project();
  const auto& health = m_session.health();
  const bool solved = health.has_value() && !m_session.edited_since_solve();
  m_workflow->setStep(WorkflowPanel::kImport, open,
                      open ? tr("%1 x %2, %3 frames")
                                 .arg(project.camera.image_width)
                                 .arg(project.camera.image_height)
                                 .arg(m_session.last_frame() - m_session.first_frame() + 1)
                           : tr("Plate or sequence"));
  m_workflow->setStep(WorkflowPanel::kTrack, !project.tracks.empty(),
                      project.tracks.empty() ? tr("Auto or manual") : tr("%1 tracks").arg(project.tracks.size()));
  m_workflow->setStep(WorkflowPanel::kSolve, solved,
                      solved ? tr("%1 px error").arg(health->rms_px, 0, 'f', 2)
                      : health.has_value() ? tr("Out of date") : tr("Camera and scene"));
  m_workflow->setStep(WorkflowPanel::kReview, solved && health->bad_tracks.empty(),
                      health.has_value() ? tr("%1 tracks look bad").arg(health->bad_tracks.size()) : tr("Adjust if needed"));
  m_workflow->setStep(WorkflowPanel::kExport, false, tr("For your pipeline"));
  m_workflow->setAutotrack(m_target, m_sensitivity, m_spacing);
  m_exportPanel->setReady(!project.poses.empty(), tr("Solve the shot first."));
  m_exportPanel->setLensReady(open && project.lens.has_value(),
                              open ? tr("There is no lens distortion yet: fit it (Distortion) or solve with a lens.")
                                   : tr("Open a plate first."));
  m_exportPanel->setTracksReady(open && (!project.trackers.empty() || !project.tracks.empty()));
  m_exportPanel->setPlateSize(project.camera.image_width, project.camera.image_height);
  m_exportPanel->setNeededOverscan(open ? m_session.plate_overscan() : std::nullopt);
  refreshOverscan();
  {
    // The export is named after the project file (astro_v004.json gives astro_v004); unsaved, after the plate.
    QString name = QFileInfo(m_projectPath).completeBaseName();
    if (name.isEmpty() && open) {
      name = QFileInfo(QString::fromStdWString(m_session.sequence_spec().wstring())).completeBaseName().section(QLatin1Char('.'), 0, 0);
    }
    // A pipeline's settings (set by a plugin or by hand) come first: its name template and export folder.
    const librecam::PipelineSettings pipeline = librecam::project_pipeline_settings(project);
    const auto templated = librecam::pipeline_export_name(pipeline);
    const auto folder = librecam::pipeline_export_folder(pipeline);
    const QString source = QString::fromStdString(pipeline.source.empty() ? std::string("the pipeline settings")
                                                                          : pipeline.source);
    if (templated.ok() && !templated.value().empty()) {
      name = QString::fromStdString(templated.value());
    }
    m_exportPanel->setDefaultName(name);
    m_exportPanel->setPipelineDefaults(
        folder.ok() ? QString::fromStdString(folder.value()) : QString(), source,
        templated.ok() && folder.ok() ? QString()
                                      : QString::fromStdString(!templated.ok() ? templated.error().message
                                                                                : folder.error().message));
  }
  m_movingAction->setEnabled(!m_busy && open && !project.tracks.empty());
  m_workflow->setMatteActive(m_session.has_exclusion_matte());
  m_infoLabel->setText(open ? tr("%1 x %2  |  frames %3-%4")
                                  .arg(project.camera.image_width)
                                  .arg(project.camera.image_height)
                                  .arg(m_session.first_frame())
                                  .arg(m_session.last_frame())
                            : QString());
  refreshDistortion();
  updateSolveSummary();
}

void MainWindow::updateSolveSummary() {
  const auto& health = m_session.health();
  const librecam::Project& project = m_session.project();
  const QString dash = QStringLiteral("-");
  const bool estimated = project.camera.source != librecam::ParamSource::kKnown;
  // The lens is said in millimetres, as on the barrel, once the sensor width is known; pixels follow.
  const double sensor_mm = m_solvePanel->sensorWidthMm();
  QString focal =
      project.camera.fx <= 0.0 ? dash
      : sensor_mm > 0.0 && project.camera.image_width > 0
          ? tr("%1 mm%2  (%3 px)")
                .arg(project.camera.fx * sensor_mm / project.camera.image_width, 0, 'f', 1)
                .arg(estimated ? tr(" est.") : QString())
                .arg(project.camera.fx, 0, 'f', 0)
          : tr("%1 px%2  (enter the sensor for mm)")
                .arg(project.camera.fx, 0, 'f', 0)
                .arg(estimated ? tr(" est.") : QString());
  // How well the shot measured it, when it was solved from the shot.
  if (const auto measured = m_session.focal_report(); measured && health.has_value()) {
    focal += measured->measured
                 ? tr("\n95 %: %1 to %2 px").arg(measured->low_px, 0, 'f', 0).arg(measured->high_px, 0, 'f', 0)
                 : tr("\nNOT MEASURED by this shot: %1%2 to %3%4 px fit")
                       .arg(measured->bounded_low ? QString() : tr("under "))
                       .arg(measured->low_px, 0, 'f', 0)
                       .arg(measured->bounded_high ? QString() : tr("over "))
                       .arg(measured->high_px, 0, 'f', 0);
  }
  if (!health.has_value()) {
    m_solvePanel->setState(SolvePanel::State::kNone, tr("Not solved yet"));
    m_solvePanel->setStats(dash, dash, focal, dash);
  } else {
    const librecam::HealthReport& h = *health;
    bool warned = false;
    for (const librecam::IdentifiabilityWarning& w : h.warnings) {
      warned = warned || w.severity != librecam::Severity::kInfo;
    }
    if (m_session.edited_since_solve()) {
      m_solvePanel->setState(SolvePanel::State::kStale, tr("Out of date: the tracks changed since this solve"));
    } else if (h.rms_px > 1.5 || warned || (m_session.focal_report() && !m_session.focal_report()->measured)) {
      m_solvePanel->setState(SolvePanel::State::kWarning, tr("Solved, with warnings"));
    } else {
      m_solvePanel->setState(SolvePanel::State::kGood, tr("Solve complete"));
    }
    m_solvePanel->setStats(tr("%1 px").arg(h.rms_px, 0, 'f', 2),
                           h.frames > 0 ? tr("%1 of %2").arg(h.registered_frames).arg(h.frames) : dash, focal,
                           project.lens.has_value() ? QString::fromStdString(project.lens->model) : tr("none"));
  }
  m_solvePanel->setFocalPx(project.camera.fx);
  m_solvePanel->setImageWidth(project.camera.image_width);
  QStringList lines;
  int n = 0;
  for (const librecam::SolveVersion& v : m_session.solve_versions()) {
    lines << tr("v%1  %2  %3 px  %4/%5 frames  %6")
                 .arg(++n)
                 .arg(QString::fromStdString(v.time))
                 .arg(v.rms_px, 0, 'f', 2)
                 .arg(v.registered_frames)
                 .arg(v.frames)
                 .arg(QString::fromStdString(v.label));
  }
  m_solvePanel->setVersions(lines);
}

void MainWindow::compareSolve(int index) {
  const auto& versions = m_session.solve_versions();
  if (index < 0 || index >= static_cast<int>(versions.size())) {
    return;
  }
  const librecam::SolveVersion& v = versions[static_cast<std::size_t>(index)];
  const auto& health = m_session.health();
  const librecam::Project& p = m_session.project();
  QString text = tr("                    this version        current\n");
  const auto row = [&](const QString& name, const QString& a, const QString& b) {
    text += QStringLiteral("%1%2%3\n").arg(name, -18).arg(a, -20).arg(b);
  };
  row(tr("error (px)"), QString::number(v.rms_px, 'f', 3), health ? QString::number(health->rms_px, 'f', 3) : QStringLiteral("-"));
  row(tr("frames solved"), QStringLiteral("%1/%2").arg(v.registered_frames).arg(v.frames),
      health ? QStringLiteral("%1/%2").arg(health->registered_frames).arg(health->frames) : QStringLiteral("-"));
  row(tr("points"), QString::number(v.points), health ? QString::number(health->points) : QStringLiteral("-"));
  row(tr("focal (px)"), QString::number(v.camera.fx, 'f', 1), QString::number(p.camera.fx, 'f', 1));
  row(tr("lens"), v.project_lens ? QString::fromStdString(v.project_lens->model) : tr("none"),
      p.lens ? QString::fromStdString(p.lens->model) : tr("none"));
  QMessageBox::information(this, tr("Compare solves"), text);
}

void MainWindow::restoreSolve(int index) {
  if (m_busy) {
    return;
  }
  const auto restored = m_session.restore_solve_version(index);
  statusLine(restored.ok() ? tr("went back to solve v%1").arg(index + 1)
                                       : QString::fromStdString(restored.error().message));
  showFrame(m_slider->value());
  refreshPanels();
}

void MainWindow::findMovingObjects() {
  startJob([this](const librecam::Session::Progress& progress) -> JobResult {
    progress("moving", -1.0);
    const auto moving = m_session.deactivate_moving_tracks(&m_cancel);
    if (!moving.ok()) {
      return {false, librecam::is_cancelled(moving.error()) ? cancelledText()
                                                              : QString::fromStdString(moving.error().message)};
    }
    const librecam::MovingReport& r = moving.value();
    if (r.whole + r.partial == 0) {
      return {true, tr("no moving objects found: %1").arg(QString::fromStdString(r.note))};
    }
    return {true, tr("%1 track(s) switched off entirely and %2 for a stretch (%3 frames): they move by themselves. "
                     "Switch one back on in the list and it stays on.")
                      .arg(r.whole)
                      .arg(r.partial)
                      .arg(r.frames_disabled)};
  });
}

void MainWindow::chooseMatte() {
  if (m_busy || !m_session.has_sequence()) {
    return;
  }
  if (m_session.has_exclusion_matte()) {
    (void)m_session.set_exclusion_matte({});
    m_workflow->setMatteActive(false);
    statusLine(tr("occluding matte cleared; tracks it switched off stay off until you switch them on"));
    return;
  }
  const QString path = QFileDialog::getOpenFileName(this, tr("Open occluding matte sequence (any frame)"));
  if (path.isEmpty()) {
    return;
  }
  QApplication::setOverrideCursor(Qt::WaitCursor);
  const auto set = m_session.set_exclusion_matte(path.toStdString());
  int frames = 0;
  if (set.ok()) {
    if (const auto applied = m_session.apply_exclusion_matte(); applied.ok()) {
      frames = applied.value();
    }
  }
  QApplication::restoreOverrideCursor();
  m_workflow->setMatteActive(m_session.has_exclusion_matte());
  statusLine(set.ok() ? tr("occluding matte in use: nothing is tracked under it, and %1 track frames under it "
                                       "were switched off")
                                        .arg(frames)
                                  : QString::fromStdString(set.error().message));
  showFrame(m_slider->value());
  refreshPanels();
}

void MainWindow::syncImageUi() {
  if (m_altToggle != nullptr) {
    const QSignalBlocker block(m_altToggle);
    m_altToggle->setChecked(m_altActive);
  }
  if (m_workflow != nullptr) {
    m_workflow->setTrackingImage(m_altImage);
    m_workflow->setImageOn(m_altActive);
  }
  if (m_barImage != nullptr) {
    const QSignalBlocker block(m_barImage);
    m_barImage->setCurrentIndex(m_altImage);
  }
  if (m_imageActions[m_altImage] != nullptr) {
    const QSignalBlocker block(m_imageActions[m_altImage]);
    m_imageActions[m_altImage]->setChecked(true);
  }
}

void MainWindow::changeTrackingImage(int kind) {
  // Choosing a picture switches the tracker over to it; "Track on this image" (F) switches back.
  m_imageActions[std::clamp(kind, 0, 7)]->trigger();
}

namespace {

void collectCommands(const QMenu* menu, const QString& path, std::vector<CommandPalette::Entry>& out) {
  for (QAction* a : menu->actions()) {
    QString name = a->text();
    name.remove(QLatin1Char('&'));
    if (a->menu() != nullptr) {
      collectCommands(a->menu(), path.isEmpty() ? name : path + QStringLiteral(" > ") + name, out);
    } else if (!a->isSeparator() && !name.isEmpty()) {
      out.push_back({path.isEmpty() ? name : path + QStringLiteral(" > ") + name, a});
    }
  }
}

}  // namespace

void MainWindow::openCommandSearch() {
  std::vector<CommandPalette::Entry> entries;
  for (QAction* top : menuBar()->actions()) {
    if (top->menu() != nullptr) {
      QString name = top->text();
      name.remove(QLatin1Char('&'));
      collectCommands(top->menu(), name, entries);
    }
  }
  if (m_palette == nullptr) {
    m_palette = new CommandPalette(this);
  }
  m_palette->setEntries(std::move(entries));
  m_palette->open();
}

void MainWindow::saveLayoutAs() {
  bool accepted = false;
  const QString name = QInputDialog::getText(this, tr("Save layout"), tr("Name for this arrangement of panels:"),
                                             QLineEdit::Normal, {}, &accepted)
                           .trimmed();
  if (!accepted || name.isEmpty()) {
    return;
  }
  QSettings saved;
  saved.setValue(QStringLiteral("layouts/%1").arg(name), saveState());
  statusLine(tr("layout \"%1\" saved (Window > Saved layouts)").arg(name));
}

void MainWindow::loadLayout(const QString& name) {
  const QByteArray state = QSettings().value(QStringLiteral("layouts/%1").arg(name)).toByteArray();
  if (state.isEmpty() || !restoreState(state)) {
    statusLine(tr("could not restore layout \"%1\"").arg(name));
    return;
  }
  statusLine(tr("layout \"%1\"").arg(name));
}

void MainWindow::updateGroups(const std::vector<librecam::TrackRow>& rows) {
  m_lastRows = rows;
  const int first = m_session.first_frame();
  const int count = std::max(1, m_session.last_frame() - first + 1);
  std::map<int, TimelineGroup> by;
  const auto ensure = [&](int gid) -> TimelineGroup& {
    TimelineGroup& g = by[gid];
    if (g.coverage.empty()) {
      g.id = gid;
      g.coverage.assign(static_cast<std::size_t>(count), 0);
      g.visible = m_hiddenGroups.count(gid) == 0;
      if (gid == -1) {
        g.name = tr("Auto-tracked");
        g.colour = QColor(111, 134, 174);
      } else if (gid == -2) {
        g.name = tr("Placed by hand");
        g.colour = QColor(194, 163, 90);
      } else {
        for (const GroupDef& d : m_groups) {
          if (d.id == gid) {
            g.name = d.name;
            g.colour = d.colour;
          }
        }
      }
    }
    return g;
  };
  m_rowGroup.clear();
  std::set<int> hidden;
  for (const librecam::TrackRow& r : rows) {
    int gid = r.manual ? -2 : -1;
    if (const auto it = m_groupOf.find(r.id); it != m_groupOf.end() &&
        std::any_of(m_groups.begin(), m_groups.end(), [&](const GroupDef& d) { return d.id == it->second; })) {
      gid = it->second;
    }
    m_rowGroup[r.id] = gid;
    TimelineGroup& g = ensure(gid);
    ++g.tracks;
    for (const librecam::FrameRange& range : r.ranges) {
      g.births.push_back(range.first);
      for (int f = std::max(range.first, first); f <= std::min(range.last, first + count - 1); ++f) {
        ++g.coverage[static_cast<std::size_t>(f - first)];
      }
    }
    if (m_hiddenGroups.count(gid) != 0 || m_hiddenPoints.count(r.id) != 0 || !librecam::matches_filter(r, m_pointFilter)) {
      hidden.insert(r.id);  // its group's eye is closed, or the point filter leaves it out
    }
    // The track's own row under its group: its usable stretches and its keys.
    TimelineTrack member;
    member.id = r.id;
    member.name = r.name.empty() ? tr("#%1").arg(r.id) : QStringLiteral("%1  #%2").arg(QString::fromStdString(r.name)).arg(r.id);
    for (const librecam::FrameRange& range : r.ranges) {
      member.ranges.emplace_back(range.first, range.last);
    }
    member.keys = r.key_frames;
    member.off = r.weight <= 0.0;
    member.hidden = hidden.count(r.id) != 0;
    g.members.push_back(std::move(member));
  }
  std::vector<TimelineGroup> list;
  for (const GroupDef& d : m_groups) {
    list.push_back(ensure(d.id));
  }
  for (const int gid : {-1, -2}) {
    if (by.count(gid) != 0) {
      list.push_back(by[gid]);
    }
  }
  {
    // PAR-85: frames with too few live points for a solve (all points together, groups or not).
    std::vector<int> total(static_cast<std::size_t>(count), 0);
    for (const auto& [gid, g] : by) {
      for (std::size_t f = 0; f < g.coverage.size(); ++f) {
        total[f] += g.coverage[f];
      }
    }
    std::vector<int> thin;
    if (!rows.empty()) {
      constexpr int kFewPoints = 6;
      for (std::size_t f = 0; f < total.size(); ++f) {
        if (total[f] < kFewPoints) {
          thin.push_back(first + static_cast<int>(f));
        }
      }
    }
    m_timeline->setThinFrames(std::move(thin));
  }
  m_timeline->setGroups(std::move(list), static_cast<int>(rows.size()));
  if (m_scene != nullptr) {
    m_scene->setHiddenTracks(hidden);
  }
  m_view->setHiddenTracks(std::move(hidden));
  {
    std::map<int, QColor> own;
    for (const auto& [id, hex] : m_session.track_colours()) {
      own[id] = QColor(QString::fromStdString(hex));
    }
    m_view->setPointColours(std::move(own));
  }
  std::set<int> active;
  for (const int id : selection()) {
    if (const auto it = m_rowGroup.find(id); it != m_rowGroup.end()) {
      active.insert(it->second);
    }
  }
  m_timeline->setActiveGroups(std::move(active));
  m_timeline->setSelectedTracks(m_selectedSet);
}

void MainWindow::assignGroup(int groupId) {
  const std::vector<int> ids = selection();
  if (ids.empty() || m_busy) {
    statusLine(tr("Select points first, then group them"));
    return;
  }
  if (groupId == 0) {
    bool accepted = false;
    const QString name = QInputDialog::getText(this, tr("New group"), tr("Name for the group:"), QLineEdit::Normal,
                                               tr("Group %1").arg(m_nextGroup), &accepted)
                             .trimmed();
    if (!accepted || name.isEmpty()) {
      return;
    }
    static const QColor colours[] = {QColor(0, 158, 115),   QColor(160, 130, 200), QColor(200, 120, 110),
                                     QColor(110, 180, 190), QColor(214, 170, 80),  QColor(130, 170, 120)};
    GroupDef d;
    d.id = m_nextGroup++;
    d.name = name;
    d.colour = colours[static_cast<std::size_t>(d.id - 1) % 6];
    m_groups.push_back(d);
    groupId = d.id;
  }
  for (const int id : ids) {
    if (groupId < 0) {
      m_groupOf.erase(id);
    } else {
      m_groupOf[id] = groupId;
    }
  }
  updateGroups(m_lastRows);
  statusLine(groupId < 0 ? tr("%1 point(s) taken out of their group").arg(ids.size())
                                     : tr("%1 point(s) grouped").arg(ids.size()));
}

void MainWindow::selectGroup(int groupId, bool additive) {
  std::vector<int> ids = additive ? m_tracks->selectedIds() : std::vector<int>();
  for (const auto& [track, gid] : m_rowGroup) {
    if (gid == groupId && std::find(ids.begin(), ids.end(), track) == ids.end()) {
      ids.push_back(track);
    }
  }
  m_tracks->setSelection(ids, ids.empty() ? -1 : ids.back());
}

void MainWindow::cancelStep() {
  if (!m_busy) {
    return;
  }
  m_cancel = true;
  m_cancelAction->setEnabled(false);
  m_cancelButton->setEnabled(false);
  statusLine(tr("cancelling..."));
}

QString MainWindow::cancelledText() const {
  return tr("cancelled; nothing was changed");
}

void MainWindow::refreshPanels() {
  refreshRoto();
  m_solvePanel->setUnits(QString::fromStdString(m_session.units()));
  m_exportPanel->setFps(m_session.fps());  // the box shows the project's rate
  const std::vector<librecam::TrackRow> rows = m_session.track_rows();
  m_tracks->setRows(rows);
  updateGroups(rows);
  updateTimeline();
  m_undoAction->setEnabled(!m_busy);  // point edits and parameter boxes both undo: it says when there is nothing
  m_redoAction->setEnabled(!m_busy);
  m_undistortAction->setEnabled(m_session.project().lens.has_value());
  m_removeDepthAction->setEnabled(m_session.depth_pass_spec().has_value());
  {
    const QSignalBlocker blocker(m_depthCueAction);
    m_depthCueAction->setChecked(m_session.depth_cue_in_solve());
  }
  m_writePlateAction->setEnabled(!m_busy && m_session.project().lens.has_value());
  m_redistortAction->setEnabled(!m_busy && m_session.project().lens.has_value());
  m_scene->setScene(m_session.scene());
  m_scene->setSelectedTracks(m_selectedSet);
  refreshProxyList();
  updateUncertainty3D();
  if (m_errorPanel != nullptr && m_errorPanel->isVisible()) {
    m_errorPanel->reload();
  }
  if (m_worldPanel != nullptr && m_worldPanel->isVisible()) {
    m_worldPanel->reload();
  }
  refreshHealth();
  updateWorkflow();
  updatePaths(m_slider->value());
}

void MainWindow::refreshHealth() {
  const auto& health = m_session.health();
  if (!health.has_value()) {
    m_health->setPlainText(tr("Not solved yet."));
    return;
  }
  const librecam::HealthReport& h = health.value_or(librecam::HealthReport{});
  QString text;
  if (m_session.edited_since_solve()) {
    text += tr("Tracks or weights changed since this solve. Solve again (S).\n\n");
  }
  text += tr("RMS %1 px over %2 points\nframes registered %3 of %4\n"
             "parallax (deg): min %5, median %6, 90th %7\n"
             "depth uncertainty: median %8, 90th %9\n")
              .arg(h.rms_px, 0, 'f', 3)
              .arg(h.points)
              .arg(h.registered_frames)
              .arg(h.frames)
              .arg(h.parallax.minimum, 0, 'f', 2)
              .arg(h.parallax.median, 0, 'f', 2)
              .arg(h.parallax.p90, 0, 'f', 2)
              .arg(h.depth_uncertainty_median, 0, 'g', 3)
              .arg(h.depth_uncertainty_p90, 0, 'g', 3);
  for (const std::string& note : h.notes) {
    text += QStringLiteral("- ") + QString::fromStdString(note) + QLatin1Char('\n');
  }
  // What is wrong, and what would help, in plain words.
  for (const librecam::IdentifiabilityWarning& w : h.warnings) {
    if (w.severity == librecam::Severity::kInfo) {
      continue;
    }
    text += QStringLiteral("! ") + QString::fromStdString(w.message);
    if (!w.capture_improvement.empty()) {
      text += QStringLiteral(" ") + QString::fromStdString(w.capture_improvement);
    }
    text += QLatin1Char('\n');
  }
  if (const auto& lens = m_session.project().lens) {
    text += tr("lens: %1, %2").arg(QString::fromStdString(lens->model),
                                   lens->source == librecam::ParamSource::kKnown
                                       ? tr("given")
                                       : (lens->source == librecam::ParamSource::kSolved
                                              ? tr("solved from a profile and this shot")
                                              : tr("ESTIMATED from the tracks")));
    QStringList values;
    for (const double v : lens->params) {
      values << QString::number(v, 'g', 4);
    }
    text += QStringLiteral(" [") + values.join(QStringLiteral(", ")) + QStringLiteral("]\n");
  } else {
    text += tr("lens: none needed to explain the tracks\n");
  }
  text += tr("%1 tracks look bad; none are removed, review them in the list.")
              .arg(h.bad_tracks.size());
  m_health->setPlainText(text);
}

void MainWindow::liveTick() {
  if (!m_busy || !m_watchAction->isChecked() || !m_session.has_sequence()) {
    return;
  }
  const auto marks = m_session.live_marks();
  if (marks.empty()) {
    return;
  }
  // The frame the run is at: the newest for a single tracker, the middle of where they all are for many
  // (an auto run has trackers spread over frames, and the middle is what advances steadily).
  std::vector<int> latest;
  latest.reserve(marks.size());
  for (const auto& mark : marks) {
    latest.push_back(mark.frame);
  }
  const std::size_t middle = latest.size() == 1 ? 0 : latest.size() / 2;
  std::nth_element(latest.begin(), latest.begin() + static_cast<std::ptrdiff_t>(middle), latest.end());
  // The point being watched: the selected one when it is in the run, else the only one there is. The
  // plate follows it, so a track that goes off can be seen going off, and stopped.
  const int selectedId = m_tracks->selectedId();
  std::set<int> inRun;
  for (const auto& mark : marks) {
    inRun.insert(mark.id);
  }
  int watchedId = -1;
  if (inRun.contains(selectedId)) {
    watchedId = selectedId;
  } else if (inRun.size() == 1) {
    watchedId = *inRun.begin();
  }
  const librecam::Session::LiveMark* watched = nullptr;
  for (const auto& mark : marks) {
    if (mark.id == watchedId && (watched == nullptr || mark.frame > watched->frame)) {
      watched = &mark;
    }
  }
  const int frame = watched != nullptr ? watched->frame : latest[middle];
  m_slider->blockSignals(true);
  m_slider->setValue(frame);
  m_slider->blockSignals(false);
  m_timeline->setCurrent(frame);
  m_frameLabel->setText(tr("Frame %1 / %2  (tracking)").arg(frame).arg(m_session.last_frame()));
  if (const auto cached = m_store.get(frame)) {
    m_view->setImage(channel_view(image_of(cached), m_channelCombo->currentIndex()));
    m_view->setFrameLabel(frame);
    m_view->setMarkers({});  // the saved markers belong to the frame the run started on
  } else if (watched != nullptr) {
    // One point being watched: show its frame now rather than wait for the cache, so the picture and the
    // dot always agree.
    QString problem;
    if (const QImage made = plateImage(frame, false, &problem); !made.isNull()) {
      m_view->setImage(channel_view(made, m_channelCombo->currentIndex()));
      m_view->setFrameLabel(frame);
      m_view->setMarkers({});
    }
  } else if (m_prefetch) {
    m_prefetch->setCurrent(frame);  // fetch it; a later tick shows it
  }
  // Each position as it was found, coloured by how good the match was: green, through yellow, to red
  // as it nears the point where the tracker gives up.
  constexpr double kStopScore = 0.75;
  std::vector<PlateView::LiveDot> dots;
  for (const auto& mark : marks) {
    if (std::abs(mark.frame - frame) <= 1) {
      const double severity = std::clamp((1.0 - mark.score) / (1.0 - kStopScore), 0.0, 1.0);
      dots.push_back({QPointF(mark.position.x(), mark.position.y()), 1.0 - severity});
    }
  }
  m_view->setLiveMarks(std::move(dots));
  if (watched != nullptr) {
    m_view->followPoint(QPointF(watched->position.x(), watched->position.y()));
  }
  // And where each has been so far, the last stretch of its path up to this frame.
  if (m_pathsAction->isChecked()) {
    const int span = m_pathFrames != nullptr && m_pathFrames->value() > 0 ? std::max(5, m_pathFrames->value()) : 40;
    std::vector<PlateView::MotionPath> paths;
    for (const auto& trail : m_session.live_trails()) {
      if (paths.size() >= 300 || trail.points.empty() || trail.points.back().first < frame - 1 ||
          trail.points.front().first > frame) {
        continue;
      }
      PlateView::MotionPath path;
      path.id = trail.id;
      for (const auto& [f, p] : trail.points) {
        if (f <= frame && f >= frame - span) {
          path.points.emplace_back(f, QPointF(p.x(), p.y()));
        }
      }
      paths.push_back(std::move(path));
    }
    m_view->setPaths(std::move(paths));
  }
  updateQualityStrip();
}

void MainWindow::updateQualityStrip() {
  if (m_quality == nullptr) {
    return;
  }
  constexpr double kStopScore = 0.75;  // the tracker's own limit (DriverOptions::min_correlation)
  std::vector<double> scores;
  QString label;
  const int id = m_tracks->selectedId();
  if (m_busy) {
    // From the run: the selected tracker's, else the one doing worst.
    const auto trails = m_session.live_trails();
    const librecam::Session::LiveTrail* pick = nullptr;
    for (const auto& trail : trails) {
      if (trail.scores.empty()) {
        continue;
      }
      if (trail.id == id) {
        pick = &trail;
        break;
      }
      if (id < 0 && (pick == nullptr || trail.scores.back() < pick->scores.back())) {
        pick = &trail;
      }
    }
    if (pick != nullptr) {
      scores = pick->scores;
      label = pick->id == id ? tr("point %1").arg(id) : tr("worst");
    }
  } else if (id >= 0 && m_session.has_sequence()) {
    // At rest: the selected tracker's quality up to the frame being looked at, as the last run found it.
    if (const librecam::Tracker* t = m_session.tracker(id)) {
      const int frame = m_slider->value();
      for (const auto& [f, q] : t->quality) {
        if (f <= frame) {
          scores.push_back(q);
        }
      }
      label = tr("point %1").arg(id);
    }
  }
  m_quality->setScores(scores, kStopScore, label);
}

void MainWindow::buildTrackingBar() {
  // Everything for tracking by hand, in one place under the display line, with its keys shown.
  const auto shortText = [](QAction* a, const QString& text) {
    if (a != nullptr) {
      a->setIconText(text);
    }
  };
  const auto tool = [this](std::size_t i) { return i < m_toolActions.size() ? m_toolActions[i] : nullptr; };
  shortText(tool(0), tr("Select  V"));
  shortText(tool(1), tr("Add  A"));
  shortText(tool(2), tr("Marquee  M"));
  shortText(tool(3), tr("Lasso  L"));
  shortText(tool(4), tr("Region ▭  ⇧M"));
  shortText(tool(5), tr("Region ◯  ⇧L"));
  shortText(m_isolateAction, tr("Isolate  I"));
  shortText(m_trackBackAction, tr("◀ Track back  Alt+←"));
  shortText(m_trackFwdAction, tr("Track fwd ▶  Alt+→"));
  shortText(m_stepBackAction, tr("◀ Step  ⇧←"));
  shortText(m_stepFwdAction, tr("Step ▶  ⇧→"));
  shortText(m_retrackAction, tr("◀ Both ▶  ⇧T"));
  shortText(m_cancelAction, tr("■ Stop  Esc"));
  shortText(m_trackAction, tr("Auto-track  T"));
  shortText(m_solveAction, tr("Solve  S"));
  shortText(m_recoverAction, tr("Re-track with camera"));
  shortText(m_grabAction, tr("Grab  ⇧G"));
  shortText(m_clearFwdAction, tr("Clear after  Ctrl+Del"));
  shortText(m_clearBackAction, tr("Clear before  Ctrl+⌫"));
  shortText(m_deleteKeyAction, tr("Del key  ⌫"));
  shortText(m_endAction, tr("End  E"));
  shortText(m_startAction, tr("Start  ⇧E"));
  shortText(m_activeAction, tr("On/off in solve  X"));
  shortText(m_altToggle, tr("Track on alt image  F"));

  addToolBarBreak();
  auto* tools = addToolBar(tr("Tracking"));
  tools->setObjectName(QStringLiteral("trackingbar"));
  tools->setMovable(false);
  tools->setFloatable(false);
  tools->setToolButtonStyle(Qt::ToolButtonTextOnly);
  m_trackingBar = tools;
  tools->addWidget(new QLabel(tr(" Tools "), tools));
  for (QAction* a : m_toolActions) {
    tools->addAction(a);
  }
  tools->addAction(m_isolateAction);
  tools->addSeparator();
  tools->addWidget(new QLabel(tr(" Track "), tools));
  for (QAction* a : {m_trackBackAction, m_stepBackAction, m_stepFwdAction, m_trackFwdAction, m_retrackAction, m_cancelAction}) {
    tools->addAction(a);
  }
  tools->addSeparator();
  for (QAction* a : {m_grabAction, m_deleteKeyAction, m_endAction, m_startAction, m_clearBackAction, m_clearFwdAction,
                     m_activeAction}) {
    tools->addAction(a);
  }
  tools->addSeparator();
  for (QAction* a : {m_trackAction, m_solveAction}) {
    tools->addAction(a);
  }
  // Refine Solve beside Solve, on the Solve and Distortion pages (the menu's action keeps Shift+S everywhere).
  m_refineBarAction = tools->addAction(tr("Refine Solve  ⇧S"), this, [this] { m_refineAction->trigger(); });
  m_refineBarAction->setToolTip(m_refineAction->toolTip());
  m_refineBarAction->setVisible(false);
  tools->addAction(m_recoverAction);

  buildQcBar();
  addToolBarBreak();
  auto* second = addToolBar(tr("Tracking range, picture and quality"));
  second->setObjectName(QStringLiteral("trackingbar2"));
  m_trackingBar2 = second;
  second->setMovable(false);
  second->setFloatable(false);
  second->setToolButtonStyle(Qt::ToolButtonTextOnly);
  second->addWidget(new QLabel(tr(" Range "), second));
  const auto rangeSpin = [second](QSpinBox*& box, const QString& special, const QString& tip) {
    box = new QSpinBox(second);
    box->setRange(0, 0);
    box->setSpecialValueText(special);
    box->setToolTip(tip);
    box->setKeyboardTracking(false);
    second->addWidget(box);
  };
  rangeSpin(m_inSpin, tr("in: start"), tr("First frame tracking works on. Type a frame, or set it from the playhead ( [ )."));
  rangeSpin(m_outSpin, tr("out: end"), tr("Last frame tracking works on. Type a frame, or set it from the playhead ( ] )."));
  const auto rangeAction = [this, second](const QString& text, const QString& tip, std::function<void()> work) {
    QAction* a = second->addAction(text);
    a->setToolTip(tip);
    connect(a, &QAction::triggered, this, [work = std::move(work)] { work(); });
  };
  rangeAction(tr("Set in  ["), tr("The work range starts at the playhead."), [this] {
    m_in = m_slider->value();
    applyWorkRange();
  });
  rangeAction(tr("Set out  ]"), tr("The work range ends at the playhead."), [this] {
    m_out = m_slider->value();
    applyWorkRange();
  });
  rangeAction(tr("Clear range"), tr("Track the whole sequence again."), [this] {
    m_in = m_out = -1;
    applyWorkRange();
  });
  connect(m_inSpin, &QSpinBox::valueChanged, this, [this](int v) {
    m_in = v == m_inSpin->minimum() ? -1 : v;
    applyWorkRange();
  });
  connect(m_outSpin, &QSpinBox::valueChanged, this, [this](int v) {
    m_out = v == m_outSpin->minimum() ? -1 : v;
    applyWorkRange();
  });
  second->addSeparator();
  second->addWidget(new QLabel(tr(" Picture "), second));
  second->addAction(m_altToggle);
  m_barImage = new QComboBox(second);
  m_barImage->addItems({tr("Luma"), tr("Red"), tr("Green"), tr("Blue"), tr("Band-pass"), tr("Edges"), tr("Y (linear)"),
                        tr("Desaturated")});
  m_barImage->setCurrentIndex(m_altImage);
  m_barImage->setToolTip(tr("What the tracker sees when \"Track on alt image\" (F) is on. Levels, gamma and the "
                            "band-pass blur are under Advanced, in the left column."));
  second->addWidget(m_barImage);
  connect(m_barImage, &QComboBox::activated, this, [this](int kind) { changeTrackingImage(kind); });
  second->addSeparator();
  m_quality = new QualityStrip(second);
  second->addWidget(m_quality);
  addToolBarBreak();
}

void MainWindow::setBusy(bool busy) {
  m_busy = busy;
  m_distortionPanel->setBusy(busy);
  m_session.set_working(busy);
  if (!busy && m_workflow->previewEnabled()) {
    m_previewTimer->start();  // the preview was held back while the job read the frames
  }
  if (busy) {
    m_session.clear_live_marks();
    m_liveTimer->start();
  } else {
    m_liveTimer->stop();
    m_view->setLiveMarks({});  // the run's trails stay in the session: the quality strip still shows the last run
  }
  if (busy && m_modalJob) {
    if (m_modalDialog == nullptr) {
      m_modalDialog = new QProgressDialog(QString(), tr("Cancel"), 0, 0, this);
      m_modalDialog->setWindowModality(Qt::WindowModal);  // nothing else can be touched meanwhile
      m_modalDialog->setMinimumDuration(0);
      m_modalDialog->setAutoClose(false);
      m_modalDialog->setAutoReset(false);
      m_modalDialog->setMinimumWidth(420);
      connect(m_modalDialog, &QProgressDialog::canceled, this, [this] {
        cancelStep();
        if (m_busy && m_modalJob) {  // the dialog hides itself on Cancel; it stays until the solve stops
          m_modalDialog->setLabelText(tr("Cancelling... it stops at its next check"));
          m_modalDialog->show();
        }
      });
    }
    m_modalDialog->setWindowTitle(m_modalTitle);
    m_modalDialog->setLabelText(tr("Starting: %1...").arg(m_modalTitle.toLower()));
    m_modalDialog->setRange(0, 0);
    // A step over in a moment never flashes a window; one that takes longer gets it on top.
    const int run = ++m_jobRun;
    QTimer::singleShot(500, this, [this, run] {
      if (m_busy && m_modalJob && run == m_jobRun && m_modalDialog != nullptr) {
        m_modalDialog->show();
      }
    });
  } else if (!busy && m_modalDialog != nullptr) {
    ++m_jobRun;
    m_modalDialog->hide();
    m_modalJob = false;
  }
  m_progress->setVisible(busy);
  m_cancelButton->setVisible(busy);
  m_cancelButton->setEnabled(busy);
  m_cancelAction->setEnabled(busy);
  if (!busy) {
    m_progress->setRange(0, 1000);
  }
  const bool open = m_session.has_sequence();
  m_trackAction->setEnabled(open && !busy);
  m_runAction->setEnabled(open && !busy);
  m_solveAction->setEnabled(open && !busy && !m_session.project().tracks.empty());
  m_refineAction->setEnabled(open && !busy && !m_session.project().points.empty());
  m_retrackAction->setEnabled(open && !busy && m_tracks->selectedId() >= 0);
  m_extendAction->setEnabled(open && !busy && !m_session.project().trackers.empty());
  m_recoverAction->setEnabled(open && !busy && m_session.project().poses.size() >= 2 &&
                              m_session.project().points.size() >= 4);
  m_movingAction->setEnabled(open && !busy && !m_session.project().tracks.empty());
  m_rangeAction->setEnabled(open && !busy);
  m_view->setEditable(!busy && trackingAllowed());
  m_undoAction->setEnabled(!busy);
  m_redoAction->setEnabled(!busy);
  m_deselectAction->setEnabled(!busy);  // Esc cancels while a step runs, and deselects otherwise
  m_solvePanel->setBusy(busy || !open);
  updatePointActions();
}

void MainWindow::trackOnly() {
  startStep(true, false);
}
void MainWindow::solveOnly() {
  startStep(false, true);
}
void MainWindow::quickLook() {
  if (m_busy || !m_session.has_sequence()) {
    return;
  }
  const auto done = m_session.reestimate();
  if (!done.ok()) {
    statusLine(QString::fromStdString(done.error().message));
    return;
  }
  refreshPanels();
  showFrame(m_slider->value());
  statusLine(tr("quick look: %1 point(s) placed again from the edited tracks, errors measured anew (solve or refine to make it real)")
                 .arg(done.value()));
}

void MainWindow::objectGroupsDialog() {
  if (m_busy || !m_session.has_sequence()) {
    return;
  }
  QDialog dialog(this);
  dialog.setWindowTitle(tr("Object groups"));
  auto* form = new QFormLayout(&dialog);
  const std::vector<librecam::Session::PointGroup> groups = m_session.point_groups();
  form->addRow(new QLabel(tr("Points on something that moves by itself go in an object group: they are kept out of the "
                             "camera solve, then solved as a rigid body against the solved camera. Put points in a group "
                             "with right-click > Object group; Solve places the objects.")));
  if (groups.empty()) {
    form->addRow(new QLabel(tr("No object groups yet.")));
  }
  for (const librecam::Session::PointGroup& g : groups) {
    int members = 0;
    for (const librecam::Tracker& t : m_session.project().trackers) {
      members += t.point_group == g.id ? 1 : 0;
    }
    auto* row = new QWidget(&dialog);
    auto* h = new QHBoxLayout(row);
    h->setContentsMargins(0, 0, 0, 0);
    h->addWidget(new QLabel(tr("%1 points%2").arg(members).arg(g.scale_distance > 0.0
                                                                   ? tr(", size %1 between points %2 and %3").arg(g.scale_distance).arg(g.scale_a).arg(g.scale_b)
                                                                   : tr(", size not known (scale guessed)")),
                            row), 1);
    auto* size = new QPushButton(tr("Size from the two selected points..."), row);
    connect(size, &QPushButton::clicked, &dialog, [this, id = g.id] {
      const std::vector<int> picked = selection();
      if (picked.size() != 2) {
        statusLine(tr("Select exactly two points of the object, then ask for its size"));
        return;
      }
      bool accepted = false;
      const double distance = QInputDialog::getDouble(this, tr("Size of the object"), tr("Distance between the two points (world units, 0 for unknown):"),
                                                       1.0, 0.0, 1.0e9, 4, &accepted);
      if (accepted) {
        const auto done = m_session.set_group_scale(id, picked[0], picked[1], distance);
        statusLine(done.ok() ? tr("size kept; solve again to use it") : QString::fromStdString(done.error().message));
      }
    });
    h->addWidget(size);
    // A flat hard surface (a screen, a sign, a wall): solved as one plane in 2D, no camera solve needed. Lost points
    // are looked for where the plane carries them, and the plane exports as a corner pin.
    const std::vector<int> planar = m_session.planar_groups();
    auto* flat = new QCheckBox(tr("Flat surface"), row);
    flat->setChecked(std::ranges::find(planar, g.id) != planar.end());
    flat->setToolTip(tr("The group's points lie on one flat surface: they are tracked and solved as a plane, which "
                        "carries them through occlusions and exports as a corner pin"));
    connect(flat, &QCheckBox::toggled, &dialog, [this, id = g.id](bool on) {
      const auto done = m_session.set_group_planar(id, on);
      if (!done.ok()) {
        statusLine(QString::fromStdString(done.error().message));
        return;
      }
      if (on) {
        const auto& planes = m_session.planar_solutions();
        const auto it = std::ranges::find(planes, id, &librecam::Session::PlanarSolution::group);
        statusLine(it != planes.end()
                       ? tr("plane solved: %1 frames, RMS %2 px, %3 observation(s) set aside, %4 gate proposal(s)")
                             .arg(it->report.frames.size())
                             .arg(it->report.rms_px, 0, 'f', 3)
                             .arg(it->report.outliers.size())
                             .arg(it->report.gate_proposals.size())
                       : tr("the plane could not be solved yet: %1")
                             .arg(QString::fromStdString(m_session.planar_note()).trimmed()));
      }
    });
    h->addWidget(flat);
    auto* pin = new QPushButton(tr("Corner pin..."), row);
    pin->setToolTip(tr("Write the plane's corner pin as a Nuke CornerPin2D script"));
    connect(pin, &QPushButton::clicked, &dialog, [this, id = g.id] {
      const QString folder = QFileDialog::getExistingDirectory(this, tr("Folder for the corner pin"));
      if (folder.isEmpty()) {
        return;
      }
      const auto written =
          m_session.export_corner_pin(id, std::filesystem::path(folder.toStdWString()),
                                      {{"frame_offset", m_exportPanel != nullptr ? m_exportPanel->frameOffset() : 0}});
      statusLine(written.ok() ? tr("corner pin written: %1").arg(QString::fromStdWString(written.value().wstring()))
                              : QString::fromStdString(written.error().message));
    });
    h->addWidget(pin);
    auto* remove = new QPushButton(tr("Remove"), row);
    connect(remove, &QPushButton::clicked, &dialog, [this, id = g.id, &dialog] {
      (void)m_session.remove_point_group(id);
      refreshPanels();
      dialog.accept();
    });
    h->addWidget(remove);
    form->addRow(QString::fromStdString(g.name), row);
  }
  // PAR-56: where the points of each auto-track region go.
  const std::size_t regionCount = 1 + m_session.autotrack_more_regions().size();
  std::vector<QComboBox*> combos;
  for (std::size_t r = 0; r < regionCount; ++r) {
    auto* combo = new QComboBox(&dialog);
    combo->addItem(tr("the camera's scene"), 0);
    for (const librecam::Session::PointGroup& g : groups) {
      combo->addItem(QString::fromStdString(g.name), g.id);
    }
    combo->setCurrentIndex(std::max(0, combo->findData(m_session.region_group(r))));
    combos.push_back(combo);
    form->addRow(regionCount == 1 ? tr("Points auto-track finds go to") : tr("Region %1 points go to").arg(r + 1), combo);
  }
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  form->addRow(buttons);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  if (dialog.exec() == QDialog::Accepted) {
    for (std::size_t r = 0; r < combos.size(); ++r) {
      (void)m_session.set_region_group(r, combos[r]->currentData().toInt());
    }
  }
}

void MainWindow::refineSolve(bool holdLensSetup) {
  if (m_busy || !m_session.has_sequence()) {
    return;
  }
  // Refine follows the Solve panel's camera settings (lens centre, pixel aspect), as a solve does.
  const librecam::CameraStates camera = pipelineOptionsFor(m_solvePanel->choices()).camera;
  startJob([this, camera, holdLensSetup](const librecam::Session::Progress& progress) -> JobResult {
    progress("refining", 0.0);
    const auto done = m_session.refine(&m_cancel, camera, progress, holdLensSetup);
    if (!done.ok()) {
      return {false, librecam::is_cancelled(done.error()) ? cancelledText() : QString::fromStdString(done.error().message)};
    }
    return {true, tr("refined: %1 frames, %2 points, RMS %3 px (the world stays where it was)")
                      .arg(done.value().frames)
                      .arg(done.value().points)
                      .arg(done.value().rms_px, 0, 'f', 3)};
  }, true, holdLensSetup ? tr("Refining with this lens setup") : tr("Refining the solve"));
}

void MainWindow::trackAndSolve() {
  startStep(true, true);
}

void MainWindow::chooseAndTrack(bool solve) {
  if (m_busy || !m_session.has_sequence()) {
    startStep(true, solve);  // reports why nothing happens, as before
    return;
  }
  // A marquee or lasso region is tracked the built-in way only: RoMaV2 is offered for whole-plate autotracking, and
  // only in a build that has it switched on (LIBRECAM_ENABLE_ROMAV2).
  constexpr bool kOfferRomaV2 = LIBRECAM_ROMAV2 != 0;
  if (!kOfferRomaV2 || m_session.autotrack_region().size() >= 3) {
    startStep(true, solve);
    return;
  }
  QDialog dialog(this);
  dialog.setWindowTitle(solve ? tr("Track and Solve") : tr("Track"));
  auto* layout = new QVBoxLayout(&dialog);
  layout->addWidget(new QLabel(tr("Autotrack the plate with LibreCam's own tracker, or with RoMaV2 (a dense neural matcher, "
                                  "run in your own Python; best on a CUDA GPU)."), &dialog));
  auto* form = new QFormLayout();
  QSettings saved;
  auto* python = new QLineEdit(romaV2Python(), &dialog);
  python->setToolTip(tr("The Python that can import romav2 and torch. See docs/user/romav2.md to install it."));
  form->addRow(tr("RoMaV2 Python:"), python);
  auto* quality = new QComboBox(&dialog);
  quality->addItem(tr("Precise (two passes, checked both ways)"), "precise");
  quality->addItem(tr("Base"), "base");
  quality->addItem(tr("Fast"), "fast");
  quality->addItem(tr("Turbo (coarse)"), "turbo");
  quality->setCurrentIndex(std::max(0, quality->findData(saved.value("romav2/setting", "precise").toString())));
  form->addRow(tr("RoMaV2 quality:"), quality);
  layout->addLayout(form);
  const QString script = findRomaV2Script();
  if (script.isEmpty()) {
    layout->addWidget(new QLabel(tr("The RoMaV2 bridge (librecam_romav2.py) was not found next to LibreCam."), &dialog));
  }
  auto* buttons = new QDialogButtonBox(&dialog);
  QPushButton* builtIn = buttons->addButton(solve ? tr("Track and Solve") : tr("Track"), QDialogButtonBox::AcceptRole);
  QPushButton* roma = buttons->addButton(solve ? tr("Track with RoMaV2 and Solve") : tr("Track with RoMaV2"),
                                         QDialogButtonBox::AcceptRole);
  buttons->addButton(QDialogButtonBox::Cancel);
  roma->setEnabled(!script.isEmpty());
  builtIn->setDefault(true);
  QPushButton* chosen = nullptr;
  connect(buttons, &QDialogButtonBox::clicked, &dialog, [&](QAbstractButton* b) {
    chosen = qobject_cast<QPushButton*>(b);
    if (chosen == builtIn || chosen == roma) {
      dialog.accept();
    } else {
      dialog.reject();
    }
  });
  layout->addWidget(buttons);
  if (dialog.exec() != QDialog::Accepted || chosen == nullptr) {
    return;
  }
  if (chosen == builtIn) {
    startStep(true, solve);
    return;
  }
  saved.setValue("romav2/python", python->text().trimmed());
  saved.setValue("romav2/setting", quality->currentData().toString());
  RomaV2Options options;
  options.python = python->text().trimmed();
  options.script = script;
  options.setting = quality->currentData().toString().toStdString();
  options.target = m_settings.max_active;
  options.min_distance_px = m_settings.min_distance_px;
  options.min_track_length = m_settings.min_track_length;
  startStep(true, solve, std::move(options));
}

void MainWindow::startStep(bool track, bool solve, std::optional<RomaV2Options> roma) {
  // How to solve is read from the Solve panel when the step starts.
  const SolveChoices choices = m_solvePanel->choices();
  if (!m_busy) {
    pushCameraEntry();
    pushDistortionSetup();  // the solve's lens step starts from what the Distortion page says
    // The squeeze comes before the focal length (the focal length given is the vertical one; fx follows from it).
    // A ratio chosen in the panel is the user's; "detect" hands it back to the solve unless the file gave one.
    const librecam::Session::SqueezeEntry current = m_session.squeeze();
    if (choices.squeeze > 0.0) {
      if (std::abs(current.value - choices.squeeze) > 1e-9) {
        m_session.set_squeeze(choices.squeeze, "user");
      }
    } else if (current.source == "user") {
      m_session.set_squeeze(1.0, "default", 0.0);
    }
  }
  if (solve && !m_busy) {
    if (choices.focal_approximate && choices.known_focal_px > 0.0) {
      m_session.set_approximate_focal(choices.known_focal_px);  // a starting value the solve may move
    } else {
      m_session.set_known_focal(choices.known_focal_px);  // 0 (unknown) releases a focal length typed earlier
    }
  }
  startJob([this, track, solve, choices, roma](const librecam::Session::Progress& progress) -> JobResult {
    QString message;
    if (track) {
      const auto tracked = roma ? m_session.track_dense(romaV2Matcher(*roma), roma->min_track_length, progress, &m_cancel)
                                : m_session.track(m_settings, 0, progress, &m_cancel);
      if (!tracked.ok()) {
        return {false, librecam::is_cancelled(tracked.error()) ? cancelledText()
                                                                : QString::fromStdString(tracked.error().message)};
      }
      if (tracked.value().cancelled) {
        // Stopped where it was: what had been tracked is kept, and a solve does not follow.
        return {true, tr("stopped: %1 tracks kept (the checks after the forward run were skipped)")
                          .arg(tracked.value().tracks)};
      }
      message = roma ? tr("%1 tracks (RoMaV2)").arg(tracked.value().tracks) : tr("%1 tracks").arg(tracked.value().tracks);
      if (tracked.value().discarded_trial > 0) {
        message += tr(" (%1 candidates dropped in the short trial)").arg(tracked.value().discarded_trial);
      }
      if (tracked.value().on_other_picture > 0) {
        message += tr(" (%1 followed on a band-pass or edge picture)").arg(tracked.value().on_other_picture);
      }
      if (tracked.value().moving > 0) {
        message += tr(" (%1 on moving objects switched off, kept)").arg(tracked.value().moving);
      }
      if (tracked.value().extended_back > 0 || tracked.value().rejected > 0) {
        message += tr(" (%1 frames added going back, %2 points switched off as unreliable)")
                       .arg(tracked.value().extended_back)
                       .arg(tracked.value().rejected);
      }
    }
    if (solve) {
      // First, tracks that move by themselves (people, cars) are switched off, so the camera is
      // solved from the static scene. They are kept, and a track switched back on stays on.
      if (choices.deactivate_moving) {
        progress("moving", -1.0);
        const auto moving = m_session.deactivate_moving_tracks(&m_cancel);
        if (moving.ok()) {
          const int n = moving.value().whole + moving.value().partial;
          message += message.isEmpty() ? QString() : QStringLiteral("; ");
          message += n > 0 ? tr("%1 moving-object track(s) switched off").arg(n) : tr("no moving objects found");
        } else if (librecam::is_cancelled(moving.error())) {
          return {false, cancelledText()};
        }
      }
      progress("solving", -1.0);
      librecam::PipelineOptions options = pipelineOptionsFor(choices);
      options.cancel = &m_cancel;
      options.progress = progress;
      auto solved = m_session.solve(options, choices.fit_lens);
      if (!solved.ok() && track && !librecam::is_cancelled(solved.error()) &&
          solved.error().message.find("no_initial_pair") != std::string::npos) {
        // Too few tracks to start the solve from. Tracking more is what the message asks for, and it is safe (the
        // tracks already made are kept): once, with a target of at least 100 features, then solve again.
        const int more = std::max(100, 2 * m_target);
        librecam::track::AutotrackSettings wider = m_settings;
        const librecam::track::AutotrackSettings sized = librecam::track::autotrack_settings_for(
            m_session.project().camera.image_width, m_session.project().camera.image_height, more);
        wider.max_active = sized.max_active;
        wider.min_active = sized.min_active;
        progress("tracking", -1.0);
        const auto again = m_session.track(wider, 1, progress, &m_cancel);
        if (again.ok() && !again.value().cancelled) {
          message += tr("; too few tracks to start the solve: tracked again for %1 features (%2 tracks)")
                         .arg(more)
                         .arg(again.value().tracks);
          progress("solving", -1.0);
          solved = m_session.solve(options, choices.fit_lens);
        }
      }
      if (!solved.ok()) {
        return {false, librecam::is_cancelled(solved.error()) ? cancelledText()
                                                               : QString::fromStdString(solved.error().message)};
      }
      message += tr("%1solved %2/%3 frames, %4 points, RMS %5 px")
                     .arg(message.isEmpty() ? QString() : QStringLiteral("; "))
                     .arg(solved.value().registered_frames)
                     .arg(solved.value().frames)
                     .arg(solved.value().points)
                     .arg(solved.value().rms_px, 0, 'f', 3);
      for (const std::string& note : solved.value().notes) {
        if (note.starts_with("lens profile skipped")) {
          message += QStringLiteral("; ") + QString::fromStdString(note);
        }
      }
      if (solved.value().lens == "profile") {
        message += tr("; lens profile moved %1 sigma%2")
                       .arg(solved.value().lens_profile_deviation, 0, 'f', 1)
                       .arg(solved.value().lens_profile_deviation > 1.0 ? tr(" (stale for this shot)") : QString());
      }
    }
    return {true, message};
  }, true, roma ? (solve ? tr("Tracking with RoMaV2 and solving") : tr("Tracking with RoMaV2"))
              : solve && track ? tr("Tracking and solving") : solve ? tr("Solving") : tr("Tracking"));
}

void MainWindow::startJob(Work work, bool modal, const QString& title) {
  if (m_busy || !m_session.has_sequence()) {
    emit stepFinished(false, tr("busy or no sequence open"));
    return;
  }
  m_cancel = false;
  // Every step runs in a window on top with its progress, how long is left and Cancel (asked for: any long-running
  // step). A quick one never shows it (see setBusy).
  (void)modal;
  m_modalJob = true;
  m_modalTitle = title.isEmpty() ? tr("Working") : title;
  m_stageShown.clear();
  m_stageFraction = -1.0;
  m_stageStarted = std::chrono::steady_clock::now();
  setBusy(true);
  note("job.start");
  const auto started = std::chrono::steady_clock::now();
  // The first stage the job names ("tracking", "solving", ...), kept for the flight recorder.
  auto firstStage = std::make_shared<std::string>();
  // The worker owns the session while it runs; the UI reads it again once it has finished.
  m_worker = QThread::create([this, work = std::move(work), started, firstStage] {
    const librecam::Session::Progress progress = [this, firstStage](const std::string& stage, double f) {
      if (firstStage->empty()) {
        *firstStage = stage;  // only this thread writes it, before the result is handed back
      }
      QMetaObject::invokeMethod(
          this, [this, stage, f] { emit progressed(QString::fromStdString(stage), f); }, Qt::QueuedConnection);
    };
    JobResult result;
    try {
      result = work(progress);
    } catch (const std::exception& e) {
      // A library failure (out of memory, a bad file) must not take the window and unsaved work down.
      result = {false, tr("internal error: %1; the project was not changed by this step if it says cancelled, otherwise save and restart").arg(QString::fromUtf8(e.what()))};
    } catch (...) {
      result = {false, tr("internal error (unknown); save and restart")};
    }
    const long long ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - started).count();
    QMetaObject::invokeMethod(
        this,
        [this, result, ms, firstStage] {
          setBusy(false);
          note("job.done", {{"ok", result.ok},
                            {"ms", ms},
                            {"stage", *firstStage},
                            {"cancelled", result.message == cancelledText()},
                            {"trackers", m_session.project().trackers.size()},
                            {"poses", m_session.project().poses.size()},
                            {"points", m_session.project().points.size()},
                            {"rms_px", m_session.solve_versions().empty() ? -1.0 : m_session.solve_versions().back().rms_px}});
          statusLine(result.message);
          showFrame(m_slider->value());
          refreshPanels();
          if (const auto squeeze = m_session.squeeze(); squeeze.source == "detected") {
            m_solvePanel->setSqueeze(squeeze.value, QStringLiteral("detected"));  // found in the tracks by the solve
          }
          emit stepFinished(result.ok, result.message);
        },
        Qt::QueuedConnection);
  });
  connect(m_worker, &QThread::finished, m_worker, &QObject::deleteLater);
  connect(m_worker, &QObject::destroyed, this, [this] { m_worker = nullptr; });
  m_worker->start();
}

void MainWindow::openSequenceDialog() {
  if (m_busy) {
    return;
  }
  const QString path = QFileDialog::getOpenFileName(this, tr("Open image sequence (any frame)"));
  if (path.isEmpty()) {
    return;
  }
  std::pair<int, int> range{0, 0};
  QString inputSpace;
  if (!rangeDialog(path, true, range, inputSpace, nullptr)) {
    return;
  }
  if (!confirmLeave(tr("open another sequence"))) {
    return;
  }
  openSequence(path, range, inputSpace);
}

bool MainWindow::rangeDialog(const QString& spec, bool loading, std::pair<int, int>& range,
                             QString& inputSpace, bool* extend) {
  const auto whole = librecam::Session::probe_range(spec.toStdString());
  if (!whole.ok()) {
    statusLine(QString::fromStdString(whole.error().message));
    return false;
  }
  QDialog dialog(this);
  dialog.setWindowTitle(loading ? tr("Load sequence") : tr("Sequence frame range"));
  auto* form = new QFormLayout(&dialog);
  form->addRow(new QLabel(tr("The files run from frame %1 to %2. Leave out a slate or handles here; "
                             "the range can be changed later without losing the tracks.")
                              .arg(whole.value().first)
                              .arg(whole.value().second)));
  auto* first = new QSpinBox(&dialog);
  auto* last = new QSpinBox(&dialog);
  for (QSpinBox* s : {first, last}) {
    s->setRange(whole.value().first, whole.value().second);
  }
  first->setValue(loading ? whole.value().first : m_session.first_frame());
  last->setValue(loading ? whole.value().second : m_session.last_frame());
  form->addRow(tr("First frame"), first);
  form->addRow(tr("Last frame"), last);
  QComboBox* space = nullptr;
  if (loading) {
    space = new QComboBox(&dialog);
    for (int i = 0; i < m_inputCombo->count(); ++i) {
      space->addItem(m_inputCombo->itemText(i));
    }
    space->setToolTip(tr("What the plate's pixel values are encoded as; it can be changed any time "
                         "from the toolbar"));
    std::string guess = holds_linear_light(spec.toStdString()) ? m_display.linear_input_space()
                                                                : m_display.default_input_space();
    // A file that names its own colour space (an EXR's colorInteropID, for example) is taken at its word.
    if (auto source = librecam::open_image_source(spec.toStdString()); source.ok()) {
      if (const auto first = source.value()->frame(source.value()->first_frame()); first.ok()) {
        if (const std::string named = m_display.input_space_for_interop(interop_id_of(first.value()->metadata));
            !named.empty()) {
          guess = named;
        }
      }
    }
    space->setCurrentText(QString::fromStdString(guess));
    form->addRow(tr("Colour space"), space);
  }
  QCheckBox* grow = nullptr;
  if (extend != nullptr) {
    grow = new QCheckBox(tr("Extend the tracks into frames that are added"), &dialog);
    grow->setChecked(true);
    form->addRow(grow);
  }
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  form->addRow(buttons);
  if (dialog.exec() != QDialog::Accepted) {
    return false;
  }
  range = {std::min(first->value(), last->value()), std::max(first->value(), last->value())};
  if (space != nullptr) {
    inputSpace = space->currentText();
  }
  if (extend != nullptr) {
    *extend = grow->isChecked();
  }
  return true;
}

void MainWindow::frameRangeDialog() {
  if (m_busy || !m_session.has_sequence()) {
    return;
  }
  std::pair<int, int> range{m_session.first_frame(), m_session.last_frame()};
  QString unused;
  bool extend = true;
  if (!rangeDialog(QString::fromStdString(m_session.sequence_spec().string()), false, range, unused, &extend)) {
    return;
  }
  setFrameRange(range.first, range.second, extend);
}

bool MainWindow::setFrameRange(int first, int last, bool extend) {
  if (m_busy || !m_session.has_sequence()) {
    return false;
  }
  const int oldFirst = m_session.first_frame();
  const int oldLast = m_session.last_frame();
  m_prefetch->stop();  // the worker reads the session; settle it before the session changes
  const auto changed = m_session.set_frame_range(first, last);
  if (!changed.ok()) {
    statusLine(QString::fromStdString(changed.error().message));
    startPrefetch();
    return false;
  }
  rangeChanged();
  const bool grew = m_session.first_frame() < oldFirst || m_session.last_frame() > oldLast;
  if (extend && grew && !m_session.project().trackers.empty()) {
    extendTracks();
  } else {
    statusLine(tr("frames %1 to %2").arg(m_session.first_frame()).arg(m_session.last_frame()));
  }
  return true;
}

void MainWindow::rangeChanged() {
  const int lo = m_session.first_frame();
  const int hi = m_session.last_frame();
  if (m_playTimer->isActive()) {
    stopPlay();
  }
  m_in = m_out = -1;  // the work range belonged to the old frames
  m_timeline->setWorkRange(std::nullopt);
  syncRangeSpins();
  m_slider->setRange(lo, hi);
  m_timeline->setRange(lo, hi);
  const int frame = std::clamp(m_slider->value(), lo, hi);
  m_slider->setValue(frame);
  startPrefetch();
  showFrame(frame);
  refreshPanels();
}

void MainWindow::retrackWithCamera() {
  startJob([this](const librecam::Session::Progress& progress) -> JobResult {
    const auto recovered = m_session.retrack_with_camera(progress, &m_cancel);
    if (!recovered.ok()) {
      return {false, librecam::is_cancelled(recovered.error()) ? cancelledText()
                                                                : QString::fromStdString(recovered.error().message)};
    }
    return {true, recovered.value() > 0
                      ? tr("%1 frames recovered from where the camera says the points are; solve again to use them")
                            .arg(recovered.value())
                      : tr("no lost frames could be recovered with the camera")};
  });
}

void MainWindow::extendTracks() {
  startJob([this](const librecam::Session::Progress& progress) -> JobResult {
    const bool wasSolved = m_session.project().poses.size() >= 2 && m_session.project().points.size() >= 4;
    const auto extended = m_session.extend_trackers(progress, &m_cancel);
    if (!extended.ok()) {
      return {false, librecam::is_cancelled(extended.error()) ? cancelledText()
                                                               : QString::fromStdString(extended.error().message)};
    }
    QString message = tr("tracks extended by %1 frames in all").arg(extended.value());
    if (!wasSolved) {
      return {true, message + tr("; solve to get the camera")};
    }
    if (extended.value() == 0) {
      return {true, message};
    }
    // A working camera guides the new one: the solve is carried into the new frames from it.
    progress("solving", -1.0);
    const auto solved = m_session.extend_solve(&m_cancel);
    if (!solved.ok()) {
      return {false, message + tr("; the camera was not extended (%1); the earlier solve is kept")
                         .arg(librecam::is_cancelled(solved.error())
                                  ? tr("cancelled")
                                  : QString::fromStdString(solved.error().message))};
    }
    message += tr("; camera extended: %1/%2 frames solved, RMS %3 px")
                   .arg(solved.value().registered_frames)
                   .arg(solved.value().frames)
                   .arg(solved.value().rms_px, 0, 'f', 3);
    for (const std::string& note : solved.value().notes) {
      if (note.starts_with("the earlier camera moved")) {
        message += QStringLiteral("; ") + QString::fromStdString(note);
      }
    }
    return {true, message};
  });
}

void MainWindow::openProjectDialog() {
  if (m_busy || !confirmLeave(tr("open another project"))) {
    return;
  }
  const QString path = QFileDialog::getOpenFileName(this, tr("Open project"), m_projectPath, "*.json");
  if (!path.isEmpty()) {
    openProject(path);
  }
}

bool MainWindow::openProject(const QString& path) {
  if (m_busy) {
    return false;
  }
  m_prefetch->stop();
  const std::filesystem::path before = m_session.sequence_spec();
  const auto loaded = m_session.load(path.toStdString());
  note("project.load", {{"ok", loaded.ok()},
                        {"trackers", m_session.project().trackers.size()},
                        {"poses", m_session.project().poses.size()}});
  if (!loaded.ok()) {
    statusLine(QString::fromStdString(loaded.error().message));
    startPrefetch();
    return false;
  }
  if (m_session.sequence_spec() != before) {
    m_store.clear();  // another plate: the frames held are not its frames (the same plate keeps its cache)
  }
  m_valueUndo->clear();
  m_projectPath = path;
  m_backedUp = false;
  addRecent(path);
  {
    // The sensor and lens entered earlier come back into the Solve panel (the width first: the focal length in
    // pixels is worked out from it).
    const librecam::Session::CameraEntry entry = m_session.camera_entry();
    m_solvePanel->setImageWidth(m_session.project().camera.image_width);
    m_solvePanel->setSensorMm(entry.sensor_width_mm, entry.sensor_height_mm);
    m_solvePanel->setFocalMm(entry.focal_mm, entry.approximate);
    const librecam::Session::SqueezeEntry squeeze = m_session.squeeze();
    m_solvePanel->setSqueeze(squeeze.value, QString::fromStdString(squeeze.source));
  }
  {
    // And the rough lens and the term states of the Distortion page.
    const librecam::Session::DistortionSetup setup = m_session.distortion_setup();
    DistortionChoices choices;
    choices.model = QString::fromStdString(setup.model);
    choices.start = setup.start;
    choices.states = setup.states;
    m_distortionPanel->setChoices(choices);
  }
  {
    // The tracking options came back with the project: the panel shows them.
    const librecam::TrackingOptions& o = m_session.tracking_options();
    m_workflow->setTrackingOptions(o.reacquire, o.backward_pass);
    m_workflow->setPatternUpdate(o.pattern_update, o.update_period, o.regrab_below);
    m_robust = o.robust;
    m_blurAware = o.blur_aware;
    m_bestPicture = o.best_picture;
    m_workflow->setMatching(m_robust, m_blurAware, m_bestPicture);
    // And the picture the tracker sees: the selector, the switch and the levels show the session's.
    const librecam::ProxySpec& spec = m_session.tracking_image();
    bool adjusted = false;
    const int kind = librecam::Session::picture_kind(spec, &adjusted);
    const double scale = std::max(1.0, m_session.project().camera.image_width / 1920.0);
    WorkflowPanel::ImageLevels levels = m_workflow->imageLevels();
    levels.black = spec.black;
    levels.white = spec.white;
    levels.gamma = spec.gamma;
    levels.contrast = spec.contrast;
    if (kind == 4) {
      levels.soften = spec.low_sigma_px / scale;
      levels.blur = spec.high_sigma_px / scale;
    } else if (kind == 5) {
      levels.blur = spec.low_sigma_px / (0.375 * scale);
    }
    m_workflow->setImageLevels(levels);
    m_altImage = kind;
    m_altActive = adjusted;
    syncImageUi();
  }
  // The footage the project was saved with comes back with it.
  const auto& note = m_session.project().provenance;
  if (note.contains("sequence") && note["sequence"].is_object()) {
    const auto& seq = note["sequence"];
    const QString spec = QString::fromStdString(seq.value("spec", std::string()));
    std::optional<std::pair<int, int>> range;
    if (seq.contains("first") && seq.contains("last")) {
      range = std::make_pair(seq.value("first", 0), seq.value("last", 0));
    }
    if (!spec.isEmpty() && openSequence(spec, range, QString::fromStdString(seq.value("input_space", std::string())), true)) {
      // The depth pass saved with it: said, since its overlay starts hidden; or why it could not be opened.
      QString depth;
      if (m_session.depth_pass() != nullptr) {
        depth = tr("; its depth pass is loaded (View > Depth pass on the plate shows it)");
      } else if (!m_session.depth_pass_problem().empty()) {
        depth = tr("; its depth pass could not be opened: %1").arg(QString::fromStdString(m_session.depth_pass_problem()));
      }
      statusLine(tr("opened %1 with its footage (%2)%3").arg(QFileInfo(path).fileName(), QDir::toNativeSeparators(spec), depth));
      markSaved();
      return true;
    }
    // openSequence said why in the status bar; the project itself is loaded.
    statusLine(tr("project loaded, but its footage could not be opened (%1): %2. File > Relink Footage... finds it")
                               .arg(QDir::toNativeSeparators(spec), m_statusLabel->text()));
    // Offer to find it now. Not modal: nothing waits on the answer (an automated run carries on).
    auto* ask = new QMessageBox(QMessageBox::Question, tr("Footage not found"),
                                tr("The footage this project was saved with is not at\n%1\n\nFind it now?")
                                    .arg(QDir::toNativeSeparators(spec)),
                                QMessageBox::Yes | QMessageBox::No, this);
    ask->setAttribute(Qt::WA_DeleteOnClose);
    connect(ask, &QMessageBox::finished, this, [this](int answer) {
      if (answer == QMessageBox::Yes) {
        relinkFootage();
      }
    });
    ask->open();
  } else {
    statusLine(tr("project loaded; it was saved without a footage note, so open its sequence (File > Open Sequence) "
                              "to see the tracks"));
  }
  refreshPanels();
  markSaved();
  return true;
}

void MainWindow::relinkFootage() {
  if (m_busy) {
    return;
  }
  // Where the footage was, its range and colour space, from the project's note (or the plate open now).
  QString was = m_session.has_sequence() ? QString::fromStdWString(m_session.sequence_spec().wstring()) : QString();
  std::optional<std::pair<int, int>> range;
  QString inputSpace;
  const auto& note = m_session.project().provenance;
  if (note.contains("sequence") && note["sequence"].is_object()) {
    const auto& seq = note["sequence"];
    if (was.isEmpty()) {
      was = QString::fromStdString(seq.value("spec", std::string()));
    }
    if (seq.contains("first") && seq.contains("last")) {
      range = std::make_pair(seq.value("first", 0), seq.value("last", 0));
    }
    inputSpace = QString::fromStdString(seq.value("input_space", std::string()));
  }
  if (m_session.has_sequence()) {
    range = std::make_pair(m_session.first_frame(), m_session.last_frame());
  }
  if (was.isEmpty() && m_session.project().trackers.empty()) {
    statusLine(tr("Open a project first: relinking points its footage somewhere new"));
    return;
  }
  // Start where the footage was, or the nearest folder above it that still exists, or beside the project.
  QString start = m_projectPath.isEmpty() ? QString() : QFileInfo(m_projectPath).absolutePath();
  for (QDir dir = QFileInfo(was).dir(); !was.isEmpty(); ) {
    if (dir.exists()) {
      start = dir.absolutePath();
      break;
    }
    if (!dir.cdUp()) {
      break;
    }
  }
  const QString name = QFileInfo(was).fileName();
  const QString path = QFileDialog::getOpenFileName(
      this, name.isEmpty() ? tr("Relink footage: pick any frame of the sequence")
                           : tr("Relink footage: pick any frame of the sequence (was %1)").arg(name),
      start);
  if (path.isEmpty()) {
    return;
  }
  if (openSequence(path, range, inputSpace, true)) {
    statusLine(tr("footage relinked to %1; save the project to keep it").arg(QDir::toNativeSeparators(path)));
    updateTitle();
  }
  // Otherwise openSequence said why (another size, no frames in the range): the project is as it was.
}

void MainWindow::markSaved() {
  m_session.set_input_space(m_inputCombo->currentText().toStdString());
  m_savedFingerprint = m_session.has_sequence() ? m_session.save_fingerprint() : 0;
  updateTitle();
}

bool MainWindow::saveProjectTo(const QString& path) {
  pushCameraEntry();
  m_session.set_input_space(m_inputCombo->currentText().toStdString());
  // A copy of what is there now, kept in "<file>.backups" (the newest twenty, at most one every five minutes): an
  // autosave writes over the project every few seconds, and this is what a bad step can be undone from.
  if (const auto kept = librecam::Session::back_up_project_file(std::filesystem::path(path.toStdWString()),
                                                                std::chrono::system_clock::now());
      !kept.ok()) {
    statusLine(tr("no backup was made: %1").arg(QString::fromStdString(kept.error().message)));
  }
  const auto saved = m_session.save(path.toStdString());
  note("project.save", {{"ok", saved.ok()}});
  if (!saved.ok()) {
    statusLine(QString::fromStdString(saved.error().message));
    return false;
  }
  if (path != m_projectPath) {
    m_backedUp = false;
  }
  m_projectPath = path;
  addRecent(path);
  markSaved();
  statusLine(tr("saved %1").arg(QDir::toNativeSeparators(path)));
  return true;
}

void MainWindow::saveProject() {
  if (m_busy) {
    return;
  }
  if (m_projectPath.isEmpty()) {
    saveProjectDialog();
  } else {
    saveProjectTo(m_projectPath);  // over the file in use, with no question
  }
}

void MainWindow::saveProjectDialog() {
  if (m_busy) {
    return;
  }
  const QString path = QFileDialog::getSaveFileName(this, tr("Save project as"), m_projectPath, "*.json");
  if (!path.isEmpty()) {
    saveProjectTo(path.endsWith(QLatin1String(".json"), Qt::CaseInsensitive) ? path : path + QStringLiteral(".json"));
  }
}

void MainWindow::saveNextVersion() {
  if (m_busy) {
    return;
  }
  if (m_projectPath.isEmpty()) {
    saveProjectDialog();  // nothing to version yet: name it first
    return;
  }
  const QFileInfo current(m_projectPath);
  const QDir folder = current.absoluteDir();
  const std::string next = librecam::next_version_name(
      current.fileName().toStdString(),
      [&folder](const std::string& name) { return folder.exists(QString::fromStdString(name)); });
  saveProjectTo(folder.absoluteFilePath(QString::fromStdString(next)));
}

bool MainWindow::loadLensProfile(const QString& path) {
  if (m_busy) {
    return false;
  }
  const auto loaded = librecam::load_lens_profile_with_sigma(path.toStdString());
  if (!loaded.ok()) {
    statusLine(QString::fromStdString(loaded.error().message));
    return false;
  }
  m_session.set_lens_profile(loaded.value().lens, loaded.value().sigma);
  statusLine(tr("lens profile loaded; Solve (S) uses it as a starting point and may adjust it"));
  return true;
}

void MainWindow::setUndistorted(bool on) {
  m_undistortAction->setChecked(on);
}

void MainWindow::pushDistortionSetup() {
  const DistortionChoices c = m_distortionPanel->choices();
  librecam::Session::DistortionSetup setup;
  setup.model = c.model.toStdString();
  setup.start = c.start;
  setup.states = c.states;
  m_session.set_distortion_setup(setup);
}

void MainWindow::adjustDistortion(bool thorough) {
  if (m_busy) {
    return;
  }
  if (m_session.project().poses.empty() || m_session.project().points.empty()) {
    statusLine(tr("Solve the camera first: the distortion is adjusted from the solved tracks"));
    return;
  }
  pushDistortionSetup();
  m_distortionPanel->clearAttempts();
  startJob([this, thorough](const librecam::Session::Progress& progress) -> JobResult {
    const auto fitted = m_session.fit_distortion(
        [this, thorough, progress](const librecam::DistortionAttempt& a) {
          QMetaObject::invokeMethod(this, [this, a] { m_distortionPanel->addAttempt(a); }, Qt::QueuedConnection);
          if (progress) {
            progress(tr("Attempt %1, best deviation %2 px").arg(a.number).arg(a.best_rms_px, 0, 'f', 3).toStdString(),
                     -1.0);
          }
        },
        &m_cancel, thorough);
    if (!fitted.ok()) {
      return {false, librecam::is_cancelled(fitted.error()) ? cancelledText() : QString::fromStdString(fitted.error().message)};
    }
    const librecam::DistortionAdjustResult& r = fitted.value();
    QMetaObject::invokeMethod(
        this, [this, check = r.check] { m_distortionPanel->showCheck(check); }, Qt::QueuedConnection);
    return {true, tr("%1: deviation %2 px with the lens, %3 px with none (%4 attempts)")
                      .arg(r.cancelled ? tr("distortion adjustment stopped, best so far kept") : tr("distortion adjusted"))
                      .arg(r.rms_px, 0, 'f', 3)
                      .arg(r.rms_pinhole_px, 0, 'f', 3)
                      .arg(r.attempts.size())};
  }, true, thorough ? tr("Thorough distortion adjustment") : tr("Distortion adjustment"));  // on top, with Cancel
}

void MainWindow::checkDistortion() {
  if (m_busy) {
    return;
  }
  startJob([this](const librecam::Session::Progress& progress) -> JobResult {
    progress("checking", 0.0);
    const auto c = m_session.distortion_check(&m_cancel, progress);
    QMetaObject::invokeMethod(
        this,
        [this, c] {
          if (c.ok()) {
            m_distortionPanel->showCheck(c.value());
          } else {
            m_distortionPanel->showCheckMessage(QString::fromStdString(c.error().message));
          }
        },
        Qt::QueuedConnection);
    if (!c.ok()) {
      return {false, librecam::is_cancelled(c.error()) ? cancelledText() : QString::fromStdString(c.error().message)};
    }
    return {true, tr("the lens was checked against the tracks")};
  }, true, tr("Checking the lens against the tracks"));
}

void MainWindow::refineWithLensSetup() {
  if (m_busy) {
    return;
  }
  if (m_session.project().poses.empty() || m_session.project().points.empty()) {
    statusLine(tr("Solve the camera first: Refine works on a solve that is there"));
    return;
  }
  pushDistortionSetup();
  refineSolve(true);
}

void MainWindow::saveLensDialog() {
  const auto& lens = m_session.project().lens;
  if (!lens) {
    statusLine(tr("There is no lens to save yet: solve or adjust the distortion first"));
    return;
  }
  QString path = QFileDialog::getSaveFileName(this, tr("Save lens"), {}, tr("Lens (*.json)"));
  if (path.isEmpty()) {
    return;
  }
  if (!path.endsWith(QStringLiteral(".json"), Qt::CaseInsensitive)) {
    path += QStringLiteral(".json");
  }
  pushDistortionSetup();
  librecam::LensProfile p;
  p.model_id = lens->model;
  p.model_version = lens->version;
  p.parameters = lens->params;
  p.provenance = lens->source == librecam::ParamSource::kKnown    ? librecam::Provenance::kMeasured
                 : lens->source == librecam::ParamSource::kSolved ? librecam::Provenance::kSolved
                                                                  : librecam::Provenance::kEstimated;
  const librecam::Session::DistortionSetup setup = m_session.distortion_setup();
  if (setup.states.size() == lens->params.size()) {
    p.extra["librecam_term_states"] = setup.states;  // 0 fixed, 1 fine adjust, 2 unknown
  }
  const librecam::CameraDef& cam = m_session.project().camera;
  p.extra["librecam_plate"] = {{"width", cam.image_width}, {"height", cam.image_height}, {"fx_px", cam.fx}, {"fy_px", cam.fy}};
  const auto saved = librecam::save_lens_profile(path.toStdString(), p);
  statusLine(saved.ok() ? tr("lens saved to %1").arg(QDir::toNativeSeparators(path))
                        : QString::fromStdString(saved.error().message));
}

void MainWindow::loadLensDialog() {
  if (m_busy) {
    return;
  }
  const QString path = QFileDialog::getOpenFileName(this, tr("Load lens"), {}, tr("Lens (*.json)"));
  if (path.isEmpty()) {
    return;
  }
  const auto loaded = librecam::load_lens_profile_with_sigma(path.toStdString());
  if (!loaded.ok()) {
    statusLine(QString::fromStdString(loaded.error().message));
    return;
  }
  const librecam::ProjectLens& lens = loaded.value().lens;
  if (const auto used = m_session.use_lens(lens); !used.ok()) {
    statusLine(QString::fromStdString(used.error().message));
    return;
  }
  m_session.set_lens_profile(lens, loaded.value().sigma);  // a solve from scratch starts from it too
  librecam::Session::DistortionSetup setup = m_session.distortion_setup();
  setup.model = lens.model;
  setup.start = lens.params;
  std::vector<int> states;
  if (const auto file = librecam::load_lens_profile(path.toStdString()); file.ok()) {
    const auto it = file.value().extra.find("librecam_term_states");
    if (it != file.value().extra.end() && it->is_array()) {
      for (const auto& v : *it) {
        states.push_back(v.is_number_integer() ? std::clamp(v.get<int>(), 0, 2) : 0);
      }
    }
  }
  if (states.size() != lens.params.size()) {
    states.assign(lens.params.size(), 0);  // no states saved: the lens as it is, every term held
  }
  setup.states = std::move(states);
  m_session.set_distortion_setup(setup);
  DistortionChoices choices;
  choices.model = QString::fromStdString(setup.model);
  choices.start = setup.start;
  choices.states = setup.states;
  m_distortionPanel->setChoices(choices);
  showFrame(m_slider->value());
  refreshPanels();
  statusLine(tr("lens loaded from %1: check it against the tracks, then refine with it (or solve from scratch)")
                 .arg(QFileInfo(path).fileName()));
}

void MainWindow::refreshOverscan() {
  const librecam::CameraDef& cam = m_session.project().camera;
  const int w = static_cast<int>(cam.image_width);
  const int h = static_cast<int>(cam.image_height);
  const auto spec = m_session.overscan_spec();
  m_distortionPanel->setPlateSize(w, h);
  m_distortionPanel->setOverscanSpec(spec);
  const librecam::Overscan o = m_session.undistort_overscan();
  // Export shows the same overscan, locked: Automatic as the pixels it comes to.
  librecam::OverscanSpec shown;
  if (spec) {
    shown = *spec;
  } else {
    shown.mode = librecam::OverscanMode::kPixels;
    shown.amount = o.left;
  }
  m_exportPanel->setProjectOverscan(shown);
  if (w <= 0 || h <= 0) {
    m_distortionPanel->setOverscanReadout(tr("Open a plate to see the sizes."));
    return;
  }
  QString text = tr("Undistorted plate: %1 x %2 (left %3, top %4, right %5, bottom %6) for a %7 x %8 plate.")
                     .arg(w + o.left + o.right)
                     .arg(h + o.top + o.bottom)
                     .arg(o.left)
                     .arg(o.top)
                     .arg(o.right)
                     .arg(o.bottom)
                     .arg(w)
                     .arg(h);
  if (!spec && !m_session.project().lens) {
    text += tr(" Automatic: none until there is a lens.");
  }
  if (const auto need = m_session.plate_overscan()) {
    if (o.left < need->left || o.top < need->top || o.right < need->right || o.bottom < need->bottom) {
      text += tr(" Less than the lens needs (left %1, top %2, right %3, bottom %4): the plate's edges are cut off.")
                  .arg(need->left)
                  .arg(need->top)
                  .arg(need->right)
                  .arg(need->bottom);
    }
  }
  m_distortionPanel->setOverscanReadout(text);
}

void MainWindow::refreshDistortion() {
  refreshOverscan();  // automatic overscan follows the lens
  // A squeezed (anamorphic) plate gets the anamorphic lens terms on this page.
  m_distortionPanel->setSqueezed(std::abs(librecam::camera_pixel_aspect(m_session.project().camera) - 1.0) > 1e-9);
  const auto& lens = m_session.project().lens;
  QString text = tr("No lens yet. Solve the camera first.");
  QString detail = tr("Lens from the tracks");
  if (lens) {
    QStringList terms;
    if (auto made = librecam::make_lens_model(lens->model, lens->version);
        made.ok() && made.value()->parameter_count() == static_cast<int>(lens->params.size())) {
      for (int i = 0; i < made.value()->parameter_count(); ++i) {
        const std::string_view term_name = made.value()->parameter_name(i);
        if (!librecam::is_lens_distortion_term(lens->model, term_name)) {
          continue;  // the anamorphic model's other parameters are not distortion terms
        }
        terms << QStringLiteral("%1 %2")
                     .arg(QString::fromStdString(std::string(made.value()->parameter_name(i))))
                     .arg(lens->params[static_cast<std::size_t>(i)], 0, 'f', 4);
      }
    }
    const QString kind = lens->source == librecam::ParamSource::kKnown ? tr("given") : tr("an estimate");
    text = tr("Lens now: %1, %2 (%3)").arg(QString::fromStdString(lens->model), terms.join(QStringLiteral(", ")), kind);
    detail = QString::fromStdString(lens->model);
  }
  m_distortionPanel->setLensNow(text);
  if (m_session.undistort_disk_cache()) {
    updateDiskCacheStatus();  // out of date after a new distortion solve: says so and offers to recache
  }
  // The solved values in the term rows, locked (they are worked out, not typed); none yet: the rows are starting values.
  if (lens) {
    m_distortionPanel->setSolvedLens(QString::fromStdString(lens->model), lens->params);
  } else {
    m_distortionPanel->setSolvedLens({}, {});
  }
  m_workflow->setStep(WorkflowPanel::kDistortion, lens.has_value(), detail);
}

void MainWindow::pushCameraEntry() {
  // The sensor and lens the user typed go to the session, which keeps them with the project and gives them to the
  // exports in place of a guessed sensor.
  librecam::Session::CameraEntry entry;
  entry.sensor_width_mm = m_solvePanel->sensorWidthMm();
  entry.sensor_height_mm = m_solvePanel->sensorHeightMm();
  entry.focal_mm = m_solvePanel->focalMm();
  entry.approximate = m_solvePanel->focalApproximate();
  m_session.set_camera_entry(entry);
}

bool MainWindow::exportTo(const QString& exporterId, const QString& directory) {
  pushCameraEntry();
  if (exporterId == QLatin1String("lens")) {
    // STMaps: which maps, how much overscan, this frame or all of them.
    const std::string kind = m_exportPanel->lensKind();
    if (kind.empty()) {
      statusLine(tr("Tick at least one map to write"));
      return false;
    }
    nlohmann::json lens_settings = {{"kind", kind}, {"overscan", overscanSettings()}, {"name", m_exportPanel->exportName()}};
    if (m_exportPanel->lensSingleFrame()) {
      lens_settings["frames"] = {m_slider->value(), m_slider->value()};
    }
    const auto maps = m_session.export_to("lens", directory.toStdString(), lens_settings);
    if (!maps.ok()) {
      statusLine(QString::fromStdString(maps.error().message));
      return false;
    }
    QStringList names;
    for (const auto& path : maps.value()) {
      if (path.extension() == ".exr") {
        names << QString::fromStdWString(path.filename().wstring());
      }
    }
    statusLine(tr("STMaps written to %1: %2").arg(directory).arg(names.join(QStringLiteral(", "))));
    return true;
  }
  nlohmann::json settings = {{"fps", m_session.fps()},
                             {"scale", m_exportPanel->scale()},
                             {"rotation_order", m_exportPanel->rotationOrder().toStdString()},
                             {"up_axis", m_exportPanel->upAxis()},
                             {"frame_offset", m_exportPanel->frameOffset()},
                             {"geometry", m_exportPanel->withGeometry()},
                             {"keys", m_exportPanel->linearKeys() ? "linear" : "spline"},
                             {"ground_scale", QSettings().value("qc/groundExtent", 1.0).toDouble()},
                             {"ground_lines", QSettings().value("qc/groundLines", 0).toInt()},
                             {"name", m_exportPanel->exportName()}};
  if (m_exportPanel->onlyWorkRange() && (m_in >= 0 || m_out >= 0)) {
    settings["frames"] = {m_in >= 0 ? m_in : m_session.first_frame(), m_out >= 0 ? m_out : m_session.last_frame()};
  }
  // With a lens solved, renders are made undistorted at this overscan (in the EXR data window with the plate camera,
  // or as a bigger image with the _overscan camera; Nuke's render camera and format), matching the STMaps written
  // with it. Each export gets a setup sheet with the values filled in.
  settings["overscan"] = overscanSettings();
  const auto written = m_session.export_to(exporterId.toStdString(), directory.toStdString(), settings);
  note("export", {{"ok", written.ok()}, {"format", exporterId.toStdString()}});
  if (!written.ok()) {
    statusLine(QString::fromStdString(written.error().message));
    return false;
  }
  QString lensNote;
  const bool cameraExport = exporterId == QLatin1String("nuke") || exporterId == QLatin1String("nuke15") ||
                            exporterId == QLatin1String("usd") || exporterId == QLatin1String("alembic") ||
                            exporterId == QLatin1String("maya") || exporterId == QLatin1String("houdini") ||
                            exporterId == QLatin1String("blender");
  if (cameraExport) {
    // The camera is the undistorted render camera, so the maps that take the lens out of the plate and put it back
    // on the render go beside it: both maps, with the overscan and the name the Export tab sets (the ones a Nuke
    // script's STMap nodes read from its own folder).
    if (m_session.project().lens.has_value()) {
      const auto maps = m_session.export_to(
          "lens", directory.toStdString(),
          {{"kind", "both"}, {"overscan", overscanSettings()}, {"name", m_exportPanel->exportName()}});
      lensNote = maps.ok() ? tr("; lens maps (STMap) written beside it")
                           : tr("; the lens maps could not be written: %1")
                                 .arg(QString::fromStdString(maps.error().message));
    } else {
      lensNote = tr("; no lens maps: the solve kept no lens, so the camera is the plate's own");
    }
  }
  statusLine(tr("exported %1 files to %2%3").arg(written.value().size()).arg(directory).arg(lensNote));
  return true;
}

void MainWindow::lensProfileDialog() {
  const QString path = QFileDialog::getOpenFileName(this, tr("Open lens profile"), {}, "*.json");
  if (!path.isEmpty()) {
    loadLensProfile(path);
  }
}

void MainWindow::exportDialog() {
  QStringList ids;
  QStringList shown;
  for (const std::string& id : librecam::Session::exporter_ids()) {
    ids << QString::fromStdString(id);
    shown << (id == "nuke15" ? QStringLiteral("nuke") : id == "nuke" ? QStringLiteral("nuke (legacy)") : ids.back());
  }
  bool accepted = false;
  const QString picked = QInputDialog::getItem(this, tr("Export camera"), tr("Format:"), shown, 0, false, &accepted);
  if (!accepted) {
    return;
  }
  const QString id = ids.value(static_cast<int>(shown.indexOf(picked)));
  const QString dir = QFileDialog::getExistingDirectory(this, tr("Export to folder"));
  if (!dir.isEmpty()) {
    exportTo(id, dir);
  }
}

void MainWindow::writeUndistortedPlate(const QString& directory) {
  const auto margins = overscanMargins();
  if (!margins.ok()) {
    statusLine(QString::fromStdString(margins.error().message));
    return;
  }
  startJob([this, directory, over = margins.value()](const librecam::Session::Progress& progress) -> JobResult {
    const auto written = m_session.write_undistorted_plate(directory.toStdString(), progress, &m_cancel, over);
    if (!written.ok()) {
      return {false, librecam::is_cancelled(written.error())
                         ? tr("cancelled; the frames already written are in %1").arg(directory)
                         : QString::fromStdString(written.error().message)};
    }
    return {true, tr("%1 undistorted frames written to %2").arg(written.value()).arg(directory)};
  });
}

void MainWindow::redistortRender(const QString& renderSpec, const QString& directory) {
  const auto margins = overscanMargins();
  if (!margins.ok()) {
    statusLine(QString::fromStdString(margins.error().message));
    return;
  }
  startJob([this, renderSpec, directory, over = margins.value()](const librecam::Session::Progress& progress) -> JobResult {
    const auto written =
        m_session.write_redistorted(renderSpec.toStdString(), directory.toStdString(), progress, &m_cancel, over);
    if (!written.ok()) {
      return {false, librecam::is_cancelled(written.error())
                         ? tr("cancelled; the frames already written are in %1").arg(directory)
                         : QString::fromStdString(written.error().message)};
    }
    return {true, tr("%1 redistorted frames written to %2").arg(written.value()).arg(directory)};
  });
}

void MainWindow::writePlateDialog() {
  const QString dir = QFileDialog::getExistingDirectory(this, tr("Write the undistorted plate to folder"));
  if (!dir.isEmpty()) {
    writeUndistortedPlate(dir);
  }
}

void MainWindow::redistortDialog() {
  const QString render = QFileDialog::getOpenFileName(
      this, tr("A render made on the undistorted plate (any frame of the sequence)"));
  if (render.isEmpty()) {
    return;
  }
  const QString dir = QFileDialog::getExistingDirectory(this, tr("Write the redistorted render to folder"));
  if (!dir.isEmpty()) {
    redistortRender(render, dir);
  }
}

void MainWindow::note(std::string_view kind, const nlohmann::json& fields) {
#ifdef LIBRECAM_PROBLEM_REPORTS
  m_recorder.record(kind, fields);
#else
  (void)kind;
  (void)fields;
#endif
}

void MainWindow::reportProblem(const nlohmann::json& crash) {
  if (m_busy) {
    statusLine(tr("a step is running; report the problem when it has finished"));
    return;
  }
  m_prefetch->stop();  // the report reads frames; nothing else should while it does
  ReportDialog dialog(m_session, m_recorder, m_slider->value(), selection(), crash, this);
  dialog.exec();
  startPrefetch();
}

void MainWindow::offerCrashReport() {
#ifdef LIBRECAM_PROBLEM_REPORTS
  const std::filesystem::path trace = LibreCam::crash_trace_path();
  std::error_code ec;
  if (trace.empty() || !std::filesystem::is_regular_file(trace, ec)) {
    return;
  }
  std::string text;
  {
    std::ifstream in(trace, std::ios::binary);
    text.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }
  // Read once, then gone: the next crash writes a new one.
  (void)librecam::remove_own_file(trace, librecam::OutputKind::kAppOwned);
  const nlohmann::json crash = librecam::report::parse_crash_trace(text);
  if (crash.value("frames", nlohmann::json::array()).empty()) {
    return;
  }
  const auto answer = QMessageBox::question(
      this, tr("LibreCam closed unexpectedly"),
      tr("LibreCam crashed the last time it ran (%1). Make a problem report with the crash trace? It holds function "
         "names only; you see everything in it before you save it, and LibreCam sends nothing.")
          .arg(QString::fromStdString(crash.value("what", std::string("unknown")))));
  if (answer == QMessageBox::Yes) {
    reportProblem(crash);
  }
#endif
}

}  // namespace LibreCam
