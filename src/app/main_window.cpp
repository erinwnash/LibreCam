#include "main_window.hpp"

#include <QAction>
#include <QActionGroup>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QSpinBox>
#include <QTimer>
#include <QFileDialog>
#include <QInputDialog>
#include <QLabel>
#include <QMenu>
#include <QMenuBar>
#include <QMetaObject>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSettings>
#include <QSignalBlocker>
#include <QStatusBar>
#include <QThread>
#include <QToolBar>
#include <QVBoxLayout>
#include <QWidget>
#include <algorithm>
#include <cctype>
#include <utility>

namespace LibreCam {

namespace {

// Display defaults for what a file holds: float images are scene-linear, the rest sRGB encoded.
bool holds_linear_light(const std::filesystem::path& file) {
  std::string ext = file.extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return ext == ".exr" || ext == ".hdr";
}

// The tracker's picture as an image to look at. A band-pass or an edge picture is centred on zero
// and mostly tiny numbers, so it is stretched between the 1st and 99th percentile of its values.
QImage image_of_gray(const librecam::track::GrayImage& gray) {
  QImage out(gray.width, gray.height, QImage::Format_Grayscale8);
  if (gray.pixels.empty() || out.isNull()) {
    return out;
  }
  std::vector<float> sample;
  for (std::size_t i = 0; i < gray.pixels.size(); i += 17) {
    sample.push_back(gray.pixels[i]);
  }
  std::sort(sample.begin(), sample.end());
  const float lo = sample[sample.size() / 100];
  float hi = sample[sample.size() - 1 - sample.size() / 100];
  if (!(hi > lo)) {
    hi = lo + 1.0F;
  }
  const float scale = 255.0F / (hi - lo);
  for (int y = 0; y < gray.height; ++y) {
    uchar* row = out.scanLine(y);
    const float* in = &gray.pixels[static_cast<std::size_t>(y) * static_cast<std::size_t>(gray.width)];
    for (int x = 0; x < gray.width; ++x) {
      row[x] = static_cast<uchar>(std::clamp((in[x] - lo) * scale, 0.0F, 255.0F));
    }
  }
  return out;
}

}  // namespace

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
  auto* central = new QWidget(this);
  auto* layout = new QVBoxLayout(central);
  m_view = new PlateView(central);
  m_slider = new QSlider(Qt::Horizontal, central);
  m_slider->setEnabled(false);
  m_timeline = new TrackTimeline(central);
  layout->addWidget(m_view, 1);
  layout->addWidget(m_slider);
  layout->addWidget(m_timeline);
  setCentralWidget(central);

  m_statusLabel = new QLabel(QString::fromUtf8(librecam::version().data()), this);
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
  m_prefetch = std::make_unique<FramePrefetcher>(m_store, this);
  connect(m_prefetch.get(), &FramePrefetcher::frameReady, this, [this](int) { updateCacheLabel(); });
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
  if (const double gb = QSettings().value("cache/budgetGB", 0.0).toDouble(); gb > 0.0) {
    m_store.set_budget(static_cast<std::uint64_t>(gb * 1024.0 * 1024.0 * 1024.0), 0);
  }
  statusBar()->addPermanentWidget(m_progress);
  statusBar()->addPermanentWidget(m_cancelButton);
  connect(m_cancelButton, &QPushButton::clicked, this, [this] { cancelStep(); });

  auto* file = menuBar()->addMenu(tr("&File"));
  file->addAction(tr("Open &Sequence..."), QKeySequence::Open, this,
                  [this] { openSequenceDialog(); });
  m_rangeAction = file->addAction(tr("Sequence &Frame Range..."), this, [this] { frameRangeDialog(); });
  m_rangeAction->setEnabled(false);
  file->addAction(tr("Open &Project..."), this, [this] { openProjectDialog(); });
  file->addAction(tr("&Save Project..."), QKeySequence::Save, this,
                  [this] { saveProjectDialog(); });
  file->addAction(tr("&Export Camera..."), this, [this] { exportDialog(); });
  file->addSeparator();
  m_writePlateAction = file->addAction(tr("Write &Undistorted Plate..."), this, [this] { writePlateDialog(); });
  m_redistortAction = file->addAction(tr("&Redistort a Render..."), this, [this] { redistortDialog(); });
  m_writePlateAction->setEnabled(false);
  m_redistortAction->setEnabled(false);
  file->addSeparator();
  file->addAction(tr("&Quit"), QKeySequence::Quit, this, &QWidget::close);

  auto* edit = menuBar()->addMenu(tr("&Edit"));
  m_undoAction = edit->addAction(tr("&Undo tracker edit"), QKeySequence::Undo, this, [this] {
    if (m_busy) {
      return;
    }
    m_statusLabel->setText(m_session.undo_edit() ? tr("undone") : tr("nothing to undo"));
    showFrame(m_slider->value());
    refreshPanels();
  });
  m_undoAction->setShortcuts({QKeySequence(QKeySequence::Undo), QKeySequence(Qt::Key_U)});
  m_undoAction->setEnabled(false);
  m_deleteAction = edit->addAction(tr("&Delete selected points"), QKeySequence::Delete, this,
                                   [this] { deleteSelected(); });
  addAction(m_deleteAction);
  edit->addSeparator();
  edit->addAction(tr("Select &all points"), QKeySequence::SelectAll, this, [this] {
    std::vector<int> ids;
    for (const librecam::TrackRow& r : m_session.track_rows()) {
      ids.push_back(r.id);
    }
    m_tracks->setSelection(ids, ids.empty() ? -1 : ids.front());
  });
  m_deselectAction = edit->addAction(tr("D&eselect  (Esc, or click empty plate)"), QKeySequence(Qt::Key_Escape),
                                     this, [this] { m_tracks->setSelection({}); });
  addAction(m_deselectAction);

  auto* calc = menuBar()->addMenu(tr("&Calc"));
  m_trackAction = calc->addAction(tr("&Track"), QKeySequence(Qt::Key_T), this, [this] { trackOnly(); });
  m_solveAction = calc->addAction(tr("&Solve"), QKeySequence(Qt::Key_S), this, [this] { solveOnly(); });
  m_runAction = calc->addAction(tr("Track and Solve"), QKeySequence(Qt::Key_R), this,
                                [this] { trackAndSolve(); });
  m_retrackAction = calc->addAction(tr("Track Selected Points &Both Ways  (Shift+T)"), QKeySequence(Qt::SHIFT | Qt::Key_T), this,
                                    [this] { retrackSelected(); });
  m_extendAction = calc->addAction(tr("&Extend Tracks and Camera into New Frames"), this, [this] { extendTracks(); });
  m_extendAction->setEnabled(false);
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
  calc->addAction(tr("Auto-track &Settings..."), this, [this] { autotrackDialog(); });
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
                                {"&Blob / marker  (B)", Qt::Key_B, librecam::TrackerMode::kMarker},
                                {"&Corner  (C)", Qt::Key_C, librecam::TrackerMode::kCorner}};
  for (int i = 0; i < 3; ++i) {
    QAction* a = trackerMenu->addAction(tr(modeItems[i].text));
    a->setShortcut(QKeySequence(modeItems[i].key));
    a->setCheckable(true);
    modeGroup->addAction(a);
    m_modeActions[i] = a;
    connect(a, &QAction::triggered, this, [this, mode = modeItems[i].mode] { setSelectedMode(mode); });
  }
  m_modeActions[0]->setChecked(true);
  trackerMenu->addSeparator();
  m_grabAction = trackerMenu->addAction(tr("&Grab: re-lock on the feature here  (G)"));
  m_grabAction->setShortcut(QKeySequence(Qt::Key_G));
  connect(m_grabAction, &QAction::triggered, this, [this] { grabSelected(); });

  // What the tracker looks at. F flips between the normal picture and the alternative chosen here,
  // at any moment; Track Selected Again (Shift+T) then follows the one tracker with it.
  trackerMenu->addSeparator();
  auto* imageMenu = trackerMenu->addMenu(tr("Tracking &image"));
  auto* imageGroup = new QActionGroup(this);
  struct ImageItem {
    const char* text;
    int kind;
  };
  const ImageItem imageItems[] = {{"&Red channel only", 1},      {"&Green channel only", 2},
                                  {"&Blue channel only", 3},     {"&Band-pass (detail without shading)", 4},
                                  {"&Edges (gradient)", 5}};
  for (const ImageItem& item : imageItems) {
    QAction* a = imageMenu->addAction(tr(item.text));
    a->setCheckable(true);
    a->setChecked(item.kind == m_altImage);
    imageGroup->addAction(a);
    connect(a, &QAction::triggered, this, [this, kind = item.kind] {
      m_altImage = kind;
      m_altActive = true;  // choosing one switches to it
      if (m_altToggle != nullptr) {
        const QSignalBlocker block(m_altToggle);
        m_altToggle->setChecked(true);
      }
      applyTrackingImage();
    });
  }
  m_altToggle = trackerMenu->addAction(tr("Track on the alternative image  (F)"));
  m_altToggle->setShortcut(QKeySequence(Qt::Key_F));
  m_altToggle->setCheckable(true);
  m_altToggle->setToolTip(tr("Flip between the normal picture and the one chosen under Tracking image."));
  connect(m_altToggle, &QAction::toggled, this, [this](bool on) {
    m_altActive = on;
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
                                 tr("Follow the selected points from their last key to the end of the shot."),
                                 [this] { trackSelected(librecam::track::TrackDirection::kForward); });
  m_trackBackAction = pointAction(tr("Track &backward from here  (Alt+Left)"), QKeySequence(Qt::ALT | Qt::Key_Left),
                                  tr("Follow the selected points from their first key back to the start of the shot."),
                                  [this] { trackSelected(librecam::track::TrackDirection::kBackward); });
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
  m_deleteKeyAction = pointAction(tr("&Delete the key on this frame  (Backspace)"), QKeySequence(Qt::Key_Backspace),
                                  tr("Remove the selected point's key on this frame."), [this] {
                                    const std::vector<int> ids = selection();
                                    if (ids.empty() || m_busy || !m_session.has_sequence()) {
                                      m_statusLabel->setText(tr("Select a point first"));
                                      return;
                                    }
                                    QStringList problems;
                                    for (const int id : ids) {
                                      const auto done = m_session.remove_tracker_key(id, m_slider->value());
                                      if (!done.ok()) {
                                        problems << QString::fromStdString(done.error().message);
                                      }
                                    }
                                    m_statusLabel->setText(problems.isEmpty()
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
  auto* frames = point->addMenu(tr("Frames in the solve"));
  const QString frameTexts[4] = {tr("Switch this frame off"), tr("Switch off from this frame on"),
                                 tr("Switch off up to this frame"), tr("Switch every frame back on")};
  for (int i = 0; i < 4; ++i) {
    m_frameActions[i] = frames->addAction(frameTexts[i]);
    m_frameActions[i]->setEnabled(false);
    connect(m_frameActions[i], &QAction::triggered, this, [this, i] { setSelectedFrames(i); });
    m_pointActions.push_back(m_frameActions[i]);
  }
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

  auto* view = menuBar()->addMenu(tr("&View"));
  m_undistortAction = view->addAction(tr("&Undistorted"));
  m_undistortAction->setCheckable(true);
  m_undistortAction->setEnabled(false);
  connect(m_undistortAction, &QAction::toggled, this, [this] {
    startPrefetch();
    showFrame(m_slider->value());
  });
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
  m_followAction = view->addAction(tr("&Follow selected track when zoomed  (Shift+F)"));
  m_followAction->setShortcut(QKeySequence(Qt::SHIFT | Qt::Key_F));
  m_followAction->setCheckable(true);
  m_followAction->setChecked(false);
  m_followAction->setToolTip(tr("Keep the selected track at the centre of the view while zoomed in."));
  connect(m_followAction, &QAction::toggled, this, [this](bool on) {
    m_view->setFollowSelected(on);
    m_statusLabel->setText(on ? tr("following the selected track (Shift+F to stop)")
                              : tr("view held still while playing and stepping"));
  });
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
  view->addSeparator();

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
  connect(m_channelCombo, &QComboBox::activated, this, [this] { displayChanged(); });
  connect(m_exposure, &QDoubleSpinBox::valueChanged, this, [this] { displayChanged(); });

  m_tracks = new TrackPanel(this);
  auto* trackDock = new QDockWidget(tr("Tracks"), this);
  trackDock->setWidget(m_tracks);
  addDockWidget(Qt::RightDockWidgetArea, trackDock);
  resizeDocks({trackDock}, {440}, Qt::Horizontal);
  m_health = new QPlainTextEdit(this);
  m_health->setReadOnly(true);
  auto* healthDock = new QDockWidget(tr("Solve health"), this);
  healthDock->setWidget(m_health);
  addDockWidget(Qt::RightDockWidgetArea, healthDock);
  m_scene = new SceneView(this);
  auto* sceneDock = new QDockWidget(tr("3D"), this);
  sceneDock->setWidget(m_scene);
  addDockWidget(Qt::BottomDockWidgetArea, sceneDock);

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
    m_statusLabel->setText(last.ok() ? tr("%1 point(s) set to weight %2; solve again (S) to use it")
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
            m_statusLabel->setText(set.ok() ? tr("track %1 settings changed; Track Again (Shift+T) uses them").arg(id)
                                            : QString::fromStdString(set.error().message));
            refreshPanels();
          });

  connect(m_view, &PlateView::markerPicked, this, [this](int id) { m_tracks->select(id); });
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
  connect(m_view, &PlateView::hint, this, [this](const QString& text) { m_statusLabel->setText(text); });
  connect(m_view, &PlateView::clicked, this, [this](double x, double y) { addTrackerAt(x, y); });
  connect(m_slider, &QSlider::valueChanged, this, [this](int f) {
    showFrame(f);
    if (m_autoDialog != nullptr && m_autoDialog->isVisible()) {
      m_previewTimer->start();  // the preview follows the playhead, a moment after it stops
    }
  });
  // The tools. Nothing adds a tracker but the Add tool; Select only picks.
  {
    auto* tools = addToolBar(tr("Tools"));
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
         "Draw an outline: auto-track places features only inside it."}};
    for (const ToolItem& item : items) {
      QAction* a = tools->addAction(tr(item.text));
      a->setShortcut(item.key);
      a->setToolTip(tr(item.tip));
      a->setCheckable(true);
      a->setChecked(item.tool == PlateTool::kSelect);
      group->addAction(a);
      connect(a, &QAction::triggered, this, [this, tool = item.tool, tip = QString(tr(item.tip))] {
        m_view->setTool(tool);
        m_statusLabel->setText(tip);
      });
    }
    tools->addSeparator();
    m_isolateAction = tools->addAction(tr("Isolate (I)"));
    m_isolateAction->setShortcut(QKeySequence(Qt::Key_I));
    m_isolateAction->setToolTip(tr("Show only the selected trackers."));
    m_isolateAction->setCheckable(true);
    connect(m_isolateAction, &QAction::toggled, this, [this](bool on) { m_view->setIsolate(on); });
    QAction* clearRegion = tools->addAction(tr("Clear region"));
    clearRegion->setToolTip(tr("Let auto-track place features over the whole plate again."));
    connect(clearRegion, &QAction::triggered, this, [this] {
      m_session.set_autotrack_region({});
      m_view->setRegionOutline({});
      m_statusLabel->setText(tr("auto-track works over the whole plate"));
    });
  }
  connect(m_view, &PlateView::shapeDrawn, this,
          [this](PlateTool tool, std::vector<QPointF> outline, bool additive) { onShapeDrawn(tool, outline, additive); });
  connect(m_view, &PlateView::selectionCleared, this, [this] { m_tracks->setSelection({}); });
  // The transport: play head moves, play, and the work range tracking is limited to.
  {
    auto* transport = addToolBar(tr("Transport"));
    const auto step = [this](int target) {
      if (m_session.has_sequence()) {
        m_slider->setValue(std::clamp(target, m_session.first_frame(), m_session.last_frame()));
      }
    };
    connect(transport->addAction(tr("|<  First")), &QAction::triggered, this, [this, step] { step(m_session.first_frame()); });
    connect(transport->addAction(tr("<  Prev")), &QAction::triggered, this, [this, step] { step(m_slider->value() - 1); });
    m_playAction = transport->addAction(tr("Play  (Space)"));
    m_playAction->setCheckable(true);
    m_playAction->setShortcuts({QKeySequence(Qt::Key_Space), QKeySequence(Qt::Key_Return), QKeySequence(Qt::Key_Enter)});
    connect(m_playAction, &QAction::triggered, this, [this] { togglePlay(); });
    connect(transport->addAction(tr("Next  >")), &QAction::triggered, this, [this, step] { step(m_slider->value() + 1); });
    connect(transport->addAction(tr("Last  >|")), &QAction::triggered, this, [this, step] { step(m_session.last_frame()); });
    transport->addSeparator();
    QAction* in = transport->addAction(tr("Set in  ["));
    in->setShortcut(QKeySequence(Qt::Key_BracketLeft));
    in->setToolTip(tr("Start of the work range: tracking works only between in and out."));
    connect(in, &QAction::triggered, this, [this] {
      m_in = m_slider->value();
      applyWorkRange();
    });
    QAction* out = transport->addAction(tr("Set out  ]"));
    out->setShortcut(QKeySequence(Qt::Key_BracketRight));
    out->setToolTip(tr("End of the work range."));
    connect(out, &QAction::triggered, this, [this] {
      m_out = m_slider->value();
      applyWorkRange();
    });
    connect(transport->addAction(tr("Clear range")), &QAction::triggered, this, [this] {
      m_in = m_out = -1;
      applyWorkRange();
    });
    transport->addSeparator();
    // Left and Right jump this many frames (the keyboard grid); Ctrl+Left and Ctrl+Right always one.
    m_stepBox = new QSpinBox(transport);
    m_stepBox->setRange(1, 100);
    m_stepBox->setValue(1);
    m_stepBox->setPrefix(tr("Jump "));
    m_stepBox->setSuffix(tr(" frames"));
    m_stepBox->setToolTip(tr("How many frames Left and Right move (Ctrl+Left and Ctrl+Right move one)."));
    transport->addWidget(m_stepBox);
    const auto key = [this](const QKeySequence& sequence, std::function<void()> work) {
      auto* a = new QAction(this);
      a->setShortcut(sequence);
      connect(a, &QAction::triggered, this, [work = std::move(work)] { work(); });
      addAction(a);
      return a;
    };
    key(QKeySequence(Qt::Key_Left), [this] { stepFrames(-m_stepBox->value()); });
    key(QKeySequence(Qt::Key_Right), [this] { stepFrames(m_stepBox->value()); });
    key(QKeySequence(Qt::CTRL | Qt::Key_Left), [this] { stepFrames(-1); });
    key(QKeySequence(Qt::CTRL | Qt::Key_Right), [this] { stepFrames(1); });
    key(QKeySequence(Qt::Key_Home), [this] { stepFrames(-1000000); });
    key(QKeySequence(Qt::Key_End), [this] { stepFrames(1000000); });
    key(QKeySequence(Qt::Key_Up), [this] { m_tracks->stepSelection(-1); });
    key(QKeySequence(Qt::Key_Down), [this] { m_tracks->stepSelection(1); });
    m_playTimer = new QTimer(this);
    m_playTimer->setInterval(1000 / 24);
    connect(m_playTimer, &QTimer::timeout, this, [this] { playTick(); });
  }
  // What is drawn over the plate and how the view behaves: paths, and following a track.
  {
    auto* overlays = addToolBar(tr("Overlays"));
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
    overlays->addAction(m_followAction);
  }
  connect(m_view, &PlateView::regionsChanged, this,
          [this](int id, double patternW, double patternH, double searchW, double searchH) {
            const auto done = m_session.set_tracker_regions(id, {patternW, patternH}, {searchW, searchH});
            m_statusLabel->setText(done.ok() ? tr("tracker %1: pattern %2 x %3, search %4 x %5 (Retrack to use them)")
                                                   .arg(id)
                                                   .arg(2.0 * patternW, 0, 'f', 0)
                                                   .arg(2.0 * patternH, 0, 'f', 0)
                                                   .arg(2.0 * searchW, 0, 'f', 0)
                                                   .arg(2.0 * searchH, 0, 'f', 0)
                                             : QString::fromStdString(done.error().message));
            refreshRegions();
            refreshPanels();
          });
  connect(m_timeline, &TrackTimeline::frameRequested, this, [this](int f) { m_slider->setValue(f); });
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
    }
    m_statusLabel->setText(fraction >= 0.0 ? tr("%1: %2%").arg(what).arg(static_cast<int>(fraction * 100.0))
                                           : what + QStringLiteral("..."));
  });
  resize(1280, 820);
}

MainWindow::~MainWindow() {
  if (m_worker != nullptr) {
    m_cancel = true;
    m_worker->wait();
  }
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
  m_displaySettings.channel = kChannels[std::clamp(m_channelCombo->currentIndex(), 0, 4)];
  startPrefetch();
  showFrame(m_slider->value());
}

bool MainWindow::openSequence(const QString& spec, std::optional<std::pair<int, int>> frameRange,
                              const QString& inputSpace) {
  if (m_busy) {
    return false;
  }
  m_prefetch->stop();  // the worker reads the session; settle it before the session changes
  const auto opened = m_session.open_sequence(spec.toStdString(), frameRange);
  if (!opened.ok()) {
    m_statusLabel->setText(QString::fromStdString(opened.error().message));
    return false;
  }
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
    togglePlay();
  }
  m_in = m_out = -1;  // the range, region and selection belonged to the sequence that was open
  m_timeline->setWorkRange(std::nullopt);
  m_view->setRegionOutline({});
  m_selectedSet.clear();
  m_view->setSelectedSet({});
  // Float image files hold linear light; everything else is sRGB encoded.
  // The load dialog's choice wins when it names a space this build offers.
  std::string input = holds_linear_light(m_session.frame_path(m_session.first_frame()))
                          ? m_display.linear_input_space()
                          : m_display.default_input_space();
  if (!inputSpace.isEmpty() && m_inputCombo->findText(inputSpace) >= 0) {
    input = inputSpace.toStdString();
  }
  m_inputCombo->setCurrentText(QString::fromStdString(input));
  m_displaySettings.input_space = input;
  startPrefetch();  // caching begins at once, on ingest, ahead of the playhead
  m_slider->setValue(m_session.first_frame());
  showFrame(m_session.first_frame());
  refreshPanels();
  m_statusLabel->setText(tr("%1 frames, %2 x %3, shown as %4")
                             .arg(m_session.last_frame() - m_session.first_frame() + 1)
                             .arg(m_session.project().camera.image_width)
                             .arg(m_session.project().camera.image_height)
                             .arg(QString::fromStdString(m_display.describe(m_displaySettings))));
  return true;
}

namespace {

// A QImage over a cached frame's pixels without copying them; the image keeps the frame alive.
QImage image_of(const std::shared_ptr<const DisplayFrame>& frame) {
  auto* keep = new std::shared_ptr<const DisplayFrame>(frame);
  return QImage(
      frame->rgba.data(), frame->width, frame->height, frame->width * 4, QImage::Format_RGBA8888,
      [](void* p) { delete static_cast<std::shared_ptr<const DisplayFrame>*>(p); }, keep);
}

}  // namespace

void MainWindow::startPrefetch() {
  if (!m_session.has_sequence()) {
    return;
  }
  const bool undistorted = m_undistortAction->isChecked() && m_session.project().lens.has_value();
  FramePrefetcher::Renderer renderer;
  if (!undistorted) {
    const DisplaySettings settings = m_displaySettings;
    renderer = [this, settings](int f) -> std::shared_ptr<const DisplayFrame> {
      const auto image = m_session.frame(f);
      if (!image.ok()) {
        return nullptr;
      }
      auto out = std::make_shared<DisplayFrame>();
      out->width = image.value()->width;
      out->height = image.value()->height;
      if (!m_display.render(image.value()->rgba.data(), out->width, out->height, settings, out->rgba)) {
        return nullptr;
      }
      return out;
    };
  }
  m_prefetch->configure(m_session.first_frame(), m_session.last_frame(), std::move(renderer),
                        m_slider->value());
  updateCacheLabel();
}

void MainWindow::updateCacheLabel() {
  if (!m_session.has_sequence()) {
    m_cacheLabel->clear();
    return;
  }
  const std::size_t total = static_cast<std::size_t>(m_session.last_frame() - m_session.first_frame() + 1);
  constexpr double kGiB = 1024.0 * 1024.0 * 1024.0;
  m_cacheLabel->setText(tr("cached %1 / %2 frames (%3 of %4 GB)")
                            .arg(m_store.held())
                            .arg(total)
                            .arg(static_cast<double>(m_store.bytes()) / kGiB, 0, 'f', 1)
                            .arg(static_cast<double>(m_store.budget()) / kGiB, 0, 'f', 0));
  m_timeline->setCachedFrames(m_store.held_frames());
}

void MainWindow::showFrame(int frame) {
  if (!m_session.has_sequence()) {
    return;
  }
  const bool undistorted = m_undistortAction->isChecked() && m_session.project().lens.has_value();
  QImage shown;
  if (m_altActive && !m_busy && !undistorted) {
    // What the tracker sees (a band-pass, a channel, edges), stretched so it can be judged by eye.
    if (const auto picture = m_session.tracking_gray(frame); picture.ok()) {
      shown = image_of_gray(picture.value());
    }
  }
  if (!undistorted && shown.isNull()) {
    if (const auto cached = m_store.get(frame)) {
      shown = image_of(cached);  // already decoded and colour managed
    }
  }
  if (shown.isNull()) {
    const auto image = m_session.frame_view(frame, undistorted);
    if (!image.ok()) {
      m_statusLabel->setText(QString::fromStdString(image.error().message));
      return;
    }
    auto made = std::make_shared<DisplayFrame>();
    made->width = image.value()->width;
    made->height = image.value()->height;
    if (!m_display.render(image.value()->rgba.data(), made->width, made->height, m_displaySettings, made->rgba)) {
      m_statusLabel->setText(tr("cannot show the plate through %1: pick another input or display")
                                 .arg(QString::fromStdString(m_display.describe(m_displaySettings))));
      return;
    }
    if (!undistorted) {
      m_store.put(frame, m_store.generation(), made, frame);  // the next visit to this frame is free
    }
    shown = image_of(made);
  }
  m_view->setImage(shown);
  m_view->setFrameLabel(frame);
  refreshRegions();
  if (m_prefetch) {
    m_prefetch->setCurrent(frame);
  }
  m_view->setMarkers(m_session.markers_at(frame, undistorted));
  m_view->setEditable(!m_busy && !undistorted);
  m_scene->setCurrentFrame(frame);
  m_timeline->setCurrent(frame);
  updatePaths(frame);
}

void MainWindow::deleteTracker(int id) {
  if (m_busy || id < 0) {
    return;
  }
  const auto removed = m_session.remove_tracker(id);
  m_statusLabel->setText(removed.ok() ? tr("tracker deleted; solve again to use the rest")
                                      : QString::fromStdString(removed.error().message));
  showFrame(m_slider->value());
  refreshPanels();
}

void MainWindow::refreshRegions() {
  const int id = m_tracks->selectedId();
  const librecam::Tracker* t = id >= 0 ? m_session.tracker(id) : nullptr;
  syncModeActions();
  if (t == nullptr) {
    m_view->clearRegions();
    return;
  }
  m_view->setSelectedRegions(id, t->pattern.half_width, t->pattern.half_height, t->search.half_width,
                             t->search.half_height);
}

void MainWindow::syncModeActions() {
  const int id = m_tracks->selectedId();
  const librecam::Tracker* t = id >= 0 ? m_session.tracker(id) : nullptr;
  const librecam::TrackerMode modes[3] = {librecam::TrackerMode::kPattern, librecam::TrackerMode::kMarker,
                                          librecam::TrackerMode::kCorner};
  for (int i = 0; i < 3; ++i) {
    const QSignalBlocker block(m_modeActions[i]);
    m_modeActions[i]->setChecked(t != nullptr && t->mode == modes[i]);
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
}

void MainWindow::updateAutotrackPreview() {
  if (m_autoDialog == nullptr || !m_autoDialog->isVisible() || !m_previewCheck->isChecked() ||
      !m_session.has_sequence()) {
    m_view->setPreviewPoints({});
    if (m_previewLabel != nullptr) {
      m_previewLabel->clear();
    }
    return;
  }
  const int frame = m_slider->value();
  QApplication::setOverrideCursor(Qt::WaitCursor);
  const auto found = m_session.preview_features(frame, m_settings);
  QApplication::restoreOverrideCursor();
  if (!found.ok()) {
    m_view->setPreviewPoints({});
    m_previewLabel->setText(QString::fromStdString(found.error().message));
    return;
  }
  std::vector<QPointF> points;
  points.reserve(found.value().size());
  for (const librecam::Vec2& p : found.value()) {
    points.emplace_back(p.x(), p.y());
  }
  m_view->setPreviewPoints(std::move(points));
  m_previewLabel->setText(tr("%1 features would start on frame %2 (target %3, at least %4 px apart)")
                              .arg(found.value().size())
                              .arg(frame)
                              .arg(m_target)
                              .arg(m_settings.min_distance_px, 0, 'f', 0));
}

void MainWindow::autotrackDialog() {
  if (!m_session.has_sequence()) {
    m_statusLabel->setText(tr("Open a sequence first"));
    return;
  }
  if (m_autoDialog == nullptr) {
    m_autoDialog = new QDialog(this);
    m_autoDialog->setWindowTitle(tr("Auto-track settings"));
    auto* form = new QFormLayout(m_autoDialog);
    auto* target = new QSpinBox(m_autoDialog);
    target->setRange(5, 3000);
    target->setValue(m_target);
    target->setToolTip(tr("How many features the auto-tracker keeps alive. It adds new ones as soon as "
                          "the count falls 15 % short."));
    form->addRow(tr("Target points"), target);
    auto* spacing = new QDoubleSpinBox(m_autoDialog);
    spacing->setRange(0.0, 800.0);
    spacing->setDecimals(0);
    spacing->setSpecialValueText(tr("Auto (from the image size)"));
    spacing->setSuffix(tr(" px"));
    spacing->setValue(m_spacing);
    spacing->setToolTip(tr("Closest two features may be: the density. Smaller packs them tighter."));
    form->addRow(tr("Minimum spacing"), spacing);
    auto* sensitivity = new QSlider(Qt::Horizontal, m_autoDialog);
    sensitivity->setRange(0, 100);
    sensitivity->setValue(static_cast<int>(m_sensitivity * 100.0));
    sensitivity->setToolTip(tr("Low takes only the strongest corners; high takes nearly anything with texture."));
    form->addRow(tr("Sensitivity"), sensitivity);
    m_previewCheck = new QCheckBox(tr("Show where features will start on this frame"), m_autoDialog);
    m_previewCheck->setChecked(true);
    form->addRow(m_previewCheck);
    m_previewLabel = new QLabel(m_autoDialog);
    m_previewLabel->setWordWrap(true);
    form->addRow(m_previewLabel);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, m_autoDialog);
    connect(buttons, &QDialogButtonBox::rejected, m_autoDialog, &QDialog::close);
    form->addRow(buttons);
    const auto changed = [this, target, spacing, sensitivity] {
      m_target = target->value();
      m_spacing = spacing->value();
      m_sensitivity = sensitivity->value() / 100.0;
      QSettings saved;
      saved.setValue("autotrack/target", m_target);
      saved.setValue("autotrack/spacing", m_spacing);
      saved.setValue("autotrack/sensitivity", m_sensitivity);
      applyAutotrackSettings();
      m_previewTimer->start();
    };
    connect(target, &QSpinBox::valueChanged, this, changed);
    connect(spacing, &QDoubleSpinBox::valueChanged, this, changed);
    connect(sensitivity, &QSlider::valueChanged, this, changed);
    connect(m_previewCheck, &QCheckBox::toggled, this, [this] { updateAutotrackPreview(); });
    connect(m_autoDialog, &QDialog::finished, this, [this] { m_view->setPreviewPoints({}); });
  }
  m_autoDialog->show();  // not modal: scrub the plate with it open and the preview follows
  m_autoDialog->raise();
  updateAutotrackPreview();
}

void MainWindow::togglePlay() {
  if (!m_session.has_sequence()) {
    m_playAction->setChecked(false);
    return;
  }
  if (m_playTimer->isActive()) {
    m_playTimer->stop();
    m_playAction->setChecked(false);
    return;
  }
  m_playWait = 0;
  m_playTimer->start();
  m_playAction->setChecked(true);
}

void MainWindow::playTick() {
  if (!m_session.has_sequence()) {
    m_playTimer->stop();
    m_playAction->setChecked(false);
    return;
  }
  const int lo = m_in >= 0 ? m_in : m_session.first_frame();
  const int hi = m_out >= 0 ? m_out : m_session.last_frame();
  const int now = m_slider->value();
  const int next = now + 1 > hi || now + 1 < lo ? lo : now + 1;  // loops over the work range
  const bool undistorted = m_undistortAction->isChecked() && m_session.project().lens.has_value();
  // The cache is filling ahead of the playhead; give it a moment to deliver the next frame rather
  // than stalling the picture on a slow synchronous decode, but not forever.
  if (!undistorted && !m_store.has(next) && m_playWait < 48) {
    ++m_playWait;
    return;
  }
  m_playWait = 0;
  m_slider->setValue(next);
}

void MainWindow::applyWorkRange() {
  if (!m_session.has_sequence()) {
    return;
  }
  if (m_in < 0 && m_out < 0) {
    m_session.set_track_range(std::nullopt);
    m_timeline->setWorkRange(std::nullopt);
    m_statusLabel->setText(tr("work range cleared: tracking covers the whole sequence"));
    return;
  }
  const int lo = m_in >= 0 ? m_in : m_session.first_frame();
  const int hi = m_out >= 0 ? m_out : m_session.last_frame();
  if (hi < lo) {
    m_statusLabel->setText(tr("out is before in: move one of them"));
    return;
  }
  m_session.set_track_range(librecam::FrameRange{lo, hi});
  m_timeline->setWorkRange(std::make_pair(lo, hi));
  m_statusLabel->setText(tr("work range %1 to %2: Track (T) works only on these frames").arg(lo).arg(hi));
}

void MainWindow::applyTrackingImage() {
  if (!m_session.has_sequence()) {
    m_statusLabel->setText(tr("Open a sequence first"));
    return;
  }
  // Sizes that are right for HD scale with the width, as the auto-track sizes do.
  const double scale = std::max(1.0, m_session.project().camera.image_width / 1920.0);
  librecam::ProxySpec spec;
  QString name = tr("the normal picture (luma)");
  if (m_altActive) {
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
        spec.low_sigma_px = 1.0 * scale;
        spec.high_sigma_px = 4.0 * scale;
        name = tr("a band-pass");
        break;
      default:
        spec.filter = librecam::FilterKind::kEdge;
        spec.low_sigma_px = 1.5 * scale;
        name = tr("edges");
        break;
    }
  }
  const auto done = m_session.set_tracking_image(spec);
  if (!done.ok()) {
    m_statusLabel->setText(QString::fromStdString(done.error().message));
    return;
  }
  m_statusLabel->setText(tr("tracking on %1, and the plate shows what the tracker sees (F flips back): Shift+T "
                            "follows the selected points with it, T auto-tracks")
                             .arg(name));
  showFrame(m_slider->value());  // the plate shows the tracking image while it is switched on
  if (m_autoDialog != nullptr && m_autoDialog->isVisible()) {
    m_previewTimer->start();  // the preview shows what the tracker would pick on this picture
  }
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
    m_session.set_autotrack_region(std::move(region), m_slider->value());
    m_view->setRegionOutline(outline);
    m_statusLabel->setText(tr("auto-track (T) will start features only inside this region, on frame %1, and follow "
                              "them both ways (Clear region to undo)")
                               .arg(m_slider->value()));
    if (m_autoDialog != nullptr && m_autoDialog->isVisible()) {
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
  m_statusLabel->setText(tr("%1 points selected (right click for what to do; Delete removes them, I shows only them)")
                             .arg(ids.size()));
}

void MainWindow::deleteSelected() {
  const std::vector<int> ids = selection();
  if (ids.empty() || m_busy) {
    return;
  }
  m_tracks->setSelection({});
  for (const int id : ids) {
    (void)m_session.remove_tracker(id);
  }
  m_statusLabel->setText(tr("%1 point(s) deleted; solve again to use the rest").arg(ids.size()));
  showFrame(m_slider->value());
  refreshPanels();
}

void MainWindow::setSelectedMode(librecam::TrackerMode mode) {
  const int id = m_tracks->selectedId();
  if (id < 0 || m_busy || m_session.tracker(id) == nullptr) {
    m_statusLabel->setText(tr("Select a tracker first (click its marker or its row)"));
    syncModeActions();
    return;
  }
  const auto done = m_session.set_tracker_mode(id, mode);
  const QString name = mode == librecam::TrackerMode::kPattern ? tr("pattern")
                       : mode == librecam::TrackerMode::kMarker ? tr("blob (marker)")
                                                                : tr("corner");
  m_statusLabel->setText(done.ok() ? tr("tracker %1 is now a %2 tracker: Grab (G) to re-lock here, then Track Selected Again "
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
    m_statusLabel->setText(tr("Select a tracker first (click its marker or its row)"));
    return;
  }
  const int frame = m_slider->value();
  const auto grabbed = m_session.grab(id, frame);
  if (!grabbed.ok()) {
    m_statusLabel->setText(QString::fromStdString(grabbed.error().message));
    return;
  }
  const librecam::GrabReport& g = grabbed.value();
  const double moved = (g.position - g.moved_from).norm();
  if (g.snapped) {
    m_statusLabel->setText(tr("tracker %1 re-locked on the %2 (moved %3 px) and keyed on frame %4")
                               .arg(id)
                               .arg(g.mode == librecam::TrackerMode::kMarker ? tr("blob") : tr("corner"))
                               .arg(moved, 0, 'f', 2)
                               .arg(frame));
  } else if (g.mode == librecam::TrackerMode::kPattern) {
    m_statusLabel->setText(tr("tracker %1 re-grabbed here: frame %2 is a key and the pattern is taken from it")
                               .arg(id)
                               .arg(frame));
  } else {
    m_statusLabel->setText(tr("tracker %1: no %2 found inside its search box, so its position is kept as a key on frame %3")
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
  m_retrackAction->setEnabled(!m_busy && id >= 0);
}

void MainWindow::updateTimeline() {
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
  m_statusLabel->setText(tr("track %1 has no marker on this frame").arg(id));
  return false;
}

void MainWindow::onMarkerMoved(int id, double x, double y) {
  if (m_busy) {
    return;
  }
  const int frame = m_slider->value();
  const auto moved = m_session.set_tracker_position(id, frame, librecam::Vec2(x, y));
  m_statusLabel->setText(moved.ok() ? tr("track %1 key on frame %2 at %3, %4; Track Again (Shift+T) follows it, Ctrl+Z undoes")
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

std::vector<int> MainWindow::selection() const {
  return m_tracks->selectedIds();
}

void MainWindow::trackSelected(librecam::track::TrackDirection direction) {
  const std::vector<int> ids = selection();
  if (ids.empty()) {
    m_statusLabel->setText(tr("Select a point first (click it, or its row in the list)"));
    return;
  }
  startJob([this, ids, direction](const librecam::Session::Progress& progress) -> JobResult {
    int frames = 0;
    for (std::size_t i = 0; i < ids.size(); ++i) {
      const librecam::Session::Progress share = [&](const std::string& stage, double f) {
        progress(stage, (static_cast<double>(i) + f) / static_cast<double>(ids.size()));
      };
      const auto tracked = m_session.retrack(ids[i], share, &m_cancel, direction);
      if (!tracked.ok()) {
        return {false, librecam::is_cancelled(tracked.error()) ? cancelledText()
                                                                : QString::fromStdString(tracked.error().message)};
      }
      frames += tracked.value();
    }
    return {true, tr("%1 point(s) followed through %2 frames").arg(ids.size()).arg(frames)};
  });
}

void MainWindow::clearSelectedRange(bool forward) {
  const std::vector<int> ids = selection();
  if (ids.empty() || m_busy || !m_session.has_sequence()) {
    m_statusLabel->setText(tr("Select a point first"));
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
  m_statusLabel->setText(problems.isEmpty()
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
    m_statusLabel->setText(tr("Select a point first"));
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
  m_statusLabel->setText(changed > 0 ? tr("%1 point(s): %2 changed on frame %3").arg(changed).arg(start ? tr("start") : tr("end")).arg(frame)
                                     : problems.first());
  showFrame(frame);
  refreshPanels();
}

void MainWindow::toggleSelectedActive() {
  const std::vector<int> ids = selection();
  if (ids.empty() || m_busy || !m_session.has_sequence()) {
    m_statusLabel->setText(tr("Select a point first"));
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
      const auto saved = m_savedWeights.find(id);
      changed += m_session.set_track_weight(id, saved != m_savedWeights.end() ? saved->second : 1.0).ok() ? 1 : 0;
    }
  }
  m_statusLabel->setText(tr("%1 point(s) switched %2 in the solve; solve again (S) to use it")
                             .arg(changed)
                             .arg(any_on ? tr("off") : tr("on")));
  refreshPanels();
}

void MainWindow::setSelectedFrames(int which) {
  const std::vector<int> ids = selection();
  if (ids.empty() || m_busy || !m_session.has_sequence()) {
    m_statusLabel->setText(tr("Select a point first"));
    return;
  }
  const int frame = m_slider->value();
  const int lo = m_session.first_frame();
  const int hi = m_session.last_frame();
  const librecam::FrameRange range = which == 0   ? librecam::FrameRange{frame, frame}
                                     : which == 1 ? librecam::FrameRange{frame, hi}
                                     : which == 2 ? librecam::FrameRange{lo, frame}
                                                  : librecam::FrameRange{lo, hi};
  for (const int id : ids) {
    (void)m_session.set_frames_enabled(id, range, which == 3);
  }
  m_statusLabel->setText(which == 3 ? tr("every frame of %1 point(s) is back in the solve; solve again (S)").arg(ids.size())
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
    m_statusLabel->setText(tr("Select a point with keys first"));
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
    m_statusLabel->setText(next ? tr("no later key") : tr("no earlier key"));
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
  m_statusLabel->setText(added.ok() ? tr("point %1 placed: Alt+Right tracks it forward, Alt+Left backward, Shift+T both ways")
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
  } else {
    const std::size_t n = selection().size();
    menu.addSection(n == 1 ? tr("Point %1").arg(m_tracks->selectedId()) : tr("%1 points").arg(n));
    menu.addAction(m_trackFwdAction);
    menu.addAction(m_trackBackAction);
    menu.addAction(m_retrackAction);
    menu.addSeparator();
    menu.addAction(m_clearFwdAction);
    menu.addAction(m_clearBackAction);
    menu.addAction(m_deleteKeyAction);
    menu.addAction(m_endAction);
    menu.addAction(m_startAction);
    menu.addSeparator();
    menu.addAction(m_activeAction);
    QMenu* frames = menu.addMenu(tr("Frames in the solve"));
    for (QAction* a : m_frameActions) {
      frames->addAction(a);
    }
    menu.addSeparator();
    menu.addAction(m_grabAction);
    QMenu* kind = menu.addMenu(tr("Tracker type"));
    for (QAction* a : m_modeActions) {
      kind->addAction(a);
    }
    menu.addSeparator();
    menu.addAction(m_isolateAction);
    menu.addAction(m_deleteAction);
    menu.addAction(m_deselectAction);
  }
  menu.exec(global);
}

void MainWindow::onSelectionChanged(const QList<int>& ids) {
  m_selectedSet = std::set<int>(ids.begin(), ids.end());
  m_view->setSelectedSet(m_selectedSet);
  updatePointActions();
  updatePaths(m_slider->value());
}

void MainWindow::updatePointActions() {
  const bool on = !m_busy && m_session.has_sequence() && !m_tracks->selectedIds().empty();
  for (QAction* a : m_pointActions) {
    a->setEnabled(on);
  }
  if (m_deleteAction != nullptr) {
    m_deleteAction->setEnabled(on);
  }
}

void MainWindow::updatePaths(int frame) {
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

void MainWindow::cancelStep() {
  if (!m_busy) {
    return;
  }
  m_cancel = true;
  m_cancelAction->setEnabled(false);
  m_cancelButton->setEnabled(false);
  m_statusLabel->setText(tr("cancelling..."));
}

QString MainWindow::cancelledText() const {
  return tr("cancelled; nothing was changed");
}

void MainWindow::refreshPanels() {
  m_tracks->setRows(m_session.track_rows());
  updateTimeline();
  m_undoAction->setEnabled(!m_busy && m_session.can_undo());
  m_undistortAction->setEnabled(m_session.project().lens.has_value());
  m_writePlateAction->setEnabled(!m_busy && m_session.project().lens.has_value());
  m_redistortAction->setEnabled(!m_busy && m_session.project().lens.has_value());
  m_scene->setScene(m_session.scene());
  refreshHealth();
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

void MainWindow::setBusy(bool busy) {
  m_busy = busy;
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
  m_retrackAction->setEnabled(open && !busy && m_tracks->selectedId() >= 0);
  m_extendAction->setEnabled(open && !busy && !m_session.project().trackers.empty());
  m_rangeAction->setEnabled(open && !busy);
  m_view->setEditable(!busy);
  m_undoAction->setEnabled(!busy && m_session.can_undo());
  m_deselectAction->setEnabled(!busy);  // Esc cancels while a step runs, and deselects otherwise
  updatePointActions();
}

void MainWindow::trackOnly() {
  startStep(true, false);
}
void MainWindow::solveOnly() {
  startStep(false, true);
}
void MainWindow::trackAndSolve() {
  startStep(true, true);
}

void MainWindow::startStep(bool track, bool solve) {
  startJob([this, track, solve](const librecam::Session::Progress& progress) -> JobResult {
    QString message;
    if (track) {
      const auto tracked = m_session.track(m_settings, 0, progress, &m_cancel);
      if (!tracked.ok()) {
        return {false, librecam::is_cancelled(tracked.error()) ? cancelledText()
                                                                : QString::fromStdString(tracked.error().message)};
      }
      message = tr("%1 tracks").arg(tracked.value().tracks);
    }
    if (solve) {
      progress("solving", -1.0);
      librecam::PipelineOptions options;
      options.cancel = &m_cancel;
      const auto solved = m_session.solve(options);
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
  });
}

void MainWindow::startJob(Work work) {
  if (m_busy || !m_session.has_sequence()) {
    emit stepFinished(false, tr("busy or no sequence open"));
    return;
  }
  m_cancel = false;
  setBusy(true);
  // The worker owns the session while it runs; the UI reads it again once it has finished.
  m_worker = QThread::create([this, work = std::move(work)] {
    const librecam::Session::Progress progress = [this](const std::string& stage, double f) {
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
    QMetaObject::invokeMethod(
        this,
        [this, result] {
          setBusy(false);
          m_statusLabel->setText(result.message);
          showFrame(m_slider->value());
          refreshPanels();
          emit stepFinished(result.ok, result.message);
        },
        Qt::QueuedConnection);
  });
  connect(m_worker, &QThread::finished, m_worker, &QObject::deleteLater);
  connect(m_worker, &QObject::destroyed, this, [this] { m_worker = nullptr; });
  m_worker->start();
}

void MainWindow::openSequenceDialog() {
  const QString path = QFileDialog::getOpenFileName(this, tr("Open image sequence (any frame)"));
  if (path.isEmpty()) {
    return;
  }
  std::pair<int, int> range{0, 0};
  QString inputSpace;
  if (!rangeDialog(path, true, range, inputSpace, nullptr)) {
    return;
  }
  openSequence(path, range, inputSpace);
}

bool MainWindow::rangeDialog(const QString& spec, bool loading, std::pair<int, int>& range,
                             QString& inputSpace, bool* extend) {
  const auto whole = librecam::Session::probe_range(spec.toStdString());
  if (!whole.ok()) {
    m_statusLabel->setText(QString::fromStdString(whole.error().message));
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
    const std::string guess = holds_linear_light(spec.toStdString()) ? m_display.linear_input_space()
                                                                      : m_display.default_input_space();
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
    m_statusLabel->setText(QString::fromStdString(changed.error().message));
    startPrefetch();
    return false;
  }
  rangeChanged();
  const bool grew = m_session.first_frame() < oldFirst || m_session.last_frame() > oldLast;
  if (extend && grew && !m_session.project().trackers.empty()) {
    extendTracks();
  } else {
    m_statusLabel->setText(tr("frames %1 to %2").arg(m_session.first_frame()).arg(m_session.last_frame()));
  }
  return true;
}

void MainWindow::rangeChanged() {
  const int lo = m_session.first_frame();
  const int hi = m_session.last_frame();
  if (m_playTimer->isActive()) {
    togglePlay();
  }
  m_in = m_out = -1;  // the work range belonged to the old frames
  m_timeline->setWorkRange(std::nullopt);
  m_slider->setRange(lo, hi);
  m_timeline->setRange(lo, hi);
  const int frame = std::clamp(m_slider->value(), lo, hi);
  m_slider->setValue(frame);
  startPrefetch();
  showFrame(frame);
  refreshPanels();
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
  const QString path = QFileDialog::getOpenFileName(this, tr("Open project"), {}, "*.json");
  if (path.isEmpty()) {
    return;
  }
  const auto loaded = m_session.load(path.toStdString());
  m_statusLabel->setText(loaded.ok() ? tr("project loaded; open its sequence to see the tracks")
                                     : QString::fromStdString(loaded.error().message));
  refreshPanels();
}

void MainWindow::saveProjectDialog() {
  const QString path = QFileDialog::getSaveFileName(this, tr("Save project"), {}, "*.json");
  if (path.isEmpty()) {
    return;
  }
  const auto saved = m_session.save(path.toStdString());
  m_statusLabel->setText(saved.ok() ? tr("saved %1").arg(path)
                                    : QString::fromStdString(saved.error().message));
}

bool MainWindow::loadLensProfile(const QString& path) {
  if (m_busy) {
    return false;
  }
  const auto loaded = librecam::load_lens_profile_with_sigma(path.toStdString());
  if (!loaded.ok()) {
    m_statusLabel->setText(QString::fromStdString(loaded.error().message));
    return false;
  }
  m_session.set_lens_profile(loaded.value().lens, loaded.value().sigma);
  m_statusLabel->setText(tr("lens profile loaded; Solve (S) uses it as a starting point and may adjust it"));
  return true;
}

void MainWindow::setUndistorted(bool on) {
  m_undistortAction->setChecked(on);
}

bool MainWindow::exportTo(const QString& exporterId, const QString& directory) {
  const auto written = m_session.export_to(exporterId.toStdString(), directory.toStdString());
  m_statusLabel->setText(written.ok() ? tr("exported %1 files to %2").arg(written.value().size()).arg(directory)
                                      : QString::fromStdString(written.error().message));
  return written.ok();
}

void MainWindow::lensProfileDialog() {
  const QString path = QFileDialog::getOpenFileName(this, tr("Open lens profile"), {}, "*.json");
  if (!path.isEmpty()) {
    loadLensProfile(path);
  }
}

void MainWindow::exportDialog() {
  QStringList ids;
  for (const std::string& id : librecam::Session::exporter_ids()) {
    ids << QString::fromStdString(id);
  }
  bool accepted = false;
  const QString id = QInputDialog::getItem(this, tr("Export camera"), tr("Format:"), ids, 0, false, &accepted);
  if (!accepted) {
    return;
  }
  const QString dir = QFileDialog::getExistingDirectory(this, tr("Export to folder"));
  if (!dir.isEmpty()) {
    exportTo(id, dir);
  }
}

void MainWindow::writeUndistortedPlate(const QString& directory) {
  startJob([this, directory](const librecam::Session::Progress& progress) -> JobResult {
    const auto written = m_session.write_undistorted_plate(directory.toStdString(), progress, &m_cancel);
    if (!written.ok()) {
      return {false, librecam::is_cancelled(written.error())
                         ? tr("cancelled; the frames already written are in %1").arg(directory)
                         : QString::fromStdString(written.error().message)};
    }
    return {true, tr("%1 undistorted frames written to %2").arg(written.value()).arg(directory)};
  });
}

void MainWindow::redistortRender(const QString& renderSpec, const QString& directory) {
  startJob([this, renderSpec, directory](const librecam::Session::Progress& progress) -> JobResult {
    const auto written =
        m_session.write_redistorted(renderSpec.toStdString(), directory.toStdString(), progress, &m_cancel);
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

}  // namespace LibreCam
