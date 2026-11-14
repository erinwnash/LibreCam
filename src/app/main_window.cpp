#include "main_window.hpp"

#include <QAction>
#include <QDockWidget>
#include <QFileDialog>
#include <QInputDialog>
#include <QListWidget>
#include <QPlainTextEdit>
#include <QActionGroup>
#include <QMenuBar>
#include <QMetaObject>
#include <QMouseEvent>
#include <QPainter>
#include <QStatusBar>
#include <QThread>
#include <QVBoxLayout>
#include <QWidget>
#include <algorithm>
#include <utility>

#include "viewer/viewer_panel.hpp"

namespace LibreCam {

PlateView::PlateView(QWidget* parent) : QWidget(parent) {
  setMinimumSize(320, 240);
  setAutoFillBackground(false);
}

void PlateView::setImage(const QImage& image) {
  m_image = image;
  update();
}

void PlateView::setMarkers(std::vector<librecam::Marker> markers) {
  m_markers = std::move(markers);
  update();
}

QRectF PlateView::imageRect() const {
  const double scale = std::min(static_cast<double>(width()) / m_image.width(),
                                static_cast<double>(height()) / m_image.height());
  const double w = m_image.width() * scale;
  const double h = m_image.height() * scale;
  return {(width() - w) / 2.0, (height() - h) / 2.0, w, h};
}

void PlateView::mousePressEvent(QMouseEvent* event) {
  if (m_image.isNull() || event->button() != Qt::LeftButton) {
    return;
  }
  const QRectF target = imageRect();
  const QPointF p = event->position();
  if (!target.contains(p)) {
    return;
  }
  const double scale = target.width() / m_image.width();
  emit clicked((p.x() - target.left()) / scale - 0.5, (p.y() - target.top()) / scale - 0.5);
}

void PlateView::paintEvent(QPaintEvent* /*event*/) {
  QPainter painter(this);
  painter.fillRect(rect(), QColor(24, 24, 28));
  if (m_image.isNull()) {
    painter.setPen(QColor(150, 150, 160));
    painter.drawText(rect(), Qt::AlignCenter, tr("File > Open Sequence..."));
    return;
  }
  const QRectF target = imageRect();
  const double scale = target.width() / m_image.width();
  painter.drawImage(target, m_image);
  painter.setRenderHint(QPainter::Antialiasing);
  for (const librecam::Marker& m : m_markers) {
    const QPointF c(target.left() + (m.x + 0.5) * scale, target.top() + (m.y + 0.5) * scale);
    if (m.track_id == m_selected) {
      painter.setPen(QPen(QColor(255, 80, 80), 2.0));
      painter.drawEllipse(c, 9.0, 9.0);
    }
    painter.setPen(QPen(m.solved ? QColor(80, 220, 120) : QColor(240, 200, 60), 1.5));
    painter.drawLine(QPointF(c.x() - 5, c.y()), QPointF(c.x() + 5, c.y()));
    painter.drawLine(QPointF(c.x(), c.y() - 5), QPointF(c.x(), c.y() + 5));
  }
}

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
  auto* central = new QWidget(this);
  auto* layout = new QVBoxLayout(central);
  m_view = new PlateView(central);
  m_slider = new QSlider(Qt::Horizontal, central);
  m_slider->setEnabled(false);
  layout->addWidget(m_view, 1);
  layout->addWidget(m_slider);
  setCentralWidget(central);

  m_statusLabel = new QLabel(QString::fromUtf8(librecam::version().data()), this);
  m_progress = new QProgressBar(this);
  m_progress->setRange(0, 1000);
  m_progress->setMaximumWidth(200);
  m_progress->setVisible(false);
  statusBar()->addWidget(m_statusLabel, 1);
  statusBar()->addPermanentWidget(m_progress);

  auto* file = menuBar()->addMenu(tr("&File"));
  file->addAction(tr("Open &Sequence..."), QKeySequence::Open, this,
                  [this] { openSequenceDialog(); });
  file->addAction(tr("Open &Project..."), this, [this] { openProjectDialog(); });
  file->addAction(tr("&Save Project..."), QKeySequence::Save, this,
                  [this] { saveProjectDialog(); });
  file->addAction(tr("&Export Camera..."), this, [this] { exportDialog(); });
  file->addSeparator();
  file->addAction(tr("&Quit"), QKeySequence::Quit, this, &QWidget::close);

  auto* calc = menuBar()->addMenu(tr("&Calc"));
  m_trackAction = calc->addAction(tr("&Track"), QKeySequence(Qt::Key_T), this, [this] { trackOnly(); });
  m_solveAction = calc->addAction(tr("&Solve"), QKeySequence(Qt::Key_S), this, [this] { solveOnly(); });
  m_runAction = calc->addAction(tr("Track and Solve"), QKeySequence(Qt::Key_R), this,
                                [this] { trackAndSolve(); });
  auto* detect = calc->addMenu(tr("Feature detection size"));
  auto* group = new QActionGroup(this);
  for (const int scale : {1, 2, 4}) {
    QAction* a = detect->addAction(scale == 1 ? tr("Full size") : tr("1/%1 size (faster)").arg(scale));
    a->setCheckable(true);
    a->setChecked(scale == 1);
    group->addAction(a);
    connect(a, &QAction::triggered, this, [this, scale] { m_settings.image_scale = scale; });
  }
  calc->addAction(tr("Load &Lens Profile..."), this, [this] { lensProfileDialog(); });
  for (QAction* a : {m_trackAction, m_solveAction, m_runAction}) {
    a->setEnabled(false);
  }
  auto* view = menuBar()->addMenu(tr("&View"));
  m_undistortAction = view->addAction(tr("&Undistorted"));
  m_undistortAction->setCheckable(true);
  m_undistortAction->setEnabled(false);
  connect(m_undistortAction, &QAction::toggled, this, [this] { showFrame(m_slider->value()); });

  m_trackList = new QListWidget(this);
  auto* trackDock = new QDockWidget(tr("Tracks"), this);
  trackDock->setWidget(m_trackList);
  addDockWidget(Qt::RightDockWidgetArea, trackDock);
  m_health = new QPlainTextEdit(this);
  m_health->setReadOnly(true);
  auto* healthDock = new QDockWidget(tr("Solve health"), this);
  healthDock->setWidget(m_health);
  addDockWidget(Qt::RightDockWidgetArea, healthDock);
  m_scene = new SceneView(this);
  auto* sceneDock = new QDockWidget(tr("3D"), this);
  sceneDock->setWidget(m_scene);
  addDockWidget(Qt::BottomDockWidgetArea, sceneDock);
  connect(m_trackList, &QListWidget::currentItemChanged, this, [this](QListWidgetItem* item) {
    m_view->setSelected(item != nullptr ? item->data(Qt::UserRole).toInt() : -1);
  });
  auto* del = new QAction(tr("Delete tracker"), this);
  del->setShortcut(QKeySequence::Delete);
  connect(del, &QAction::triggered, this, [this] { deleteSelectedTracker(); });
  addAction(del);
  calc->addAction(del);
  connect(m_view, &PlateView::clicked, this, [this](double x, double y) {
    if (m_busy || !m_session.has_sequence()) {
      return;
    }
    const auto added = m_session.add_tracker(m_slider->value(), x, y);
    m_statusLabel->setText(added.ok() ? tr("tracker %1 placed; Track (T) follows it").arg(added.value())
                                      : QString::fromStdString(added.error().message));
    showFrame(m_slider->value());
  });
  connect(m_slider, &QSlider::valueChanged, this, [this](int f) { showFrame(f); });
  connect(this, &MainWindow::progressed, this, [this](const QString& stage, double fraction) {
    m_progress->setValue(static_cast<int>(fraction * 1000.0));
    m_statusLabel->setText(stage);
  });
  resize(1100, 760);
}

MainWindow::~MainWindow() {
  if (m_worker != nullptr) {
    m_worker->wait();
  }
}

QString MainWindow::title() const {
  return windowTitle();
}

bool MainWindow::openSequence(const QString& spec) {
  if (m_busy) {
    return false;
  }
  const auto opened = m_session.open_sequence(spec.toStdString());
  if (!opened.ok()) {
    m_statusLabel->setText(QString::fromStdString(opened.error().message));
    return false;
  }
  m_slider->setRange(m_session.first_frame(), m_session.last_frame());
  m_slider->setEnabled(true);
  for (QAction* a : {m_trackAction, m_runAction}) {
    a->setEnabled(true);
  }
  m_solveAction->setEnabled(false);
  m_slider->setValue(m_session.first_frame());
  showFrame(m_session.first_frame());
  m_statusLabel->setText(tr("%1 frames, %2 x %3")
                             .arg(m_session.last_frame() - m_session.first_frame() + 1)
                             .arg(m_session.project().camera.image_width)
                             .arg(m_session.project().camera.image_height));
  return true;
}

void MainWindow::showFrame(int frame) {
  if (!m_session.has_sequence()) {
    return;
  }
  const bool undistorted = m_undistortAction->isChecked() && m_session.project().lens.has_value();
  const auto image = m_session.frame_view(frame, undistorted);
  if (!image.ok()) {
    m_statusLabel->setText(QString::fromStdString(image.error().message));
    return;
  }
  // The viewer's CPU path turns the float plate into display bytes. Colour management for the
  // display is not wired yet: values are shown as stored.
  Plate plate;
  plate.width = image.value()->width;
  plate.height = image.value()->height;
  plate.rgbaLinear = image.value()->rgba;
  std::vector<unsigned char> bytes;
  compose(plate, View{}, DisplayChannel::kWeights, 0.0, 1.0, bytes);
  QImage out(plate.width, plate.height, QImage::Format_RGBA8888);
  for (int y = 0; y < plate.height && !bytes.empty(); ++y) {
    std::copy_n(bytes.data() + static_cast<std::size_t>(y) * plate.width * 4U,
                static_cast<std::size_t>(plate.width) * 4U, out.scanLine(y));
  }
  m_view->setImage(out);
  m_view->setMarkers(m_session.markers_at(frame, undistorted));
  m_scene->setCurrentFrame(frame);
  if (!m_busy) {
    refreshPanels();
  }
}

void MainWindow::deleteSelectedTracker() {
  const QListWidgetItem* item = m_trackList->currentItem();
  if (m_busy || item == nullptr) {
    return;
  }
  const auto removed = m_session.remove_tracker(item->data(Qt::UserRole).toInt());
  m_statusLabel->setText(removed.ok() ? tr("tracker deleted; solve again to use the rest")
                                      : QString::fromStdString(removed.error().message));
  showFrame(m_slider->value());
}

void MainWindow::refreshPanels() {
  const int keep = m_trackList->currentItem() != nullptr
                       ? m_trackList->currentItem()->data(Qt::UserRole).toInt()
                       : -1;
  m_trackList->clear();
  for (const librecam::TrackRow& r : m_session.track_rows()) {
    auto* item = new QListWidgetItem(
        tr("#%1  %2 frames%3%4%5")
            .arg(r.id)
            .arg(r.length)
            .arg(r.solved ? tr("  solved") : QString())
            .arg(r.manual ? tr("  manual") : QString())
            .arg(!r.bad ? QString()
                        : (r.rms_px < 0.0 ? tr("  BAD (no 3D point)")
                                          : tr("  BAD (%1 px)").arg(r.rms_px, 0, 'f', 2))));
    item->setData(Qt::UserRole, r.id);
    m_trackList->addItem(item);
    if (r.id == keep) {
      m_trackList->setCurrentItem(item);
    }
  }
  m_undistortAction->setEnabled(m_session.project().lens.has_value());
  m_scene->setScene(m_session.scene());
  const auto& health = m_session.health();
  if (!health.has_value()) {
    m_health->setPlainText(tr("Not solved yet."));
    return;
  }
  const librecam::HealthReport& h = health.value_or(librecam::HealthReport{});
  QString text = tr("RMS %1 px over %2 points\nframes registered %3 of %4\n"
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
  const bool open = m_session.has_sequence();
  m_trackAction->setEnabled(open && !busy);
  m_runAction->setEnabled(open && !busy);
  m_solveAction->setEnabled(open && !busy && !m_session.project().tracks.empty());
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
  if (m_busy || !m_session.has_sequence()) {
    emit stepFinished(false, tr("busy or no sequence open"));
    return;
  }
  setBusy(true);
  // The worker owns the session while it runs; the UI reads it again once it has finished.
  m_worker = QThread::create([this, track, solve] {
    QString message;
    bool ok = true;
    if (track) {
      const auto tracked = m_session.track(m_settings, 0, [this](const std::string& stage, double f) {
        QMetaObject::invokeMethod(
            this, [this, stage, f] { emit progressed(QString::fromStdString(stage), f); },
            Qt::QueuedConnection);
      });
      if (tracked.ok()) {
        message = tr("%1 tracks").arg(tracked.value().tracks);
      } else {
        ok = false;
        message = QString::fromStdString(tracked.error().message);
      }
    }
    if (ok && solve) {
      const auto solved = m_session.solve();
      if (solved.ok()) {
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
                         .arg(solved.value().lens_profile_deviation > 1.0 ? tr(" (stale for this shot)")
                                                                          : QString());
        }
      } else {
        ok = false;
        message = QString::fromStdString(solved.error().message);
      }
    }
    QMetaObject::invokeMethod(
        this,
        [this, ok, message] {
          setBusy(false);
          m_statusLabel->setText(message);
          showFrame(m_slider->value());
          emit stepFinished(ok, message);
        },
        Qt::QueuedConnection);
  });
  connect(m_worker, &QThread::finished, m_worker, &QObject::deleteLater);
  connect(m_worker, &QObject::destroyed, this, [this] { m_worker = nullptr; });
  m_worker->start();
}

void MainWindow::openSequenceDialog() {
  const QString path = QFileDialog::getOpenFileName(this, tr("Open image sequence (any frame)"));
  if (!path.isEmpty()) {
    openSequence(path);
  }
}

void MainWindow::openProjectDialog() {
  const QString path = QFileDialog::getOpenFileName(this, tr("Open project"), {}, "*.json");
  if (path.isEmpty()) {
    return;
  }
  const auto loaded = m_session.load(path.toStdString());
  m_statusLabel->setText(loaded.ok() ? tr("project loaded; open its sequence to see the tracks")
                                     : QString::fromStdString(loaded.error().message));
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
  const auto loaded = librecam::load_lens_profile_file(path.toStdString());
  if (!loaded.ok()) {
    m_statusLabel->setText(QString::fromStdString(loaded.error().message));
    return false;
  }
  m_session.set_lens_profile(loaded.value());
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

}  // namespace LibreCam
