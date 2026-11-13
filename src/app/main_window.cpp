#include "main_window.hpp"

#include <QAction>
#include <QFileDialog>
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
  file->addSeparator();
  file->addAction(tr("&Quit"), QKeySequence::Quit, this, &QWidget::close);

  auto* calc = menuBar()->addMenu(tr("&Calc"));
  m_trackAction = calc->addAction(tr("&Track"), QKeySequence(Qt::Key_T), this, [this] { trackOnly(); });
  m_solveAction = calc->addAction(tr("&Solve"), QKeySequence(Qt::Key_S), this, [this] { solveOnly(); });
  m_runAction = calc->addAction(tr("Track and Solve"), QKeySequence(Qt::Key_R), this,
                                [this] { trackAndSolve(); });
  for (QAction* a : {m_trackAction, m_solveAction, m_runAction}) {
    a->setEnabled(false);
  }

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
  const auto image = m_session.frame(frame);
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
  m_view->setMarkers(m_session.markers_at(frame));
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
      const auto tracked = m_session.track({}, 0, [this](const std::string& stage, double f) {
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

}  // namespace LibreCam
