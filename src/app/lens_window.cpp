#include "lens_window.hpp"

#include <QComboBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QScrollArea>
#include <QSpinBox>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <set>

#include "librecam/calib_profile.hpp"
#include "librecam/lens_model.hpp"
#include "plate_view.hpp"

namespace LibreCam {

namespace {

constexpr const char* kGridLayer = "lens grid";
constexpr const char* kFoundLayer = "lens found";
constexpr const char* kLinesLayer = "lens lines";

std::vector<std::pair<QPointF, QPointF>> cross(const librecam::Vec2& p, double r) {
  return {{QPointF(p.x() - r, p.y() - r), QPointF(p.x() + r, p.y() + r)},
          {QPointF(p.x() - r, p.y() + r), QPointF(p.x() + r, p.y() - r)}};
}

}  // namespace

LensWindow::LensWindow(librecam::Session& session, PlateView* plate, std::function<int()> currentFrame,
                       QWidget* parent)
    : QWidget(parent), m_session(session), m_plate(plate), m_currentFrame(std::move(currentFrame)) {
  auto* outer = new QVBoxLayout(this);
  outer->setContentsMargins(0, 0, 0, 0);
  auto* scroll = new QScrollArea(this);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  outer->addWidget(scroll);
  auto* page = new QWidget(scroll);
  scroll->setWidget(page);
  auto* layout = new QVBoxLayout(page);

  auto* setup = new QGroupBox(tr("Lens model and target"), page);
  auto* setupForm = new QFormLayout(setup);
  m_modelBox = new QComboBox(setup);
  std::set<std::string> seen;
  for (const librecam::LensModelEntry& e : librecam::builtin_lens_registry().entries()) {
    if (e.id != "identity" && seen.insert(e.id).second) {
      m_modelBox->addItem(QString::fromStdString(e.id));
    }
  }
  m_modelBox->setCurrentText(QStringLiteral("brown_conrady"));
  m_modelBox->setToolTip(tr("The distortion model to fit. Radial models suit most spherical lenses."));
  setupForm->addRow(tr("Model"), m_modelBox);
  m_kind = new QComboBox(setup);
  m_kind->addItems({tr("Checkerboard (inner corners)"), tr("ChArUco"), tr("Dots")});
  setupForm->addRow(tr("Target"), m_kind);
  m_columns = new QSpinBox(setup);
  m_columns->setRange(2, 100);
  m_columns->setValue(9);
  m_rows = new QSpinBox(setup);
  m_rows->setRange(2, 100);
  m_rows->setValue(6);
  auto* size = new QHBoxLayout();
  size->addWidget(m_columns);
  size->addWidget(new QLabel(tr("x"), setup));
  size->addWidget(m_rows);
  setupForm->addRow(tr("Columns x rows"), size);
  layout->addWidget(setup);

  auto* handles = new QGroupBox(tr("Handles (the lens as it stands)"), page);
  auto* handleForm = new QFormLayout(handles);
  const auto spin = [handles](double lo, double hi, int decimals) {
    auto* box = new QDoubleSpinBox(handles);
    box->setRange(lo, hi);
    box->setDecimals(decimals);
    box->setKeyboardTracking(false);
    return box;
  };
  m_cx = spin(-100000.0, 100000.0, 2);
  m_cy = spin(-100000.0, 100000.0, 2);
  m_focal = spin(1.0, 1000000.0, 1);
  m_cx->setToolTip(tr("Lens centre (principal point), x in plate pixels."));
  m_cy->setToolTip(tr("Lens centre (principal point), y in plate pixels."));
  m_focal->setToolTip(tr("Focal length in pixels. The start value (the longer image side) is a guess."));
  handleForm->addRow(tr("Centre x"), m_cx);
  handleForm->addRow(tr("Centre y"), m_cy);
  handleForm->addRow(tr("Focal (px)"), m_focal);
  m_paramBox = new QWidget(handles);
  m_paramForm = new QFormLayout(m_paramBox);
  m_paramForm->setContentsMargins(0, 0, 0, 0);
  handleForm->addRow(m_paramBox);
  layout->addWidget(handles);

  auto* actions = new QGroupBox(tr("Measure"), page);
  auto* actionLayout = new QVBoxLayout(actions);
  const auto button = [actions, actionLayout](const QString& text, const QString& tip) {
    auto* b = new QPushButton(text, actions);
    b->setToolTip(tip);
    actionLayout->addWidget(b);
    return b;
  };
  QPushButton* find = button(tr("Find the grid on this frame"),
                             tr("Looks for the target on the current frame and adds it as a view. Shoot the target "
                                "at several angles, reaching the corners of the frame."));
  QPushButton* fit = button(tr("Fit the virtual grid to the view"),
                            tr("Moves, turns and scales the drawn grid onto the found one for the current lens."));
  QPushButton* fromGrids = button(tr("Calibrate from the grid views"), tr("Fits the lens to every view found."));
  m_lineButton = button(tr("Draw a straight line"),
                        tr("Click along an edge that is straight in the scene (three points or more), away from the "
                           "centre, then press again to finish it."));
  m_lineButton->setCheckable(true);
  QPushButton* removeLine = button(tr("Remove the last line"), QString());
  QPushButton* fromLines = button(tr("Calibrate from the lines"), tr("Fits the lens so the drawn lines come out straight."));
  QPushButton* refine = button(tr("Refine the handles on the view"),
                               tr("Starts from the handles and fits them to the active grid view."));
  layout->addWidget(actions);

  auto* result = new QGroupBox(tr("Use it"), page);
  auto* resultLayout = new QVBoxLayout(result);
  auto* use = new QPushButton(tr("Use as the shot's lens profile"), result);
  use->setToolTip(tr("The next solve starts from this lens and may adjust it (as Calc > Load Lens Profile)."));
  auto* save = new QPushButton(tr("Save the profile..."), result);
  resultLayout->addWidget(use);
  resultLayout->addWidget(save);
  layout->addWidget(result);

  m_status = new QLabel(page);
  m_status->setWordWrap(true);
  layout->addWidget(m_status);
  QString guidance;
  for (const std::string& line : librecam::LensPanelModel::guidance()) {
    guidance += QStringLiteral("• ") + QString::fromStdString(line) + QLatin1Char('\n');
  }
  auto* hints = new QLabel(guidance.trimmed(), page);
  hints->setWordWrap(true);
  hints->setProperty("role", "caption");
  layout->addWidget(hints);
  layout->addStretch(1);

  connect(m_modelBox, &QComboBox::activated, this, [this] { reset(); });
  connect(m_kind, &QComboBox::activated, this, [this] { reset(); });
  connect(m_columns, &QSpinBox::editingFinished, this, [this] { reset(); });
  connect(m_rows, &QSpinBox::editingFinished, this, [this] { reset(); });
  for (QDoubleSpinBox* box : {m_cx, m_cy, m_focal}) {
    connect(box, &QDoubleSpinBox::valueChanged, this, [this] { handlesChanged(); });
  }
  connect(find, &QPushButton::clicked, this, [this] {
    if (!m_model) {
      return;
    }
    auto gray = m_session.tracking_gray(m_currentFrame());
    if (!gray.ok()) {
      report(QString::fromStdString(gray.error().message));
      return;
    }
    const auto& g = gray.value();
    const auto [lo, hi] = std::minmax_element(g.pixels.begin(), g.pixels.end());
    const float span = (lo != g.pixels.end() && *hi > *lo) ? *hi - *lo : 1.0F;
    librecam::GridImage image;
    image.width = g.width;
    image.height = g.height;
    image.pixels.resize(g.pixels.size());
    for (std::size_t i = 0; i < g.pixels.size(); ++i) {
      image.pixels[i] = static_cast<std::uint8_t>(std::clamp((g.pixels[i] - *lo) / span * 255.0F, 0.0F, 255.0F));
    }
    const auto found = m_model->detect_view(image);
    if (!found.ok()) {
      report(QString::fromStdString(found.error().message));
      return;
    }
    (void)m_model->fit_grid_to_view();
    report(tr("grid found on frame %1: %2 view(s) now").arg(m_currentFrame()).arg(m_model->views().size()));
    redraw();
  });
  connect(fit, &QPushButton::clicked, this, [this] {
    if (m_model) {
      const auto done = m_model->fit_grid_to_view();
      report(done.ok() ? tr("the grid is placed on the view") : QString::fromStdString(done.error().message));
      redraw();
    }
  });
  const auto calibrated = [this](const librecam::Result<librecam::CalibrationProfile>& r, const QString& what) {
    if (!r.ok()) {
      report(QString::fromStdString(r.error().message));
      return;
    }
    m_lastFit = r.value();
    rebuildHandles();
    report(tr("%1: done; the handles show the fitted lens").arg(what));
    redraw();
  };
  connect(fromGrids, &QPushButton::clicked, this, [this, calibrated] {
    if (m_model) {
      calibrated(m_model->calibrate_grid_views(), tr("calibrated from %1 grid view(s)").arg(m_model->views().size()));
    }
  });
  connect(fromLines, &QPushButton::clicked, this, [this, calibrated] {
    if (m_model) {
      calibrated(m_model->calibrate_lines(), tr("calibrated from %1 line(s)").arg(m_model->lines().size()));
    }
  });
  connect(refine, &QPushButton::clicked, this, [this, calibrated] {
    if (m_model) {
      calibrated(m_model->refine_manual(), tr("handles refined on the view"));
    }
  });
  connect(m_lineButton, &QPushButton::toggled, this, [this](bool on) {
    if (on) {
      m_drawing.clear();
      if (m_plate != nullptr) {
        m_plate->setPointCapture(true);
      }
      m_lineButton->setText(tr("Finish the line"));
      report(tr("click along a straight edge on the plate; press Finish the line when done"));
    } else {
      if (m_plate != nullptr) {
        m_plate->setPointCapture(false);
      }
      m_lineButton->setText(tr("Draw a straight line"));
      finishLine();
    }
  });
  if (m_plate != nullptr) {
    connect(m_plate, &PlateView::pointCaptured, this, [this](double x, double y) {
      if (m_lineButton->isChecked()) {
        m_drawing.emplace_back(x, y);
        redraw();
      }
    });
  }
  connect(removeLine, &QPushButton::clicked, this, [this] {
    if (m_model && !m_model->lines().empty()) {
      (void)m_model->remove_line(m_model->lines().size() - 1);
      redraw();
    }
  });
  connect(use, &QPushButton::clicked, this, [this] {
    if (m_model) {
      useProfile(m_lastFit.value_or(m_model->current_profile()), false);
    }
  });
  connect(save, &QPushButton::clicked, this, [this] {
    if (m_model) {
      useProfile(m_lastFit.value_or(m_model->current_profile()), true);
    }
  });
  reset();
}

LensWindow::~LensWindow() {
  setActive(false);
}

void LensWindow::reset() {
  const auto& camera = m_session.project().camera;
  if (camera.image_width <= 0 || camera.image_height <= 0) {
    m_model.reset();
    report(tr("Open a sequence first."));
    return;
  }
  librecam::GridSpec spec;
  spec.kind = static_cast<librecam::GridKind>(m_kind->currentIndex());
  spec.columns = m_columns->value();
  spec.rows = m_rows->value();
  auto made = librecam::LensPanelModel::create(spec, camera.image_width, camera.image_height,
                                               m_modelBox->currentText().toStdString());
  if (!made.ok()) {
    m_model.reset();
    report(QString::fromStdString(made.error().message));
    return;
  }
  m_model.emplace(std::move(made.value()));
  m_lastFit.reset();
  m_drawing.clear();
  rebuildHandles();
  report(tr("The handles start from a guess (estimated). Find grids or draw lines to measure the lens."));
  redraw();
}

void LensWindow::rebuildHandles() {
  if (!m_model) {
    return;
  }
  const QSignalBlocker a(m_cx), b(m_cy), c(m_focal);
  m_cx->setValue(m_model->intrinsics().cx);
  m_cy->setValue(m_model->intrinsics().cy);
  m_focal->setValue(m_model->intrinsics().fx);
  while (m_paramForm->rowCount() > 0) {
    m_paramForm->removeRow(0);
  }
  m_params.clear();
  const auto lens = librecam::make_lens_model(m_modelBox->currentText().toStdString());
  for (std::size_t i = 0; i < m_model->params().size(); ++i) {
    auto* box = new QDoubleSpinBox(m_paramBox);
    double lo = -10.0;
    double hi = 10.0;
    QString name = QStringLiteral("p%1").arg(i);
    if (lens.ok() && static_cast<int>(i) < lens.value()->parameter_count()) {
      const auto& meta = lens.value()->parameter_meta(static_cast<int>(i));
      lo = meta.min_value;
      hi = meta.max_value;
      name = QString::fromStdString(meta.name);
    }
    box->setRange(lo, hi);
    box->setDecimals(6);
    box->setSingleStep(std::max(1e-4, (hi - lo) / 1000.0));
    box->setKeyboardTracking(false);
    box->setValue(m_model->params()[i]);
    m_paramForm->addRow(name, box);
    m_params.push_back(box);
    connect(box, &QDoubleSpinBox::valueChanged, this, [this] { handlesChanged(); });
  }
}

void LensWindow::handlesChanged() {
  if (!m_model) {
    return;
  }
  m_model->set_centre(m_cx->value(), m_cy->value());
  m_model->set_focal(m_focal->value());
  for (std::size_t i = 0; i < m_params.size(); ++i) {
    (void)m_model->set_param(static_cast<int>(i), m_params[i]->value());
  }
  m_lastFit.reset();  // edited by hand: the profile is the handles as they stand
  redraw();
}

void LensWindow::finishLine() {
  if (!m_model) {
    return;
  }
  if (m_drawing.size() >= 3) {
    m_model->add_line(librecam::LineConstraint{m_drawing, 1.0});
    const auto diagnostics = m_model->line_diagnostics();
    const QString note = diagnostics.empty() ? QString() : QString::fromStdString(diagnostics.back().note);
    report(tr("line %1 added%2").arg(m_model->lines().size()).arg(note.isEmpty() ? QString() : QStringLiteral(": ") + note));
  } else if (!m_drawing.empty()) {
    report(tr("a line needs three points or more; it was not kept"));
  }
  m_drawing.clear();
  redraw();
}

void LensWindow::report(const QString& text) {
  QString line = text;
  if (m_model) {
    const librecam::GridResidual r = m_model->residual();
    line += tr("\n%1 grid view(s); grid residual %2 px RMS over %3 points; %4 line(s), %5 px from straight.")
                .arg(m_model->views().size())
                .arg(r.rms_px, 0, 'f', 3)
                .arg(r.count)
                .arg(m_model->lines().size())
                .arg(m_model->line_rms(), 0, 'f', 3);
  }
  m_status->setText(line);
  emit message(text);
}

void LensWindow::setActive(bool active) {
  m_active = active;
  if (!active && m_plate != nullptr) {
    m_plate->setOverlayLayer(QString::fromLatin1(kGridLayer), {}, Qt::cyan);
    m_plate->setOverlayLayer(QString::fromLatin1(kFoundLayer), {}, Qt::green);
    m_plate->setOverlayLayer(QString::fromLatin1(kLinesLayer), {}, Qt::magenta);
    m_plate->setPointCapture(false);
    if (m_lineButton != nullptr && m_lineButton->isChecked()) {
      const QSignalBlocker block(m_lineButton);
      m_lineButton->setChecked(false);
      m_lineButton->setText(tr("Draw a straight line"));
    }
  } else {
    redraw();
  }
}

void LensWindow::redraw() {
  if (m_plate == nullptr || !m_active || !m_model) {
    return;
  }
  const auto lens = librecam::make_lens_model(m_modelBox->currentText().toStdString());
  const librecam::Intrinsics& k = m_model->intrinsics();
  const std::vector<double>& params = m_model->params();
  // A grid point of the undistorted image through the current lens, in plate pixels.
  const auto through = [&](const librecam::Vec2& undistorted) -> std::optional<QPointF> {
    if (!lens.ok()) {
      return std::nullopt;
    }
    const librecam::Vec2 n((undistorted.x() - k.cx) / k.fx, (undistorted.y() - k.cy) / k.fy);
    librecam::Vec2 d;
    if (!lens.value()->distort(params.data(), n, d)) {
      return std::nullopt;
    }
    return QPointF(k.fx * d.x() + k.cx, k.fy * d.y() + k.cy);
  };
  const librecam::GridSpec& spec = m_model->grid().spec();
  const int count = librecam::grid_point_count(spec);
  const int cols = spec.kind == librecam::GridKind::kCharuco ? spec.columns - 1 : spec.columns;
  std::vector<std::pair<QPointF, QPointF>> grid;
  for (int id = 0; id < count && cols > 0; ++id) {
    const auto a = through(m_model->grid().undistorted_point(id));
    if (!a) {
      continue;
    }
    // Each edge in a few pieces, so it bends as the lens bends it.
    const auto edge_to = [&](int other) {
      constexpr int kPieces = 6;
      const librecam::Vec2 p0 = m_model->grid().undistorted_point(id);
      const librecam::Vec2 p1 = m_model->grid().undistorted_point(other);
      std::optional<QPointF> last = a;
      for (int i = 1; i <= kPieces; ++i) {
        const auto q = through(p0 + (p1 - p0) * (static_cast<double>(i) / kPieces));
        if (q && last) {
          grid.emplace_back(*last, *q);
        }
        last = q;
      }
    };
    if (id % cols != cols - 1 && id + 1 < count) {
      edge_to(id + 1);
    }
    if (id + cols < count) {
      edge_to(id + cols);
    }
  }
  m_plate->setOverlayLayer(QString::fromLatin1(kGridLayer), std::move(grid), QColor(80, 220, 255, 200));
  std::vector<std::pair<QPointF, QPointF>> found;
  if (!m_model->views().empty()) {
    for (const librecam::Vec2& c : m_model->views().back().corners) {
      for (const auto& seg : cross(c, 3.0)) {
        found.push_back(seg);
      }
    }
  }
  m_plate->setOverlayLayer(QString::fromLatin1(kFoundLayer), std::move(found), QColor(120, 255, 120), 1.2);
  std::vector<std::pair<QPointF, QPointF>> lines;
  const auto polyline = [&lines](const std::vector<librecam::Vec2>& points) {
    for (std::size_t i = 1; i < points.size(); ++i) {
      lines.emplace_back(QPointF(points[i - 1].x(), points[i - 1].y()), QPointF(points[i].x(), points[i].y()));
    }
    for (const librecam::Vec2& p : points) {
      for (const auto& seg : cross(p, 2.5)) {
        lines.push_back(seg);
      }
    }
  };
  for (const librecam::LineConstraint& line : m_model->lines()) {
    polyline(line.points);
  }
  polyline(m_drawing);
  m_plate->setOverlayLayer(QString::fromLatin1(kLinesLayer), std::move(lines), QColor(255, 90, 220), 1.4);
}

void LensWindow::useProfile(const librecam::CalibrationProfile& profile, bool save) {
  QString path;
  if (save) {
    path = QFileDialog::getSaveFileName(this, tr("Save the lens profile"), QStringLiteral("lens.json"),
                                        tr("Lens profiles (*.json)"));
    if (path.isEmpty()) {
      return;
    }
  } else {
    path = QDir::temp().filePath(QStringLiteral("librecam_lens_window_profile.json"));
  }
  const auto written = librecam::save_calibration_profile(path.toStdString(), profile);
  if (!written.ok()) {
    report(QString::fromStdString(written.error().message));
    return;
  }
  if (save) {
    report(tr("profile saved to %1").arg(path));
  } else {
    report(m_lastFit ? tr("the fitted lens is the shot's lens profile now; Solve (S) starts from it")
                     : tr("the handles are the shot's lens profile now (set by hand: an estimate); Solve (S) starts from it"));
    emit profileReady(path);
  }
}

}  // namespace LibreCam
