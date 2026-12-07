#include "export_panel.hpp"

#include <algorithm>
#include <initializer_list>
#include <cmath>

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSettings>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QVBoxLayout>

namespace LibreCam {

namespace {

QLabel* caption(const QString& text, QWidget* parent) {
  auto* label = new QLabel(text, parent);
  label->setWordWrap(true);
  label->setProperty("role", "caption");
  return label;
}

}  // namespace

ExportPanel::ExportPanel(QWidget* parent) : QWidget(parent) {
  QSettings saved;
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(10, 8, 10, 8);
  layout->setSpacing(8);

  // One folder for everything written from here.
  {
    auto* row = new QHBoxLayout();
    row->addWidget(new QLabel(tr("Folder"), this));
    m_folder = new QLineEdit(this);
    m_folder->setPlaceholderText(tr("Folder to write into"));
    m_folder->setText(saved.value("export/folder").toString());
    auto* browse = new QPushButton(tr("Browse..."), this);
    row->addWidget(m_folder, 1);
    row->addWidget(browse);
    layout->addLayout(row);
    connect(browse, &QPushButton::clicked, this, [this] {
      const QString dir = QFileDialog::getExistingDirectory(this, tr("Export to folder"), m_folder->text());
      if (!dir.isEmpty()) {
        m_folder->setText(dir);
      }
    });
  }
  {
    auto* row = new QHBoxLayout;
    row->addWidget(new QLabel(tr("Name"), this));
    m_name = new QLineEdit(this);
    m_name->setToolTip(tr("Every file of an export starts with this: name.nk, name.usda, name_undistort.exr, "
                          "name_redistort.exr... Empty: the project's name. Letters, digits, '.', '-' and '_'; "
                          "anything else becomes '_'."));
    row->addWidget(m_name, 1);
    layout->addLayout(row);
  }

  // ----- The camera -----
  m_camera = new QGroupBox(tr("Camera"), this);
  {
    auto* form = new QFormLayout(m_camera);
    m_format = new QComboBox(m_camera);
    form->addRow(tr("Format"), m_format);
    m_fps = new QDoubleSpinBox(m_camera);
    m_fps->setRange(1.0, 240.0);
    m_fps->setDecimals(3);
    m_fps->setValue(saved.value("export/fps", 24.0).toDouble());
    m_fps->setSuffix(tr(" fps"));
    m_fps->setToolTip(tr("The shot's frame rate (also Calc > Frame rate), written into USD, Alembic and compositor "
                         "scripts. Read from the plate's files when they carry it."));
    form->addRow(tr("Frame rate"), m_fps);
    connect(m_fps, &QDoubleSpinBox::valueChanged, this, [this](double fps) { emit fpsEdited(fps); });
    m_offset = new QSpinBox(m_camera);
    m_offset->setRange(-1000000, 1000000);
    m_offset->setValue(saved.value("export/frameOffset", 0).toInt());
    m_offset->setToolTip(tr("Added to the frame numbers in the files (for a comp that starts at 1001 while the plate starts at 0)."));
    form->addRow(tr("Frame number offset"), m_offset);
    m_scale = new QDoubleSpinBox(m_camera);
    m_scale->setRange(0.0001, 100000.0);
    m_scale->setDecimals(4);
    m_scale->setValue(saved.value("export/scale", 1.0).toDouble());
    m_scale->setToolTip(tr("Scene scale for the 3D-package scripts: one world unit becomes this many units there."));
    form->addRow(tr("Scale"), m_scale);
    m_order = new QComboBox(m_camera);
    m_order->addItems({QStringLiteral("ZXY"), QStringLiteral("XYZ"), QStringLiteral("XZY"), QStringLiteral("YXZ"),
                       QStringLiteral("YZX"), QStringLiteral("ZYX")});
    m_order->setCurrentText(saved.value("export/rotationOrder", QStringLiteral("ZXY")).toString());
    m_order->setToolTip(tr("Rotation order of the chan file."));
    form->addRow(tr("Rotation order"), m_order);
    m_up = new QComboBox(m_camera);
    m_up->addItems({tr("Y up (most packages)"), tr("Z up (as in the 3D view)")});
    m_up->setCurrentIndex(saved.value("export/upAxis", 0).toInt());
    m_up->setToolTip(tr("Which way is up in the written file. The world in LibreCam is Z up."));
    form->addRow(tr("Up axis"), m_up);
    m_range = new QCheckBox(tr("Only the work range"), m_camera);
    m_range->setToolTip(tr("Write only the frames between In and Out."));
    form->addRow(m_range);
    m_geometry = new QCheckBox(tr("With the ground and the proxy geometry"), m_camera);
    m_geometry->setToolTip(tr("USD and Alembic: the ground grid and every proxy go in beside the camera, each as an "
                              "object with its own pivot. The other formats carry the camera and points only."));
    m_geometry->setChecked(true);
    form->addRow(m_geometry);
    m_linearKeys = new QCheckBox(tr("Linear camera keys"), m_camera);
    m_linearKeys->setToolTip(tr("Maya, Blender, Houdini and Nuke: key the camera with linear interpolation, so it "
                                "follows the solved path exactly between frames (motion blur samples there). Off: the "
                                "package's default spline, which can overshoot slightly."));
    m_linearKeys->setChecked(saved.value("export/linearKeys", true).toBool());
    form->addRow(m_linearKeys);
    m_note = caption(QString(), m_camera);
    form->addRow(m_note);
    m_export = new QPushButton(tr("Export camera..."), m_camera);
    form->addRow(m_export);
    connect(m_export, &QPushButton::clicked, this, [this] {
      const QString dir = folder();
      if (!dir.isEmpty()) {
        emit exportRequested(m_format->currentData().toString(), dir);
      }
    });
  }
  layout->addWidget(m_camera);

  // ----- 2D tracks and 3D points -----
  m_tracks = new QGroupBox(tr("2D tracks and 3D points"), this);
  {
    auto* form = new QFormLayout(m_tracks);
    m_trackWhat = new QComboBox(m_tracks);
    // 2D tracks first (TrackFormat order), then 3D points (PointFormat order).
    m_trackWhat->addItems({tr("2D tracks: CSV, one row per point and frame"), tr("2D tracks: CSV, one row per frame"),
                           tr("2D tracks: TSV"), tr("2D tracks: JSON"), tr("2D tracks: text, one file per point"),
                           tr("2D tracks: compositor text (bottom-left origin)"), tr("3D points: CSV"),
                           tr("3D points: JSON"), tr("3D points: PLY"), tr("3D points: XYZ"), tr("3D points: OBJ")});
    m_trackWhat->setCurrentIndex(saved.value("export/trackWhat", 0).toInt());
    form->addRow(tr("Write"), m_trackWhat);
    m_trackCoords = new QComboBox(m_tracks);
    m_trackCoords->addItems({tr("Centre of the top-left pixel is 0,0 (as LibreCam)"), tr("Top-left corner of the image is 0,0"),
                             tr("Bottom-left corner is 0,0, y up (compositors)")});
    m_trackCoords->setCurrentIndex(saved.value("export/trackCoords", 0).toInt());
    form->addRow(tr("2D positions"), m_trackCoords);
    m_trackSelected = new QCheckBox(tr("Only the selected points"), m_tracks);
    form->addRow(m_trackSelected);
    m_trackLost = new QCheckBox(tr("Include lost and switched-off frames"), m_tracks);
    form->addRow(m_trackLost);
    m_trackRange = new QCheckBox(tr("Only the work range"), m_tracks);
    form->addRow(m_trackRange);
    m_trackExport = new QPushButton(tr("Export tracks..."), m_tracks);
    form->addRow(m_trackExport);
    const auto coordsFollow = [this](int i) { m_trackCoords->setEnabled(i < 6); };
    connect(m_trackWhat, &QComboBox::currentIndexChanged, this, coordsFollow);
    coordsFollow(m_trackWhat->currentIndex());
    connect(m_trackExport, &QPushButton::clicked, this, [this] {
      const QString dir = folder();
      if (!dir.isEmpty()) {
        emit tracksRequested(dir);
      }
    });
  }
  layout->addWidget(m_tracks);

  // ----- The lens: maps, undistorted plate, redistorting a render -----
  m_lens = new QGroupBox(tr("Distortion"), this);
  {
    auto* form = new QFormLayout(m_lens);
    m_overscanMode = new QComboBox(m_lens);
    m_overscanMode->addItems({tr("Pixels on every side"), tr("Percent of the plate"), tr("Final size")});
    m_overscanMode->setToolTip(tr("How much bigger the undistorted image is than the plate. Percent is a share of the "
                                  "plate's own size (10 % makes it 1.1 times as wide and as tall). The redistort "
                                  "maps and redistorted renders are always the plate's size."));
    m_overscanMode->setCurrentIndex(saved.value("export/overscanMode", 0).toInt());
    form->addRow(tr("Overscan"), m_overscanMode);
    m_overscanOverride = new QCheckBox(tr("Override the project's overscan for this export"), m_lens);
    m_overscanOverride->setToolTip(tr("The overscan is the project's, set on the Distortion page, so the undistorted "
                                      "plate cache, the plates and the maps all match. Tick to use other values here "
                                      "(shown in red); untick to go back to the project's."));
    form->addRow(m_overscanOverride);
    m_overscanPixels = new QDoubleSpinBox(m_lens);
    m_overscanPixels->setRange(0.0, 20000.0);
    m_overscanPixels->setDecimals(0);
    m_overscanPixels->setSuffix(tr(" px"));
    m_overscanPixels->setValue(saved.value("export/overscanPixels", saved.value("export/stmapOverscan", 0)).toDouble());
    m_overscanPercent = new QDoubleSpinBox(m_lens);
    m_overscanPercent->setRange(0.0, 400.0);
    m_overscanPercent->setDecimals(2);
    m_overscanPercent->setSingleStep(1.0);
    m_overscanPercent->setSuffix(tr(" %"));
    m_overscanPercent->setValue(saved.value("export/overscanPercent", 10.0).toDouble());
    m_overscanSize = new QWidget(m_lens);
    {
      auto* row = new QHBoxLayout(m_overscanSize);
      row->setContentsMargins(0, 0, 0, 0);
      m_overscanWidth = new QSpinBox(m_overscanSize);
      m_overscanHeight = new QSpinBox(m_overscanSize);
      for (QSpinBox* box : {m_overscanWidth, m_overscanHeight}) {
        box->setRange(1, 100000);
        box->setSuffix(tr(" px"));
      }
      m_overscanWidth->setValue(saved.value("export/overscanWidth", 2048).toInt());
      m_overscanHeight->setValue(saved.value("export/overscanHeight", 1152).toInt());
      row->addWidget(m_overscanWidth, 1);
      row->addWidget(new QLabel(QStringLiteral("x"), m_overscanSize));
      row->addWidget(m_overscanHeight, 1);
    }
    form->addRow(tr("Amount"), m_overscanPixels);
    form->addRow(tr("Amount"), m_overscanPercent);
    form->addRow(tr("Size"), m_overscanSize);
    m_overscanReadout = caption(QString(), m_lens);
    form->addRow(m_overscanReadout);
    const auto modeFollows = [this, form](int mode) {
      form->setRowVisible(m_overscanPixels, mode == 0);
      form->setRowVisible(m_overscanPercent, mode == 1);
      form->setRowVisible(m_overscanSize, mode == 2);
      updateOverscanReadout();
    };
    connect(m_overscanMode, &QComboBox::currentIndexChanged, this, modeFollows);
    for (QDoubleSpinBox* box : {m_overscanPixels, m_overscanPercent}) {
      connect(box, &QDoubleSpinBox::valueChanged, this, [this] { updateOverscanReadout(); });
    }
    for (QSpinBox* box : {m_overscanWidth, m_overscanHeight}) {
      connect(box, &QSpinBox::valueChanged, this, [this] { updateOverscanReadout(); });
    }
    modeFollows(m_overscanMode->currentIndex());
    connect(m_overscanOverride, &QCheckBox::toggled, this, [this] {
      applyOverscanLock();
      updateOverscanReadout();
    });
    applyOverscanLock();

    m_undistort = new QCheckBox(tr("Undistort map (distorted plate to straight, with the overscan)"), m_lens);
    m_undistort->setChecked(saved.value("export/stmapUndistort", true).toBool());
    m_redistort = new QCheckBox(tr("Redistort map (straight render back onto the plate, plate size)"), m_lens);
    m_redistort->setChecked(saved.value("export/stmapRedistort", true).toBool());
    m_single = new QCheckBox(tr("Only the current frame's maps"), m_lens);
    m_single->setChecked(saved.value("export/stmapSingle", true).toBool());
    m_single->setToolTip(tr("A lens that is the same on every frame gets one map of each kind either way; a zoom or "
                            "focus shot gets one per frame, or just this frame's."));
    form->addRow(m_undistort);
    form->addRow(m_redistort);
    form->addRow(m_single);
    m_writeMaps = new QPushButton(tr("Write STMaps..."), m_lens);
    m_writeMaps->setToolTip(tr("32-bit float EXR, linear data: red and green hold the lookup position, 0 to 1. The lens "
                               "profile and the OFX parameter file are written with them."));
    form->addRow(m_writeMaps);
    m_writePlate = new QPushButton(tr("Write the undistorted plate..."), m_lens);
    m_writePlate->setToolTip(tr("Every frame with the lens taken off, as float EXR at the overscanned size, to render CG "
                                "against an ideal camera."));
    form->addRow(m_writePlate);
    m_redistortRender = new QPushButton(tr("Redistort a render..."), m_lens);
    m_redistortRender->setToolTip(tr("A render made on the undistorted plate (at its overscanned size, with the overscan "
                                     "set here) gets the lens put back, at the plate's size, so it lays over the footage."));
    form->addRow(m_redistortRender);
    m_lensNote = caption(QString(), m_lens);
    form->addRow(m_lensNote);
    connect(m_writeMaps, &QPushButton::clicked, this, [this] {
      const QString dir = folder();
      if (!dir.isEmpty()) {
        emit stmapsRequested(dir);
      }
    });
    connect(m_writePlate, &QPushButton::clicked, this, [this] {
      const QString dir = folder();
      if (!dir.isEmpty()) {
        emit undistortedPlateRequested(dir);
      }
    });
    connect(m_redistortRender, &QPushButton::clicked, this, [this] {
      saveChoices();
      emit redistortRequested();
    });
  }
  layout->addWidget(m_lens);
  layout->addStretch(1);
  setReady(false, tr("Solve the shot first."));
  setLensReady(false, tr("There is no lens distortion yet: fit it (Distortion) or solve with a lens."));
}

void ExportPanel::setContext(Context context) {
  m_camera->setVisible(context == Context::kCamera || context == Context::kAll);
  m_tracks->setVisible(context == Context::kTrack || context == Context::kAll);
  m_lens->setVisible(context == Context::kDistortion || context == Context::kAll);
}

QString ExportPanel::folder() {
  QString dir = m_folder->text();
  if (dir.isEmpty()) {
    dir = QFileDialog::getExistingDirectory(this, tr("Export to folder"));
    if (dir.isEmpty()) {
      return {};
    }
    m_folder->setText(dir);
  }
  saveChoices();
  return dir;
}

void ExportPanel::saveChoices() {
  QSettings saved;
  if (m_pipelineFolder.isEmpty() || m_folder->text() != m_pipelineFolder) {  // the pipeline's is the project's own
    saved.setValue("export/folder", m_folder->text());
  }
  saved.setValue("export/format", m_format->currentData().toString());
  saved.setValue("export/fps", m_fps->value());
  saved.setValue("export/frameOffset", m_offset->value());
  saved.setValue("export/scale", m_scale->value());
  saved.setValue("export/linearKeys", m_linearKeys->isChecked());
  saved.setValue("export/rotationOrder", m_order->currentText());
  saved.setValue("export/upAxis", m_up->currentIndex());
  saved.setValue("export/trackWhat", m_trackWhat->currentIndex());
  saved.setValue("export/trackCoords", m_trackCoords->currentIndex());
  saved.setValue("export/stmapUndistort", m_undistort->isChecked());
  saved.setValue("export/stmapRedistort", m_redistort->isChecked());
  saved.setValue("export/stmapSingle", m_single->isChecked());
  saved.setValue("export/overscanMode", m_overscanMode->currentIndex());
  saved.setValue("export/overscanPixels", m_overscanPixels->value());
  saved.setValue("export/overscanPercent", m_overscanPercent->value());
  saved.setValue("export/overscanWidth", m_overscanWidth->value());
  saved.setValue("export/overscanHeight", m_overscanHeight->value());
}

void ExportPanel::setFormats(const QStringList& ids) {
  m_format->clear();
  for (const QString& id : ids) {
    if (id != QLatin1String("lens")) {  // the maps are in the Distortion section
      // Shown names: the new 3D system's script is plain "nuke", the classic one "nuke (legacy)"; the id underneath
      // (what scripts and saved settings use) is unchanged.
      const QString shown = id == QLatin1String("nuke15") ? QStringLiteral("nuke")
                            : id == QLatin1String("nuke") ? QStringLiteral("nuke (legacy)")
                                                          : id;
      m_format->addItem(shown, id);
    }
  }
  const int at = m_format->findData(QSettings().value("export/format").toString());
  if (at >= 0) {
    m_format->setCurrentIndex(at);
  }
}

void ExportPanel::setPlateSize(int width, int height) {
  const bool first = m_plateWidth == 0;
  m_plateWidth = width;
  m_plateHeight = height;
  m_overscanWidth->setMinimum(std::max(1, width));
  m_overscanHeight->setMinimum(std::max(1, height));
  if (first && width > 0 && !QSettings().contains("export/overscanWidth")) {
    // A first final size: ten percent over the plate.
    m_overscanWidth->setValue(width + width / 10);
    m_overscanHeight->setValue(height + height / 10);
  }
  updateOverscanReadout();
}

void ExportPanel::updateOverscanReadout() {
  if (m_plateWidth <= 0 || m_plateHeight <= 0) {
    m_overscanReadout->setText(tr("Open a plate to see the sizes."));
    return;
  }
  const auto margins = librecam::resolve_overscan(overscan(), m_plateWidth, m_plateHeight);
  if (!margins.ok()) {
    m_overscanReadout->setText(QString::fromStdString(margins.error().message));
    return;
  }
  const librecam::Overscan& o = margins.value();
  m_overscanReadout->setText((overscanOverridden() ? tr("OVERRIDDEN: not the project's overscan. ")
                                                   : tr("The project's overscan (Distortion page). ")) +
                             tr("Undistorted: %1 x %2 (left %3, top %4, right %5, bottom %6). Redistort maps and "
                                "redistorted renders: %7 x %8, the plate's size.")
                                 .arg(m_plateWidth + o.left + o.right)
                                 .arg(m_plateHeight + o.top + o.bottom)
                                 .arg(o.left)
                                 .arg(o.top)
                                 .arg(o.right)
                                 .arg(o.bottom)
                                 .arg(m_plateWidth)
                                 .arg(m_plateHeight));
  if (m_neededOverscan.has_value()) {
    const librecam::Overscan& n = *m_neededOverscan;
    const bool enough = o.left >= n.left && o.top >= n.top && o.right >= n.right && o.bottom >= n.bottom;
    const double share = 100.0 * std::max(static_cast<double>(n.left + n.right) / m_plateWidth,
                                          static_cast<double>(n.top + n.bottom) / m_plateHeight);
    QString line = tr("Keeping every plate pixel through this lens needs at least left %1, top %2, right %3, bottom %4 "
                      "(about %5 %).")
                       .arg(n.left)
                       .arg(n.top)
                       .arg(n.right)
                       .arg(n.bottom)
                       .arg(std::ceil(share * 10.0) / 10.0);
    if (!enough) {
      line = QStringLiteral("<span style='color:#d33'>") +
             tr("Too little overscan: the undistorted plate loses its edges and the redistort cannot bring them back. ")
                 .toHtmlEscaped() +
             line.toHtmlEscaped() + QStringLiteral("</span>");
    }
    m_overscanReadout->setText(m_overscanReadout->text().toHtmlEscaped() + QStringLiteral("<br>") + line);
  }
}

void ExportPanel::setNeededOverscan(std::optional<librecam::Overscan> needed) {
  if (needed == m_neededOverscan) {
    return;
  }
  m_neededOverscan = needed;
  updateOverscanReadout();
}

void ExportPanel::setProjectOverscan(const librecam::OverscanSpec& spec) {
  m_projectOverscan = spec;
  applyOverscanLock();
  updateOverscanReadout();
}

bool ExportPanel::overscanOverridden() const {
  return m_overscanOverride != nullptr && m_overscanOverride->isChecked();
}

void ExportPanel::showSpec(const librecam::OverscanSpec& spec) {
  const QSignalBlocker b0(m_overscanMode);
  const QSignalBlocker b1(m_overscanPixels);
  const QSignalBlocker b2(m_overscanPercent);
  const QSignalBlocker b3(m_overscanWidth);
  const QSignalBlocker b4(m_overscanHeight);
  switch (spec.mode) {
    case librecam::OverscanMode::kPercent:
      m_overscanMode->setCurrentIndex(1);
      m_overscanPercent->setValue(spec.amount);
      break;
    case librecam::OverscanMode::kSize:
      m_overscanMode->setCurrentIndex(2);
      m_overscanWidth->setValue(spec.width);
      m_overscanHeight->setValue(spec.height);
      break;
    case librecam::OverscanMode::kPixels:
      m_overscanMode->setCurrentIndex(0);
      m_overscanPixels->setValue(spec.amount);
      break;
  }
  // The rows that show follow the mode (the signal was blocked).
  if (auto* form = qobject_cast<QFormLayout*>(m_lens->layout())) {
    const int mode = m_overscanMode->currentIndex();
    form->setRowVisible(m_overscanPixels, mode == 0);
    form->setRowVisible(m_overscanPercent, mode == 1);
    form->setRowVisible(m_overscanSize, mode == 2);
  }
}

void ExportPanel::applyOverscanLock() {
  const bool over = overscanOverridden();
  if (!over) {
    showSpec(m_projectOverscan);
  }
  const QString red = over ? QStringLiteral("color: #e04848;") : QString();
  for (QWidget* w : std::initializer_list<QWidget*>{m_overscanMode, m_overscanPixels, m_overscanPercent,
                                                    m_overscanWidth, m_overscanHeight}) {
    w->setEnabled(over);
    w->setStyleSheet(red);
  }
  m_overscanOverride->setStyleSheet(over ? QStringLiteral("color: #e04848; font-weight: bold;") : QString());
}

librecam::OverscanSpec ExportPanel::overscan() const {
  if (!overscanOverridden()) {
    return m_projectOverscan;
  }
  librecam::OverscanSpec spec;
  switch (m_overscanMode->currentIndex()) {
    case 1:
      spec.mode = librecam::OverscanMode::kPercent;
      spec.amount = m_overscanPercent->value();
      break;
    case 2:
      spec.mode = librecam::OverscanMode::kSize;
      spec.width = m_overscanWidth->value();
      spec.height = m_overscanHeight->value();
      break;
    default:
      spec.mode = librecam::OverscanMode::kPixels;
      spec.amount = m_overscanPixels->value();
      break;
  }
  return spec;
}

void ExportPanel::setDefaultName(const QString& name) {
  if (name == m_defaultName) {
    return;
  }
  // A new project starts from its own name; a name typed for the previous project does not carry over.
  m_defaultName = name;
  m_name->clear();
  m_name->setPlaceholderText(name);
}

void ExportPanel::setPipelineDefaults(const QString& folder, const QString& source, const QString& problem) {
  if (!problem.isEmpty()) {
    m_name->setToolTip(tr("The pipeline settings could not name this export: %1").arg(problem));
    return;
  }
  if (folder.isEmpty()) {
    if (!m_pipelineFolder.isEmpty() && m_folder->text() == m_pipelineFolder) {
      m_folder->setText(QSettings().value("export/folder").toString());
    }
    m_pipelineFolder.clear();
    m_folder->setToolTip(QString());
    return;
  }
  if (folder != m_pipelineFolder) {
    m_pipelineFolder = folder;
    m_folder->setText(folder);
  }
  m_folder->setToolTip(tr("From %1.").arg(source));
  m_name->setToolTip(tr("Empty: the name from %1 (%2).").arg(source, m_defaultName));
}

std::string ExportPanel::exportName() const {
  const QString typed = m_name->text().trimmed();
  return (typed.isEmpty() ? m_defaultName : typed).toStdString();
}

std::string ExportPanel::lensKind() const {
  if (m_undistort->isChecked() && m_redistort->isChecked()) {
    return "both";
  }
  return m_undistort->isChecked() ? "undistort" : m_redistort->isChecked() ? "redistort" : "";
}

bool ExportPanel::lensSingleFrame() const {
  return m_single->isChecked();
}

int ExportPanel::trackWhat() const {
  return m_trackWhat->currentIndex();
}

int ExportPanel::trackCoordinates() const {
  return m_trackCoords->currentIndex();
}

bool ExportPanel::trackSelectedOnly() const {
  return m_trackSelected->isChecked();
}

bool ExportPanel::trackIncludeLost() const {
  return m_trackLost->isChecked();
}

bool ExportPanel::trackWorkRange() const {
  return m_trackRange->isChecked();
}

void ExportPanel::setFps(double fps) {
  const QSignalBlocker block(m_fps);  // shown, not edited
  m_fps->setValue(fps);
}

int ExportPanel::frameOffset() const {
  return m_offset->value();
}

double ExportPanel::fps() const {
  return m_fps->value();
}

double ExportPanel::scale() const {
  return m_scale->value();
}

std::string ExportPanel::upAxis() const {
  return m_up->currentIndex() == 1 ? "z" : "y";
}

QString ExportPanel::rotationOrder() const {
  return m_order->currentText();
}

bool ExportPanel::onlyWorkRange() const {
  return m_range->isChecked();
}

bool ExportPanel::linearKeys() const {
  return m_linearKeys->isChecked();
}

bool ExportPanel::withGeometry() const {
  return m_geometry->isChecked();
}

void ExportPanel::setReady(bool ready, const QString& why) {
  m_export->setEnabled(ready);
  m_note->setText(ready ? tr("The solved camera goes out with its lens. A lens fitted from the tracks is marked "
                             "as an estimate, never as measured.")
                        : why);
}

void ExportPanel::setLensReady(bool ready, const QString& why) {
  for (QPushButton* b : {m_writeMaps, m_writePlate, m_redistortRender}) {
    b->setEnabled(ready);
  }
  m_lensNote->setText(ready ? QString() : why);
  m_lensNote->setVisible(!ready);
}

void ExportPanel::setTracksReady(bool ready) {
  m_trackExport->setEnabled(ready);
}

}  // namespace LibreCam
