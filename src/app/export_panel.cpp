#include "export_panel.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QVBoxLayout>

namespace LibreCam {

ExportPanel::ExportPanel(QWidget* parent) : QWidget(parent) {
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(10, 8, 10, 8);
  layout->setSpacing(6);
  auto* title = new QLabel(tr("EXPORT"), this);
  title->setProperty("role", "section");
  layout->addWidget(title);

  auto* form = new QFormLayout();
  form->setContentsMargins(0, 0, 0, 0);
  m_format = new QComboBox(this);
  m_folder = new QLineEdit(this);
  m_folder->setPlaceholderText(tr("Folder to write into"));
  auto* browse = new QPushButton(tr("Browse..."), this);
  auto* row = new QHBoxLayout();
  row->addWidget(m_folder, 1);
  row->addWidget(browse);
  form->addRow(tr("Format"), m_format);
  form->addRow(tr("Folder"), row);
  m_fps = new QDoubleSpinBox(this);
  m_fps->setRange(1.0, 240.0);
  m_fps->setDecimals(3);
  m_fps->setValue(QSettings().value("export/fps", 24.0).toDouble());
  m_fps->setSuffix(tr(" fps"));
  m_fps->setToolTip(tr("The frame rate written into USD, Alembic and compositor scripts."));
  form->addRow(tr("Frame rate"), m_fps);
  m_offset = new QSpinBox(this);
  m_offset->setRange(-1000000, 1000000);
  m_offset->setValue(QSettings().value("export/frameOffset", 0).toInt());
  m_offset->setToolTip(tr("Added to the frame numbers in the files (for a comp that starts at 1001 while the plate starts at 0)."));
  form->addRow(tr("Frame number offset"), m_offset);
  m_scale = new QDoubleSpinBox(this);
  m_scale->setRange(0.0001, 100000.0);
  m_scale->setDecimals(4);
  m_scale->setValue(QSettings().value("export/scale", 1.0).toDouble());
  m_scale->setToolTip(tr("Scene scale for the 3D-package scripts: one world unit becomes this many units there."));
  form->addRow(tr("Scale"), m_scale);
  m_order = new QComboBox(this);
  m_order->addItems({QStringLiteral("ZXY"), QStringLiteral("XYZ"), QStringLiteral("XZY"), QStringLiteral("YXZ"),
                     QStringLiteral("YZX"), QStringLiteral("ZYX")});
  m_order->setCurrentText(QSettings().value("export/rotationOrder", QStringLiteral("ZXY")).toString());
  m_order->setToolTip(tr("Rotation order of the chan file."));
  form->addRow(tr("Rotation order"), m_order);
  m_up = new QComboBox(this);
  m_up->addItems({tr("Y up (most packages)"), tr("Z up (as in the 3D view)")});
  m_up->setCurrentIndex(QSettings().value("export/upAxis", 0).toInt());
  m_up->setToolTip(tr("Which way is up in the written file. The world in LibreCam is Z up."));
  form->addRow(tr("Up axis"), m_up);
  m_range = new QCheckBox(tr("Only the work range"), this);
  m_range->setToolTip(tr("Write only the frames between In and Out."));
  form->addRow(m_range);
  layout->addLayout(form);

  // STMaps: the lens as 32-bit float EXR lookup maps, for a compositor.
  m_lensOptions = new QWidget(this);
  auto* lens = new QFormLayout(m_lensOptions);
  lens->setContentsMargins(0, 0, 0, 0);
  m_undistort = new QCheckBox(tr("Undistort map (distorted plate to straight)"), m_lensOptions);
  m_undistort->setChecked(QSettings().value("export/stmapUndistort", true).toBool());
  m_redistort = new QCheckBox(tr("Redistort map (straight render back onto the plate)"), m_lensOptions);
  m_redistort->setChecked(QSettings().value("export/stmapRedistort", true).toBool());
  m_overscan = new QSpinBox(m_lensOptions);
  m_overscan->setRange(0, 4000);
  m_overscan->setSuffix(tr(" px"));
  m_overscan->setValue(QSettings().value("export/stmapOverscan", 0).toInt());
  m_overscan->setToolTip(tr("Pixels added on every side of each map, so a render with overscan can be redistorted."));
  m_single = new QCheckBox(tr("Only the current frame"), m_lensOptions);
  m_single->setChecked(QSettings().value("export/stmapSingle", true).toBool());
  m_single->setToolTip(tr("A lens that is the same on every frame gets one map of each kind either way; a zoom or "
                          "focus shot gets one per frame, or just this frame's."));
  auto* stmapNote = new QLabel(tr("32-bit float EXR, linear data: red and green hold the lookup position, 0 to 1. "
                                  "The lens profile and the OFX parameter file are written with them."),
                               m_lensOptions);
  stmapNote->setWordWrap(true);
  stmapNote->setProperty("role", "caption");
  lens->addRow(m_undistort);
  lens->addRow(m_redistort);
  lens->addRow(tr("Overscan"), m_overscan);
  lens->addRow(m_single);
  lens->addRow(stmapNote);
  layout->addWidget(m_lensOptions);
  m_lensOptions->setVisible(false);
  connect(m_format, &QComboBox::currentTextChanged, this, [this](const QString& id) {
    const bool lens_format = id == QLatin1String("lens");
    m_lensOptions->setVisible(lens_format);
    // The frame rate, scale and rotation order belong to the camera formats, not to the maps.
    m_fps->setEnabled(!lens_format);
    m_scale->setEnabled(!lens_format);
    m_order->setEnabled(!lens_format);
    m_up->setEnabled(!lens_format);
    m_range->setEnabled(!lens_format);
  });

  m_note = new QLabel(this);
  m_note->setWordWrap(true);
  m_note->setProperty("role", "caption");
  layout->addWidget(m_note);
  m_export = new QPushButton(tr("Export..."), this);
  layout->addWidget(m_export);
  layout->addStretch(1);

  m_folder->setText(QSettings().value("export/folder").toString());
  connect(browse, &QPushButton::clicked, this, [this] {
    const QString dir = QFileDialog::getExistingDirectory(this, tr("Export to folder"), m_folder->text());
    if (!dir.isEmpty()) {
      m_folder->setText(dir);
    }
  });
  connect(m_export, &QPushButton::clicked, this, [this] {
    QString dir = m_folder->text();
    if (dir.isEmpty()) {
      dir = QFileDialog::getExistingDirectory(this, tr("Export to folder"));
      if (dir.isEmpty()) {
        return;
      }
      m_folder->setText(dir);
    }
    QSettings saved;
    saved.setValue("export/folder", dir);
    saved.setValue("export/format", m_format->currentText());
    saved.setValue("export/fps", m_fps->value());
    saved.setValue("export/frameOffset", m_offset->value());
    saved.setValue("export/scale", m_scale->value());
    saved.setValue("export/rotationOrder", m_order->currentText());
    saved.setValue("export/upAxis", m_up->currentIndex());
    saved.setValue("export/stmapUndistort", m_undistort->isChecked());
    saved.setValue("export/stmapRedistort", m_redistort->isChecked());
    saved.setValue("export/stmapOverscan", m_overscan->value());
    saved.setValue("export/stmapSingle", m_single->isChecked());
    emit exportRequested(m_format->currentText(), dir);
  });
  setReady(false, tr("Solve the shot first."));
}

void ExportPanel::setFormats(const QStringList& ids) {
  m_format->clear();
  m_format->addItems(ids);
  const int at = m_format->findText(QSettings().value("export/format").toString());
  if (at >= 0) {
    m_format->setCurrentIndex(at);
  }
  m_lensOptions->setVisible(m_format->currentText() == QLatin1String("lens"));
}

std::string ExportPanel::lensKind() const {
  if (m_undistort->isChecked() && m_redistort->isChecked()) {
    return "both";
  }
  return m_undistort->isChecked() ? "undistort" : m_redistort->isChecked() ? "redistort" : "";
}

int ExportPanel::lensOverscan() const {
  return m_overscan->value();
}

bool ExportPanel::lensSingleFrame() const {
  return m_single->isChecked();
}

void ExportPanel::setFps(double fps) {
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

void ExportPanel::setReady(bool ready, const QString& why) {
  m_export->setEnabled(ready);
  m_note->setText(ready ? tr("The solved camera goes out with its lens. A lens fitted from the tracks is marked "
                             "as an estimate, never as measured.")
                        : why);
}

}  // namespace LibreCam
