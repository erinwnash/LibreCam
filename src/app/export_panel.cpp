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
  m_range = new QCheckBox(tr("Only the work range"), this);
  m_range->setToolTip(tr("Write only the frames between In and Out."));
  form->addRow(m_range);
  layout->addLayout(form);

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
    saved.setValue("export/scale", m_scale->value());
    saved.setValue("export/rotationOrder", m_order->currentText());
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
}

double ExportPanel::fps() const {
  return m_fps->value();
}

double ExportPanel::scale() const {
  return m_scale->value();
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
