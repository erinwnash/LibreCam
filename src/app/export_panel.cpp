#include "export_panel.hpp"

#include <QComboBox>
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

void ExportPanel::setReady(bool ready, const QString& why) {
  m_export->setEnabled(ready);
  m_note->setText(ready ? tr("The solved camera goes out with its lens. A lens fitted from the tracks is marked "
                             "as an estimate, never as measured.")
                        : why);
}

}  // namespace LibreCam
