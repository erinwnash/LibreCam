// Calc > Align world to a set scan: load a LIDAR or photogrammetry scan (PLY, LAS, LAZ, XYZ, PTS), mark three or more solved
// points with where they are in the scan (read off in the scan software), and the world takes the scan's place,
// up and metric scale; registration then pulls every solved point onto the scan (librecam/scan.hpp).

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGridLayout>
#include <QLabel>
#include <QPushButton>
#include <QHBoxLayout>
#include <QSlider>
#include <algorithm>
#include <array>
#include <filesystem>
#include <set>

#include "librecam/scan.hpp"
#include "main_window.hpp"

namespace LibreCam {

void MainWindow::scanAlignDialog() {
  if (m_busy || !m_session.has_sequence()) {
    statusLine(tr("Open a sequence first"));
    return;
  }
  if (m_session.project().points.empty()) {
    statusLine(tr("Solve the shot first: the scan is aligned to the solved points"));
    return;
  }
  QDialog dialog(this);
  dialog.setWindowTitle(tr("Align the world to a set scan"));
  auto* form = new QFormLayout(&dialog);
  auto* intro = new QLabel(tr("The world takes the scan's place, up and metric scale. Select three or more solved "
                              "points spread over the set, and type where each is in the scan (read off in the scan "
                              "software, in metres as the scan is loaded). Registration then pulls every solved point "
                              "onto the scan, leaving out points the scan does not have (people, moving things)."),
                           &dialog);
  intro->setWordWrap(true);
  form->addRow(intro);

  auto* scanLabel = new QLabel(&dialog);
  const auto describe = [this, scanLabel] {
    const librecam::ScanCloud* cloud = m_session.scan();
    scanLabel->setText(cloud == nullptr ? tr("no scan loaded")
                                        : tr("%1: %L2 points after thinning")
                                              .arg(QString::fromStdWString(cloud->source.filename().wstring()))
                                              .arg(static_cast<qulonglong>(cloud->size())));
  };
  describe();
  auto* units = new QComboBox(&dialog);
  for (const char* u : {"m", "cm", "mm", "ft", "in"}) {
    units->addItem(QString::fromLatin1(u));
  }
  auto* up = new QComboBox(&dialog);
  up->addItem(tr("Z up"), QChar('z'));
  up->addItem(tr("Y up"), QChar('y'));
  auto* load = new QPushButton(tr("Load a scan..."), &dialog);
  connect(load, &QPushButton::clicked, &dialog, [this, &dialog, units, up, describe] {
    const QString file = QFileDialog::getOpenFileName(&dialog, tr("Set scan"), {},
                                                      tr("Scans (*.e57 *.ply *.las *.laz *.xyz *.pts *.txt *.csv)"));
    if (file.isEmpty()) {
      return;
    }
    librecam::ScanReadOptions options;
    options.units = units->currentText().toStdString();
    options.up = up->currentData().toChar().toLatin1();
    const auto done = m_session.load_scan(std::filesystem::path(file.toStdWString()), options);
    statusLine(done.ok() ? tr("scan loaded") : QString::fromStdString(done.error().message));
    describe();
  });
  auto* scanRow = new QHBoxLayout();
  scanRow->addWidget(scanLabel, 1);
  scanRow->addWidget(new QLabel(tr("units"), &dialog));
  scanRow->addWidget(units);
  scanRow->addWidget(up);
  scanRow->addWidget(load);
  form->addRow(tr("Scan"), scanRow);

  // A row per selected solved point: where it is in the scan.
  const std::vector<int> picked = selection();
  std::set<int> solved;
  for (const librecam::PointEntry& p : m_session.project().points) {
    solved.insert(p.track_id);
  }
  auto* grid = new QGridLayout();
  grid->addWidget(new QLabel(tr("Point"), &dialog), 0, 0);
  grid->addWidget(new QLabel(tr("Scan X (m)"), &dialog), 0, 1);
  grid->addWidget(new QLabel(tr("Scan Y (m)"), &dialog), 0, 2);
  grid->addWidget(new QLabel(tr("Scan Z (m)"), &dialog), 0, 3);
  std::vector<std::pair<int, std::array<QDoubleSpinBox*, 3>>> rows;
  for (const int id : picked) {
    if (!solved.contains(id)) {
      continue;
    }
    const int r = static_cast<int>(rows.size()) + 1;
    grid->addWidget(new QLabel(QString::number(id), &dialog), r, 0);
    std::array<QDoubleSpinBox*, 3> boxes{};
    for (int k = 0; k < 3; ++k) {
      boxes[k] = new QDoubleSpinBox(&dialog);
      boxes[k]->setRange(-1.0e8, 1.0e8);
      boxes[k]->setDecimals(4);
      grid->addWidget(boxes[k], r, k + 1);
    }
    rows.emplace_back(id, boxes);
  }
  form->addRow(grid);
  if (rows.empty()) {
    form->addRow(new QLabel(tr("No solved point is selected: select three or more for a first alignment, or none to "
                               "refine an alignment made before."),
                            &dialog));
  }
  auto* refine = new QCheckBox(tr("Refine by registration (every solved point onto the scan)"), &dialog);
  refine->setChecked(true);
  form->addRow(refine);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  buttons->button(QDialogButtonBox::Ok)->setText(tr("Align"));
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  form->addRow(buttons);
  if (dialog.exec() != QDialog::Accepted) {
    return;
  }
  std::vector<std::pair<int, librecam::Vec3>> pairs;
  for (const auto& [id, boxes] : rows) {
    pairs.emplace_back(id, librecam::Vec3(boxes[0]->value(), boxes[1]->value(), boxes[2]->value()));
  }
  const auto aligned = m_session.align_to_scan(pairs, refine->isChecked());
  if (!aligned.ok()) {
    statusLine(QString::fromStdString(aligned.error().message));
    return;
  }
  QString worst;
  if (!aligned.value().pair_residuals.empty()) {
    const auto it = std::ranges::max_element(aligned.value().pair_residuals);
    worst = tr("; the worst marked pair (point %1) is %2 m off")
                .arg(rows[static_cast<std::size_t>(it - aligned.value().pair_residuals.begin())].first)
                .arg(*it, 0, 'f', 3);
  }
  refresh3D();
  refreshPanels();
  showFrame(m_slider->value());
  statusLine(tr("world aligned to the scan: scale x%1, %2 matches, rms %3 m%4 (Undo world move takes it back)")
                 .arg(aligned.value().scan_from_world.scale, 0, 'g', 6)
                 .arg(aligned.value().matches)
                 .arg(aligned.value().rms_m, 0, 'f', 4)
                 .arg(worst));
}

void MainWindow::checkAgainstScan() {
  const auto check = m_session.scan_check();
  if (!check.ok()) {
    statusLine(QString::fromStdString(check.error().message));
    return;
  }
  const librecam::ScanCheck& c = check.value();
  statusLine(tr("set scan: %1 solved points within 0.5 m, median %2 cm from it (9 in 10 within %3 cm); %4 not near it")
                 .arg(c.distance.size())
                 .arg(c.median * 100.0, 0, 'f', 1)
                 .arg(c.p90 * 100.0, 0, 'f', 1)
                 .arg(c.unmatched));
}

void MainWindow::solveWithScan() {
  if (m_busy) {
    return;
  }
  startJob(
      [this](const librecam::Session::Progress&) -> JobResult {
        const auto solved = m_session.solve_with_scan();
        if (!solved.ok()) {
          return {false, QString::fromStdString(solved.error().message)};
        }
        const librecam::ScanSolve& s = solved.value();
        return {true, tr("solved with the scan: %1 points held to it, median %2 cm (was %3 cm), %4 px rms, focal %5 px")
                          .arg(s.matches)
                          .arg(s.after.median * 100.0, 0, 'f', 1)
                          .arg(s.before.median * 100.0, 0, 'f', 1)
                          .arg(s.rms_px, 0, 'f', 2)
                          .arg(s.focal_px, 0, 'f', 0)};
      },
      true, tr("Solving with the set scan"));
}

}  // namespace LibreCam
