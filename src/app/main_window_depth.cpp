// Depth-pass extras under Calculate: one frame of the pass as a surface, and putting a scale source on the world.

#include <QFileDialog>
#include <QInputDialog>
#include <QMessageBox>
#include <QStringList>

#include "librecam/track_export.hpp"
#include "main_window.hpp"

namespace LibreCam {

void MainWindow::exportDepthSurface() {
  if (m_busy) {
    return;
  }
  const int frame = m_slider->value();
  const auto mesh = m_session.depth_mesh(frame);
  if (!mesh.ok()) {
    statusLine(QString::fromStdString(mesh.error().message));
    return;
  }
  const QString folder = QFileDialog::getExistingDirectory(this, tr("Folder for the surface"));
  if (folder.isEmpty()) {
    return;
  }
  const auto written = librecam::write_exported(
      folder.toStdString(),
      {librecam::depth_mesh_ply(mesh.value(), 0.0, "depth_surface." + std::to_string(frame) + ".ply")});
  statusLine(written.ok() ? tr("surface written (%1 triangles, an estimate, in solve units)")
                                .arg(mesh.value().triangles.size())
                          : QString::fromStdString(written.error().message));
}

void MainWindow::applyScaleSource() {
  if (m_busy) {
    return;
  }
  const librecam::ScaleReport report = m_session.scale_report();
  if (report.sources.empty()) {
    statusLine(tr("No scale source yet: solve, then give a survey distance, a focus distance or a depth pass"));
    return;
  }
  QStringList choices;
  for (const auto& s : report.sources) {
    choices << tr("%1: %2 m per unit, about %3 % uncertain, %4")
                   .arg(QString::fromLatin1(librecam::scale_source_name(s.kind)))
                   .arg(s.metres_per_unit, 0, 'g', 4)
                   .arg(s.relative_uncertainty * 100.0, 0, 'f', 0)
                   .arg(s.measured ? tr("measured") : tr("estimated"));
  }
  bool ok = false;
  const QString picked = QInputDialog::getItem(this, tr("Apply a scale to the world"),
                                               tr("Scale the world by (Undo in the World panel takes it back):"),
                                               choices, std::max(0, report.best), false, &ok);
  if (!ok) {
    return;
  }
  const auto& source = report.sources[static_cast<std::size_t>(choices.indexOf(picked))];
  const auto done =
      m_session.apply_scale(source.metres_per_unit, librecam::scale_source_name(source.kind), source.measured);
  if (!done.ok()) {
    statusLine(QString::fromStdString(done.error().message));
    return;
  }
  refreshPanels();
  showFrame(m_slider->value());
  statusLine(tr("world scaled from the %1").arg(QString::fromLatin1(librecam::scale_source_name(source.kind))));
}

}  // namespace LibreCam
