// Deforming objects and rotomation, under Calculate: an object group solved as a rigid motion plus modes of
// deformation (a face), and a rig of joints fitted to the trackers bound to it (librecam/deform_object.hpp,
// librecam/articulated.hpp). Everything here is also scriptable (Session::solve_deforming_group, solve_rig).

#include <QFile>
#include <QFileDialog>
#include <QInputDialog>
#include <QLineEdit>
#include <QMenu>
#include <QStringList>
#include <nlohmann/json.hpp>

#include "main_window.hpp"

namespace LibreCam {

namespace {

/// "x y z" (spaces or commas) as three numbers.
std::optional<librecam::Vec3> parse_triple(const QString& text) {
  QString t = text;
  t.replace(',', ' ');
  const QStringList parts = t.split(' ', Qt::SkipEmptyParts);
  if (parts.size() != 3) {
    return std::nullopt;
  }
  librecam::Vec3 v;
  for (int i = 0; i < 3; ++i) {
    bool ok = false;
    v[i] = parts[i].toDouble(&ok);
    if (!ok) {
      return std::nullopt;
    }
  }
  return v;
}

}  // namespace

void MainWindow::buildDeformMenu(QMenu* parent) {
  QMenu* menu = parent->addMenu(tr("&Deforming Objects and Rotomation"));
  menu->setToolTipsVisible(true);
  QAction* deform = menu->addAction(tr("Solve a Group as &Deforming (face)..."), this, [this] { solveDeformingGroup(); });
  deform->setToolTip(tr("An object group whose points move on it as well as with it: its solved rigid motion plus a "
                        "few shared modes of deformation. Known points (a landmarks template) stay rigid."));
  menu->addSeparator();
  QAction* load = menu->addAction(tr("&Load Rig..."), this, [this] { loadRig(); });
  load->setToolTip(tr("A rig as JSON: joints with offsets, free axes and limits (docs/user/rotomation.md)."));
  menu->addAction(tr("&Bind Selected Points to a Joint..."), this, [this] { bindToJoint(); });
  menu->addAction(tr("&Key a Joint Here..."), this, [this] { keyJoint(); });
  QAction* fit = menu->addAction(tr("&Fit the Rig"), this, [this] { fitRig(); });
  fit->setToolTip(tr("Turn the joints and move the root so every bound point lands on its tracker, frame by frame, "
                     "with the camera solved. Keys are held exactly."));
  menu->addAction(tr("Make a Rig from the &Mocap Clip"), this, [this] {
    const auto done = m_session.rig_from_clip();
    refreshPanels();
    showFrame(m_slider->value());
    statusLine(done.ok() ? tr("rig made from the clip, keyed every 12 frames; Ctrl+drag a joint on the plate to pose it, "
                              "then Fit the Rig")
                         : QString::fromStdString(done.error().message));
  });
  menu->addAction(tr("E&xport the Rig..."), this, [this] {
    const QString folder = QFileDialog::getExistingDirectory(this, tr("Export the rig to"));
    if (folder.isEmpty()) {
      return;
    }
    const auto written = m_session.export_rig(folder.toStdString(), "rotomation");
    statusLine(written.ok() ? tr("rig written to %1 (BVH and USD, Y up)").arg(folder)
                            : QString::fromStdString(written.error().message));
  });
  menu->addAction(tr("Export Deforming &Points..."), this, [this] {
    int group = -1;
    for (const auto& g : m_session.point_groups()) {
      if (m_session.deforming_group(g.id)) {
        group = g.id;
        break;
      }
    }
    if (group < 0) {
      statusLine(tr("Solve a group as deforming first"));
      return;
    }
    const QString folder = QFileDialog::getExistingDirectory(this, tr("Export the points to"));
    if (folder.isEmpty()) {
      return;
    }
    const auto written = m_session.export_deforming_points(group, folder.toStdString(), "deforming");
    statusLine(written.ok() ? tr("point cache written to %1 (USD, Y up)").arg(folder)
                            : QString::fromStdString(written.error().message));
  });
  menu->addAction(tr("&Remove the Rig"), this, [this] {
    const auto done = m_session.set_rotomation_setup(std::nullopt);
    statusLine(done.ok() ? tr("rig removed") : QString::fromStdString(done.error().message));
  });
}

void MainWindow::solveDeformingGroup() {
  const auto groups = m_session.point_groups();
  if (groups.empty()) {
    statusLine(tr("Make an object group first (Calculate > Object groups)"));
    return;
  }
  QStringList names;
  for (const auto& g : groups) {
    names << QString::fromStdString(g.name);
  }
  bool ok = false;
  const QString picked = QInputDialog::getItem(this, tr("Deforming object"), tr("Group:"), names, 0, false, &ok);
  if (!ok) {
    return;
  }
  const int group = groups[static_cast<std::size_t>(names.indexOf(picked))].id;
  const int modes = QInputDialog::getInt(this, tr("Deforming object"),
                                         tr("Modes of deformation (more follows more, but needs more points):"), 3, 1,
                                         8, 1, &ok);
  if (!ok) {
    return;
  }
  startJob(
      [this, group, modes](const librecam::Session::Progress&) -> JobResult {
        librecam::DeformOptions options;
        options.modes = modes;
        const auto solved = m_session.solve_deforming_group(group, options);
        if (!solved.ok()) {
          return {false, QString::fromStdString(solved.error().message)};
        }
        return {true, tr("deforming object solved: %1 modes, %2 px rms (depth of the deformation estimated)")
                          .arg(solved.value().modes)
                          .arg(solved.value().rms_px, 0, 'f', 2)};
      },
      true, tr("Solving the deforming object"));
}

void MainWindow::loadRig() {
  const QString file = QFileDialog::getOpenFileName(this, tr("Load rig"), QString(), tr("Rig (*.json)"));
  if (file.isEmpty()) {
    return;
  }
  QFile f(file);
  if (!f.open(QIODevice::ReadOnly)) {
    statusLine(tr("could not read %1").arg(file));
    return;
  }
  const QByteArray bytes = f.readAll();
  const nlohmann::json j = nlohmann::json::parse(bytes.constData(), bytes.constData() + bytes.size(), nullptr, false);
  if (j.is_discarded()) {
    statusLine(tr("%1 is not JSON").arg(file));
    return;
  }
  auto setup = librecam::roto_setup_from_json(j);
  if (!setup.ok()) {
    statusLine(QString::fromStdString(setup.error().message));
    return;
  }
  // Keep the bindings and keys already made when the new rig has the same joints.
  if (const auto old = m_session.rotomation_setup();
      old && old->rig.joints.size() == setup.value().rig.joints.size() && setup.value().bindings.empty()) {
    setup.value().bindings = old->bindings;
    setup.value().keys = old->keys;
  }
  const auto done = m_session.set_rotomation_setup(setup.value());
  statusLine(done.ok() ? tr("rig \"%1\": %2 joints")
                             .arg(QString::fromStdString(setup.value().rig.name))
                             .arg(setup.value().rig.joints.size())
                       : QString::fromStdString(done.error().message));
}

std::optional<int> MainWindow::pickJoint(const QString& title) {
  const auto setup = m_session.rotomation_setup();
  if (!setup) {
    statusLine(tr("Load a rig first"));
    return std::nullopt;
  }
  QStringList names;
  for (const auto& j : setup->rig.joints) {
    names << QString::fromStdString(j.name);
  }
  bool ok = false;
  const QString picked = QInputDialog::getItem(this, title, tr("Joint:"), names, 0, false, &ok);
  if (!ok) {
    return std::nullopt;
  }
  return static_cast<int>(names.indexOf(picked));
}

void MainWindow::bindToJoint() {
  const std::vector<int> ids = m_tracks->selectedIds();
  if (ids.empty()) {
    statusLine(tr("Select the points on the part first"));
    return;
  }
  const auto joint = pickJoint(tr("Bind to a joint"));
  if (!joint) {
    return;
  }
  auto setup = *m_session.rotomation_setup();
  std::erase_if(setup.bindings, [&](const librecam::RigBinding& b) {
    return std::ranges::find(ids, b.track) != ids.end();
  });
  for (const int id : ids) {
    // Where the point sits on its joint is not known from the picture alone: the fit finds it, starting at the joint.
    setup.bindings.push_back(librecam::RigBinding{id, *joint, librecam::Vec3::Zero(), true});
  }
  const auto done = m_session.set_rotomation_setup(setup);
  statusLine(done.ok() ? tr("%1 points bound to %2")
                             .arg(ids.size())
                             .arg(QString::fromStdString(setup.rig.joints[static_cast<std::size_t>(*joint)].name))
                       : QString::fromStdString(done.error().message));
}

void MainWindow::keyJoint() {
  const auto joint = pickJoint(tr("Key a joint"));
  if (!joint) {
    return;
  }
  const int frame = m_slider->value();
  bool ok = false;
  const QString text = QInputDialog::getText(this, tr("Key a joint"),
                                             tr("Angles on frame %1, degrees (X Y Z; empty removes the key):").arg(frame),
                                             QLineEdit::Normal, QString(), &ok);
  if (!ok) {
    return;
  }
  std::optional<librecam::Vec3> angles;
  if (!text.trimmed().isEmpty()) {
    angles = parse_triple(text);
    if (!angles) {
      statusLine(tr("three numbers, please: X Y Z"));
      return;
    }
  }
  const auto done = m_session.set_rotomation_key(frame, *joint, angles);
  statusLine(done.ok() ? (angles ? tr("key set on frame %1").arg(frame) : tr("key removed on frame %1").arg(frame))
                       : QString::fromStdString(done.error().message));
}

void MainWindow::fitRig() {
  if (!m_session.rotomation_setup()) {
    statusLine(tr("Load a rig first"));
    return;
  }
  startJob(
      [this](const librecam::Session::Progress&) -> JobResult {
        const auto solved = m_session.solve_rig();
        if (!solved.ok()) {
          return {false, QString::fromStdString(solved.error().message)};
        }
        const librecam::RotoSolution& s = solved.value();
        QString message = tr("rig fitted on %1 frames, %2 px rms").arg(s.poses.size()).arg(s.rms_px, 0, 'f', 2);
        if (!s.unmeasured.empty()) {
          message += tr("; %1 frames have joints nothing measures (held at the keys)").arg(s.unmeasured.size());
        }
        return {true, message};
      },
      true, tr("Fitting the rig"));
}

}  // namespace LibreCam
