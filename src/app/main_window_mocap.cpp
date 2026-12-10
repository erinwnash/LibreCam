// Markerless Mocap, under Calculate: a motion-capture clip from outside (BVH, or LibreCam mocap JSON from
// tools/mocap/npz_to_librecam.py) put onto the tracks through the solved camera, drawn over the plate, and written out
// aligned (librecam/mocap.hpp, librecam/mocap_align.hpp, Session::quick_align_mocap).

#include <QFileDialog>
#include <QInputDialog>
#include <QLineEdit>
#include <QMenu>
#include <QStringList>
#include <cmath>
#include <limits>

#include "main_window.hpp"

namespace LibreCam {

void MainWindow::buildMocapMenu(QMenu* parent) {
  QMenu* menu = parent->addMenu(tr("Markerless &Mocap"));
  menu->setToolTipsVisible(true);
  QAction* load = menu->addAction(tr("&Load Mocap Clip..."), this, [this] { loadMocap(); });
  load->setToolTip(tr("A skeleton from a markerless capture tool: BVH, or LibreCam mocap JSON (joint positions). "
                      "The file is only read."));
  QAction* quick = menu->addAction(tr("&Quick Align"), this, [this] { quickAlignMocap(); });
  quick->setToolTip(tr("Find the points that follow the clip's joints, the clip's time offset, scale, turn and place, "
                       "and correct its drift. A clip placed relative to its camera needs no points bound by hand; "
                       "a clip in a world of its own needs two or more."));
  menu->addAction(tr("&Bind Selected Points to a Joint..."), this, [this] { bindMocapJoint(); });
  menu->addAction(tr("&Unbind Selected Points"), this, [this] {
    const auto done = m_session.bind_mocap(m_tracks->selectedIds(), -1);
    statusLine(done.ok() ? tr("points unbound") : QString::fromStdString(done.error().message));
  });
  menu->addAction(tr("&Align with These Bindings..."), this, [this] { alignMocap(); });
  menu->addSeparator();
  menu->addAction(tr("&Export Aligned Mocap..."), this, [this] { exportMocap(); });
  menu->addAction(tr("&Remove the Clip"), this, [this] {
    m_session.clear_mocap();
    refreshMocap(m_slider->value());
    statusLine(tr("mocap clip removed"));
  });
}

void MainWindow::loadMocap() {
  const QString file =
      QFileDialog::getOpenFileName(this, tr("Load mocap clip"), QString(), tr("Mocap (*.bvh *.json);;All files (*)"));
  if (file.isEmpty()) {
    return;
  }
  const auto done = m_session.load_mocap(file.toStdString());
  if (!done.ok()) {
    statusLine(QString::fromStdString(done.error().message));
    return;
  }
  const librecam::MocapClip* clip = m_session.mocap_clip();
  const librecam::MocapSummary m = librecam::describe_mocap_clip(*clip);
  statusLine(tr("mocap clip \"%1\": %2 joints, %3 frames at %4 fps. %5 up, body %6 m (units %7: %8), travels %9 m")
                 .arg(QString::fromStdString(clip->name))
                 .arg(clip->joints.size())
                 .arg(clip->frame_count())
                 .arg(clip->fps, 0, 'f', 2)
                 .arg(QString::fromStdString(m.up))
                 .arg(m.height_m, 0, 'f', 2)
                 .arg(m.units_stated ? tr("from the file") : tr("guessed"))
                 .arg(tr("1 = %1 m").arg(m.units_scale, 0, 'g', 4))
                 .arg(m.travel_m, 0, 'f', 2));
  refreshMocap(m_slider->value());
}

void MainWindow::quickAlignMocap() {
  if (m_session.mocap_clip() == nullptr) {
    statusLine(tr("Load a mocap clip first"));
    return;
  }
  startJob(
      [this](const librecam::Session::Progress&) -> JobResult {
        const auto aligned = m_session.quick_align_mocap({});
        if (!aligned.ok()) {
          return {false, QString::fromStdString(aligned.error().message)};
        }
        return {true, mocapSummary(aligned.value())};
      },
      true, tr("Aligning the mocap clip"));
}

QString MainWindow::mocapSummary(const librecam::MocapAlignment& a) {
  QString text = tr("mocap aligned (%1 clip): %2 points, %3 px rms, offset %4 frames, scale %5")
                     .arg(a.space == librecam::MocapSpace::kWorld ? tr("world") : tr("camera"))
                     .arg(a.bindings.size())
                     .arg(a.rms_px, 0, 'f', 2)
                     .arg(a.offset, 0, 'f', 2)
                     .arg(a.scale, 0, 'g', 4);
  for (const std::string& note : a.notes) {
    text += "; " + QString::fromStdString(note);
  }
  return text;
}

void MainWindow::bindMocapJoint() {
  const librecam::MocapClip* clip = m_session.mocap_clip();
  if (clip == nullptr) {
    statusLine(tr("Load a mocap clip first"));
    return;
  }
  const std::vector<int> ids = m_tracks->selectedIds();
  if (ids.empty()) {
    statusLine(tr("Select the points on the actor first"));
    return;
  }
  QStringList names;
  for (const auto& j : clip->joints) {
    names << QString::fromStdString(j.name);
  }
  bool ok = false;
  const QString picked = QInputDialog::getItem(this, tr("Bind to a joint"), tr("Joint:"), names, 0, false, &ok);
  if (!ok) {
    return;
  }
  const auto done = m_session.bind_mocap(ids, static_cast<int>(names.indexOf(picked)));
  statusLine(done.ok() ? tr("%1 points bound to %2").arg(ids.size()).arg(picked)
                       : QString::fromStdString(done.error().message));
}

void MainWindow::alignMocap() {
  if (m_session.mocap_clip() == nullptr) {
    statusLine(tr("Load a mocap clip first"));
    return;
  }
  const QStringList spaces = {tr("Camera: placed relative to its own camera"), tr("World: a space of its own")};
  bool ok = false;
  const QString space = QInputDialog::getItem(this, tr("Align mocap"), tr("The clip is:"), spaces, 0, false, &ok);
  if (!ok) {
    return;
  }
  const int search = QInputDialog::getInt(this, tr("Align mocap"), tr("Search the time offset this many frames either way:"),
                                          24, 0, 10000, 1, &ok);
  if (!ok) {
    return;
  }
  librecam::MocapAlignOptions options;
  options.space = space == spaces[1] ? librecam::MocapSpace::kWorld : librecam::MocapSpace::kCamera;
  options.search_frames = search;
  const librecam::MocapClip* clip = m_session.mocap_clip();
  if (clip->units == "cm") {
    options.units_scale = 0.01;
  } else if (clip->units == "mm") {
    options.units_scale = 0.001;
  }
  if (m_session.fps() > 0.0 && clip->fps > 0.0) {
    options.rate = m_session.fps() / clip->fps;
  }
  if (const auto previous = m_session.mocap_alignment()) {
    options.offset = previous->offset;
  } else if (!m_session.project().poses.empty()) {
    options.offset = m_session.project().poses.front().frame;
  }
  options.correct_drift = true;
  startJob(
      [this, options](const librecam::Session::Progress&) -> JobResult {
        const auto aligned = m_session.align_mocap(options);
        if (!aligned.ok()) {
          return {false, QString::fromStdString(aligned.error().message)};
        }
        return {true, mocapSummary(aligned.value())};
      },
      true, tr("Aligning the mocap clip"));
}

void MainWindow::exportMocap() {
  if (!m_session.mocap_alignment()) {
    statusLine(tr("Align the mocap clip first"));
    return;
  }
  const QString folder = QFileDialog::getExistingDirectory(this, tr("Export aligned mocap to"));
  if (folder.isEmpty()) {
    return;
  }
  bool ok = false;
  const QStringList ups = {tr("Y up (Maya, Houdini, Nuke, USD)"), tr("Z up (Blender)")};
  const QString up = QInputDialog::getItem(this, tr("Export aligned mocap"), tr("Up axis:"), ups, 0, false, &ok);
  if (!ok) {
    return;
  }
  const QString name = QInputDialog::getText(this, tr("Export aligned mocap"), tr("Name:"), QLineEdit::Normal,
                                             QString::fromStdString(m_session.mocap_clip()->name), &ok);
  if (!ok) {
    return;
  }
  const auto written = m_session.export_mocap(folder.toStdString(), name.toStdString(), up == ups[1]);
  if (!written.ok()) {
    statusLine(QString::fromStdString(written.error().message));
    return;
  }
  QStringList files;
  for (const std::string& f : written.value()) {
    files << QString::fromStdString(f);
  }
  statusLine(tr("written to %1: %2").arg(folder, files.join(", ")));
}

void MainWindow::refreshMocap(int frame) {
  const librecam::MocapClip* clip = m_session.has_sequence() ? m_session.mocap_clip() : nullptr;
  const auto alignment = clip != nullptr ? m_session.mocap_alignment() : std::nullopt;
  if (clip == nullptr || !alignment) {
    m_view->setSkeleton({}, {});
    return;
  }
  const librecam::Project& project = m_session.project();
  std::map<int, Sophus::SE3d> cams;
  for (const librecam::FramePose& p : project.poses) {
    if (p.frame == frame) {
      cams[p.frame] = p.camera_from_world;
    }
  }
  const auto cam = cams.find(frame);
  if (cam == cams.end()) {
    m_view->setSkeleton({}, {});
    return;
  }
  const librecam::Intrinsics k = m_session.intrinsics_at(frame);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  std::vector<librecam::Vec2> joints;
  std::vector<std::pair<int, int>> bones;
  for (int j = 0; j < static_cast<int>(clip->joints.size()); ++j) {
    librecam::Vec2 uv(nan, nan);
    if (const auto w = librecam::mocap_world_position(*clip, *alignment, cams, j, frame)) {
      const librecam::Vec3 c = cam->second * *w;
      if (c.z() > 1e-9) {
        uv = librecam::Vec2(k.fx * c.x() / c.z() + k.cx, k.fy * c.y() / c.z() + k.cy);
      }
    }
    joints.push_back(uv);
    if (clip->joints[static_cast<std::size_t>(j)].parent >= 0) {
      bones.emplace_back(clip->joints[static_cast<std::size_t>(j)].parent, j);
    }
  }
  m_view->setSkeleton(std::move(joints), std::move(bones));
}

}  // namespace LibreCam
