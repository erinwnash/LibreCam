// Masks menu and the Mask tool (O): bezier roto masks over things the solve must ignore (a person, a car, a
// reflection). Points inside a mask are switched off on the frames it covers; a mask can be tracked to the object
// under it, and every point can be keyed on any frame by dragging it (librecam/roto.hpp, RotoOverlay).

#include <QAction>
#include <QInputDialog>
#include <QLineEdit>
#include <QMenu>
#include <QMenuBar>
#include <algorithm>
#include <cmath>

#include "main_window.hpp"

namespace LibreCam {

void MainWindow::refreshRoto() {
  if (!m_session.has_sequence()) {
    m_view->roto().setShapes({}, 0);
    return;
  }
  m_view->roto().setShapes(m_session.roto_masks(), m_slider->value());
  m_view->update();
}

std::optional<librecam::RotoShape> MainWindow::pickedMask() {
  const int id = m_view->roto().selected();
  std::optional<librecam::RotoShape> shape = id >= 0 ? m_session.roto_mask(id) : std::nullopt;
  if (!shape) {
    statusLine(tr("Select a mask first: Roto mask tool (O), then click inside a mask"));
  }
  return shape;
}

void MainWindow::editMask(const std::function<bool(librecam::RotoShape&)>& change, const QString& done) {
  std::optional<librecam::RotoShape> shape = pickedMask();
  if (!shape || !change(*shape)) {
    return;
  }
  const auto stored = m_session.update_roto_mask(*shape);
  statusLine(stored.ok() ? done : QString::fromStdString(stored.error().message));
  refreshRoto();
  refreshPanels();
}

void MainWindow::trackMask(int direction) {
  const std::optional<librecam::RotoShape> shape = pickedMask();
  if (!shape) {
    return;
  }
  const int id = shape->id;
  const int from = m_slider->value();
  int to = direction > 0 ? m_slider->maximum() : m_slider->minimum();
  if (shape->life) {
    to = direction > 0 ? std::min(to, shape->life->last) : std::max(to, shape->life->first);
  }
  if (to == from) {
    statusLine(tr("There are no frames that way to track the mask through"));
    return;
  }
  startJob(
      [this, id, from, to](const librecam::Session::Progress& progress) -> JobResult {
        const auto run = m_session.track_roto_mask(id, from, to, progress, &m_cancel);
        if (!run.ok()) {
          return {false, librecam::is_cancelled(run.error()) ? cancelledText()
                                                             : QString::fromStdString(run.error().message)};
        }
        const librecam::track::RotoTrackRun& r = run.value();
        QString message = tr("mask tracked through %1 frames, to frame %2").arg(r.frames_tracked).arg(r.last_frame);
        if (!r.stop_reason.empty()) {
          message += tr("; stopped: %1").arg(QString::fromStdString(r.stop_reason));
        }
        return {true, message};
      },
      true, direction > 0 ? tr("Tracking the mask forward") : tr("Tracking the mask backward"));
}

void MainWindow::buildMasksMenu() {
  RotoOverlay::Callbacks callbacks;
  callbacks.created = [this](std::vector<librecam::RotoVertex> vertices) {
    const auto made = m_session.add_roto_mask(vertices, m_slider->value());
    if (!made.ok()) {
      statusLine(QString::fromStdString(made.error().message));
      return;
    }
    refreshRoto();
    m_view->roto().setSelected(made.value());
    statusLine(tr("Mask %1 made on frame %2. Masks > Track Mask Forward follows the object; points inside it are "
                  "switched off when tracked (or Masks > Switch Off Points Inside Masks)")
                   .arg(made.value())
                   .arg(m_slider->value()));
    refreshPanels();
  };
  callbacks.edited = [this](librecam::RotoShape shape) {
    const auto stored = m_session.update_roto_mask(shape);
    if (!stored.ok()) {
      statusLine(QString::fromStdString(stored.error().message));
    }
    refreshRoto();
    refreshPanels();
  };
  callbacks.picked = [this](int id) {
    if (id >= 0) {
      if (const auto shape = m_session.roto_mask(id)) {
        statusLine(tr("%1: %2 points, keys on %3 frames")
                       .arg(QString::fromStdString(shape->name))
                       .arg(shape->points.size())
                       .arg(librecam::shape_key_frames(*shape).size()));
      }
    }
    m_view->update();
  };
  callbacks.hint = [this](const QString& text) { statusLine(text); };
  m_view->roto().setCallbacks(std::move(callbacks));

  auto* masks = menuBar()->addMenu(tr("&Masks"));
  const auto add = [this, masks](const QString& text, const QString& tip, std::function<void()> work,
                                 const QKeySequence& key = {}) {
    QAction* a = masks->addAction(text);
    a->setToolTip(tip);
    a->setStatusTip(tip);
    if (!key.isEmpty()) {
      a->setShortcut(key);
      addAction(a);
    }
    connect(a, &QAction::triggered, this, [work = std::move(work)] { work(); });
    return a;
  };
  add(tr("Roto Mask Tool"), tr("Draw and edit masks on the plate (O)"), [this] {
    for (QAction* a : m_toolActions) {
      if (a->data().toInt() == static_cast<int>(PlateTool::kRoto)) {
        a->trigger();
      }
    }
  });
  masks->addSeparator();
  add(tr("Track Mask Forward"), tr("Follow the object under the selected mask from this frame to the end, keying "
                                    "every point on every frame"),
      [this] { trackMask(1); }, QKeySequence(Qt::ALT | Qt::Key_O));
  add(tr("Track Mask Backward"), tr("Follow the object under the selected mask from this frame back to the start"),
      [this] { trackMask(-1); }, QKeySequence(Qt::ALT | Qt::SHIFT | Qt::Key_O));
  masks->addSeparator();
  add(tr("Key All Points Here"), tr("Key every point of the selected mask on this frame where it is now"), [this] {
    const int frame = m_slider->value();
    editMask(
        [frame](librecam::RotoShape& s) {
          const std::vector<librecam::RotoVertex> v = librecam::shape_at(s, frame);
          return librecam::key_shape(s, frame, v);
        },
        tr("every point of the mask keyed on frame %1").arg(frame));
  });
  add(tr("Remove Keys Here"), tr("Remove the selected mask's keys on this frame (each point keeps at least one)"),
      [this] {
        const int frame = m_slider->value();
        editMask([frame](librecam::RotoShape& s) { return librecam::remove_shape_key(s, frame) > 0; },
                 tr("the mask's keys on frame %1 removed").arg(frame));
      });
  add(tr("Remove Keys After Here"), tr("Remove the selected mask's keys after this frame (to track it again)"),
      [this] {
        const int frame = m_slider->value();
        editMask(
            [this, frame](librecam::RotoShape& s) {
              return librecam::remove_shape_keys(s, frame + 1, std::max(frame + 1, m_slider->maximum())) > 0;
            },
            tr("the mask's keys after frame %1 removed").arg(frame));
      });
  masks->addSeparator();
  add(tr("Mask Starts Here"), tr("The selected mask works from this frame on"), [this] {
    const int frame = m_slider->value();
    editMask(
        [this, frame](librecam::RotoShape& s) {
          const int last = s.life ? s.life->last : m_slider->maximum();
          s.life = librecam::FrameRange{frame, std::max(frame, last)};
          return true;
        },
        tr("the mask starts on frame %1").arg(frame));
  });
  add(tr("Mask Ends Here"), tr("The selected mask works up to this frame"), [this] {
    const int frame = m_slider->value();
    editMask(
        [this, frame](librecam::RotoShape& s) {
          const int first = s.life ? s.life->first : m_slider->minimum();
          s.life = librecam::FrameRange{std::min(first, frame), frame};
          return true;
        },
        tr("the mask ends on frame %1").arg(frame));
  });
  add(tr("Mask on Every Frame"), tr("The selected mask works on the whole shot"), [this] {
    editMask(
        [](librecam::RotoShape& s) {
          s.life.reset();
          return true;
        },
        tr("the mask works on every frame"));
  });
  masks->addSeparator();
  add(tr("Switch Mask On or Off"), tr("A switched-off mask is drawn grey and ignores nothing"), [this] {
    editMask(
        [](librecam::RotoShape& s) {
          s.enabled = !s.enabled;
          return true;
        },
        tr("mask switched on or off"));
  });
  add(tr("Invert Mask"), tr("Ignore everything outside the selected mask instead of inside it"), [this] {
    editMask(
        [](librecam::RotoShape& s) {
          s.inverted = !s.inverted;
          return true;
        },
        tr("mask inverted"));
  });
  add(tr("Grow Mask..."), tr("Let the selected mask reach a few pixels past its outline"), [this] {
    const std::optional<librecam::RotoShape> shape = pickedMask();
    if (!shape) {
      return;
    }
    bool ok = false;
    const double grow = QInputDialog::getDouble(this, tr("Grow Mask"), tr("Reach past the outline (pixels):"),
                                                shape->grow_px, 0.0, 500.0, 1, &ok);
    if (ok) {
      editMask(
          [grow](librecam::RotoShape& s) {
            s.grow_px = grow;
            return true;
          },
          tr("mask grown by %1 px").arg(grow));
    }
  });
  add(tr("Rename Mask..."), tr("Name the selected mask"), [this] {
    const std::optional<librecam::RotoShape> shape = pickedMask();
    if (!shape) {
      return;
    }
    bool ok = false;
    const QString name = QInputDialog::getText(this, tr("Rename Mask"), tr("Name:"), QLineEdit::Normal,
                                               QString::fromStdString(shape->name), &ok);
    if (ok && !name.trimmed().isEmpty()) {
      editMask(
          [name](librecam::RotoShape& s) {
            s.name = name.trimmed().toStdString();
            return true;
          },
          tr("mask renamed"));
    }
  });
  add(tr("Delete Mask"), tr("Remove the selected mask"), [this] {
    const std::optional<librecam::RotoShape> shape = pickedMask();
    if (!shape) {
      return;
    }
    const auto gone = m_session.remove_roto_mask(shape->id);
    statusLine(gone.ok() ? tr("mask deleted") : QString::fromStdString(gone.error().message));
    refreshRoto();
    refreshPanels();
  });
  masks->addSeparator();
  add(tr("Switch Off Points Inside Masks"),
      tr("Switch off, in every point, the frames where a mask covers it (tracking does this for the points it "
         "tracks)"),
      [this] {
        const auto off = m_session.apply_roto_masks();
        statusLine(off.ok() ? tr("%1 frames of points switched off inside masks").arg(off.value())
                            : QString::fromStdString(off.error().message));
        refreshPanels();
        showFrame(m_slider->value());
      });
}

}  // namespace LibreCam
