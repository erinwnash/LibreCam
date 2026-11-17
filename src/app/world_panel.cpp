#include "world_panel.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QPushButton>
#include <QVBoxLayout>

namespace librecam::app {

namespace {

QDoubleSpinBox* spin(QWidget* parent, double lo, double hi, double value, int decimals, double step, const QString& suffix = {}) {
  auto* box = new QDoubleSpinBox(parent);
  box->setRange(lo, hi);
  box->setDecimals(decimals);
  box->setSingleStep(step);
  box->setValue(value);
  box->setSuffix(suffix);
  box->setKeyboardTracking(false);
  return box;
}

}  // namespace

WorldPanel::WorldPanel(librecam::Session& session, Hooks hooks, QWidget* parent)
    : QDialog(parent, Qt::Tool), m_session(session), m_hooks(std::move(hooks)) {
  setWindowTitle(tr("World: ground, camera and proxy geometry"));
  auto* root = new QVBoxLayout(this);

  // ---- Ground and origin ----
  auto* ground = new QGroupBox(tr("Ground and origin  (select points first, in the plate, the list or the 3D view)"), this);
  auto* gl = new QVBoxLayout(ground);
  auto* one = new QPushButton(tr("1 point: make the selected point the origin"), ground);
  one->setToolTip(tr("Moves the camera and all points so the selected point sits at 0, 0, 0. The orientation is kept."));
  connect(one, &QPushButton::clicked, this, [this] { originFromPoint(); });
  gl->addWidget(one);
  auto* three = new QPushButton(tr("3 or more points: they are the ground (y = 0)"), ground);
  three->setToolTip(tr("Levels the world so the selected points lie on the ground plane."));
  connect(three, &QPushButton::clicked, this, [this] { groundFromPoints(); });
  gl->addWidget(three);
  m_originFirst = new QCheckBox(tr("origin at the first selected point (else the middle of them)"), ground);
  m_axisToSecond = new QCheckBox(tr("+X points from the first to the second selected point"), ground);
  m_scaleOn = new QCheckBox(tr("scale: the first two selected points are this far apart"), ground);
  m_scaleDistance = spin(ground, 0.0001, 1e6, 1.0, 4, 0.1);
  gl->addWidget(m_originFirst);
  gl->addWidget(m_axisToSecond);
  auto* scaleRow = new QHBoxLayout();
  scaleRow->addWidget(m_scaleOn);
  scaleRow->addWidget(m_scaleDistance);
  gl->addLayout(scaleRow);
  root->addWidget(ground);

  // ---- Move everything ----
  auto* move = new QGroupBox(tr("Move the camera and all points together"), this);
  auto* ml = new QFormLayout(move);
  const char* axes[3] = {"X", "Y", "Z"};
  auto* moveRow = new QHBoxLayout();
  auto* turnRow = new QHBoxLayout();
  for (int i = 0; i < 3; ++i) {
    m_move[i] = spin(move, -1e6, 1e6, 0.0, 4, 0.1);
    m_turn[i] = spin(move, -360.0, 360.0, 0.0, 3, 1.0, QStringLiteral(" deg"));
    moveRow->addWidget(new QLabel(QString::fromLatin1(axes[i]), move));
    moveRow->addWidget(m_move[i]);
    turnRow->addWidget(new QLabel(QString::fromLatin1(axes[i]), move));
    turnRow->addWidget(m_turn[i]);
  }
  m_scale = spin(move, 0.0001, 1e6, 1.0, 4, 0.1);
  ml->addRow(tr("Position"), moveRow);
  ml->addRow(tr("Orientation"), turnRow);
  ml->addRow(tr("Scale"), m_scale);
  auto* applyRow = new QHBoxLayout();
  auto* apply = new QPushButton(tr("Apply"), move);
  apply->setToolTip(tr("Turns about the origin (X, then Y, then Z), scales, then moves. Each Apply builds on the last."));
  connect(apply, &QPushButton::clicked, this, [this] { applyTransform(); });
  m_undo = new QPushButton(tr("Undo last world change"), move);
  connect(m_undo, &QPushButton::clicked, this, [this] {
    say(m_session.undo_world() ? tr("undone") : tr("nothing to undo"));
    if (m_hooks.changed) {
      m_hooks.changed();
    }
    reload();
  });
  applyRow->addWidget(apply);
  applyRow->addWidget(m_undo);
  ml->addRow(applyRow);
  root->addWidget(move);

  // ---- Proxy geometry ----
  auto* proxy = new QGroupBox(tr("Proxy geometry"), this);
  auto* pl = new QVBoxLayout(proxy);
  auto* shapeRow = new QHBoxLayout();
  m_kind = new QComboBox(proxy);
  m_kind->addItem(tr("Box"), QStringLiteral("box"));
  m_kind->addItem(tr("Plane"), QStringLiteral("plane"));
  m_kind->addItem(tr("Locator"), QStringLiteral("locator"));
  shapeRow->addWidget(m_kind);
  for (int i = 0; i < 3; ++i) {
    m_size[i] = spin(proxy, 0.0001, 1e6, 1.0, 3, 0.1);
    shapeRow->addWidget(new QLabel(QString::fromLatin1(axes[i]), proxy));
    shapeRow->addWidget(m_size[i]);
  }
  pl->addLayout(shapeRow);
  auto* drop = new QPushButton(tr("Drop on the selected point(s)"), proxy);
  connect(drop, &QPushButton::clicked, this, [this] { dropProxy(); });
  pl->addWidget(drop);
  m_proxies = new QListWidget(proxy);
  m_proxies->setMaximumHeight(90);
  pl->addWidget(m_proxies);
  auto* remove = new QPushButton(tr("Remove the chosen proxy"), proxy);
  connect(remove, &QPushButton::clicked, this, [this] { removeProxy(); });
  pl->addWidget(remove);
  root->addWidget(proxy);

  m_status = new QLabel(this);
  m_status->setWordWrap(true);
  root->addWidget(m_status);
  reload();
}

void WorldPanel::reload() {
  m_undo->setEnabled(m_session.can_undo_world());
  m_proxies->clear();
  for (const librecam::Dummy& d : m_session.dummies()) {
    m_proxies->addItem(QString::fromStdString(d.name));
  }
}

void WorldPanel::say(const QString& text) {
  m_status->setText(text);
}

void WorldPanel::done(const librecam::Status& status, const QString& ok) {
  say(status.ok() ? ok : QString::fromStdString(status.error().message));
  if (status.ok() && m_hooks.changed) {
    m_hooks.changed();
  }
  reload();
}

void WorldPanel::originFromPoint() {
  const std::vector<int> ids = m_hooks.selection ? m_hooks.selection() : std::vector<int>{};
  if (ids.empty()) {
    say(tr("Select a point first."));
    return;
  }
  done(m_session.set_origin_at_point(ids.front()), tr("point %1 is the origin now").arg(ids.front()));
}

void WorldPanel::groundFromPoints() {
  const std::vector<int> ids = m_hooks.selection ? m_hooks.selection() : std::vector<int>{};
  if (ids.size() < 3) {
    say(tr("Select at least 3 points that are on the ground."));
    return;
  }
  librecam::AlignmentSpec spec;
  spec.ground_tracks = ids;
  if (m_originFirst->isChecked()) {
    spec.origin_track = ids[0];
  }
  if (m_axisToSecond->isChecked()) {
    spec.x_axis_tracks = std::make_pair(ids[0], ids[1]);
  }
  if (m_scaleOn->isChecked()) {
    spec.scale = librecam::AlignmentSpec::Scale{ids[0], ids[1], m_scaleDistance->value()};
  }
  done(m_session.align_world(spec), tr("%1 points are the ground now").arg(ids.size()));
}

void WorldPanel::applyTransform() {
  const librecam::Similarity move = librecam::Session::world_transform(
      librecam::Vec3(m_move[0]->value(), m_move[1]->value(), m_move[2]->value()),
      librecam::Vec3(m_turn[0]->value(), m_turn[1]->value(), m_turn[2]->value()), m_scale->value());
  done(m_session.transform_world(move), tr("the camera and all points were moved"));
}

void WorldPanel::dropProxy() {
  const std::vector<int> ids = m_hooks.selection ? m_hooks.selection() : std::vector<int>{};
  if (ids.empty()) {
    say(tr("Select a solved point first."));
    return;
  }
  int added = 0;
  QString problem;
  for (const int id : ids) {
    const auto made = m_session.add_dummy_at_point(m_kind->currentData().toString().toStdString(), id,
                                                   librecam::Vec3(m_size[0]->value(), m_size[1]->value(), m_size[2]->value()));
    if (made.ok()) {
      ++added;
    } else if (problem.isEmpty()) {
      problem = QString::fromStdString(made.error().message);
    }
  }
  done(added > 0 ? librecam::ok_status() : librecam::Status(librecam::Error{problem.toStdString()}),
       tr("%1 proxy(s) dropped").arg(added));
}

void WorldPanel::removeProxy() {
  const auto* item = m_proxies->currentItem();
  if (item == nullptr) {
    say(tr("Choose a proxy in the list."));
    return;
  }
  done(m_session.remove_dummy(item->text().toStdString()), tr("removed"));
}

}  // namespace librecam::app
