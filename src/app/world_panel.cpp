#include "world_panel.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QIcon>
#include <QPixmap>
#include <QPushButton>
#include <QTableWidget>
#include <QVBoxLayout>
#include <algorithm>

#include "group_outline.hpp"
#include "view3d/alignment_tools.hpp"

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
  auto* three = new QPushButton(tr("3 or more points: they are the ground (z = 0)"), ground);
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
  m_reset = new QPushButton(tr("Reset world"), move);
  m_reset->setToolTip(tr("Undo every world change since the solve: the world as the solve left it, Z up."));
  connect(m_reset, &QPushButton::clicked, this, [this] {
    const int steps = m_session.reset_world();
    say(steps > 0 ? tr("%1 world change(s) undone").arg(steps) : tr("nothing to reset"));
    if (m_hooks.changed) {
      m_hooks.changed();
    }
    reload();
  });
  applyRow->addWidget(apply);
  applyRow->addWidget(m_undo);
  applyRow->addWidget(m_reset);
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

  // ---- Survey points ----
  auto* survey = new QGroupBox(tr("Survey points (measured positions)"), this);
  auto* sl = new QVBoxLayout(survey);
  m_survey = new QTableWidget(0, 5, survey);
  m_survey->setHorizontalHeaderLabels({tr("Point"), tr("X"), tr("Y"), tr("Z"), tr("Accuracy")});
  m_survey->setToolTip(tr("Where points really are, measured on set (in your world units), and how accurately. "
                          "Type the values; they are kept with the project."));
  m_survey->setMaximumHeight(140);
  sl->addWidget(m_survey);
  auto* surveyRow = new QHBoxLayout();
  auto* addSurvey = new QPushButton(tr("Add the selected point(s)"), survey);
  addSurvey->setToolTip(tr("Starts each from where the solve puts it; then type the measured position."));
  auto* removeSurvey = new QPushButton(tr("Remove the row"), survey);
  auto* fitSurvey = new QPushButton(tr("Fit the world to the survey"), survey);
  fitSurvey->setToolTip(tr("Moves, turns and scales the camera and all points together so the surveyed points sit "
                           "where they were measured (3 or more, weighted by accuracy). The solve itself is unchanged."));
  surveyRow->addWidget(addSurvey);
  surveyRow->addWidget(removeSurvey);
  surveyRow->addWidget(fitSurvey);
  sl->addLayout(surveyRow);
  auto* inSolve = new QCheckBox(tr("Use the survey inside the solve"), survey);
  inSolve->setChecked(m_session.survey_in_solve());
  inSolve->setToolTip(tr("On: the next solve is fitted to these positions as well as the tracks, so the result "
                         "is already in your world's scale and orientation (3 or more points not in a line). "
                         "Off: the solve ignores them; use Fit the world to the survey afterwards."));
  connect(inSolve, &QCheckBox::toggled, this, [this](bool on) { m_session.set_survey_in_solve(on); });
  sl->addWidget(inSolve);
  root->addWidget(survey);
  connect(addSurvey, &QPushButton::clicked, this, [this] { addSurveyFromSelection(); });
  connect(removeSurvey, &QPushButton::clicked, this, [this] {
    if (m_survey->currentRow() >= 0) {
      m_survey->removeRow(m_survey->currentRow());
      storeSurvey();
    }
  });
  connect(fitSurvey, &QPushButton::clicked, this, [this] { fitToSurvey(); });
  connect(m_survey, &QTableWidget::itemChanged, this, [this] {
    if (!m_loadingSurvey) {
      storeSurvey();
    }
  });

  // ---- Constraints ----
  auto* constraints = new QGroupBox(tr("Measured distances, planes and directions"), this);
  auto* cl = new QVBoxLayout(constraints);
  auto* note = new QLabel(tr("Kept with the project and used by every solve. A distance fixes the scale. A plane or a "
                             "direction is in the world's own frame, so it is used only when three survey points "
                             "fix that frame."),
                          constraints);
  note->setWordWrap(true);
  note->setProperty("role", "caption");
  cl->addWidget(note);
  auto* addRow = new QHBoxLayout();
  m_constraintKind = new QComboBox(constraints);
  m_constraintKind->addItem(tr("Distance between two points"), QStringLiteral("distance"));
  m_constraintKind->addItem(tr("Points on the ground (Z = value)"), QStringLiteral("plane"));
  m_constraintKind->addItem(tr("Points on one plane (anywhere; guides the solve)"), QStringLiteral("coplanar"));
  m_constraintKind->addItem(tr("Two points in line with X"), QStringLiteral("x"));
  m_constraintKind->addItem(tr("Two points in line with Y"), QStringLiteral("y"));
  m_constraintKind->addItem(tr("Two points in line with Z"), QStringLiteral("z"));
  m_constraintValue = spin(constraints, -1e9, 1e9, 1.0, 4, 0.1);
  m_constraintValue->setToolTip(tr("The distance, or the height of the plane; unused for a direction."));
  auto* addConstraintButton = new QPushButton(tr("Add for the selected points"), constraints);
  addRow->addWidget(m_constraintKind);
  addRow->addWidget(m_constraintValue);
  addRow->addWidget(addConstraintButton);
  cl->addLayout(addRow);
  m_constraints = new QListWidget(constraints);
  m_constraints->setMaximumHeight(90);
  cl->addWidget(m_constraints);
  auto* removeConstraintButton = new QPushButton(tr("Remove the chosen one"), constraints);
  cl->addWidget(removeConstraintButton);
  root->addWidget(constraints);
  connect(addConstraintButton, &QPushButton::clicked, this, [this] { addConstraint(); });
  connect(removeConstraintButton, &QPushButton::clicked, this, [this] { removeConstraint(); });

  // The coplanar groups, each in its outline colour: see one's points, change them, or remove it.
  auto* groups = new QGroupBox(tr("Coplanar groups"), this);
  auto* groupsLayout = new QVBoxLayout(groups);
  m_groups = new QListWidget(groups);
  m_groups->setMaximumHeight(120);
  m_groups->setToolTip(tr("Double-click a group to select its points."));
  groupsLayout->addWidget(m_groups);
  auto* groupRow = new QHBoxLayout();
  auto* selectGroup = new QPushButton(tr("Select its points"), groups);
  auto* addToGroup = new QPushButton(tr("Add the selected points"), groups);
  auto* takeFromGroup = new QPushButton(tr("Take out the selected points"), groups);
  auto* removeGroup = new QPushButton(tr("Remove"), groups);
  for (QPushButton* b : {selectGroup, addToGroup, takeFromGroup, removeGroup}) {
    groupRow->addWidget(b);
  }
  groupsLayout->addLayout(groupRow);
  root->addWidget(groups);
  const auto selectChosen = [this] {
    const int g = chosenGroup();
    const auto all = m_session.coplanar_groups();
    if (g < 0 || g >= static_cast<int>(all.size())) {
      say(tr("Choose a group in the list first."));
      return;
    }
    if (m_hooks.select) {
      m_hooks.select(all[static_cast<std::size_t>(g)]);
    }
    say(tr("group %1: %2 points selected").arg(g + 1).arg(all[static_cast<std::size_t>(g)].size()));
  };
  connect(selectGroup, &QPushButton::clicked, this, selectChosen);
  connect(m_groups, &QListWidget::itemDoubleClicked, this, selectChosen);
  connect(addToGroup, &QPushButton::clicked, this, [this] { editGroup(true); });
  connect(takeFromGroup, &QPushButton::clicked, this, [this] { editGroup(false); });
  connect(removeGroup, &QPushButton::clicked, this, [this] {
    const int g = chosenGroup();
    if (g < 0) {
      say(tr("Choose a group in the list first."));
      return;
    }
    m_session.remove_coplanar_group(g);
    say(tr("group removed; solve or refine again"));
    loadConstraints();
    loadGroups();
    if (m_hooks.changed) {
      m_hooks.changed();
    }
  });

  m_status = new QLabel(this);
  m_status->setWordWrap(true);
  root->addWidget(m_status);
  reload();
}

void WorldPanel::loadGroups() {
  if (m_groups == nullptr) {
    return;
  }
  const int was = m_groups->currentRow();
  m_groups->clear();
  const auto all = m_session.coplanar_groups();
  for (std::size_t i = 0; i < all.size(); ++i) {
    QPixmap swatch(14, 14);
    swatch.fill(::LibreCam::groupColour(static_cast<int>(i)));
    m_groups->addItem(new QListWidgetItem(QIcon(swatch), tr("Group %1: %2 points").arg(i + 1).arg(all[i].size())));
  }
  if (was >= 0 && was < m_groups->count()) {
    m_groups->setCurrentRow(was);
  }
}

int WorldPanel::chosenGroup() const {
  return m_groups != nullptr ? m_groups->currentRow() : -1;
}

void WorldPanel::editGroup(bool add) {
  const int g = chosenGroup();
  const auto all = m_session.coplanar_groups();
  if (g < 0 || g >= static_cast<int>(all.size())) {
    say(tr("Choose a group in the list first."));
    return;
  }
  const std::vector<int> picked = m_hooks.selection ? m_hooks.selection() : std::vector<int>{};
  if (picked.empty()) {
    say(tr("Select the points first (plate, list or 3D view)."));
    return;
  }
  std::vector<int> ids = all[static_cast<std::size_t>(g)];
  if (add) {
    ids.insert(ids.end(), picked.begin(), picked.end());
  } else {
    std::erase_if(ids, [&](int id) { return std::find(picked.begin(), picked.end(), id) != picked.end(); });
  }
  const auto done = m_session.set_coplanar_group(g, ids);
  say(done.ok() ? tr("group %1 now has %2 points; solve or refine again").arg(g + 1).arg(m_session.coplanar_groups()[static_cast<std::size_t>(g)].size())
                : QString::fromStdString(done.error().message));
  loadConstraints();
  loadGroups();
  if (done.ok() && m_hooks.changed) {
    m_hooks.changed();
  }
}

void WorldPanel::loadConstraints() {
  m_constraints->clear();
  const nlohmann::json c = m_session.constraints();
  for (const nlohmann::json& d : c.value("distances", nlohmann::json::array())) {
    m_constraints->addItem(tr("distance %1 - %2 = %3")
                               .arg(d.value("a", 0))
                               .arg(d.value("b", 0))
                               .arg(d.value("distance", 0.0)));
  }
  for (const nlohmann::json& p : c.value("planes", nlohmann::json::array())) {
    m_constraints->addItem(tr("ground: %1 points at Z = %2").arg(p.value("tracks", std::vector<int>{}).size()).arg(p.value("offset", 0.0)));
  }
  for (const nlohmann::json& a : c.value("axes", nlohmann::json::array())) {
    m_constraints->addItem(tr("line %1 - %2 along (%3, %4, %5)")
                               .arg(a.value("a", 0))
                               .arg(a.value("b", 0))
                               .arg(a.at("direction").at(0).get<double>())
                               .arg(a.at("direction").at(1).get<double>())
                               .arg(a.at("direction").at(2).get<double>()));
  }
  for (const nlohmann::json& g : c.value("coplanar", nlohmann::json::array())) {
    m_constraints->addItem(tr("coplanar: %1 points on one plane").arg(g.value("tracks", std::vector<int>{}).size()));
  }
  loadGroups();  // the coplanar groups' own list follows
}

void WorldPanel::addConstraint() {
  const std::vector<int> ids = m_hooks.selection ? m_hooks.selection() : std::vector<int>{};
  const QString kind = m_constraintKind->currentData().toString();
  nlohmann::json c = m_session.constraints();
  if (!c.is_object()) {
    c = nlohmann::json::object();
  }
  if (kind == QLatin1String("coplanar")) {
    const auto added = m_session.add_coplanar_group(ids);
    say(added.ok() ? tr("added; solve or refine again to use it") : QString::fromStdString(added.error().message));
    loadConstraints();
    return;
  }
  if (kind == QLatin1String("plane")) {
    if (ids.size() < 3) {
      say(tr("Select three or more points on the ground first."));
      return;
    }
    c["planes"].push_back({{"tracks", ids}, {"normal", {0.0, 0.0, 1.0}}, {"offset", m_constraintValue->value()}, {"sigma", 0.01}});
  } else {
    if (ids.size() != 2) {
      say(tr("Select exactly two points first."));
      return;
    }
    if (kind == QLatin1String("distance")) {
      if (!(m_constraintValue->value() > 0.0)) {
        say(tr("A distance is above zero."));
        return;
      }
      c["distances"].push_back({{"a", ids[0]}, {"b", ids[1]}, {"distance", m_constraintValue->value()}, {"sigma", 0.01}});
    } else {
      const nlohmann::json direction = kind == QLatin1String("x") ? nlohmann::json{1.0, 0.0, 0.0}
                                       : kind == QLatin1String("y") ? nlohmann::json{0.0, 1.0, 0.0}
                                                                    : nlohmann::json{0.0, 0.0, 1.0};
      c["axes"].push_back({{"a", ids[0]}, {"b", ids[1]}, {"direction", direction}, {"sigma_degrees", 0.5}});
    }
  }
  m_session.set_constraints(std::move(c));
  say(tr("added; solve again to use it"));
  loadConstraints();
}

void WorldPanel::removeConstraint() {
  int row = m_constraints->currentRow();
  if (row < 0) {
    return;
  }
  nlohmann::json c = m_session.constraints();
  for (const char* key : {"distances", "planes", "axes", "coplanar"}) {
    if (!c.contains(key)) {
      continue;
    }
    auto& list = c[key];
    if (row < static_cast<int>(list.size())) {
      list.erase(list.begin() + row);
      break;
    }
    row -= static_cast<int>(list.size());
  }
  m_session.set_constraints(std::move(c));
  loadConstraints();
}

void WorldPanel::reload() {
  m_undo->setEnabled(m_session.can_undo_world());
  m_reset->setEnabled(m_session.can_undo_world());
  m_proxies->clear();
  for (const librecam::Dummy& d : m_session.dummies()) {
    m_proxies->addItem(QString::fromStdString(d.name));
  }
  loadSurvey();
  loadConstraints();
}

void WorldPanel::loadSurvey() {
  m_loadingSurvey = true;
  m_survey->setRowCount(0);
  for (const nlohmann::json& j : m_session.survey_points()) {
    if (!j.contains("track_id") || !j.contains("position") || j.at("position").size() != 3) {
      continue;
    }
    const int row = m_survey->rowCount();
    m_survey->insertRow(row);
    auto* id = new QTableWidgetItem(QString::number(j.at("track_id").get<int>()));
    id->setFlags(id->flags() & ~Qt::ItemIsEditable);
    m_survey->setItem(row, 0, id);
    for (int c = 0; c < 3; ++c) {
      m_survey->setItem(row, c + 1, new QTableWidgetItem(QString::number(j.at("position")[c].get<double>(), 'g', 10)));
    }
    m_survey->setItem(row, 4, new QTableWidgetItem(QString::number(j.value("sigma", 0.01), 'g', 6)));
  }
  m_loadingSurvey = false;
}

void WorldPanel::storeSurvey() {
  nlohmann::json list = nlohmann::json::array();
  for (int row = 0; row < m_survey->rowCount(); ++row) {
    const auto text = [&](int c) { return m_survey->item(row, c) != nullptr ? m_survey->item(row, c)->text() : QString(); };
    bool ok[5] = {};
    const int id = text(0).toInt(&ok[0]);
    const double x = text(1).toDouble(&ok[1]);
    const double y = text(2).toDouble(&ok[2]);
    const double z = text(3).toDouble(&ok[3]);
    const double sigma = text(4).toDouble(&ok[4]);
    if (!(ok[0] && ok[1] && ok[2] && ok[3])) {
      continue;
    }
    list.push_back({{"track_id", id},
                    {"position", {x, y, z}},
                    {"sigma", ok[4] && sigma > 0.0 ? sigma : 0.01},
                    {"label", "Survey #" + std::to_string(id)}});
  }
  m_session.set_survey_points(std::move(list));
  if (m_hooks.changed) {
    m_hooks.changed();
  }
}

void WorldPanel::addSurveyFromSelection() {
  const std::vector<int> ids = m_hooks.selection ? m_hooks.selection() : std::vector<int>{};
  if (ids.empty()) {
    say(tr("Select the surveyed points first."));
    return;
  }
  m_loadingSurvey = true;
  for (const int id : ids) {
    librecam::Vec3 at = librecam::Vec3::Zero();
    for (const librecam::PointEntry& p : m_session.project().points) {
      if (p.track_id == id) {
        at = p.position;
      }
    }
    bool listed = false;
    for (int row = 0; row < m_survey->rowCount(); ++row) {
      listed = listed || (m_survey->item(row, 0) != nullptr && m_survey->item(row, 0)->text().toInt() == id);
    }
    if (listed) {
      continue;
    }
    const int row = m_survey->rowCount();
    m_survey->insertRow(row);
    auto* item = new QTableWidgetItem(QString::number(id));
    item->setFlags(item->flags() & ~Qt::ItemIsEditable);
    m_survey->setItem(row, 0, item);
    for (int c = 0; c < 3; ++c) {
      m_survey->setItem(row, c + 1, new QTableWidgetItem(QString::number(at(c), 'g', 10)));
    }
    m_survey->setItem(row, 4, new QTableWidgetItem(QStringLiteral("0.01")));
  }
  m_loadingSurvey = false;
  storeSurvey();
  say(tr("%1 point(s) added: type each one's measured position and accuracy.").arg(m_survey->rowCount()));
}

void WorldPanel::fitToSurvey() {
  storeSurvey();
  librecam::Project copy = m_session.project();
  librecam::AlignmentTools tools(copy);
  std::vector<librecam::SurveyPointEntry> entries;
  for (const nlohmann::json& j : m_session.survey_points()) {
    librecam::SurveyPointEntry e;
    e.track_id = j.at("track_id").get<int>();
    e.position = librecam::Vec3(j.at("position")[0].get<double>(), j.at("position")[1].get<double>(),
                                j.at("position")[2].get<double>());
    e.sigma = j.value("sigma", 0.01);
    e.label = j.value("label", std::string());
    entries.push_back(e);
  }
  if (const auto set = tools.set_survey_points(entries); !set.ok()) {
    say(QString::fromStdString(set.error().message));
    return;
  }
  const auto alignment = tools.compute_alignment_from_survey();
  if (!alignment.ok()) {
    say(QString::fromStdString(alignment.error().message));
    return;
  }
  done(m_session.transform_world(alignment.value()),
       tr("the world is fitted to %1 surveyed point(s) (undo with Undo last world change)").arg(m_survey->rowCount()));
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
