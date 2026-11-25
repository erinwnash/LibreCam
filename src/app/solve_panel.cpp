#include "solve_panel.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QFrame>
#include <QHeaderView>
#include <QLineEdit>
#include <QStandardItemModel>
#include <QToolButton>
#include <QTreeWidget>
#include <map>
#include <QVBoxLayout>
#include <cmath>

#include "theme/tokens.hpp"

namespace LibreCam {

namespace {

QLabel* heading(const QString& text, QWidget* parent) {
  auto* label = new QLabel(text.toUpper(), parent);
  label->setProperty("role", "section");
  return label;
}

// A figure with its caption above it.
QWidget* figure(const QString& caption, QLabel*& value, QWidget* parent) {
  auto* box = new QWidget(parent);
  auto* l = new QVBoxLayout(box);
  l->setContentsMargins(0, 0, 0, 0);
  l->setSpacing(0);
  auto* c = new QLabel(caption, box);
  c->setProperty("role", "caption");
  value = new QLabel(QStringLiteral("-"), box);
  value->setProperty("role", "figure");
  l->addWidget(c);
  l->addWidget(value);
  return box;
}

}  // namespace

SolvePanel::SolvePanel(QWidget* parent) : QWidget(parent) {
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(10, 8, 10, 8);
  layout->setSpacing(6);

  layout->addWidget(heading(tr("Solve"), this));
  auto* status = new QHBoxLayout();
  m_dot = new QLabel(QStringLiteral("●"), this);
  m_headline = new QLabel(tr("Not solved yet"), this);
  status->addWidget(m_dot);
  status->addWidget(m_headline, 1);
  layout->addLayout(status);

  auto* grid = new QGridLayout();
  grid->addWidget(figure(tr("Reprojection error"), m_error, this), 0, 0);
  grid->addWidget(figure(tr("Frames solved"), m_coverage, this), 0, 1);
  grid->addWidget(figure(tr("Focal length"), m_focal, this), 1, 0);
  grid->addWidget(figure(tr("Distortion"), m_distortion, this), 1, 1);
  layout->addLayout(grid);

  m_view3d = new QPushButton(tr("View 3D Scene"), this);
  m_view3d->setToolTip(tr("Open the 3D view in a window of its own, e.g. on a second display."));
  layout->addWidget(m_view3d);
  connect(m_view3d, &QPushButton::clicked, this, [this] { emit view3dRequested(); });

  // Everything below is for the Solve workspace; the compact card shows only what is above.
  m_detail = new QWidget(this);
  auto* detail = new QVBoxLayout(m_detail);
  detail->setContentsMargins(0, 0, 0, 0);
  detail->setSpacing(6);
  layout->addWidget(m_detail, 1);
  detail->addSpacing(4);
  detail->addWidget(heading(tr("Strategy"), m_detail));
  auto* form = new QFormLayout();
  form->setContentsMargins(0, 0, 0, 0);
  m_mode = new QComboBox(this);
  m_mode->addItems({tr("Automatic (look at the shot)"), tr("Free camera (it moves: jib, dolly, handheld)"), tr("Planar scene"),
                    tr("Nodal (rotation only)")});
  m_mode->setToolTip(tr("Automatic picks from the tracks and checks the choice against them; the others force it."));
  m_focalMode = new QComboBox(this);
  m_focalMode->addItems({tr("Solve it from the shot"), tr("Hold the value below"), tr("Variable (a zoom)")});
  m_known = new QDoubleSpinBox(this);
  m_known->setRange(0.0, 200000.0);
  m_known->setDecimals(1);
  m_known->setSuffix(tr(" px"));
  m_known->setSpecialValueText(tr("unknown (estimated)"));
  m_known->setToolTip(tr("The focal length in pixels: worked out from the lens and sensor above, or typed if you only know it "
                         "this way. 0 leaves a guess to be solved."));
  m_focalMm = new QDoubleSpinBox(this);
  m_focalMm->setRange(0.0, 2000.0);
  m_focalMm->setDecimals(2);
  m_focalMm->setSuffix(tr(" mm"));
  m_focalMm->setSpecialValueText(tr("unknown"));
  m_sensorPreset = new QToolButton(this);
  m_sensorPreset->setToolButtonStyle(Qt::ToolButtonTextOnly);
  m_sensorPreset->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  m_sensorPreset->setArrowType(Qt::NoArrow);
  m_sensorPreset->setText(tr("Custom size"));
  m_sensorPreset->setToolTip(tr("Pick the camera and its shooting format: Digital cameras, Phones or Film, then the maker "
                                "and the camera (twirl the groups open, or type to filter). Or type the sensor's width "
                                "and height below for a custom size."));
  // The tree pops up under the button and closes when a format is picked or the user clicks elsewhere.
  m_sensorPopup = new QFrame(this, Qt::Popup);
  m_sensorPopup->setFrameShape(QFrame::StyledPanel);
  auto* popupLayout = new QVBoxLayout(m_sensorPopup);
  popupLayout->setContentsMargins(4, 4, 4, 4);
  m_sensorFilter = new QLineEdit(m_sensorPopup);
  m_sensorFilter->setPlaceholderText(tr("Filter: maker, camera or format"));
  m_sensorFilter->setClearButtonEnabled(true);
  m_sensorTree = new QTreeWidget(m_sensorPopup);
  m_sensorTree->setHeaderHidden(true);
  m_sensorTree->setColumnCount(2);
  m_sensorTree->header()->setStretchLastSection(false);
  m_sensorTree->header()->setSectionResizeMode(0, QHeaderView::Stretch);
  m_sensorTree->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
  m_sensorTree->setUniformRowHeights(true);
  popupLayout->addWidget(m_sensorFilter);
  popupLayout->addWidget(m_sensorTree, 1);
  m_sensorPopup->resize(460, 520);
  connect(m_sensorPreset, &QToolButton::clicked, this, [this] { showSensorTree(); });
  connect(m_sensorFilter, &QLineEdit::textChanged, this, [this](const QString& text) { filterSensorTree(text); });
  const auto pick = [this](QTreeWidgetItem* item) {
    if (item == nullptr) {
      return;
    }
    const QVariant index = item->data(0, Qt::UserRole);
    if (!index.isValid()) {
      item->setExpanded(!item->isExpanded());  // a group: twirl it
      return;
    }
    m_sensorPopup->hide();
    if (index.toInt() < 0) {
      showCustomSize();
    } else {
      choosePreset(index.toInt());
    }
  };
  connect(m_sensorTree, &QTreeWidget::itemClicked, this, [pick](QTreeWidgetItem* item, int) { pick(item); });
  connect(m_sensorTree, &QTreeWidget::itemActivated, this, [pick](QTreeWidgetItem* item, int) { pick(item); });
  m_sensorMm = new QDoubleSpinBox(this);
  m_sensorMm->setRange(0.0, 200.0);
  m_sensorMm->setDecimals(2);
  m_sensorMm->setSuffix(tr(" mm"));
  m_sensorMm->setSpecialValueText(tr("unknown"));
  m_sensorMm->setToolTip(tr("The width (x) of the sensor or film gate the plate was shot on. With the lens it gives "
                            "the focal length in pixels."));
  m_sensorHeightMm = new QDoubleSpinBox(this);
  m_sensorHeightMm->setRange(0.0, 200.0);
  m_sensorHeightMm->setDecimals(2);
  m_sensorHeightMm->setSuffix(tr(" mm"));
  m_sensorHeightMm->setSpecialValueText(tr("unknown"));
  m_sensorHeightMm->setToolTip(tr("The height (y) of the sensor or film gate."));
  m_approx = new QCheckBox(tr("Approximate"), this);
  m_approx->setToolTip(tr("Tick when the focal length is only roughly known: the solve starts from it and is free to "
                          "move it. Unticked, a focal length you enter is held exactly as typed. Leave the focal "
                          "length empty to have it worked out from the shot alone."));
  const auto from_millimetres = [this] {
    if (m_focalMm->value() > 0.0 && m_sensorMm->value() > 0.0 && m_imageWidth > 0) {
      m_known->setValue(m_focalMm->value() * m_imageWidth / m_sensorMm->value());
      m_focalMode->setCurrentIndex(m_approx->isChecked() ? 0 : 1);  // exact: held; approximate: solved from here
    }
  };
  m_fromMillimetres = from_millimetres;
  connect(m_approx, &QCheckBox::toggled, this, [from_millimetres](bool) { from_millimetres(); });
  connect(m_focalMm, &QDoubleSpinBox::editingFinished, this, from_millimetres);
  connect(m_sensorMm, &QDoubleSpinBox::editingFinished, this, [this, from_millimetres] {
    showCustomSize();  // typed by hand: a custom size
    from_millimetres();
  });
  connect(m_sensorHeightMm, &QDoubleSpinBox::editingFinished, this, [this] { showCustomSize(); });
  // The squeeze of the plate: an anamorphic lens records the scene squeezed horizontally, so the camera's horizontal
  // focal length is the vertical one divided by it. The plate's own metadata sets it when it can; otherwise the solve
  // looks for it in the tracks. 1.0 is a spherical lens.
  m_squeezePreset = new QComboBox(this);
  m_squeezePreset->addItem(tr("Detect from the shot"), 0.0);
  m_squeezePreset->addItem(tr("1.0  (spherical)"), 1.0);
  m_squeezePreset->addItem(tr("1.25x"), 1.25);
  m_squeezePreset->addItem(tr("1.33x"), 1.33);
  m_squeezePreset->addItem(tr("1.5x"), 1.5);
  m_squeezePreset->addItem(tr("1.8x"), 1.8);
  m_squeezePreset->addItem(tr("2.0x"), 2.0);
  m_squeezePreset->addItem(tr("Other"), -1.0);
  m_squeezePreset->setToolTip(tr("Anamorphic squeeze. Detect looks for it in the tracks when the shot is solved (and "
                                 "calls it a guess). Choose the ratio when you know it: the plate's pixels are then "
                                 "treated as that much narrower than they are tall."));
  m_squeeze = new QDoubleSpinBox(this);
  m_squeeze->setRange(0.0, 4.0);
  m_squeeze->setDecimals(3);
  m_squeeze->setSingleStep(0.05);
  m_squeeze->setSpecialValueText(tr("detect"));
  m_squeeze->setSuffix(tr("x"));
  connect(m_squeezePreset, &QComboBox::activated, this, [this](int row) {
    const double v = m_squeezePreset->itemData(row).toDouble();
    if (v >= 0.0) {
      m_squeeze->setValue(v);
    }
  });
  connect(m_squeeze, &QDoubleSpinBox::editingFinished, this, [this] {
    const double v = m_squeeze->value();
    for (int i = 0; i < m_squeezePreset->count(); ++i) {
      if (std::abs(m_squeezePreset->itemData(i).toDouble() - v) < 1e-9 && m_squeezePreset->itemData(i).toDouble() >= 0.0) {
        m_squeezePreset->setCurrentIndex(i);
        return;
      }
    }
    m_squeezePreset->setCurrentIndex(m_squeezePreset->count() - 1);  // "Other"
  });
  m_lens = new QCheckBox(tr("Estimate lens distortion"), this);
  m_lens->setChecked(true);
  m_bad = new QCheckBox(tr("Solve again without bad tracks"), this);
  m_moving = new QCheckBox(tr("Switch off moving-object tracks first"), this);
  m_moving->setChecked(true);
  m_moving->setToolTip(tr("Before solving, find tracks that slide against the rest of the scene (people, cars) and "
                          "switch them off. They are kept, not deleted; switch one back on and it stays on."));
  m_shutter = new QDoubleSpinBox(this);
  m_shutter->setRange(0.0, 1.0);
  m_shutter->setSingleStep(0.1);
  m_shutter->setDecimals(2);
  m_shutter->setSpecialValueText(tr("global shutter"));
  m_shutter->setToolTip(tr("Rolling shutter: the readout time from the top row to the bottom, in frame periods."));
  form->addRow(tr("Camera"), m_mode);
  form->addRow(tr("Focal length"), m_focalMode);
  {
    auto* focal_row = new QHBoxLayout();
    focal_row->addWidget(m_focalMm, 1);
    focal_row->addWidget(m_approx);
    form->addRow(tr("Lens focal length"), focal_row);
  }
  form->addRow(tr("Sensor"), m_sensorPreset);
  form->addRow(tr("Sensor x (width)"), m_sensorMm);
  form->addRow(tr("Sensor y (height)"), m_sensorHeightMm);
  form->addRow(tr("Focal in pixels (derived)"), m_known);
  {
    auto* squeeze_row = new QHBoxLayout();
    squeeze_row->addWidget(m_squeezePreset, 1);
    squeeze_row->addWidget(m_squeeze);
    form->addRow(tr("Squeeze (anamorphic)"), squeeze_row);
  }
  form->addRow(tr("Shutter"), m_shutter);
  m_units = new QComboBox(m_detail);
  for (const char* unit : {"m", "cm", "mm", "ft", "in"}) {
    m_units->addItem(QString::fromLatin1(unit));
  }
  m_units->setToolTip(tr("Scene units: one world unit is one of these (metres unless chosen). Also in File > Project "
                         "Settings."));
  connect(m_units, &QComboBox::activated, this, [this] { emit unitsRequested(m_units->currentText()); });
  form->addRow(tr("Scene units"), m_units);
  const auto stateCombo = [this](const QString& tip) {
    auto* box = new QComboBox(this);
    box->addItems({tr("Fixed (as entered)"), tr("Fine adjust (near the entered value)"), tr("Unknown (solve it)")});
    box->setToolTip(tip);
    return box;
  };
  m_aspectState = stateCombo(tr("Pixel aspect: held, refined within about 2 %, or left free. Use Unknown only "
                                "when the shot has enough variety to tell it from the focal length."));
  m_centreState = stateCombo(tr("Lens centre (principal point): held at the middle, refined within about 2 % of "
                                "the image size, or left free."));
  form->addRow(tr("Pixel aspect"), m_aspectState);
  form->addRow(tr("Lens centre"), m_centreState);
  m_blendEdge = new QDoubleSpinBox(this);
  m_blendEdge->setRange(0.0, 2000.0);
  m_blendEdge->setSuffix(tr(" px"));
  m_blendEdge->setSpecialValueText(tr("Off"));
  m_blendEdge->setToolTip(tr("Fade a track's weight over this distance at the frame edge, where distortion "
                             "and vignetting make positions less reliable."));
  m_blendLife = new QSpinBox(this);
  m_blendLife->setRange(0, 200);
  m_blendLife->setSuffix(tr(" frames"));
  m_blendLife->setSpecialValueText(tr("Off"));
  m_blendLife->setToolTip(tr("Fade a track's weight in and out over this many frames at each end of its "
                             "life, so tracks starting and stopping do not make the solve pop."));
  form->addRow(tr("Fade at frame edge"), m_blendEdge);
  form->addRow(tr("Fade in/out of tracks"), m_blendLife);
  form->addRow(m_lens);
  form->addRow(m_moving);
  form->addRow(m_bad);
  detail->addLayout(form);
  m_solve = new QPushButton(tr("Solve  (S)"), m_detail);
  m_solve->setToolTip(tr("Solve from scratch."));
  m_refine = new QPushButton(tr("Refine from this solve  (Shift+S)"), m_detail);
  m_refine->setToolTip(tr("Solve again starting from the current solve, after trimming frames or keys: the first solve "
                          "guides the second and the world stays where it is."));
  {
    auto* solveRow = new QHBoxLayout();
    solveRow->addWidget(m_solve, 1);
    solveRow->addWidget(m_refine, 1);
    detail->addLayout(solveRow);
  }

  detail->addSpacing(4);
  detail->addWidget(heading(tr("Why"), m_detail));
  m_diagnosis = new QPlainTextEdit(m_detail);
  m_diagnosis->setReadOnly(true);
  m_diagnosis->setMinimumHeight(90);
  detail->addWidget(m_diagnosis, 2);

  detail->addWidget(heading(tr("Versions"), m_detail));
  m_versions = new QListWidget(m_detail);
  m_versions->setMinimumHeight(70);
  detail->addWidget(m_versions, 1);
  auto* buttons = new QHBoxLayout();
  m_restore = new QPushButton(tr("Go back to this"), m_detail);
  m_compare = new QPushButton(tr("Compare with current"), m_detail);
  buttons->addWidget(m_restore);
  buttons->addWidget(m_compare);
  detail->addLayout(buttons);
  layout->addStretch(0);

  connect(m_solve, &QPushButton::clicked, this, [this] { emit solveRequested(); });
  connect(m_refine, &QPushButton::clicked, this, [this] { emit refineRequested(); });
  connect(m_restore, &QPushButton::clicked, this, [this] {
    if (m_versions->currentRow() >= 0) {
      emit restoreRequested(m_versions->currentRow());
    }
  });
  connect(m_compare, &QPushButton::clicked, this, [this] {
    if (m_versions->currentRow() >= 0) {
      emit compareRequested(m_versions->currentRow());
    }
  });
  setState(State::kNone, tr("Not solved yet"));
}

void SolvePanel::setState(State state, const QString& headline) {
  const char* colour = Theme::kStateIdle;
  if (state == State::kGood) {
    colour = Theme::kStateTracked;
  } else if (state == State::kWarning || state == State::kStale) {
    colour = Theme::kStateWarning;
  }
  m_dot->setStyleSheet(QStringLiteral("color: %1;").arg(QLatin1String(colour)));
  m_headline->setText(headline);
}

void SolvePanel::setStats(const QString& error, const QString& coverage, const QString& focal, const QString& distortion) {
  m_error->setText(error);
  m_coverage->setText(coverage);
  m_focal->setText(focal);
  m_distortion->setText(distortion);
}

void SolvePanel::setDiagnosis(const QString& text) {
  m_diagnosis->setPlainText(text);
}

SolveChoices SolvePanel::choices() const {
  SolveChoices c;
  c.mode = m_mode->currentIndex();
  c.focal = m_focalMode->currentIndex();
  c.known_focal_px = m_known->value();
  c.focal_approximate = m_approx->isChecked();
  c.squeeze = m_squeeze->value();
  c.fit_lens = m_lens->isChecked();
  c.remove_bad = m_bad->isChecked();
  c.deactivate_moving = m_moving->isChecked();
  c.rolling_shutter = m_shutter->value();
  c.pixel_aspect_state = m_aspectState->currentIndex();
  c.lens_centre_state = m_centreState->currentIndex();
  c.blend_edge_px = m_blendEdge->value();
  c.blend_lifetime_frames = m_blendLife->value();
  return c;
}

void SolvePanel::setFocalPx(double px) {
  // Only suggests a starting value; a value the user typed is kept.
  if (m_known->value() == 0.0 && px > 0.0) {
    m_known->setToolTip(tr("The focal length in pixels, when you know it. The camera has %1 px now.").arg(px, 0, 'f', 1));
  }
}

void SolvePanel::setImageWidth(int width) {
  m_imageWidth = width;
}

void SolvePanel::setSensorPresets(const QList<SensorPreset>& presets) {
  m_presets = presets;
  m_sensorTree->clear();
  auto* custom = new QTreeWidgetItem(m_sensorTree, {tr("Custom size (type it below)")});
  custom->setData(0, Qt::UserRole, -1);
  // Digital cameras, phones and film apart; within each, a maker, its cameras, and each camera's shooting formats.
  const std::pair<QString, QString> kinds[] = {{QStringLiteral("digital"), tr("Digital cameras")},
                                               {QStringLiteral("phone"), tr("Phones")},
                                               {QStringLiteral("film"), tr("Film")}};
  for (const auto& [kind, title] : kinds) {
    QTreeWidgetItem* top = nullptr;
    std::map<QString, QTreeWidgetItem*> makers;
    std::map<QString, QTreeWidgetItem*> cameras;
    for (int i = 0; i < m_presets.size(); ++i) {
      const SensorPreset& p = m_presets[i];
      if (p.kind != kind) {
        continue;
      }
      if (top == nullptr) {
        top = new QTreeWidgetItem(m_sensorTree, {title});
        QFont bold = top->font(0);
        bold.setBold(true);
        top->setFont(0, bold);
        top->setExpanded(true);  // the three kinds open; makers and cameras closed until twirled
      }
      QTreeWidgetItem*& maker = makers[p.maker];
      if (maker == nullptr) {
        maker = new QTreeWidgetItem(top, {p.maker});
      }
      const QString camera_name = p.camera.isEmpty() ? p.maker : p.camera;
      QTreeWidgetItem*& camera = cameras[p.maker + QLatin1Char('|') + camera_name];
      if (camera == nullptr) {
        camera = new QTreeWidgetItem(maker, {camera_name});
      }
      auto* format = new QTreeWidgetItem(camera, {p.name, QStringLiteral("%1 x %2 mm")
                                                              .arg(p.width_mm, 0, 'f', 2)
                                                              .arg(p.height_mm, 0, 'f', 2)});
      format->setData(0, Qt::UserRole, i);
      format->setToolTip(0, QStringLiteral("%1 %2: %3").arg(p.maker, camera_name, p.name));
    }
  }
}

void SolvePanel::showSensorTree() {
  m_sensorFilter->clear();
  const QPoint below = m_sensorPreset->mapToGlobal(QPoint(0, m_sensorPreset->height()));
  m_sensorPopup->move(below);
  m_sensorPopup->show();
  m_sensorFilter->setFocus();
}

void SolvePanel::filterSensorTree(const QString& text) {
  const QString needle = text.trimmed();
  // An item shows when it, an item above it or an item below it matches; matches are opened up to.
  std::function<bool(QTreeWidgetItem*, bool)> visit = [&](QTreeWidgetItem* item, bool parentMatches) {
    const bool self = needle.isEmpty() || item->text(0).contains(needle, Qt::CaseInsensitive);
    bool child = false;
    for (int c = 0; c < item->childCount(); ++c) {
      child = visit(item->child(c), parentMatches || (self && !needle.isEmpty())) || child;
    }
    const bool shown = needle.isEmpty() || self || child || parentMatches;
    item->setHidden(!shown);
    if (!needle.isEmpty() && child) {
      item->setExpanded(true);
    }
    return self || child;
  };
  for (int i = 0; i < m_sensorTree->topLevelItemCount(); ++i) {
    visit(m_sensorTree->topLevelItem(i), false);
  }
}

void SolvePanel::choosePreset(int index) {
  if (index < 0 || index >= m_presets.size()) {
    return;
  }
  const SensorPreset& p = m_presets[index];
  m_sensorMm->setValue(p.width_mm);
  m_sensorHeightMm->setValue(p.height_mm);
  m_sensorPreset->setText(QStringLiteral("%1 %2: %3").arg(p.maker, p.camera, p.name).simplified());
  if (m_fromMillimetres) {
    m_fromMillimetres();
  }
}

void SolvePanel::showCustomSize() {
  m_sensorPreset->setText(tr("Custom size"));
}

double SolvePanel::sensorWidthMm() const {
  return m_sensorMm->value();
}

void SolvePanel::setSensorMm(double width, double height) {
  showCustomSize();
  m_sensorMm->setValue(width);
  m_sensorHeightMm->setValue(height);
}

void SolvePanel::setSqueeze(double value, const QString& source) {
  const QSignalBlocker block_preset(m_squeezePreset);
  const QSignalBlocker block_value(m_squeeze);
  // A plate nobody said anything about is square and shown as "detect": the solve will look for a squeeze.
  const bool unknown = source == QLatin1String("default") && std::abs(value - 1.0) < 1e-9;
  m_squeeze->setValue(unknown ? 0.0 : value);
  int row = m_squeezePreset->count() - 1;  // "Other"
  for (int i = 0; i < m_squeezePreset->count(); ++i) {
    const double v = m_squeezePreset->itemData(i).toDouble();
    if (v >= 0.0 && std::abs(v - (unknown ? 0.0 : value)) < 1e-9) {
      row = i;
      break;
    }
  }
  m_squeezePreset->setCurrentIndex(row);
  QString where;
  if (source == QLatin1String("metadata")) {
    where = tr("from the plate's own pixel aspect");
  } else if (source == QLatin1String("detected")) {
    where = tr("detected from the tracks (a guess)");
  } else if (source == QLatin1String("user")) {
    where = tr("as you set it");
  }
  m_squeeze->setToolTip(where.isEmpty() ? QString() : tr("Squeeze %1").arg(where));
}

double SolvePanel::focalMm() const {
  return m_focalMm->value();
}

bool SolvePanel::focalApproximate() const {
  return m_approx->isChecked();
}

void SolvePanel::setFocalMm(double mm, bool approximate) {
  {
    const QSignalBlocker block(m_approx);
    m_approx->setChecked(approximate);
  }
  m_focalMm->setValue(mm);
  // The sensor and image width must already be in the panel (restoring a saved entry sets them first).
  if (mm > 0.0 && m_sensorMm->value() > 0.0 && m_imageWidth > 0) {
    m_known->setValue(mm * m_imageWidth / m_sensorMm->value());
    m_focalMode->setCurrentIndex(approximate ? 0 : 1);
  }
}

double SolvePanel::sensorHeightMm() const {
  return m_sensorHeightMm->value();
}

void SolvePanel::setVersions(const QStringList& lines) {
  const int keep = m_versions->currentRow();
  m_versions->clear();
  m_versions->addItems(lines);
  if (!lines.isEmpty()) {
    m_versions->setCurrentRow(keep >= 0 && keep < lines.size() ? keep : lines.size() - 1);
  }
}

void SolvePanel::setCompact(bool compact) {
  m_detail->setVisible(!compact);
}

void SolvePanel::setUnits(const QString& unit) {
  const QSignalBlocker block(m_units);
  m_units->setCurrentText(unit);
}

void SolvePanel::setBusy(bool busy) {
  m_solve->setEnabled(!busy);
  m_refine->setEnabled(!busy);
  m_restore->setEnabled(!busy);
  m_compare->setEnabled(!busy);
}

}  // namespace LibreCam
