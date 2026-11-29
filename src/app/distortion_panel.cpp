#include "distortion_panel.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QFileDialog>
#include <QLineEdit>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QListWidget>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QStringList>
#include <QTableWidget>
#include <QToolButton>
#include <QVBoxLayout>
#include <QVariant>
#include <algorithm>
#include <cmath>
#include <set>
#include <string_view>

#include "librecam/lens_model.hpp"
#include "theme/tokens.hpp"

namespace LibreCam {

namespace {

QLabel* heading(const QString& text, QWidget* parent) {
  auto* label = new QLabel(text.toUpper(), parent);
  label->setProperty("role", "section");
  return label;
}

QLabel* note(const QString& text, QWidget* parent) {
  auto* label = new QLabel(text, parent);
  label->setWordWrap(true);
  label->setProperty("role", "caption");
  return label;
}

QString terms_text(const std::vector<double>& params) {
  QStringList parts;
  for (const double v : params) {
    parts << QString::number(v, 'f', 4);
  }
  return parts.join(QStringLiteral(", "));
}

}  // namespace

DistortionPanel::DistortionPanel(QWidget* parent) : QWidget(parent) {
  auto* outer = new QVBoxLayout(this);
  outer->setContentsMargins(0, 0, 0, 0);
  auto* scroll = new QScrollArea(this);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  outer->addWidget(scroll);
  auto* page = new QWidget(scroll);
  scroll->setWidget(page);
  auto* layout = new QVBoxLayout(page);
  layout->setContentsMargins(10, 8, 10, 8);
  layout->setSpacing(6);

  layout->addWidget(heading(tr("Distortion"), page));
  m_lensNow = new QLabel(tr("No lens yet. Solve the camera first."), page);
  m_lensNow->setWordWrap(true);
  layout->addWidget(m_lensNow);
  layout->addWidget(note(tr("Every lens bends the picture a little. With no grid, the tracks themselves show how: start "
                            "from a rough lens, and the points that should not move against each other tell the lens how to "
                            "bend. What you set here is used by every solve."),
                         page));

  // ---- Where it starts ----
  layout->addWidget(heading(tr("Where it starts"), page));
  auto* form = new QFormLayout();
  form->setContentsMargins(0, 0, 0, 0);
  m_model = new QComboBox(page);
  m_model->addItem(tr("Automatic (spherical, or anamorphic for a squeezed plate)"), QStringLiteral("auto"));
  std::set<std::string> seen;
  for (const librecam::LensModelEntry& e : librecam::builtin_lens_registry().entries()) {
    if (e.id != "identity" && seen.insert(e.id).second) {
      m_model->addItem(QString::fromStdString(e.id), QString::fromStdString(e.id));
    }
  }
  m_model->setCurrentIndex(0);
  m_model->setToolTip(tr("The distortion model. Automatic uses a radial lens for a spherical plate and the anamorphic lens, "
                         "with separate terms for the two axes, for a squeezed plate (the squeeze itself is in the camera)."));
  form->addRow(tr("Model"), m_model);
  m_typical = new QComboBox(page);
  m_typical->addItem(tr("Typical lens..."), QVariant());
  m_typical->addItem(tr("Good film lens (none)"), 0.0);
  m_typical->addItem(tr("Slight barrel (-0.05)"), -0.05);
  m_typical->addItem(tr("Wide angle, barrel (-0.15)"), -0.15);
  m_typical->addItem(tr("Slight pincushion (+0.05)"), 0.05);
  m_typical->setToolTip(tr("A rough value for the main term, when you know the kind of lens but not its numbers."));
  form->addRow(tr("Rough start"), m_typical);
  layout->addLayout(form);
  m_termBox = new QWidget(page);
  m_termLayout = new QVBoxLayout(m_termBox);
  m_termLayout->setContentsMargins(0, 0, 0, 0);
  m_termLayout->setSpacing(3);
  layout->addWidget(m_termBox);
  layout->addWidget(note(tr("Fixed: held at the value. Fine adjust: refined near the value. Unknown: searched for, first "
                            "coarsely, then finely. Leave the higher terms fixed until the check shows the edges need them."),
                         page));

  // ---- From the tracks ----
  layout->addWidget(heading(tr("From the tracks"), page));
  auto* run = new QHBoxLayout();
  m_adjust = new QPushButton(tr("Adjust from the tracks"), page);
  m_adjust->setToolTip(tr("Try lenses over the range around the start, refit the camera for each, keep the one the tracks "
                          "agree with best, then adjust everything together. Cancel keeps the best so far."));
  m_cancel = new QPushButton(tr("Cancel"), page);
  m_cancel->setEnabled(false);
  run->addWidget(m_adjust, 1);
  run->addWidget(m_cancel);
  layout->addLayout(run);
  m_adjustThorough = new QPushButton(tr("Thorough adjust from tracks (Slow)"), page);
  m_adjustThorough->setToolTip(
      tr("Every candidate is solved on the whole shot until it settles, the search widens when the best lens lies at "
         "the end of the range, and the higher terms are freed one group at a time, each kept when it brings the "
         "tracks closer. Terms the edges do not pin down are held near zero, and no step may fold the lens in the "
         "overscan, so the result is always a usable lens. Minutes, not seconds; Cancel keeps the best so far."));
  layout->addWidget(m_adjustThorough);
  m_progress = new QLabel(page);
  m_progress->setWordWrap(true);
  layout->addWidget(m_progress);
  m_attempts = new QListWidget(page);
  m_attempts->setMinimumHeight(110);
  m_attempts->setUniformItemSizes(true);
  layout->addWidget(m_attempts);

  // ---- Check against the tracks ----
  layout->addWidget(heading(tr("Check against the tracks"), page));
  layout->addWidget(note(tr("Whatever the lens came from (this page, a grid, lines, a database record, typed numbers), "
                            "the tracks have the last word: the camera is refitted with the lens and without it."),
                         page));
  m_check = new QPushButton(tr("Check the lens against the tracks"), page);
  layout->addWidget(m_check);
  m_verdict = new QLabel(page);
  m_verdict->setWordWrap(true);
  m_verdict->setProperty("role", "figure");
  layout->addWidget(m_verdict);
  m_figures = new QLabel(page);
  m_figures->setWordWrap(true);
  layout->addWidget(m_figures);
  m_rings = new QTableWidget(0, 4, page);
  m_rings->setHorizontalHeaderLabels({tr("Out from centre"), tr("Points"), tr("With lens"), tr("Without")});
  m_rings->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  m_rings->verticalHeader()->hide();
  m_rings->setEditTriggers(QAbstractItemView::NoEditTriggers);
  m_rings->setMaximumHeight(170);
  layout->addWidget(m_rings);
  m_notes = new QPlainTextEdit(page);
  m_notes->setReadOnly(true);
  m_notes->setMaximumHeight(110);
  layout->addWidget(m_notes);

  // ---- Grid or lines ----
  layout->addWidget(heading(tr("If you have a grid or straight lines"), page));
  layout->addWidget(note(tr("A grid shot of the same lens is the most precise start, and straight edges in the plate "
                            "are the backup. Either way the result still goes through the check above."),
                         page));
  auto* ways = new QHBoxLayout();
  auto* grid = new QPushButton(tr("Grid image..."), page);
  auto* lines = new QPushButton(tr("Straight lines..."), page);
  ways->addWidget(grid);
  ways->addWidget(lines);
  layout->addLayout(ways);

  // ---- Save or load a lens ----
  auto* files = new QHBoxLayout();
  auto* saveLens = new QPushButton(tr("Save lens..."), page);
  saveLens->setToolTip(tr("Write the lens (its model, its terms and their Fixed / Fine adjust / Unknown states) to a "
                          "file, to use on another shot from the same lens."));
  auto* loadLens = new QPushButton(tr("Load lens..."), page);
  loadLens->setToolTip(tr("Make a saved lens (or a lens profile) the lens now, and its terms the setup above. Check it "
                          "against the tracks, then refine with it."));
  files->addWidget(saveLens);
  files->addWidget(loadLens);
  layout->addLayout(files);
  connect(saveLens, &QPushButton::clicked, this, [this] { emit saveLensRequested(); });
  connect(loadLens, &QPushButton::clicked, this, [this] { emit loadLensRequested(); });

  // ---- Use the lens in the solve ----
  m_refine = new QPushButton(tr("Refine with this lens setup (keeps the ground)"), page);
  m_refine->setToolTip(tr("Refines the solve that is there with the lens above: the cameras and points move only as far "
                          "as the lens asks, the ground, the scale and the world stay where they are, and terms marked "
                          "Fixed are held. The usual next step once the lens is confirmed."));
  layout->addWidget(m_refine);
  m_solve = new QPushButton(tr("Solve from scratch with this lens setup"), page);
  m_solve->setToolTip(tr("Runs the whole solve again, its lens step starting from the setup above. The world is set "
                         "up again, so the ground and the orientation may need setting again."));
  layout->addWidget(m_solve);

  // ---- Overscan: how much bigger the undistorted plate is than the plate ----
  layout->addWidget(heading(tr("Overscan"), page));
  layout->addWidget(note(tr("The undistorted plate is bigger than the plate where the lens bends the edges out. Set "
                            "here once for the project: the disk cache below, the undistorted plates and the STMaps in "
                            "Export all use it, so a plate written for QC is the one comp renders on."),
                         page));
  {
    auto* row = new QHBoxLayout();
    m_overscanMode = new QComboBox(page);
    m_overscanMode->addItem(tr("Automatic (the least that keeps every plate pixel)"));
    m_overscanMode->addItem(tr("Pixels on every side"));
    m_overscanMode->addItem(tr("Percent of the plate"));
    m_overscanMode->addItem(tr("Final size"));
    m_overscanMode->setToolTip(tr("Automatic follows the lens: the smallest overscan, the same on every side, that "
                                  "keeps every pixel of the plate. Percent is a share of the plate's own size (10 % "
                                  "makes it 1.1 times as wide and as tall). Final size is the undistorted image's."));
    row->addWidget(m_overscanMode, 1);
    m_overscanPixels = new QDoubleSpinBox(page);
    m_overscanPixels->setRange(0.0, 20000.0);
    m_overscanPixels->setDecimals(0);
    m_overscanPixels->setSuffix(tr(" px"));
    m_overscanPercent = new QDoubleSpinBox(page);
    m_overscanPercent->setRange(0.0, 400.0);
    m_overscanPercent->setDecimals(2);
    m_overscanPercent->setSuffix(tr(" %"));
    m_overscanPercent->setValue(10.0);
    m_overscanSize = new QWidget(page);
    auto* size = new QHBoxLayout(m_overscanSize);
    size->setContentsMargins(0, 0, 0, 0);
    m_overscanWidth = new QSpinBox(m_overscanSize);
    m_overscanHeight = new QSpinBox(m_overscanSize);
    for (QSpinBox* box : {m_overscanWidth, m_overscanHeight}) {
      box->setRange(1, 65535);
    }
    size->addWidget(m_overscanWidth, 1);
    size->addWidget(new QLabel(QStringLiteral("x"), m_overscanSize));
    size->addWidget(m_overscanHeight, 1);
    row->addWidget(m_overscanPixels);
    row->addWidget(m_overscanPercent);
    row->addWidget(m_overscanSize);
    m_overscanLock = new QPushButton(tr("Change..."), page);
    m_overscanLock->setToolTip(tr("The overscan is locked. Change unlocks it to try settings; Lock applies the new "
                                  "setting (only then is the disk cache out of date, and you are asked to recache)."));
    row->addWidget(m_overscanLock);
    layout->addLayout(row);
    m_overscanReadout = new QLabel(page);
    m_overscanReadout->setWordWrap(true);
    layout->addWidget(m_overscanReadout);
    // While unlocked, a change is only shown: it is applied when the overscan is locked again.
    const auto changed = [this] { showOverscanMode(); };
    connect(m_overscanLock, &QPushButton::clicked, this, [this] {
      if (!m_overscanUnlocked) {
        setOverscanEditable(true);
        return;
      }
      const auto now = overscanSpec();
      const auto same = [](const std::optional<librecam::OverscanSpec>& a, const std::optional<librecam::OverscanSpec>& b) {
        if (a.has_value() != b.has_value()) {
          return false;
        }
        if (!a) {
          return true;
        }
        if (a->mode != b->mode) {
          return false;
        }
        return a->mode == librecam::OverscanMode::kSize ? a->width == b->width && a->height == b->height
                                                        : a->amount == b->amount;
      };
      const bool differs = !same(now, m_appliedSpec);
      if (differs) {
        m_appliedSpec = now;
      }
      setOverscanEditable(false);
      if (differs) {
        emit overscanChanged();
      }
    });
    connect(m_overscanMode, &QComboBox::activated, this, changed);
    connect(m_overscanPixels, &QDoubleSpinBox::editingFinished, this, changed);
    connect(m_overscanPercent, &QDoubleSpinBox::editingFinished, this, changed);
    connect(m_overscanWidth, &QSpinBox::editingFinished, this, changed);
    connect(m_overscanHeight, &QSpinBox::editingFinished, this, changed);
    showOverscanMode();
    setOverscanEditable(false);
  }

  // ---- Undistorted plate on disk ----
  layout->addWidget(heading(tr("Undistorted plate cache"), page));
  layout->addWidget(note(tr("QC looks through a pinhole camera, so it shows the plate with the lens taken out. Kept "
                            "on disk, each frame is undistorted once and read back after that, for smooth playback. "
                            "A new lens writes over the frames made with the old one."),
                         page));
  m_diskOn = new QCheckBox(tr("Cache the undistorted plate to disk"), page);
  layout->addWidget(m_diskOn);
  auto* where = new QHBoxLayout();
  m_diskFolder = new QLineEdit(page);
  m_diskFolder->setPlaceholderText(tr("folder for the cached frames"));
  m_diskFolder->setToolTip(tr("Where the undistorted frames are written (undistort.000123.exr). Not the plate's own "
                              "folder: nothing is ever written there."));
  auto* browse = new QPushButton(tr("Browse..."), page);
  where->addWidget(m_diskFolder, 1);
  where->addWidget(browse);
  layout->addLayout(where);
  auto* how = new QHBoxLayout();
  how->addWidget(new QLabel(tr("Format"), page));
  m_diskCompression = new QComboBox(page);
  m_diskCompression->addItem(tr("EXR half, DWAA (small, fast; very slightly lossy)"), QStringLiteral("dwaa"));
  m_diskCompression->addItem(tr("EXR half, DWAB (as DWAA, bigger blocks)"), QStringLiteral("dwab"));
  m_diskCompression->addItem(tr("EXR half, ZIP (lossless)"), QStringLiteral("zip"));
  m_diskCompression->addItem(tr("EXR half, PIZ (lossless, grainy plates)"), QStringLiteral("piz"));
  how->addWidget(m_diskCompression, 1);
  layout->addLayout(how);
  auto* actions = new QHBoxLayout();
  m_diskFill = new QPushButton(tr("Cache every frame now"), page);
  m_diskFill->setToolTip(tr("Undistorts and writes every frame the cache does not hold for this lens (a job: Esc "
                            "stops it). Otherwise frames are written as they are first shown."));
  auto* clear = new QPushButton(tr("Clear"), page);
  clear->setToolTip(tr("Removes the cached frames (only files LibreCam wrote there)."));
  actions->addWidget(m_diskFill, 1);
  actions->addWidget(clear);
  layout->addLayout(actions);
  m_diskStatus = new QLabel(page);
  m_diskStatus->setWordWrap(true);
  layout->addWidget(m_diskStatus);
  layout->addStretch(1);
  const auto changed = [this] {
    if (!m_loading) {
      emit diskCacheChanged();
    }
  };
  connect(m_diskOn, &QCheckBox::toggled, this, changed);
  connect(m_diskFolder, &QLineEdit::editingFinished, this, changed);
  connect(m_diskCompression, &QComboBox::activated, this, changed);
  connect(browse, &QPushButton::clicked, this, [this, changed] {
    const QString chosen = QFileDialog::getExistingDirectory(this, tr("Folder for the undistorted plate cache"),
                                                             m_diskFolder->text());
    if (!chosen.isEmpty()) {
      m_diskFolder->setText(chosen);
      m_diskOn->setChecked(true);  // choosing a folder means using it
      changed();
    }
  });
  connect(m_diskFill, &QPushButton::clicked, this, [this] { emit fillDiskCacheRequested(); });
  connect(clear, &QPushButton::clicked, this, [this] { emit clearDiskCacheRequested(); });

  rebuildTerms(effectiveModel());

  connect(m_model, &QComboBox::activated, this, [this] {
    rebuildTerms(effectiveModel());
    emit setupChanged();
  });
  connect(m_typical, &QComboBox::activated, this, [this](int row) {
    const QVariant v = m_typical->itemData(row);
    if (v.isValid() && !m_terms.empty() && !m_terms.front().value->isReadOnly()) {  // not over a solved value
      m_terms.front().value->setValue(v.toDouble());  // setValue emits the change
    }
    m_typical->setCurrentIndex(0);
  });
  connect(m_adjust, &QPushButton::clicked, this, [this] { emit adjustRequested(); });
  connect(m_adjustThorough, &QPushButton::clicked, this, [this] { emit adjustThoroughRequested(); });
  connect(m_cancel, &QPushButton::clicked, this, [this] { emit cancelRequested(); });
  connect(m_check, &QPushButton::clicked, this, [this] { emit checkRequested(); });
  connect(m_solve, &QPushButton::clicked, this, [this] { emit solveRequested(); });
  connect(m_refine, &QPushButton::clicked, this, [this] { emit refineRequested(); });
  connect(grid, &QPushButton::clicked, this, [this] { emit gridRequested(); });
  connect(lines, &QPushButton::clicked, this, [this] { emit linesRequested(); });
}

QString DistortionPanel::effectiveModel() const {
  const QString id = m_model->currentData().toString();
  if (id == QLatin1String("auto") || id.isEmpty()) {
    return m_squeezed ? QStringLiteral("anamorphic") : QStringLiteral("brown_conrady");
  }
  return id;
}

void DistortionPanel::setSqueezed(bool squeezed) {
  if (m_squeezed == squeezed) {
    return;
  }
  m_squeezed = squeezed;
  if (effectiveModel() != m_shownModel) {
    rebuildTerms(effectiveModel());
  }
}

void DistortionPanel::rebuildTerms(const QString& model) {
  m_shownModel = model;
  const bool was_loading = m_loading;
  m_loading = true;
  for (const Term& t : m_terms) {
    delete t.value->parentWidget();
  }
  m_terms.clear();
  auto made = librecam::make_lens_model(model.toStdString());
  if (made.ok()) {
    const std::vector<double> defaults = made.value()->default_parameters();
    for (int i = 0; i < made.value()->parameter_count(); ++i) {
      auto* row = new QWidget(m_termBox);
      auto* h = new QHBoxLayout(row);
      h->setContentsMargins(0, 0, 0, 0);
      auto* name = new QLabel(QString::fromStdString(std::string(made.value()->parameter_name(i))), row);
      name->setMinimumWidth(34);
      auto* value = new QDoubleSpinBox(row);
      value->setRange(-5.0, 5.0);
      value->setDecimals(4);
      value->setSingleStep(0.01);
      value->setValue(defaults[static_cast<std::size_t>(i)]);
      auto* state = new QComboBox(row);
      state->addItems({tr("Fixed"), tr("Fine adjust"), tr("Unknown")});
      const std::string_view term_name = made.value()->parameter_name(i);
      // The main radial term is searched for: k1, or for the anamorphic lens its two per-axis terms.
      state->setCurrentIndex(term_name == "k1" || term_name == "kx1" || term_name == "ky1" ? 2 : 0);
      // The anamorphic model has parameters that are not distortion (the squeeze, which the camera carries, the focus
      // and focal slopes, the centre): they stay at their defaults and are not shown.
      const bool anamorphic = model == QLatin1String("anamorphic");
      const bool distortion_term = librecam::is_lens_distortion_term("anamorphic", term_name);
      row->setVisible(!anamorphic || distortion_term);
      auto* unlock = new QToolButton(row);
      unlock->setText(tr("Edit"));
      unlock->setAutoRaise(true);
      unlock->setToolTip(tr("This value was worked out by the solve. Edit unlocks it for typing; it locks again when "
                            "you click away, and the lens takes the value you typed."));
      unlock->hide();
      h->addWidget(name);
      h->addWidget(value, 1);
      h->addWidget(unlock);
      h->addWidget(state);
      m_termLayout->addWidget(row);
      const std::size_t index = m_terms.size();
      m_terms.push_back(Term{value, state, unlock, 0.0});
      connect(unlock, &QToolButton::clicked, this, [this, index] {
        Term& t = m_terms[index];
        t.before = t.value->value();
        lockTerm(index, false);
        t.value->setFocus(Qt::MouseFocusReason);
        t.value->selectAll();
      });
      connect(value, &QDoubleSpinBox::editingFinished, this, [this, index] {
        Term& t = m_terms[index];
        if (m_haveSolved && !t.value->isReadOnly()) {
          // Clicked off (or Enter): locked again, and a changed value goes to the lens.
          lockTerm(index, true);
          if (std::abs(t.value->value() - t.before) > 1e-12) {
            emit lensValueEdited(static_cast<int>(index), t.value->value());
          }
        }
        if (!m_loading) {
          emit setupChanged();
        }
      });
      connect(value, &QDoubleSpinBox::valueChanged, this, [this](double) {
        if (!m_loading) {
          emit setupChanged();
        }
      });
      connect(state, &QComboBox::activated, this, [this] {
        if (!m_loading) {
          emit setupChanged();
        }
      });
    }
  }
  m_loading = was_loading;
}

DistortionChoices DistortionPanel::choices() const {
  DistortionChoices c;
  c.model = m_model->currentData().toString();
  for (const Term& t : m_terms) {
    c.start.push_back(t.value->value());
    c.states.push_back(t.state->currentIndex());
  }
  return c;
}

void DistortionPanel::setChoices(const DistortionChoices& choices) {
  m_loading = true;
  const int at = m_model->findData(choices.model);
  m_model->setCurrentIndex(at >= 0 ? at : 0);
  rebuildTerms(effectiveModel());
  m_loading = true;
  for (std::size_t i = 0; i < m_terms.size(); ++i) {
    if (i < choices.start.size()) {
      m_terms[i].value->setValue(choices.start[i]);
    }
    if (i < choices.states.size()) {
      m_terms[i].state->setCurrentIndex(std::clamp(choices.states[i], 0, 2));
    }
  }
  m_loading = false;
}

void DistortionPanel::setBusy(bool busy) {
  m_adjust->setEnabled(!busy);
  m_adjustThorough->setEnabled(!busy);
  m_check->setEnabled(!busy);
  m_solve->setEnabled(!busy);
  m_refine->setEnabled(!busy);
  m_cancel->setEnabled(busy);
}

void DistortionPanel::setLensNow(const QString& text) {
  m_lensNow->setText(text);
}

void DistortionPanel::lockTerm(std::size_t index, bool locked) {
  if (index >= m_terms.size()) {
    return;
  }
  Term& t = m_terms[index];
  t.value->setReadOnly(locked);
  t.value->setButtonSymbols(locked ? QAbstractSpinBox::NoButtons : QAbstractSpinBox::UpDownArrows);
  t.value->setToolTip(locked ? tr("Worked out by the solve (locked). Edit unlocks it.") : QString());
  t.edit->setVisible(locked && m_haveSolved);
}

void DistortionPanel::setSolvedLens(const QString& model, const std::vector<double>& params) {
  const bool was_loading = m_loading;
  m_loading = true;
  if (model.isEmpty()) {
    // No lens yet: the rows are the starting values, typed freely.
    m_haveSolved = false;
    for (std::size_t i = 0; i < m_terms.size(); ++i) {
      lockTerm(i, false);
    }
    m_loading = was_loading;
    return;
  }
  if (model != m_shownModel) {
    const int at = m_model->findData(model);
    if (at >= 0) {
      m_model->setCurrentIndex(at);
    }
    rebuildTerms(model);
    m_loading = true;
  }
  m_haveSolved = true;
  for (std::size_t i = 0; i < m_terms.size(); ++i) {
    Term& t = m_terms[i];
    if (!t.value->isReadOnly() && t.value->hasFocus()) {
      continue;  // being typed in: left alone until it is locked again
    }
    if (i < params.size()) {
      t.value->setValue(params[i]);
    }
    lockTerm(i, true);
  }
  m_loading = was_loading;
}

bool DistortionPanel::diskCacheOn() const {
  return m_diskOn->isChecked() && !m_diskFolder->text().trimmed().isEmpty();
}

QString DistortionPanel::diskCacheFolder() const {
  return m_diskFolder->text().trimmed();
}

QString DistortionPanel::diskCacheCompression() const {
  return m_diskCompression->currentData().toString();
}

void DistortionPanel::setDiskCache(bool on, const QString& folder, const QString& compression) {
  m_loading = true;
  m_diskOn->setChecked(on);
  m_diskFolder->setText(folder);
  const int at = m_diskCompression->findData(compression);
  m_diskCompression->setCurrentIndex(at >= 0 ? at : 0);
  m_loading = false;
}

void DistortionPanel::setDiskCacheStatus(const QString& text) {
  m_diskStatus->setText(text);
}

void DistortionPanel::setOverscanEditable(bool editable) {
  m_overscanUnlocked = editable;
  for (QWidget* w : {static_cast<QWidget*>(m_overscanMode), static_cast<QWidget*>(m_overscanPixels),
                     static_cast<QWidget*>(m_overscanPercent), m_overscanSize}) {
    w->setEnabled(editable);
  }
  m_overscanLock->setText(editable ? tr("Lock") : tr("Change..."));
  m_overscanLock->setStyleSheet(editable ? QStringLiteral("color: #e04848; font-weight: bold;") : QString());
  if (!editable) {
    // Locked: what the project has is shown.
    const auto applied = m_appliedSpec;
    setOverscanSpec(applied);
  }
}

void DistortionPanel::showOverscanMode() {
  const int mode = m_overscanMode->currentIndex();
  m_overscanPixels->setVisible(mode == 1);
  m_overscanPercent->setVisible(mode == 2);
  m_overscanSize->setVisible(mode == 3);
}

std::optional<librecam::OverscanSpec> DistortionPanel::overscanSpec() const {
  librecam::OverscanSpec spec;
  switch (m_overscanMode->currentIndex()) {
    case 1:
      spec.mode = librecam::OverscanMode::kPixels;
      spec.amount = m_overscanPixels->value();
      return spec;
    case 2:
      spec.mode = librecam::OverscanMode::kPercent;
      spec.amount = m_overscanPercent->value();
      return spec;
    case 3:
      spec.mode = librecam::OverscanMode::kSize;
      spec.width = m_overscanWidth->value();
      spec.height = m_overscanHeight->value();
      return spec;
    default:
      return std::nullopt;
  }
}

void DistortionPanel::setOverscanSpec(const std::optional<librecam::OverscanSpec>& spec) {
  m_appliedSpec = spec;
  if (m_overscanUnlocked) {
    return;  // being changed: the boxes keep what is being tried until Lock
  }
  const bool was = m_loading;
  m_loading = true;
  const QSignalBlocker b0(m_overscanMode);
  if (!spec) {
    m_overscanMode->setCurrentIndex(0);
  } else {
    switch (spec->mode) {
      case librecam::OverscanMode::kPixels:
        m_overscanMode->setCurrentIndex(1);
        m_overscanPixels->setValue(spec->amount);
        break;
      case librecam::OverscanMode::kPercent:
        m_overscanMode->setCurrentIndex(2);
        m_overscanPercent->setValue(spec->amount);
        break;
      case librecam::OverscanMode::kSize:
        m_overscanMode->setCurrentIndex(3);
        m_overscanWidth->setValue(spec->width);
        m_overscanHeight->setValue(spec->height);
        break;
    }
  }
  showOverscanMode();
  m_loading = was;
}

void DistortionPanel::setPlateSize(int width, int height) {
  if (width <= 0 || height <= 0) {
    return;
  }
  const bool first = m_overscanWidth->minimum() <= 1;
  m_overscanWidth->setMinimum(width);
  m_overscanHeight->setMinimum(height);
  if (first && m_overscanMode->currentIndex() != 3) {
    m_overscanWidth->setValue(width + width / 10);  // a first final size: ten percent over the plate
    m_overscanHeight->setValue(height + height / 10);
  }
}

void DistortionPanel::setOverscanReadout(const QString& text) {
  m_overscanReadout->setText(text);
}

void DistortionPanel::clearAttempts() {
  m_attempts->clear();
  m_progress->clear();
}

void DistortionPanel::addAttempt(const librecam::DistortionAttempt& a) {
  const QString dev = std::isfinite(a.rms_px) ? QString::number(a.rms_px, 'f', 3) + QStringLiteral(" px") : tr("no fit");
  const QString line = tr("%1  %2  [%3]  %4  (best %5 px)")
                           .arg(a.number)
                           .arg(a.level == librecam::DistortionLevel::kCoarse ? tr("coarse") : tr("fine"))
                           .arg(terms_text(a.params))
                           .arg(dev)
                           .arg(a.best_rms_px, 0, 'f', 3);
  m_attempts->addItem(line);
  m_attempts->scrollToBottom();
  m_progress->setText(tr("Attempt %1: deviation %2 (best %3 px)").arg(a.number).arg(dev).arg(a.best_rms_px, 0, 'f', 3));
}

void DistortionPanel::setProgress(const QString& line) {
  m_progress->setText(line);
}

void DistortionPanel::showCheckMessage(const QString& text) {
  m_verdict->setText(text);
  m_verdict->setStyleSheet(QString());
  m_figures->clear();
  m_rings->setRowCount(0);
  m_notes->clear();
}

void DistortionPanel::showCheck(const librecam::DistortionCheck& check) {
  const char* colour = Theme::kStateIdle;
  QString words;
  switch (check.verdict) {
    case librecam::DistortionVerdict::kSupported:
      colour = Theme::kStateTracked;
      words = tr("The tracks support this lens.");
      break;
    case librecam::DistortionVerdict::kNoEvidence:
      colour = Theme::kStateWarning;
      words = tr("The tracks do not show this lens either way.");
      break;
    case librecam::DistortionVerdict::kContradicted:
      colour = Theme::kStateError;
      words = tr("The tracks disagree with this lens.");
      break;
  }
  m_verdict->setText(words);
  m_verdict->setStyleSheet(QStringLiteral("color: %1;").arg(QLatin1String(colour)));
  m_figures->setText(tr("Deviation with the lens %1 px, without %2 px.  %3 points, %4 % of them near the edges.")
                         .arg(check.rms_with_px, 0, 'f', 3)
                         .arg(check.rms_without_px, 0, 'f', 3)
                         .arg(check.observations)
                         .arg(static_cast<int>(std::lround(check.edge_share * 100.0))));
  m_rings->setRowCount(static_cast<int>(check.bins.size()));
  for (std::size_t i = 0; i < check.bins.size(); ++i) {
    const librecam::DistortionBin& b = check.bins[i];
    const auto cell = [](const QString& s) {
      auto* item = new QTableWidgetItem(s);
      item->setTextAlignment(Qt::AlignCenter);
      return item;
    };
    const int row = static_cast<int>(i);
    m_rings->setItem(row, 0, cell(QStringLiteral("%1 - %2").arg(b.radius_from, 0, 'f', 1).arg(b.radius_to, 0, 'f', 1)));
    m_rings->setItem(row, 1, cell(QString::number(b.count)));
    m_rings->setItem(row, 2, cell(b.count > 0 ? QString::number(b.rms_with_px, 'f', 3) : QStringLiteral("-")));
    m_rings->setItem(row, 3, cell(b.count > 0 ? QString::number(b.rms_without_px, 'f', 3) : QStringLiteral("-")));
  }
  QStringList lines;
  for (const std::string& n : check.notes) {
    lines << QString::fromStdString(n);
  }
  m_notes->setPlainText(lines.join(QStringLiteral("\n")));
}

}  // namespace LibreCam
