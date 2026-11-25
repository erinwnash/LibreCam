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
#include <QStringList>
#include <QTableWidget>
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

  m_solve = new QPushButton(tr("Solve again with this lens setup"), page);
  m_solve->setToolTip(tr("Runs the solve; its lens step starts from the setup above."));
  layout->addWidget(m_solve);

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
    if (v.isValid() && !m_terms.empty()) {
      m_terms.front().value->setValue(v.toDouble());  // setValue emits the change
    }
    m_typical->setCurrentIndex(0);
  });
  connect(m_adjust, &QPushButton::clicked, this, [this] { emit adjustRequested(); });
  connect(m_cancel, &QPushButton::clicked, this, [this] { emit cancelRequested(); });
  connect(m_check, &QPushButton::clicked, this, [this] { emit checkRequested(); });
  connect(m_solve, &QPushButton::clicked, this, [this] { emit solveRequested(); });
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
      const bool distortion_term = term_name == "kx1" || term_name == "kx2" || term_name == "ky1" || term_name == "ky2" ||
                                   term_name == "cyl_x" || term_name == "cyl_y";
      row->setVisible(!anamorphic || distortion_term);
      h->addWidget(name);
      h->addWidget(value, 1);
      h->addWidget(state);
      m_termLayout->addWidget(row);
      m_terms.push_back(Term{value, state});
      connect(value, &QDoubleSpinBox::editingFinished, this, [this] {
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
  m_check->setEnabled(!busy);
  m_solve->setEnabled(!busy);
  m_cancel->setEnabled(busy);
}

void DistortionPanel::setLensNow(const QString& text) {
  m_lensNow->setText(text);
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
