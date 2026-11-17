#include "workflow_panel.hpp"

#include <QAction>
#include <QButtonGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QIcon>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QToolButton>
#include <QVBoxLayout>

namespace LibreCam {

namespace {

QLabel* heading(const QString& text, QWidget* parent) {
  auto* label = new QLabel(text.toUpper(), parent);
  label->setProperty("role", "section");
  return label;
}

// A tool's picture, drawn with strokes on a 24 unit square, so no image files ship with it.
QIcon glyph_icon(const QString& kind, const QColor& colour) {
  QPixmap pm(48, 48);
  pm.setDevicePixelRatio(2.0);
  pm.fill(Qt::transparent);
  QPainter p(&pm);
  p.setRenderHint(QPainter::Antialiasing);
  QPen pen(colour, 1.7);
  pen.setCapStyle(Qt::RoundCap);
  pen.setJoinStyle(Qt::RoundJoin);
  p.setPen(pen);
  p.setBrush(Qt::NoBrush);
  const QPen dashed(colour, 1.6, Qt::DashLine);
  if (kind == QLatin1String("select")) {
    QPolygonF arrow;
    arrow << QPointF(6, 3) << QPointF(6, 19) << QPointF(10.5, 15) << QPointF(13.5, 21) << QPointF(16, 20)
          << QPointF(13, 14) << QPointF(19, 14);
    p.drawPolygon(arrow);
  } else if (kind == QLatin1String("add")) {
    p.drawEllipse(QPointF(12, 12), 8.5, 8.5);
    p.drawLine(QPointF(12, 8), QPointF(12, 16));
    p.drawLine(QPointF(8, 12), QPointF(16, 12));
  } else if (kind == QLatin1String("marquee")) {
    p.setPen(dashed);
    p.drawRect(QRectF(4, 5, 16, 14));
  } else if (kind == QLatin1String("lasso")) {
    p.setPen(dashed);
    p.drawEllipse(QRectF(4, 5, 16, 11));
    p.setPen(pen);
    p.drawLine(QPointF(9, 16), QPointF(7, 20));
  } else if (kind == QLatin1String("marquee_region")) {
    p.setPen(dashed);
    p.drawRect(QRectF(4, 5, 16, 14));
    p.setPen(pen);
    p.drawEllipse(QPointF(12, 12), 2.2, 2.2);
  } else if (kind == QLatin1String("lasso_region")) {
    p.setPen(dashed);
    p.drawEllipse(QRectF(4, 5, 16, 11));
    p.setPen(pen);
    p.drawEllipse(QPointF(12, 10.5), 2.2, 2.2);
  } else if (kind == QLatin1String("isolate")) {
    QPainterPath eye;
    eye.moveTo(3, 12);
    eye.quadTo(12, 3, 21, 12);
    eye.quadTo(12, 21, 3, 12);
    p.drawPath(eye);
    p.drawEllipse(QPointF(12, 12), 2.6, 2.6);
  } else {  // clear
    p.drawRect(QRectF(5, 5, 14, 14));
    p.drawLine(QPointF(9, 9), QPointF(15, 15));
    p.drawLine(QPointF(15, 9), QPointF(9, 15));
  }
  return QIcon(pm);
}

}  // namespace

WorkflowPanel::WorkflowPanel(QWidget* parent) : QWidget(parent) {
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(10, 8, 10, 8);
  layout->setSpacing(6);

  layout->addWidget(heading(tr("Workflow"), this));
  const QString titles[kStepCount] = {tr("Import"), tr("Track"), tr("Solve"), tr("Review"), tr("Export")};
  const QString hints[kStepCount] = {tr("Plate or sequence"), tr("Auto or manual"), tr("Camera and scene"),
                                     tr("Adjust if needed"), tr("For your pipeline")};
  m_stepGroup = new QButtonGroup(this);
  m_stepGroup->setExclusive(true);
  for (int i = 0; i < kStepCount; ++i) {
    m_names[i] = titles[i];
    auto* b = new QPushButton(this);
    b->setCheckable(true);
    b->setFlat(true);
    b->setProperty("role", "step");
    b->setToolTip(tr("Go to the %1 workspace").arg(titles[i]));
    m_steps[i] = b;
    m_stepGroup->addButton(b, i);
    layout->addWidget(b);
    setStep(static_cast<Step>(i), false, hints[i]);
    connect(b, &QPushButton::clicked, this, [this, i] { emit stepRequested(i); });
  }

  layout->addSpacing(6);
  layout->addWidget(heading(tr("Tracking tools"), this));
  m_tools = new QGridLayout();
  m_tools->setSpacing(4);
  layout->addLayout(m_tools);

  layout->addSpacing(6);
  layout->addWidget(heading(tr("Track settings"), this));
  auto* form = new QFormLayout();
  form->setContentsMargins(0, 0, 0, 0);
  m_target = new QSpinBox(this);
  m_target->setRange(5, 3000);
  m_target->setToolTip(tr("How many features auto-track keeps alive."));
  m_sensitivity = new QSlider(Qt::Horizontal, this);
  m_sensitivity->setRange(0, 100);
  m_sensitivity->setToolTip(tr("Low takes only the strongest corners, high takes nearly anything with texture."));
  m_type = new QComboBox(this);
  m_type->addItems({tr("Pattern"), tr("Blob / marker"), tr("Corner")});
  m_type->setToolTip(tr("How the selected point finds its feature (P, B, C)."));
  m_image = new QComboBox(this);
  m_image->addItems({tr("Luma (Rec.709)"), tr("Red channel"), tr("Green channel"), tr("Blue channel"),
                     tr("Band-pass (plate minus a blur)"), tr("Edges"), tr("Y (linear-light luminance)"),
                     tr("Desaturated")});
  m_image->setToolTip(tr("What the tracker sees. The plate shows it while \"Track on this image\" is on (F flips)."));
  form->addRow(tr("Points"), m_target);
  form->addRow(tr("Sensitivity"), m_sensitivity);
  form->addRow(tr("Point type"), m_type);
  layout->addLayout(form);

  m_reacquire = new QCheckBox(tr("Pick up after occlusion"), this);
  m_reacquire->setChecked(true);
  m_reacquire->setToolTip(tr("A feature hidden for a while (something crosses it) is looked for on the far side and "
                             "picked up again. The hidden frames get no result: nothing is interpolated."));
  m_backVet = new QCheckBox(tr("Extend back and vet"), this);
  m_backVet->setChecked(true);
  m_backVet->setToolTip(tr("After the forward run, points that began along the way are followed back to the start, "
                           "then every new point is tracked both ways and compared with itself. Points whose two "
                           "directions disagree are switched off (kept, never deleted)."));
  layout->addWidget(m_reacquire);
  layout->addWidget(m_backVet);
  m_matte = new QPushButton(tr("Occluding matte..."), this);
  m_matte->setToolTip(tr("A matte sequence for things that move in front of the scene (white = occluder). "
                         "Nothing is tracked under it, and existing tracks are switched off where it covers them."));
  layout->addWidget(m_matte);
  auto* run = new QPushButton(tr("Auto-track  (T)"), this);
  run->setToolTip(tr("Find features and follow them through the shot. A region (Shift+M) limits it to one frame and area."));
  auto* advanced = new QPushButton(tr("Advanced..."), this);
  advanced->setFlat(true);
  layout->addWidget(run);
  layout->addWidget(advanced);

  // How the tracker matches: options that cost a little time and help on difficult plates.
  layout->addSpacing(6);
  layout->addWidget(heading(tr("Matching"), this));
  m_robust = new QCheckBox(tr("Robust matching"), this);
  m_robust->setToolTip(tr("Down-weights grain, flicker, passing highlights and a partly covered pattern, so they do not "
                          "drag the result. Exposure changes (gain and offset) are always compensated. Switched on "
                          "for you when the plate looks like it needs it."));
  m_blurAware = new QCheckBox(tr("Blur-aware matching"), this);
  m_blurAware->setToolTip(tr("Blurs the pattern along the motion on frames where a feature moves more than a pixel or "
                             "two, so fast motion matches its own blur. Rolling shutter is not modelled."));
  m_bestPicture = new QCheckBox(tr("Best picture per feature (slow)"), this);
  m_bestPicture->setToolTip(tr("Heavy. Each new feature is tried on the normal picture, a band-pass and an edge picture, "
                               "and followed on the one it holds best on. Keeps three copies of the shot in memory "
                               "and adds a trial for every feature. Off unless you ask for it."));
  layout->addWidget(m_robust);
  layout->addWidget(m_blurAware);
  layout->addWidget(m_bestPicture);
  const auto matching_changed = [this] {
    emit matchingChanged(m_robust->isChecked(), m_blurAware->isChecked(), m_bestPicture->isChecked());
  };
  connect(m_bestPicture, &QCheckBox::toggled, this, matching_changed);
  connect(m_robust, &QCheckBox::toggled, this, matching_changed);
  connect(m_blurAware, &QCheckBox::toggled, this, matching_changed);

  // The picture the tracker works on, with levels, kept under Advanced: the tracker follows what is
  // set up here, and the plate shows it while it is on.
  layout->addSpacing(6);
  layout->addWidget(heading(tr("Tracking image"), this));
  layout->addWidget(m_image);
  m_imageOn = new QCheckBox(tr("Track on this image  (F)"), this);
  m_imageOn->setToolTip(tr("Off: the tracker sees the normal picture. On: it sees this one, with the levels below, "
                           "and so does the plate."));
  layout->addWidget(m_imageOn);
  auto* levels = new QFormLayout();
  levels->setContentsMargins(0, 0, 0, 0);
  const auto spin = [this, levels](QDoubleSpinBox*& box, const QString& name, double lo, double hi, double step,
                                   double value, const QString& tip) {
    box = new QDoubleSpinBox(this);
    box->setRange(lo, hi);
    box->setDecimals(3);
    box->setSingleStep(step);
    box->setValue(value);
    box->setToolTip(tip);
    levels->addRow(name, box);
    connect(box, &QDoubleSpinBox::valueChanged, this, [this] { emit imageLevelsChanged(); });
  };
  spin(m_black, tr("Black point"), -10.0, 10.0, 0.01, 0.0, tr("Values at or under this go to black."));
  spin(m_white, tr("White point"), -10.0, 100.0, 0.05, 1.0, tr("Values at or over this go to white."));
  spin(m_gamma, tr("Gamma"), 0.05, 10.0, 0.05, 1.0, tr("Above 1 brightens the mid-tones, below 1 darkens them."));
  spin(m_contrast, tr("Contrast"), 0.0, 20.0, 0.1, 1.0, tr("About middle grey: above 1 pushes tones apart."));
  spin(m_soften, tr("Soften"), 0.0, 20.0, 0.25, 0.0,
       tr("Band-pass: blur the plate this much before taking the difference (0: none). Takes out grain."));
  spin(m_blur, tr("Blur"), 0.25, 80.0, 0.5, 4.0,
       tr("Band-pass: the plate minus a copy blurred this much, in pixels (at 1920 wide; it scales with the plate). "
          "Edges: the softening before the gradient."));
  spin(m_gain, tr("Display gain"), 0.1, 100.0, 0.5, 4.0,
       tr("Only brightens a band-pass or edge picture on screen. What is tracked is not changed by it."));
  layout->addLayout(levels);
  auto* reset = new QPushButton(tr("Reset levels"), this);
  layout->addWidget(reset);
  connect(reset, &QPushButton::clicked, this, [this] {
    {
      const QSignalBlocker a(m_black), b(m_white), c(m_gamma), d(m_contrast), e(m_soften), f(m_blur), g(m_gain);
      m_black->setValue(0.0);
      m_white->setValue(1.0);
      m_gamma->setValue(1.0);
      m_contrast->setValue(1.0);
      m_soften->setValue(0.0);
      m_blur->setValue(4.0);
      m_gain->setValue(4.0);
    }
    emit imageLevelsChanged();
  });
  connect(m_imageOn, &QCheckBox::toggled, this, [this](bool on) { emit trackingImageSwitched(on); });
  layout->addStretch(1);

  const auto options_changed = [this] { emit trackingOptionsChanged(m_reacquire->isChecked(), m_backVet->isChecked()); };
  connect(m_reacquire, &QCheckBox::toggled, this, options_changed);
  connect(m_backVet, &QCheckBox::toggled, this, options_changed);
  connect(m_matte, &QPushButton::clicked, this, [this] { emit matteRequested(); });
  connect(run, &QPushButton::clicked, this, [this] { emit autotrackRequested(); });
  connect(advanced, &QPushButton::clicked, this, [this] { emit advancedRequested(); });
  connect(m_target, &QSpinBox::editingFinished, this,
          [this] { emit autotrackSettingsChanged(m_target->value(), m_sensitivity->value() / 100.0); });
  connect(m_sensitivity, &QSlider::sliderReleased, this,
          [this] { emit autotrackSettingsChanged(m_target->value(), m_sensitivity->value() / 100.0); });
  connect(m_type, &QComboBox::activated, this, [this](int i) { emit trackerTypeChosen(i); });
  connect(m_image, &QComboBox::activated, this, [this](int i) { emit trackingImageChosen(i); });
  setTrackerType(-1);
}

void WorkflowPanel::setStep(Step step, bool done, const QString& detail) {
  m_steps[step]->setText(QStringLiteral("%1  %2%3\n      %4")
                             .arg(static_cast<int>(step) + 1)
                             .arg(m_names[step])
                             .arg(done ? QStringLiteral("   ✓") : QString())
                             .arg(detail));
}

void WorkflowPanel::setCurrent(Step step) {
  const QSignalBlocker block(m_stepGroup);
  m_steps[step]->setChecked(true);
}

void WorkflowPanel::addTool(QAction* action, const QString& glyph) {
  action->setIcon(glyph_icon(glyph, palette().color(QPalette::ButtonText)));
  auto* b = new QToolButton(this);
  b->setDefaultAction(action);
  b->setToolButtonStyle(Qt::ToolButtonIconOnly);
  b->setIconSize(QSize(24, 24));
  b->setMinimumSize(40, 34);
  b->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  m_tools->addWidget(b, m_toolCount / 4, m_toolCount % 4);
  ++m_toolCount;
}

void WorkflowPanel::setAutotrack(int target, double sensitivity) {
  const QSignalBlocker a(m_target);
  const QSignalBlocker b(m_sensitivity);
  m_target->setValue(target);
  m_sensitivity->setValue(static_cast<int>(sensitivity * 100.0 + 0.5));
}

WorkflowPanel::ImageLevels WorkflowPanel::imageLevels() const {
  return ImageLevels{m_black->value(),  m_white->value(), m_gamma->value(), m_contrast->value(),
                     m_soften->value(), m_blur->value(),  m_gain->value()};
}

void WorkflowPanel::setMatching(bool robust, bool blurAware, bool bestPicture) {
  const QSignalBlocker a(m_robust);
  const QSignalBlocker b(m_blurAware);
  const QSignalBlocker c(m_bestPicture);
  m_robust->setChecked(robust);
  m_blurAware->setChecked(blurAware);
  m_bestPicture->setChecked(bestPicture);
}

void WorkflowPanel::setRobustRecommended(bool recommended) {
  m_robust->setText(recommended ? tr("Robust matching (recommended for this shot)") : tr("Robust matching"));
}

void WorkflowPanel::setImageOn(bool on) {
  const QSignalBlocker block(m_imageOn);
  m_imageOn->setChecked(on);
}

void WorkflowPanel::setTrackingImage(int kind) {
  const QSignalBlocker block(m_image);
  m_image->setCurrentIndex(kind);
}

void WorkflowPanel::setTrackingOptions(bool reacquire, bool backAndVet) {
  const QSignalBlocker a(m_reacquire);
  const QSignalBlocker b(m_backVet);
  m_reacquire->setChecked(reacquire);
  m_backVet->setChecked(backAndVet);
}

void WorkflowPanel::setMatteActive(bool active) {
  m_matte->setText(active ? tr("Occluding matte: on (clear)") : tr("Occluding matte..."));
}

void WorkflowPanel::setTrackerType(int mode) {
  const QSignalBlocker block(m_type);
  m_type->setEnabled(mode >= 0);
  if (mode >= 0) {
    m_type->setCurrentIndex(mode);
  }
}

}  // namespace LibreCam
