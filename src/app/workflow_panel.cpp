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
#include <QScrollArea>
#include <QSettings>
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
  } else if (kind == QLatin1String("roto")) {
    QPainterPath shape;  // a closed bezier with a handle on one point
    shape.moveTo(5, 14);
    shape.cubicTo(4, 6, 13, 3, 18, 7);
    shape.cubicTo(22, 11, 19, 20, 12, 19);
    shape.cubicTo(8, 18.5, 6, 17, 5, 14);
    p.drawPath(shape);
    p.setBrush(colour);
    p.drawRect(QRectF(16.5, 5.5, 3, 3));
    p.drawLine(QPointF(13, 4), QPointF(22, 10));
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

// A panel section that rolls up under an arrow. Its open or closed state is remembered between runs.
class CollapsibleSection : public QWidget {
 public:
  CollapsibleSection(const QString& title, const QString& key, bool open, QWidget* parent, bool nested = false)
      : QWidget(parent), m_key(QStringLiteral("ui/section/") + key) {
    auto* outer = new QVBoxLayout(this);
    outer->setContentsMargins(0, 0, 0, 0);
    outer->setSpacing(2);
    m_head = new QToolButton(this);
    m_head->setText(nested ? title : title.toUpper());
    m_head->setCheckable(true);
    m_head->setAutoRaise(true);
    m_head->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    m_head->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    QFont font = m_head->font();
    font.setBold(!nested);
    m_head->setFont(font);
    m_body = new QWidget(this);
    m_layout = new QVBoxLayout(m_body);
    m_layout->setContentsMargins(nested ? 10 : 2, 2, 0, 6);
    m_layout->setSpacing(6);
    outer->addWidget(m_head);
    outer->addWidget(m_body);
    open = QSettings().value(m_key, open).toBool();
    m_head->setChecked(open);
    show_body(open);
    connect(m_head, &QToolButton::toggled, this, [this](bool on) {
      show_body(on);
      QSettings().setValue(m_key, on);
    });
  }
  [[nodiscard]] QVBoxLayout* body() const {
    return m_layout;
  }
  void setOpen(bool on) {
    m_head->setChecked(on);
  }

 private:
  void show_body(bool on) {
    m_body->setVisible(on);
    m_head->setArrowType(on ? Qt::DownArrow : Qt::RightArrow);
  }
  QString m_key;
  QToolButton* m_head = nullptr;
  QWidget* m_body = nullptr;
  QVBoxLayout* m_layout = nullptr;
};

WorkflowPanel::WorkflowPanel(QWidget* parent) : QWidget(parent) {
  // Everything scrolls: the panel never asks the window for more room than it has, however many
  // sections are open.
  auto* outerLayout = new QVBoxLayout(this);
  outerLayout->setContentsMargins(0, 0, 0, 0);
  m_scroll = new QScrollArea(this);
  m_scroll->setWidgetResizable(true);
  m_scroll->setFrameShape(QFrame::NoFrame);
  m_scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  auto* page = new QWidget(m_scroll);
  m_scroll->setWidget(page);
  outerLayout->addWidget(m_scroll);
  auto* layout = new QVBoxLayout(page);
  layout->setContentsMargins(10, 8, 10, 8);
  layout->setSpacing(4);

  // ---- Workflow
  auto* workflow = new CollapsibleSection(tr("Workflow"), QStringLiteral("workflow"), true, page);
  layout->addWidget(workflow);
  const QString titles[kStepCount] = {tr("Import"), tr("Track"),  tr("Solve"),
                                      tr("Distortion"), tr("Review"), tr("Export")};
  const QString hints[kStepCount] = {tr("Plate or sequence"), tr("Auto or manual"), tr("Camera and scene"),
                                     tr("Lens from the tracks"), tr("Adjust if needed"), tr("For your pipeline")};
  m_stepGroup = new QButtonGroup(this);
  m_stepGroup->setExclusive(true);
  for (int i = 0; i < kStepCount; ++i) {
    m_names[i] = titles[i];
    auto* b = new QPushButton(page);
    b->setCheckable(true);
    b->setFlat(true);
    b->setProperty("role", "step");
    b->setToolTip(tr("Go to the %1 workspace").arg(titles[i]));
    m_steps[i] = b;
    m_stepGroup->addButton(b, i);
    workflow->body()->addWidget(b);
    setStep(static_cast<Step>(i), false, hints[i]);
    connect(b, &QPushButton::clicked, this, [this, i] { emit stepRequested(i); });
  }

  // ---- Tracking tools
  auto* tools = new CollapsibleSection(tr("Tracking tools"), QStringLiteral("tools"), true, page);
  layout->addWidget(tools);
  m_tools = new QGridLayout();
  m_tools->setSpacing(4);
  tools->body()->addLayout(m_tools);

  // ---- Track settings
  auto* settings = new CollapsibleSection(tr("Track settings"), QStringLiteral("settings"), true, page);
  layout->addWidget(settings);
  // What shows here follows what is being done: one point (select or add tool, or a point picked) or
  // auto-track and area work (region tools, nothing picked).
  m_contextLabel = new QLabel(page);
  QFont contextFont = m_contextLabel->font();
  contextFont.setItalic(true);
  m_contextLabel->setFont(contextFont);
  settings->body()->addWidget(m_contextLabel);
  m_pointBox = new QWidget(page);
  m_areaBox = new QWidget(page);
  auto* pointLayout = new QVBoxLayout(m_pointBox);
  auto* areaLayout = new QVBoxLayout(m_areaBox);
  pointLayout->setContentsMargins(0, 0, 0, 0);
  areaLayout->setContentsMargins(0, 0, 0, 0);
  auto* form = new QFormLayout();
  form->setContentsMargins(0, 0, 0, 0);
  auto* pointForm = new QFormLayout();
  pointForm->setContentsMargins(0, 0, 0, 0);
  m_target = new QSpinBox(page);
  m_target->setRange(5, 3000);
  m_target->setToolTip(tr("How many features auto-track keeps alive."));
  m_sensitivity = new QSlider(Qt::Horizontal, page);
  m_sensitivity->setRange(0, 100);
  m_sensitivity->setToolTip(tr("Low takes only the strongest corners, high takes nearly anything with texture."));
  m_type = new QComboBox(page);
  m_type->addItems({tr("Pattern"), tr("Blob / marker"), tr("Corner")});
  m_type->setToolTip(tr("How the selected point finds its feature (P, B, C)."));
  form->addRow(tr("Points"), m_target);
  form->addRow(tr("Sensitivity"), m_sensitivity);
  pointForm->addRow(tr("Point type"), m_type);
  m_patternUpdate = new QComboBox(page);
  m_patternUpdate->addItems({tr("While the first frame still agrees"), tr("Never (always the first frame)"),
                             tr("Every few frames"), tr("Where the match weakens")});
  m_patternUpdate->setToolTip(tr("When a point takes a new pattern from the frame it is on. The default grabs one nearly "
                                 "every frame while the first frame's pattern confirms it. \"Where the match weakens\" keeps "
                                 "the pattern until the match score falls under the limit below, and grabs there: where "
                                 "the error starts to grow."));
  m_updatePeriod = new QSpinBox(page);
  m_updatePeriod->setRange(1, 500);
  m_updatePeriod->setValue(10);
  m_updatePeriod->setSuffix(tr(" frames"));
  m_regrabBelow = new QDoubleSpinBox(page);
  m_regrabBelow->setRange(0.5, 0.999);
  m_regrabBelow->setDecimals(3);
  m_regrabBelow->setSingleStep(0.01);
  m_regrabBelow->setValue(0.9);
  m_regrabBelow->setToolTip(tr("Match score (1 is perfect) under which a new pattern is grabbed. The track stops at 0.75."));
  pointForm->addRow(tr("New pattern"), m_patternUpdate);
  m_updatePeriodRow = new QLabel(tr("Every"), page);
  m_regrabRow = new QLabel(tr("Grab under"), page);
  pointForm->addRow(m_updatePeriodRow, m_updatePeriod);
  pointForm->addRow(m_regrabRow, m_regrabBelow);
  pointLayout->addLayout(pointForm);
  areaLayout->addLayout(form);
  settings->body()->addWidget(m_pointBox);
  settings->body()->addWidget(m_areaBox);
  m_reacquire = new QCheckBox(tr("Pick up after occlusion"), page);
  m_reacquire->setChecked(true);
  m_reacquire->setToolTip(tr("A feature hidden for a while (something crosses it) is looked for on the far side and "
                             "picked up again. The hidden frames get no result: nothing is interpolated."));
  m_backVet = new QCheckBox(tr("Extend back and vet all points (slow)"), page);
  m_backVet->setChecked(false);
  m_backVet->setToolTip(tr("Slow: it roughly triples the tracking time. After the forward run, points that began "
                           "along the way are followed back to the start, then every new point is tracked both ways "
                           "and compared with itself. Points whose two directions disagree are switched off (kept, "
                           "never deleted). Off by default: track first, then check."));
  settings->body()->addWidget(m_reacquire);
  areaLayout->addWidget(m_backVet);
  m_matte = new QPushButton(tr("Occluding matte..."), page);
  m_matte->setToolTip(tr("A matte sequence for things that move in front of the scene (white = occluder). "
                         "Nothing is tracked under it, and existing tracks are switched off where it covers them."));
  settings->body()->addWidget(m_matte);
  auto* run = new QPushButton(tr("Auto-track  (T)"), page);
  run->setToolTip(tr("Find features and follow them through the shot. A region (Shift+M) limits it to one frame and area."));
  areaLayout->addWidget(run);
  setContext(false);

  // ---- Advanced: everything else, rolled up, in sub-sections
  m_advanced = new CollapsibleSection(tr("Advanced"), QStringLiteral("advanced"), false, page);
  layout->addWidget(m_advanced);

  auto* auto_section = new CollapsibleSection(tr("Auto-track placement"), QStringLiteral("advanced_auto"), false, page, true);
  m_advanced->body()->addWidget(auto_section);
  auto* auto_form = new QFormLayout();
  auto_form->setContentsMargins(0, 0, 0, 0);
  m_spacing = new QDoubleSpinBox(page);
  m_spacing->setRange(0.0, 800.0);
  m_spacing->setDecimals(0);
  m_spacing->setSpecialValueText(tr("Auto"));
  m_spacing->setSuffix(tr(" px"));
  m_spacing->setToolTip(tr("Closest two features may be: the density. Smaller packs them tighter. Auto takes it from the "
                           "image size."));
  auto_form->addRow(tr("Min spacing"), m_spacing);
  m_topUp = new QSpinBox(page);
  m_topUp->setRange(0, 5000);
  m_topUp->setSpecialValueText(tr("Auto"));
  m_topUp->setToolTip(tr("New features are looked for when fewer than this many are being followed (at most the "
                         "Points count). Auto: when it falls 15 % short of Points."));
  auto_form->addRow(tr("Top up under"), m_topUp);
  m_minLength = new QSpinBox(page);
  m_minLength->setRange(2, 1000);
  m_minLength->setValue(5);
  m_minLength->setSuffix(tr(" frames"));
  m_minLength->setToolTip(tr("Features followed for fewer frames than this are not kept: too short to help the solve."));
  auto_form->addRow(tr("Min track length"), m_minLength);
  m_interval = new QSpinBox(page);
  m_interval->setRange(1, 1000);
  m_interval->setValue(1);
  m_interval->setPrefix(tr("every "));
  m_interval->setSuffix(tr(" frame(s)"));
  m_interval->setToolTip(tr("How often to look for new features. Larger is faster but fills gaps later."));
  auto_form->addRow(tr("Look for new features"), m_interval);
  auto_section->body()->addLayout(auto_form);
  const auto limits_changed = [this] { emit limitsChanged(m_topUp->value(), m_minLength->value(), m_interval->value()); };
  connect(m_topUp, &QSpinBox::valueChanged, this, limits_changed);
  connect(m_minLength, &QSpinBox::valueChanged, this, limits_changed);
  connect(m_interval, &QSpinBox::valueChanged, this, limits_changed);
  m_preview = new QCheckBox(tr("Show where features start"), page);
  m_preview->setToolTip(tr("Marks, on the current frame, where auto-track would start features with these settings. "
                           "It follows the playhead."));
  auto_section->body()->addWidget(m_preview);
  m_previewLabel = new QLabel(page);
  m_previewLabel->setWordWrap(true);
  auto_section->body()->addWidget(m_previewLabel);

  auto* matching = new CollapsibleSection(tr("Matching"), QStringLiteral("advanced_matching"), false, page, true);
  m_advanced->body()->addWidget(matching);
  m_robust = new QCheckBox(tr("Robust matching"), page);
  m_robust->setToolTip(tr("Down-weights grain, flicker, passing highlights and a partly covered pattern, so they do not "
                          "drag the result. Exposure changes (gain and offset) are always compensated. Switched on "
                          "for you when the plate looks like it needs it."));
  m_robustHint = new QLabel(tr("recommended for this shot"), page);
  m_robustHint->setWordWrap(true);
  m_robustHint->setVisible(false);
  m_blurAware = new QCheckBox(tr("Blur-aware matching"), page);
  m_blurAware->setToolTip(tr("Blurs the pattern along the motion on frames where a feature moves more than a pixel or "
                             "two, so fast motion matches its own blur. Rolling shutter is not modelled."));
  m_bestPicture = new QCheckBox(tr("Best picture per feature (slow)"), page);
  m_bestPicture->setToolTip(tr("Heavy. Each new feature is tried on the normal picture, a band-pass and an edge picture, "
                               "and followed on the one it holds best on. Keeps three copies of the shot in memory "
                               "and adds a trial for every feature. Off unless you ask for it."));
  matching->body()->addWidget(m_robust);
  matching->body()->addWidget(m_robustHint);
  matching->body()->addWidget(m_blurAware);
  matching->body()->addWidget(m_bestPicture);
  const auto matching_changed = [this] {
    emit matchingChanged(m_robust->isChecked(), m_blurAware->isChecked(), m_bestPicture->isChecked());
  };
  connect(m_bestPicture, &QCheckBox::toggled, this, matching_changed);
  connect(m_robust, &QCheckBox::toggled, this, matching_changed);
  connect(m_blurAware, &QCheckBox::toggled, this, matching_changed);

  auto* picture = new CollapsibleSection(tr("Tracking image"), QStringLiteral("advanced_image"), false, page, true);
  m_advanced->body()->addWidget(picture);
  m_image = new QComboBox(page);
  m_image->addItems({tr("Luma (Rec.709)"), tr("Red channel"), tr("Green channel"), tr("Blue channel"),
                     tr("Band-pass (plate minus a blur)"), tr("Edges"), tr("Y (linear-light luminance)"),
                     tr("Desaturated")});
  m_image->setToolTip(tr("What the tracker sees. The plate shows it while \"Track on this image\" is on (F flips)."));
  picture->body()->addWidget(m_image);
  m_imageOn = new QCheckBox(tr("Track on this image  (F)"), page);
  m_imageOn->setToolTip(tr("Off: the tracker sees the normal picture. On: it sees this one, with the levels below, "
                           "and so does the plate."));
  picture->body()->addWidget(m_imageOn);
  auto* levels = new QFormLayout();
  levels->setContentsMargins(0, 0, 0, 0);
  const auto spin = [this, page, levels](QDoubleSpinBox*& box, const QString& name, double lo, double hi, double step,
                                         double value, const QString& tip) {
    box = new QDoubleSpinBox(page);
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
  picture->body()->addLayout(levels);
  auto* reset = new QPushButton(tr("Reset levels"), page);
  picture->body()->addWidget(reset);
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
  const auto update_changed = [this] {
    syncPatternRows();
    emit patternUpdateChanged(m_patternUpdate->currentIndex(), m_updatePeriod->value(), m_regrabBelow->value());
  };
  connect(m_patternUpdate, &QComboBox::activated, this, update_changed);
  connect(m_updatePeriod, &QSpinBox::valueChanged, this, update_changed);
  connect(m_regrabBelow, &QDoubleSpinBox::valueChanged, this, update_changed);
  connect(run, &QPushButton::clicked, this, [this] { emit autotrackRequested(); });
  connect(m_target, &QSpinBox::editingFinished, this,
          [this] { emit autotrackSettingsChanged(m_target->value(), m_sensitivity->value() / 100.0); });
  connect(m_sensitivity, &QSlider::sliderReleased, this,
          [this] { emit autotrackSettingsChanged(m_target->value(), m_sensitivity->value() / 100.0); });
  connect(m_spacing, &QDoubleSpinBox::valueChanged, this, [this](double v) { emit spacingChanged(v); });
  connect(m_preview, &QCheckBox::toggled, this, [this](bool on) { emit previewToggled(on); });
  connect(m_type, &QComboBox::activated, this, [this](int i) { emit trackerTypeChosen(i); });
  connect(m_image, &QComboBox::activated, this, [this](int i) { emit trackingImageChosen(i); });
  setTrackerType(-1);
}

void WorkflowPanel::showAdvanced() {
  m_advanced->setOpen(true);
  m_scroll->ensureWidgetVisible(m_advanced);
}

bool WorkflowPanel::previewEnabled() const {
  return m_preview->isChecked();
}

void WorkflowPanel::setPreviewText(const QString& text) {
  m_previewLabel->setText(text);
}

void WorkflowPanel::setSpacing(double px) {
  const QSignalBlocker block(m_spacing);
  m_spacing->setValue(px);
}

void WorkflowPanel::setLimits(int topUpUnder, int minLength, int interval) {
  const QSignalBlocker a(m_topUp), b(m_minLength), c(m_interval);
  m_topUp->setValue(topUpUnder);
  m_minLength->setValue(minLength);
  m_interval->setValue(interval);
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

void WorkflowPanel::setAutotrack(int target, double sensitivity, double spacing) {
  const QSignalBlocker a(m_target);
  const QSignalBlocker b(m_sensitivity);
  const QSignalBlocker c(m_spacing);
  m_spacing->setValue(spacing);
  m_target->setValue(target);
  m_sensitivity->setValue(static_cast<int>(sensitivity * 100.0 + 0.5));
}

void WorkflowPanel::setImageLevels(const ImageLevels& v) {
  const QSignalBlocker a(m_black), b(m_white), c(m_gamma), d(m_contrast), e(m_soften), f(m_blur), g(m_gain);
  m_black->setValue(v.black);
  m_white->setValue(v.white);
  m_gamma->setValue(v.gamma);
  m_contrast->setValue(v.contrast);
  m_soften->setValue(v.soften);
  m_blur->setValue(v.blur);
  m_gain->setValue(v.gain);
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
  m_robustHint->setVisible(recommended);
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

void WorkflowPanel::setContext(bool point) {
  m_pointBox->setVisible(point);
  m_areaBox->setVisible(!point);
  m_contextLabel->setText(point ? tr("One point: its own settings") : tr("Auto-track and area: settings for the run"));
  syncPatternRows();
}

void WorkflowPanel::syncPatternRows() {
  const int kind = m_patternUpdate->currentIndex();
  m_updatePeriod->setVisible(kind == 2);
  m_updatePeriodRow->setVisible(kind == 2);
  m_regrabBelow->setVisible(kind == 3);
  m_regrabRow->setVisible(kind == 3);
}

void WorkflowPanel::setPatternUpdate(int kind, int period, double below) {
  const QSignalBlocker a(m_patternUpdate);
  const QSignalBlocker b(m_updatePeriod);
  const QSignalBlocker c(m_regrabBelow);
  m_patternUpdate->setCurrentIndex(std::clamp(kind, 0, 3));
  m_updatePeriod->setValue(period);
  m_regrabBelow->setValue(below);
  syncPatternRows();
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
