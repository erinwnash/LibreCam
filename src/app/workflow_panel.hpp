#pragma once

#include <QString>
#include <QWidget>
#include <vector>

class QAction;
class QLabel;
class QScrollArea;
class QButtonGroup;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QGridLayout;
class QPushButton;
class QSlider;
class QSpinBox;

namespace LibreCam {

class CollapsibleSection;

/// The left column of the Track workspace: the five workflow steps with what each has reached, the
/// tracking tools, and the settings of the tracker and the auto-tracker. It owns no state of the
/// project; it shows what it is told and asks through signals.
class WorkflowPanel : public QWidget {
  Q_OBJECT

 public:
  enum Step { kImport, kTrack, kSolve, kDistortion, kReview, kExport, kStepCount };

  /// How the tracker's picture is adjusted before it is followed (and shown): levels, and for the
  /// band-pass and edge pictures the two blurs and the gain of the display.
  struct ImageLevels {
    double black = 0.0;
    double white = 1.0;
    double gamma = 1.0;
    double contrast = 1.0;
    double soften = 0.0;  ///< Band-pass: softening of the plate before the difference (0 none).
    double blur = 4.0;    ///< Band-pass: the blurred copy that is taken off. Edges: the softening.
    double gain = 4.0;    ///< Brightens a band-pass or edge picture on screen only; tracking is unaffected.
  };

  explicit WorkflowPanel(QWidget* parent = nullptr);
  [[nodiscard]] ImageLevels imageLevels() const;
  /// Shows these levels without announcing a change.
  void setImageLevels(const ImageLevels& levels);
  /// The "track on this image" switch follows F.
  void setImageOn(bool on);
  /// The two matching options under Advanced. `setRobust` sets the box without announcing it.
  void setMatching(bool robust, bool blurAware, bool bestPicture);
  /// Marks the robust option "(recommended for this shot)" while `recommended` is true.
  void setRobustRecommended(bool recommended);

  /// What a step shows: a tick when done, and a line of detail under its name.
  void setStep(Step step, bool done, const QString& detail);
  /// The step the current workspace belongs to is highlighted.
  void setCurrent(Step step);
  /// A button for a tool (the action keeps its shortcut and checked state), drawn as one of the
  /// pictures select, add, marquee, lasso, marquee_region, lasso_region, isolate or clear.
  void addTool(QAction* action, const QString& glyph);
  void setAutotrack(int target, double sensitivity, double spacing);
  /// Opens the Advanced section and brings it into view.
  void showAdvanced();
  /// The "show where features start" box under Advanced, and the line it writes its count on.
  [[nodiscard]] bool previewEnabled() const;
  void setPreviewText(const QString& text);
  void setSpacing(double px);
  /// The auto-track limits under Advanced: top up under this many points (0 auto), the shortest track
  /// kept, and how often new features are looked for. Shown without announcing a change.
  void setLimits(int topUpUnder, int minLength, int interval);
  /// 0 the normal picture (luma), then red, green, blue, band-pass, edges, Y (linear light), desaturated.
  void setTrackingImage(int kind);
  /// The type of the selected tracker (0 pattern, 1 blob, 2 corner); -1 when none is selected.
  void setTrackerType(int mode);
  /// Pick a feature up again after something crosses it; extend new features back and check them.
  void setTrackingOptions(bool reacquire, bool backAndVet);
  /// The settings shown follow the work: true for one point (its type, when it takes a new pattern),
  /// false for auto-track and area work (how many points, sensitivity, extend back and vet).
  void setContext(bool point);
  /// When a point takes a new pattern: 0 while the first frame agrees, 1 never, 2 every `period`
  /// frames, 3 where the match score falls under `below`.
  void setPatternUpdate(int kind, int period, double below);
  /// Whether an occluding matte is in use (the button then clears it).
  void setMatteActive(bool active);

 signals:
  void stepRequested(int step);
  void autotrackRequested();
  void autotrackSettingsChanged(int target, double sensitivity);
  void spacingChanged(double px);
  void limitsChanged(int topUpUnder, int minLength, int interval);
  void previewToggled(bool on);
  void trackerTypeChosen(int mode);
  void trackingImageChosen(int kind);
  /// Robust matching or blur-aware matching was ticked or cleared.
  void matchingChanged(bool robust, bool blurAware, bool bestPicture);
  /// The "track on this image" box was ticked or cleared.
  void trackingImageSwitched(bool on);
  /// A level, blur or gain was changed.
  void imageLevelsChanged();
  void trackingOptionsChanged(bool reacquire, bool backAndVet);
  void patternUpdateChanged(int kind, int period, double below);
  /// The matte button was pressed: choose a matte sequence, or clear the one in use.
  void matteRequested();

 private:
  QPushButton* m_steps[kStepCount] = {};
  QButtonGroup* m_stepGroup = nullptr;
  QGridLayout* m_tools = nullptr;
  int m_toolCount = 0;
  QSpinBox* m_target = nullptr;
  QSlider* m_sensitivity = nullptr;
  QComboBox* m_type = nullptr;
  QComboBox* m_image = nullptr;
  QCheckBox* m_imageOn = nullptr;
  QScrollArea* m_scroll = nullptr;
  CollapsibleSection* m_advanced = nullptr;
  QDoubleSpinBox* m_spacing = nullptr;
  QSpinBox* m_topUp = nullptr;
  QSpinBox* m_minLength = nullptr;
  QSpinBox* m_interval = nullptr;
  QCheckBox* m_preview = nullptr;
  QLabel* m_previewLabel = nullptr;
  QLabel* m_robustHint = nullptr;
  QCheckBox* m_robust = nullptr;
  QCheckBox* m_blurAware = nullptr;
  QCheckBox* m_bestPicture = nullptr;
  QDoubleSpinBox* m_black = nullptr;
  QDoubleSpinBox* m_white = nullptr;
  QDoubleSpinBox* m_gamma = nullptr;
  QDoubleSpinBox* m_contrast = nullptr;
  QDoubleSpinBox* m_soften = nullptr;
  QDoubleSpinBox* m_blur = nullptr;
  QDoubleSpinBox* m_gain = nullptr;
  void syncPatternRows();
  QWidget* m_pointBox = nullptr;
  QWidget* m_areaBox = nullptr;
  QLabel* m_contextLabel = nullptr;
  QComboBox* m_patternUpdate = nullptr;
  QSpinBox* m_updatePeriod = nullptr;
  QDoubleSpinBox* m_regrabBelow = nullptr;
  QLabel* m_updatePeriodRow = nullptr;
  QLabel* m_regrabRow = nullptr;
  QCheckBox* m_reacquire = nullptr;
  QCheckBox* m_backVet = nullptr;
  QPushButton* m_matte = nullptr;
  QString m_names[kStepCount];
};

}  // namespace LibreCam
