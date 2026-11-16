#pragma once

#include <QString>
#include <QWidget>
#include <vector>

class QAction;
class QButtonGroup;
class QCheckBox;
class QComboBox;
class QGridLayout;
class QPushButton;
class QSlider;
class QSpinBox;

namespace LibreCam {

/// The left column of the Track workspace: the five workflow steps with what each has reached, the
/// tracking tools, and the settings of the tracker and the auto-tracker. It owns no state of the
/// project; it shows what it is told and asks through signals.
class WorkflowPanel : public QWidget {
  Q_OBJECT

 public:
  enum Step { kImport, kTrack, kSolve, kReview, kExport, kStepCount };

  explicit WorkflowPanel(QWidget* parent = nullptr);

  /// What a step shows: a tick when done, and a line of detail under its name.
  void setStep(Step step, bool done, const QString& detail);
  /// The step the current workspace belongs to is highlighted.
  void setCurrent(Step step);
  /// A button for a tool (the action keeps its shortcut and checked state), drawn as one of the
  /// pictures select, add, marquee, lasso, marquee_region, lasso_region, isolate or clear.
  void addTool(QAction* action, const QString& glyph);
  void setAutotrack(int target, double sensitivity);
  /// 0 the normal picture, then red, green, blue, band-pass, edges.
  void setTrackingImage(int kind);
  /// The type of the selected tracker (0 pattern, 1 blob, 2 corner); -1 when none is selected.
  void setTrackerType(int mode);
  /// Pick a feature up again after something crosses it; extend new features back and check them.
  void setTrackingOptions(bool reacquire, bool backAndVet);
  /// Whether an occluding matte is in use (the button then clears it).
  void setMatteActive(bool active);

 signals:
  void stepRequested(int step);
  void autotrackRequested();
  void autotrackSettingsChanged(int target, double sensitivity);
  void advancedRequested();
  void trackerTypeChosen(int mode);
  void trackingImageChosen(int kind);
  void trackingOptionsChanged(bool reacquire, bool backAndVet);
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
  QCheckBox* m_reacquire = nullptr;
  QCheckBox* m_backVet = nullptr;
  QPushButton* m_matte = nullptr;
  QString m_names[kStepCount];
};

}  // namespace LibreCam
