#pragma once

#include <QDialog>
#include <functional>
#include <vector>

#include "session/session.hpp"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QListWidget;
class QPushButton;
class QTableWidget;

namespace librecam::app {

/// The world: set the ground and origin from the selected points, move / turn / scale the camera and all
/// points together, and drop proxy geometry on solved points. A window that stays beside the plate, so
/// points can be picked while it is open. Everything goes through the session and is undoable.
class WorldPanel : public QDialog {
  Q_OBJECT

 public:
  struct Hooks {
    std::function<std::vector<int>()> selection;  ///< Track ids selected in the plate, list or 3D view.
    std::function<void()> changed;                ///< Called after the world or the proxies changed.
    std::function<void(const std::vector<int>&)> select;  ///< Select these tracks in the plate, list and 3D view.
  };
  WorldPanel(librecam::Session& session, Hooks hooks, QWidget* parent = nullptr);

  /// Refreshes the proxy list and the undo button after something else changed the session.
  void reload();

 private:
  void say(const QString& text);
  void done(const librecam::Status& status, const QString& ok);
  void originFromPoint();
  void groundFromPoints();
  void applyTransform();
  void dropProxy();
  void removeProxy();
  // Survey points: measured world positions of points; the world is fitted to them.
  void loadSurvey();
  void storeSurvey();
  void addSurveyFromSelection();
  void fitToSurvey();
  // Measured distances, planes and directions.
  void addConstraint();
  void removeConstraint();
  void loadConstraints();
  void loadGroups();
  /// The coplanar group chosen in the list, or -1.
  [[nodiscard]] int chosenGroup() const;
  void editGroup(bool add);

  librecam::Session& m_session;
  QListWidget* m_groups = nullptr;
  Hooks m_hooks;
  QCheckBox* m_originFirst = nullptr;
  QCheckBox* m_axisToSecond = nullptr;
  QCheckBox* m_scaleOn = nullptr;
  QDoubleSpinBox* m_scaleDistance = nullptr;
  QDoubleSpinBox* m_move[3] = {};
  QDoubleSpinBox* m_turn[3] = {};
  QDoubleSpinBox* m_scale = nullptr;
  QComboBox* m_kind = nullptr;
  QDoubleSpinBox* m_size[3] = {};
  QListWidget* m_proxies = nullptr;
  QTableWidget* m_survey = nullptr;
  bool m_loadingSurvey = false;
  QListWidget* m_constraints = nullptr;
  QComboBox* m_constraintKind = nullptr;
  QDoubleSpinBox* m_constraintValue = nullptr;
  QPushButton* m_undo = nullptr;
  QPushButton* m_reset = nullptr;
  QLabel* m_status = nullptr;
};

}  // namespace librecam::app
