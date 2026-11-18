#pragma once

// Lens distortion by hand or from a target, in the viewer: a virtual grid drawn through the current
// lens over the plate, handles for the centre, focal length and distortion terms, grids found on
// frames, straight lines drawn along edges that are straight in the scene, and calibration from either.
// The result becomes the shot's lens profile (a soft prior of the next solve) or a profile file.
// Built on the Qt-free LensPanelModel.

#include <QWidget>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

#include "lens/lens_panel.hpp"
#include "session/session.hpp"

class QComboBox;
class QDoubleSpinBox;
class QFormLayout;
class QLabel;
class QPushButton;
class QSpinBox;

namespace LibreCam {

class PlateView;

class LensWindow : public QWidget {
  Q_OBJECT

 public:
  LensWindow(librecam::Session& session, PlateView* plate, std::function<int()> currentFrame,
             QWidget* parent = nullptr);
  ~LensWindow() override;

  /// Starts afresh for the open shot (its image size), keeping the chosen model and target.
  void reset();
  /// Shows or takes away what this window draws on the plate (while the window is open).
  void setActive(bool active);

 signals:
  /// A profile file was written for the shot to use: load it as the lens profile.
  void profileReady(const QString& path);
  void message(const QString& text);

 private:
  void rebuildHandles();
  void handlesChanged();
  void redraw();
  void finishLine();
  void report(const QString& text);
  void useProfile(const librecam::CalibrationProfile& profile, bool save);

  librecam::Session& m_session;
  PlateView* m_plate = nullptr;
  std::function<int()> m_currentFrame;
  std::optional<librecam::LensPanelModel> m_model;
  std::optional<librecam::CalibrationProfile> m_lastFit;
  std::vector<librecam::Vec2> m_drawing;  ///< Points of the line being drawn.
  bool m_active = false;

  QComboBox* m_modelBox = nullptr;
  QComboBox* m_kind = nullptr;
  QSpinBox* m_columns = nullptr;
  QSpinBox* m_rows = nullptr;
  QDoubleSpinBox* m_cx = nullptr;
  QDoubleSpinBox* m_cy = nullptr;
  QDoubleSpinBox* m_focal = nullptr;
  QFormLayout* m_paramForm = nullptr;
  QWidget* m_paramBox = nullptr;
  std::vector<QDoubleSpinBox*> m_params;
  QPushButton* m_lineButton = nullptr;
  QLabel* m_status = nullptr;
};

}  // namespace LibreCam
