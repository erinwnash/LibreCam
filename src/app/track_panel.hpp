#pragma once

#include <QString>
#include <QWidget>
#include <vector>

#include "session/session.hpp"

class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QComboBox;
class QSpinBox;
class QTableWidget;
class QPushButton;

namespace LibreCam {

/// The tracks as a list of objects: one row each with the figures that matter (frames, error,
/// weight), and under the list the selected track's own properties to edit and everything known
/// about it. Nothing here changes the session; it asks through signals.
class TrackPanel : public QWidget {
  Q_OBJECT

 public:
  explicit TrackPanel(QWidget* parent = nullptr);
  void setRows(const std::vector<librecam::TrackRow>& rows);
  [[nodiscard]] int selectedId() const;
  void select(int id);
  /// The text of the details block for a row (what the user reads about a track).
  [[nodiscard]] static QString describe(const librecam::TrackRow& row);

 signals:
  void selected(int id);
  void frameRequested(int frame);
  void weightEdited(int id, double weight);
  void settingsEdited(int id, const QString& name, int mode, double patternHalf, double searchHalf);
  void retrackRequested(int id);
  void deleteRequested(int id);

 private:
  void showDetails(int id);
  void emitSettings();

  QTableWidget* m_table = nullptr;
  QLineEdit* m_name = nullptr;
  QDoubleSpinBox* m_weight = nullptr;
  QComboBox* m_mode = nullptr;
  QSpinBox* m_pattern = nullptr;
  QSpinBox* m_search = nullptr;
  QLabel* m_details = nullptr;
  QPushButton* m_retrack = nullptr;
  QPushButton* m_delete = nullptr;
  QWidget* m_form = nullptr;
  std::vector<librecam::TrackRow> m_rows;
  bool m_filling = false;
};

}  // namespace LibreCam
