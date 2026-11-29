#pragma once

#include <QList>
#include <QPoint>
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
  /// The list leaves the left and right arrow keys to the window: its own handling of them (with
  /// Shift, extending the selection) would otherwise win over "track one frame" and stepping.
  bool eventFilter(QObject* watched, QEvent* event) override;
  void setRows(const std::vector<librecam::TrackRow>& rows);
  /// Outside the Track workspace the inspector only shows and weights points: tracking settings and the
  /// retrack button are off.
  void setTrackingEnabled(bool enabled);
  /// The track the details show: the current one of the selection, or -1 when nothing is selected.
  [[nodiscard]] int selectedId() const;
  /// Every selected track (Shift and Ctrl pick several, as in any list), in list order.
  [[nodiscard]] std::vector<int> selectedIds() const;
  void select(int id);
  /// Selects exactly these tracks; `primary` (when among them) is the one the details show.
  void setSelection(const std::vector<int>& ids, int primary = -1);
  /// Shows only the rows that pass the filter (the viewer follows the same one).
  void setFilter(librecam::PointFilter filter);
  /// Selects the track `delta` rows from the current one in the order shown (wrapping round); the
  /// first or last row when nothing is selected.
  void stepSelection(int delta);
  /// The text of the details block for a row (what the user reads about a track).
  [[nodiscard]] static QString describe(const librecam::TrackRow& row);

 signals:
  void selected(int id);
  /// The whole selection changed (also when the primary stayed the same).
  void selectionChanged(QList<int> ids);
  /// Right click on the list: where to open the menu, with the row under it already selected.
  void contextRequested(QPoint global);
  void frameRequested(int frame);
  void weightEdited(int id, double weight);
  void settingsEdited(int id, const QString& name, int mode, double patternHalf, double searchHalf);
  void retrackRequested(int id);
  void deleteRequested(int id);

 private:
  void showDetails(int id);
  void emitSettings();
  void applyFilter();
  librecam::PointFilter m_filter = librecam::PointFilter::kAll;

  QTableWidget* m_table = nullptr;
  QLineEdit* m_name = nullptr;
  QDoubleSpinBox* m_weight = nullptr;
  QComboBox* m_mode = nullptr;
  QSpinBox* m_pattern = nullptr;
  QSpinBox* m_search = nullptr;
  int m_patternWas = 0;  ///< The sizes as filled in: a pattern change carries the search with it in proportion
  int m_searchWas = 0;
  QLabel* m_details = nullptr;
  QPushButton* m_retrack = nullptr;
  QPushButton* m_delete = nullptr;
  QWidget* m_form = nullptr;
  std::vector<librecam::TrackRow> m_rows;
  bool m_filling = false;
  bool m_trackingEnabled = true;
};

}  // namespace LibreCam
