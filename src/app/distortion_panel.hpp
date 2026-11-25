#pragma once

// The Distortion page, between Solve and QC: where the lens distortion starts (a rough lens and what each term is
// allowed to do), the adjustment from the tracks with its attempts shown as they are made, the check of whatever
// lens the project has against the tracks, and the ways in when there is a grid or straight lines. What is set here
// is the session's distortion setup, which every solve's lens step uses: a fix made here feeds back into the solve.

#include <QString>
#include <QWidget>
#include <vector>

#include "librecam/distortion_adjust.hpp"

class QCheckBox;
class QComboBox;
class QLineEdit;
class QDoubleSpinBox;
class QLabel;
class QListWidget;
class QPlainTextEdit;
class QPushButton;
class QTableWidget;
class QVBoxLayout;

namespace LibreCam {

/// The rough lens the user chose: the model, one start value per term, and one state per term
/// (0 fixed, 1 fine adjust, 2 unknown).
struct DistortionChoices {
  QString model = QStringLiteral("brown_conrady");
  std::vector<double> start;
  std::vector<int> states;
};

class DistortionPanel : public QWidget {
  Q_OBJECT

 public:
  explicit DistortionPanel(QWidget* parent = nullptr);

  [[nodiscard]] DistortionChoices choices() const;
  /// Shows these choices (rebuilding the term rows when the model differs). No setupChanged is emitted.
  void setChoices(const DistortionChoices& choices);

  /// Whether the plate is squeezed (anamorphic): with the model on "Automatic" this picks the anamorphic lens, whose terms
  /// are shown instead of the spherical ones. The rows are rebuilt only when the model that applies changes.
  void setSqueezed(bool squeezed);

  /// While a job runs the buttons that start one are off and Cancel is on.
  void setBusy(bool busy);
  /// What the lens is now ("brown_conrady: k1 -0.081, k2 0.079 (an estimate)", or that there is none).
  void setLensNow(const QString& text);

  void clearAttempts();
  /// One line per attempt, as it is made: number, level, the terms tried, the deviation, the best so far.
  void addAttempt(const librecam::DistortionAttempt& attempt);
  void setProgress(const QString& line);

  /// The check of the lens against the tracks, or why there is none.
  void showCheck(const librecam::DistortionCheck& check);
  void showCheckMessage(const QString& text);

  /// The undistorted plate's disk cache: on or off, where, and the EXR compression ("dwaa", "zip"...).
  [[nodiscard]] bool diskCacheOn() const;
  [[nodiscard]] QString diskCacheFolder() const;
  [[nodiscard]] QString diskCacheCompression() const;
  /// Shows these settings (no diskCacheChanged is emitted).
  void setDiskCache(bool on, const QString& folder, const QString& compression);
  /// What the cache holds now ("120 frames, 1.4 GB").
  void setDiskCacheStatus(const QString& text);

 signals:
  void setupChanged();     ///< A start value or a state was changed.
  void adjustRequested();  ///< Adjust from the tracks.
  void checkRequested();   ///< Check the lens against the tracks.
  void solveRequested();   ///< Solve again with this setup.
  void cancelRequested();
  void gridRequested();    ///< Open the grid tools (a grid image, virtual grid, handles).
  void linesRequested();   ///< Open the straight-line tools.
  void diskCacheChanged();       ///< On or off, the folder or the compression was changed.
  void fillDiskCacheRequested();  ///< Write every frame's undistorted plate now.
  void clearDiskCacheRequested();

 private:
  void rebuildTerms(const QString& model);
  /// The model the page is showing: "Automatic" resolves by the squeeze.
  [[nodiscard]] QString effectiveModel() const;

  struct Term {
    QDoubleSpinBox* value = nullptr;
    QComboBox* state = nullptr;
  };

  QComboBox* m_model = nullptr;
  QComboBox* m_typical = nullptr;
  QWidget* m_termBox = nullptr;
  QVBoxLayout* m_termLayout = nullptr;
  std::vector<Term> m_terms;
  QLabel* m_lensNow = nullptr;
  QPushButton* m_adjust = nullptr;
  QPushButton* m_cancel = nullptr;
  QPushButton* m_check = nullptr;
  QPushButton* m_solve = nullptr;
  QLabel* m_progress = nullptr;
  QListWidget* m_attempts = nullptr;
  QLabel* m_verdict = nullptr;
  QLabel* m_figures = nullptr;
  QTableWidget* m_rings = nullptr;
  QPlainTextEdit* m_notes = nullptr;
  QCheckBox* m_diskOn = nullptr;
  QLineEdit* m_diskFolder = nullptr;
  QComboBox* m_diskCompression = nullptr;
  QLabel* m_diskStatus = nullptr;
  QPushButton* m_diskFill = nullptr;
  bool m_loading = false;  ///< Rows are being filled: their change signals are not the user's.
  bool m_squeezed = false;  ///< The plate is anamorphic.
  QString m_shownModel;     ///< The model the term rows were built for.
};

}  // namespace LibreCam
