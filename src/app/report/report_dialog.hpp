#pragma once

// Help > Report a Problem (docs/report/README.md): the user says what went wrong, LibreCam makes the report on this
// machine (reading the plates only to measure score maps; no pixel goes in), shows what it holds, and saves it where
// the user says. Nothing is sent: the user sends the file.

#include <QDialog>
#include <nlohmann/json.hpp>
#include <vector>

#include "librecam/report/flight_recorder.hpp"

class QCheckBox;
class QComboBox;
class QPlainTextEdit;
class QPushButton;
class QStackedWidget;
class QLabel;

namespace librecam {
class Session;
}

class ReportDialog : public QDialog {
  Q_OBJECT

 public:
  /// `frame` and `trackers` are what the window shows and has selected; `crash` a trace from the last run (empty
  /// when there was none).
  ReportDialog(librecam::Session& session, const librecam::report::FlightRecorder& recorder, int frame,
               std::vector<int> trackers, nlohmann::json crash, QWidget* parent = nullptr);

 private:
  void make();
  void save();
  void showEverything();

  librecam::Session& m_session;
  const librecam::report::FlightRecorder& m_recorder;
  int m_frame;
  std::vector<int> m_trackers;
  nlohmann::json m_crash;
  nlohmann::json m_report;

  QStackedWidget* m_pages = nullptr;
  QComboBox* m_category = nullptr;
  QCheckBox* m_aboutFrame = nullptr;
  QCheckBox* m_aboutTrackers = nullptr;
  QCheckBox* m_measure = nullptr;
  QCheckBox* m_probe = nullptr;
  QCheckBox* m_randomise = nullptr;
  QCheckBox* m_withCrash = nullptr;
  QPlainTextEdit* m_description = nullptr;
  QPlainTextEdit* m_summary = nullptr;
  QLabel* m_sizeNote = nullptr;
};
