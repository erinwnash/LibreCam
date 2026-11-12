#pragma once

#include <QLabel>
#include <QMainWindow>
#include <librecam/version.hpp>

// Main window of the LibreCam desktop application (Qt6 Widgets).
//
// This window performs no long core work: heavy operations go through job system added in S08C
// (`docs/plan/S08/08C_job-system.md`), so nothing here blocks the UI thread on a core API call.
// The only core access is `librecam::version()`, a constant-time string used once at construction.
namespace LibreCam {

class MainWindow : public QMainWindow {
  Q_OBJECT

 public:
  explicit MainWindow(QWidget* parent = nullptr);
  [[nodiscard]] QString title() const;

 private:
  QLabel* m_statusLabel = nullptr;
};

}  // namespace LibreCam
