// LibreCam desktop entry (chunk S08 08A: GUI application skeleton).
//
// Qt modules are brought in dynamically through their own imported targets; no copy of the Qt
// shared libraries is baked in and no GPL code is linked.

#include <QApplication>

#include "main_window.hpp"

// NOLINTNEXTLINE(readability-identifier-naming): Qt expects argc/argv in main()
int main(int argc, char* argv[]) {
  QApplication app(argc, argv);

  // The window shows only short-lived derived state at startup; long operations belong to
  // the job system added in S08C (docs/plan/S08/08C_job-system.md) so the UI thread is never
  // blocked by core APIs.
  LibreCam::MainWindow window;
  window.setWindowTitle(
      QStringLiteral("LibreCam %1").arg(QString::fromUtf8(librecam::version().data())));
  window.show();

  return app.exec();
}
