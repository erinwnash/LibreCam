// LibreCam desktop entry.
//
// Qt modules are brought in dynamically through their own imported targets; no copy of the Qt
// shared libraries is baked in and no GPL code is linked.
//
//   librecam_gui                          start with an empty window
//   librecam_gui <sequence>               open a sequence
//   librecam_gui <sequence> --auto        open, track and solve, print the outcome, exit
//                                         (exit 0 on success, 1 otherwise; works offscreen)
//   --screenshot FILE                     with --auto, save the window to FILE (last frame)
//   --lens-profile FILE                   a measured lens to start from (see the solve's lens stage)
//   --undistorted                         with --auto, the screenshot shows the lens removed
//   --export DIR                          with --auto, export the solved camera as JSON to DIR

#include <QApplication>
#include <QCommandLineParser>
#include <QTimer>
#include <iostream>

#include "main_window.hpp"

// NOLINTNEXTLINE(readability-identifier-naming): Qt expects argc/argv in main()
int main(int argc, char* argv[]) {
  QApplication app(argc, argv);
  QCommandLineParser parser;
  parser.addPositionalArgument("sequence", "Image sequence to open.");
  QCommandLineOption autoOpt("auto", "Track and solve, print the outcome and exit.");
  parser.addOption(autoOpt);
  QCommandLineOption shotOpt("screenshot", "Save the window to this PNG after --auto.", "file");
  parser.addOption(shotOpt);
  QCommandLineOption lensOpt("lens-profile", "A measured lens profile to start the solve from.", "file");
  parser.addOption(lensOpt);
  QCommandLineOption exportOpt("export", "With --auto, export the solved camera to this folder.", "dir");
  parser.addOption(exportOpt);
  QCommandLineOption undistortedOpt("undistorted", "Show the plate with the solved lens removed.");
  parser.addOption(undistortedOpt);
  parser.process(app);

  LibreCam::MainWindow window;
  window.setWindowTitle(
      QStringLiteral("LibreCam %1").arg(QString::fromUtf8(librecam::version().data())));
  window.show();

  const QStringList args = parser.positionalArguments();
  if (!args.isEmpty() && !window.openSequence(args.first())) {
    std::cerr << "could not open " << args.first().toStdString() << "\n";
    return parser.isSet(autoOpt) ? 1 : app.exec();
  }
  if (parser.isSet(lensOpt) && !window.loadLensProfile(parser.value(lensOpt))) {
    std::cerr << "could not read lens profile " << parser.value(lensOpt).toStdString() << "\n";
    return parser.isSet(autoOpt) ? 1 : app.exec();
  }
  if (parser.isSet(autoOpt)) {
    QObject::connect(&window, &LibreCam::MainWindow::stepFinished, &app,
                     [&app, &window, &parser, shotOpt, exportOpt, undistortedOpt](bool ok, const QString& message) {
                       if (ok && parser.isSet(exportOpt) &&
                           !window.exportTo(QStringLiteral("json"), parser.value(exportOpt))) {
                         std::cout << "failed: export\n";
                         app.exit(1);
                         return;
                       }
                       if (ok && parser.isSet(undistortedOpt)) {
                         window.setUndistorted(true);
                       }
                       if (ok && parser.isSet(shotOpt)) {
                         window.showLastFrame();
                         window.grab().save(parser.value(shotOpt));
                       }
                       std::cout << (ok ? "ok: " : "failed: ") << message.toStdString() << "\n";
                       app.exit(ok ? 0 : 1);
                     });
    QTimer::singleShot(0, &window, [&window] { window.trackAndSolve(); });
  }
  return app.exec();
}
