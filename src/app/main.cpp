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
  if (parser.isSet(autoOpt)) {
    QObject::connect(&window, &LibreCam::MainWindow::stepFinished, &app,
                     [&app, &window, &parser, shotOpt](bool ok, const QString& message) {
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
