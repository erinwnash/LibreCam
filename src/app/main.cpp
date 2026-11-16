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
//   --select ID                           with --auto, select a track (0: the longest) after the solve
//   --nudge DX,DY                         with --select, move it on the last frame as the numpad would
//   --drag DX,DY[,fine]                   with --select, Alt-drag (fine: Ctrl+Alt) the selected marker by
//                                         that many screen pixels with real mouse events
//   --numpad KEY[,ctrl]                   with --select, press a numpad key (1-9) on the plate view
//   --write-undistorted DIR               with --auto, write the plate with the lens removed to DIR
//   --redistort-render SPEC --redistort-out DIR
//                                         with --auto, put the lens back on a render of the plate

#include <QApplication>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QCommandLineParser>
#include <QPalette>
#include <QStyleFactory>
#include <QTimer>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "crash_report.hpp"
#include "main_window.hpp"

namespace {

// A dark, even interface that does not fight the picture: panels and windows are 18% grey (sRGB
// 118, middle grey), lists and fields a step darker, buttons a step lighter, text near white, and
// the accent the orange the plate view already uses. Qt's own Fusion style draws it, so nothing is
// added to what ships.
void apply_theme(QApplication& app) {
  app.setStyle(QStyleFactory::create(QStringLiteral("Fusion")));
  QPalette p;
  const QColor window(118, 118, 118);
  const QColor text(240, 240, 240);
  const QColor accent(255, 150, 40);
  p.setColor(QPalette::Window, window);
  p.setColor(QPalette::WindowText, text);
  p.setColor(QPalette::Base, QColor(96, 96, 96));
  p.setColor(QPalette::AlternateBase, QColor(104, 104, 104));
  p.setColor(QPalette::Text, text);
  p.setColor(QPalette::PlaceholderText, QColor(190, 190, 190));
  p.setColor(QPalette::Button, QColor(132, 132, 132));
  p.setColor(QPalette::ButtonText, text);
  p.setColor(QPalette::BrightText, Qt::white);
  p.setColor(QPalette::ToolTipBase, QColor(60, 60, 60));
  p.setColor(QPalette::ToolTipText, text);
  p.setColor(QPalette::Highlight, accent);
  p.setColor(QPalette::HighlightedText, Qt::black);
  p.setColor(QPalette::Link, QColor(140, 195, 255));
  p.setColor(QPalette::Light, QColor(160, 160, 160));
  p.setColor(QPalette::Midlight, QColor(142, 142, 142));
  p.setColor(QPalette::Mid, QColor(98, 98, 98));
  p.setColor(QPalette::Dark, QColor(80, 80, 80));
  p.setColor(QPalette::Shadow, Qt::black);
  const QColor dim(78, 78, 78);
  for (const auto role : {QPalette::WindowText, QPalette::Text, QPalette::ButtonText}) {
    p.setColor(QPalette::Disabled, role, dim);
  }
  p.setColor(QPalette::Disabled, QPalette::Highlight, QColor(100, 100, 100));
  p.setColor(QPalette::Disabled, QPalette::HighlightedText, QColor(150, 150, 150));
  app.setPalette(p);
}

}  // namespace

// NOLINTNEXTLINE(readability-identifier-naming): Qt expects argc/argv in main()
int main(int argc, char* argv[]) {
  LibreCam::install_crash_report();
  QApplication app(argc, argv);
  apply_theme(app);
  QCoreApplication::setOrganizationName("LibreCam");  // where the user's settings are kept
  QCoreApplication::setApplicationName("LibreCam");
  QCommandLineParser parser;
  parser.addPositionalArgument("sequence", "Image sequence to open.");
  QCommandLineOption autoOpt("auto", "Track and solve, print the outcome and exit.");
  parser.addOption(autoOpt);
  QCommandLineOption firstOpt("first", "Open only frames from this frame number on (leave a slate out).", "frame");
  parser.addOption(firstOpt);
  QCommandLineOption lastOpt("last", "Open only frames up to this frame number.", "frame");
  parser.addOption(lastOpt);
  QCommandLineOption shotOpt("screenshot", "Save the window to this PNG after --auto.", "file");
  parser.addOption(shotOpt);
  QCommandLineOption lensOpt("lens-profile", "A measured lens profile to start the solve from.", "file");
  parser.addOption(lensOpt);
  QCommandLineOption exportOpt("export", "With --auto, export the solved camera to this folder.", "dir");
  parser.addOption(exportOpt);
  QCommandLineOption exporterOpt("exporter", "With --export, the exporter id (default json; see File > Export).", "id", "json");
  parser.addOption(exporterOpt);
  QCommandLineOption undistortedOpt("undistorted", "Show the plate with the solved lens removed.");
  parser.addOption(undistortedOpt);
  QCommandLineOption selectOpt("select", "With --auto, select this track after the solve (0: the longest).", "id");
  parser.addOption(selectOpt);
  QCommandLineOption nudgeOpt("nudge", "With --select, nudge the selected track on the last frame by DX,DY pixels.", "dx,dy");
  parser.addOption(nudgeOpt);
  QCommandLineOption dragOpt("drag", "With --select, Alt-drag the marker by DX,DY screen pixels (add ,fine for Ctrl+Alt).", "dx,dy[,fine]");
  parser.addOption(dragOpt);
  QCommandLineOption numpadOpt("numpad", "With --select, press this numpad key (add ,ctrl for a tenth of a pixel).", "key[,ctrl]");
  parser.addOption(numpadOpt);
  QCommandLineOption plateOpt("write-undistorted", "With --auto, write the undistorted plate to this folder.", "dir");
  parser.addOption(plateOpt);
  QCommandLineOption renderOpt("redistort-render", "With --auto, a render of the undistorted plate to put the lens back on.", "spec");
  parser.addOption(renderOpt);
  QCommandLineOption renderOutOpt("redistort-out", "Folder for the redistorted render.", "dir");
  parser.addOption(renderOutOpt);
  parser.process(app);

  LibreCam::MainWindow window;
  window.setWindowTitle(
      QStringLiteral("LibreCam %1").arg(QString::fromUtf8(librecam::version().data())));
  window.show();

  const QStringList args = parser.positionalArguments();
  std::optional<std::pair<int, int>> frameRange;
  if (parser.isSet(firstOpt) || parser.isSet(lastOpt)) {
    frameRange = std::make_pair(parser.isSet(firstOpt) ? parser.value(firstOpt).toInt() : std::numeric_limits<int>::min(),
                                parser.isSet(lastOpt) ? parser.value(lastOpt).toInt() : std::numeric_limits<int>::max());
  }
  if (!args.isEmpty() && !window.openSequence(args.first(), frameRange)) {
    std::cerr << "could not open " << args.first().toStdString() << "\n";
    return parser.isSet(autoOpt) ? 1 : app.exec();
  }
  if (parser.isSet(lensOpt) && !window.loadLensProfile(parser.value(lensOpt))) {
    std::cerr << "could not read lens profile " << parser.value(lensOpt).toStdString() << "\n";
    return parser.isSet(autoOpt) ? 1 : app.exec();
  }
  if (parser.isSet(autoOpt)) {
    // After the first step: the instant edits, then any further background steps one by one, then
    // the screenshot and the exit.
    auto later = std::make_shared<std::vector<std::function<void()>>>();
    auto first = std::make_shared<bool>(true);
    QObject::connect(
        &window, &LibreCam::MainWindow::stepFinished, &app,
        [&app, &window, &parser, shotOpt, exportOpt, exporterOpt, undistortedOpt, selectOpt, nudgeOpt, dragOpt, numpadOpt, plateOpt,
         renderOpt, renderOutOpt, later, first](bool ok, const QString& message) {
          std::cout << (ok ? "ok: " : "failed: ") << message.toStdString() << "\n";
          if (!ok) {
            app.exit(1);
            return;
          }
          if (*first) {
            *first = false;
            if (parser.isSet(exportOpt) && !window.exportTo(parser.value(exporterOpt), parser.value(exportOpt))) {
              std::cout << "failed: export\n";
              app.exit(1);
              return;
            }
            if (parser.isSet(undistortedOpt)) {
              window.setUndistorted(true);
            }
            if (parser.isSet(selectOpt)) {
              window.showLastFrame();
              if (!window.selectTrack(parser.value(selectOpt).toInt())) {
                std::cout << "failed: no such track\n";
                app.exit(1);
                return;
              }
              if (parser.isSet(nudgeOpt)) {
                const QStringList parts = parser.value(nudgeOpt).split(QLatin1Char(','));
                if (parts.size() != 2 || !window.nudgeSelected(parts[0].toDouble(), parts[1].toDouble())) {
                  std::cout << "failed: nudge\n";
                  app.exit(1);
                  return;
                }
                std::cout << "ok: " << window.statusText().toStdString() << "\n";
              }
            }
            if (parser.isSet(dragOpt)) {
              // The real events: press with Alt, move, release, on the plate view.
              const QStringList parts = parser.value(dragOpt).split(QLatin1Char(','));
              const auto at = window.plateView()->widgetPositionOf(window.selectedTrackId());
              if (parts.size() < 2 || !at.has_value()) {
                std::cout << "failed: drag\n";
                app.exit(1);
                return;
              }
              Qt::KeyboardModifiers mods = Qt::AltModifier;
              if (parts.size() > 2 && parts[2] == QLatin1String("fine")) {
                mods |= Qt::ControlModifier;
              }
              const QPointF to = *at + QPointF(parts[0].toDouble(), parts[1].toDouble());
              QWidget* view = window.plateView();
              const auto send = [&](QEvent::Type type, const QPointF& p, Qt::MouseButtons buttons) {
                QMouseEvent e(type, p, view->mapToGlobal(p), Qt::LeftButton, buttons, mods);
                QApplication::sendEvent(view, &e);
              };
              send(QEvent::MouseButtonPress, *at, Qt::LeftButton);
              send(QEvent::MouseMove, (*at + to) / 2.0, Qt::LeftButton);
              send(QEvent::MouseMove, to, Qt::LeftButton);
              send(QEvent::MouseButtonRelease, to, Qt::NoButton);
              std::cout << "ok: " << window.statusText().toStdString() << "\n";
            }
            if (parser.isSet(numpadOpt)) {
              const QStringList parts = parser.value(numpadOpt).split(QLatin1Char(','));
              Qt::KeyboardModifiers mods = Qt::KeypadModifier;
              if (parts.size() > 1 && parts[1] == QLatin1String("ctrl")) {
                mods |= Qt::ControlModifier;
              }
              QKeyEvent e(QEvent::KeyPress, Qt::Key_0 + parts[0].toInt(), mods);
              QApplication::sendEvent(window.plateView(), &e);
              std::cout << "ok: " << window.statusText().toStdString() << "\n";
            }
            if (parser.isSet(plateOpt)) {
              later->push_back([&window, &parser, plateOpt] { window.writeUndistortedPlate(parser.value(plateOpt)); });
            }
            if (parser.isSet(renderOpt) && parser.isSet(renderOutOpt)) {
              later->push_back([&window, &parser, renderOpt, renderOutOpt] {
                window.redistortRender(parser.value(renderOpt), parser.value(renderOutOpt));
              });
            }
          }
          if (!later->empty()) {
            const auto next = later->front();
            later->erase(later->begin());
            next();
            return;
          }
          if (parser.isSet(shotOpt)) {
            if (!parser.isSet(selectOpt)) {
              window.showLastFrame();
            }
            window.grab().save(parser.value(shotOpt));
          }
          app.exit(0);
        });
    QTimer::singleShot(0, &window, [&window] { window.trackAndSolve(); });
  }
  return app.exec();
}
