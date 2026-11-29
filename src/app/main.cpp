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
#include <QIcon>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QCommandLineParser>
#include <QPalette>
#include <QSettings>
#include <QStyleFactory>
#include <QTimer>
#include <functional>

#include "spin_nudge.hpp"
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include <QImage>
#include <filesystem>

#include "crash_report.hpp"
#include "librecam/output_guard.hpp"
#include "main_window.hpp"
#include "theme/tokens.hpp"
#include "theme/tokens.hpp"

namespace {

// A calm charcoal interface that keeps the footage dominant. Every colour comes from the design
// tokens (theme/tokens.hpp): neutral surfaces in steps, one restrained blue accent for selection and
// focus, and green, amber and vermillion kept for meaning (solved, warning, error). Qt's own Fusion
// style draws it with a little stylesheet for the panel headings, steps and workspace tabs.
void apply_theme(QApplication& app) {
  using namespace LibreCam::Theme;
  const auto colour = [](const char* token) { return QColor(QLatin1String(token)); };
  app.setStyle(QStyleFactory::create(QStringLiteral("Fusion")));
  const QColor background = colour(kBackground);
  const QColor surface = colour(kSurface);
  const QColor alt = colour(kSurfaceAlt);
  const QColor border = colour(kBorder);
  const QColor text = colour(kTextPrimary);
  const QColor accent = colour(kAccent);
  QPalette p;
  p.setColor(QPalette::Window, surface);
  p.setColor(QPalette::WindowText, text);
  p.setColor(QPalette::Base, background);
  p.setColor(QPalette::AlternateBase, surface);
  p.setColor(QPalette::Text, text);
  p.setColor(QPalette::PlaceholderText, colour(kTextMuted));
  p.setColor(QPalette::Button, alt);
  p.setColor(QPalette::ButtonText, text);
  p.setColor(QPalette::BrightText, Qt::white);
  p.setColor(QPalette::ToolTipBase, alt);
  p.setColor(QPalette::ToolTipText, text);
  p.setColor(QPalette::Highlight, accent);
  p.setColor(QPalette::HighlightedText, Qt::white);
  p.setColor(QPalette::Link, accent.lighter(140));
  p.setColor(QPalette::Light, alt.lighter(150));
  p.setColor(QPalette::Midlight, alt.lighter(120));
  p.setColor(QPalette::Mid, border.darker(200));
  p.setColor(QPalette::Dark, background);
  p.setColor(QPalette::Shadow, Qt::black);
  const QColor dim = colour(kTextMuted).darker(150);
  for (const auto role : {QPalette::WindowText, QPalette::Text, QPalette::ButtonText}) {
    p.setColor(QPalette::Disabled, role, dim);
  }
  p.setColor(QPalette::Disabled, QPalette::Highlight, alt);
  p.setColor(QPalette::Disabled, QPalette::HighlightedText, dim);
  app.setPalette(p);

  const QString sheet = QStringLiteral(
                            "QLabel[role=\"section\"] { color: %1; font-size: 8pt; font-weight: 600; padding-top: 4px; }"
                            "QLabel[role=\"caption\"] { color: %2; font-size: 8pt; }"
                            "QLabel[role=\"figure\"] { font-size: 13pt; color: %3; }"
                            "QPushButton[role=\"step\"] { text-align: left; padding: 6px 8px; border: none;"
                            "  border-left: 3px solid transparent; border-radius: 4px; background: transparent; }"
                            "QPushButton[role=\"step\"]:checked { background: %4; border-left: 3px solid %5; }"
                            "QPushButton[role=\"step\"]:hover { background: %4; }"
                            "QTabBar::tab { padding: 8px 18px; color: %2; background: transparent;"
                            "  border-bottom: 2px solid transparent; }"
                            "QTabBar::tab:selected { color: %3; border-bottom: 2px solid %5; }"
                            "QTabBar::tab:hover { color: %3; }"
                            "QToolBar { border: none; spacing: 4px; }"
                            "QToolButton:checked { background: %4; border: 1px solid %5; border-radius: 3px; }"
                            "QLabel[role=\"brand\"] { font-size: 12pt; font-weight: 600; padding: 0 18px 0 8px; }"
                            "QDockWidget::title { background: %6; padding: 3px 8px; }"
                            "QPlainTextEdit, QListWidget, QTableWidget { border: 1px solid %6; }")
                            .arg(QLatin1String(kTextMuted), QLatin1String(kTextSecondary), QLatin1String(kTextPrimary),
                                 QLatin1String(kSurfaceAlt), QLatin1String(kAccent), QLatin1String(kBackground));
  app.setStyleSheet(sheet);
}

/// The user's settings live in one INI file, never in the Windows registry:
///   Windows  %APPDATA%\LibreCam\LibreCam.ini
///   Linux    $XDG_CONFIG_HOME/LibreCam/LibreCam.ini (~/.config/LibreCam/LibreCam.ini)
/// Called after the organisation and application names are set and before anything reads a setting. Settings an
/// older build kept in Qt's native place (the registry on Windows, LibreCam.conf on Linux) are moved over once, and
/// the old copy removed, only when the INI file has none yet and was written.
void use_ini_settings() {
  QSettings::setDefaultFormat(QSettings::IniFormat);
  const QString org = QCoreApplication::organizationName();
  const QString app = QCoreApplication::applicationName();
#ifdef Q_OS_WIN
  {
    // Opening the registry settings creates their key, so look for it first and touch nothing if it is not there.
    QSettings software(QStringLiteral("HKEY_CURRENT_USER\\Software"), QSettings::NativeFormat);
    if (!software.childGroups().contains(org, Qt::CaseInsensitive)) {
      return;
    }
  }
#endif
  QSettings old(QSettings::NativeFormat, QSettings::UserScope, org, app);
  const QStringList keys = old.allKeys();
  if (keys.isEmpty()) {
    return;
  }
  QSettings ini;
  if (ini.allKeys().isEmpty()) {
    for (const QString& key : keys) {
      ini.setValue(key, old.value(key));
    }
  }
  ini.sync();
  if (ini.status() != QSettings::NoError) {
    return;  // keep the old settings when the INI file could not be written
  }
#ifdef Q_OS_WIN
  QSettings(QStringLiteral("HKEY_CURRENT_USER\\Software"), QSettings::NativeFormat).remove(org);
#else
  const std::filesystem::path conf = old.fileName().toStdWString();
  if (conf.extension() == ".conf") {
    (void)librecam::remove_own_file(conf, librecam::OutputKind::kAppOwned);
  }
#endif
}

}  // namespace

// NOLINTNEXTLINE(readability-identifier-naming): Qt expects argc/argv in main()
int main(int argc, char* argv[]) {
  LibreCam::install_crash_report();
  QApplication app(argc, argv);
  apply_theme(app);
  {
    QIcon icon;  // a tracking marker; every size, so each place picks a sharp one
    for (const int size : {16, 24, 32, 48, 64, 128, 256}) {
      icon.addFile(QStringLiteral(":/icons/librecam_%1.png").arg(size), QSize(size, size));
    }
    QApplication::setWindowIcon(icon);
  }
  QCoreApplication::setOrganizationName("LibreCam");  // where the user's settings are kept
  QCoreApplication::setApplicationName("LibreCam");
  use_ini_settings();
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
  QCommandLineOption workspaceOpt("workspace", "With --screenshot, show workspace 1-4 first.", "n");
  parser.addOption(workspaceOpt);
  QCommandLineOption sceneKeyOpt("scene-key", "With --screenshot, press this key (digit) in the 3D view first.", "key[,ctrl]");
  parser.addOption(sceneKeyOpt);
  QCommandLineOption plateOpt("write-undistorted", "With --auto, write the undistorted plate to this folder.", "dir");
  parser.addOption(plateOpt);
  QCommandLineOption renderOpt("redistort-render", "With --auto, a render of the undistorted plate to put the lens back on.", "spec");
  parser.addOption(renderOpt);
  QCommandLineOption renderOutOpt("redistort-out", "Folder for the redistorted render.", "dir");
  parser.addOption(renderOutOpt);
  parser.process(app);

  // Every number box: Up/Down on the digit at the cursor, Alt+drag a digit, right-button ladder of steps.
  app.installEventFilter(new LibreCam::SpinNudge(&app));
  LibreCam::MainWindow window;
  window.setWindowTitle(
      QStringLiteral("LibreCam %1").arg(QString::fromUtf8(librecam::version().data())));
  window.show();
  if (!parser.isSet(autoOpt)) {
    // A crash trace the last run left: offered as a problem report once the window is up.
    QTimer::singleShot(0, &window, [&window] { window.offerCrashReport(); });
  }

  const QStringList args = parser.positionalArguments();
  std::optional<std::pair<int, int>> frameRange;
  if (parser.isSet(firstOpt) || parser.isSet(lastOpt)) {
    frameRange = std::make_pair(parser.isSet(firstOpt) ? parser.value(firstOpt).toInt() : std::numeric_limits<int>::min(),
                                parser.isSet(lastOpt) ? parser.value(lastOpt).toInt() : std::numeric_limits<int>::max());
  }
  if (!args.isEmpty() && args.first().endsWith(QLatin1String(".json"), Qt::CaseInsensitive)) {
    if (!window.openProject(args.first())) {
      std::cerr << "could not open project " << args.first().toStdString() << "\n";
      return parser.isSet(autoOpt) ? 1 : app.exec();
    }
  } else if (!args.isEmpty() && !window.openSequence(args.first(), frameRange)) {
    std::cerr << "could not open " << args.first().toStdString() << "\n";
    return parser.isSet(autoOpt) ? 1 : app.exec();
  }
  if (parser.isSet(lensOpt) && !window.loadLensProfile(parser.value(lensOpt))) {
    std::cerr << "could not read lens profile " << parser.value(lensOpt).toStdString() << "\n";
    return parser.isSet(autoOpt) ? 1 : app.exec();
  }
  if (parser.isSet(shotOpt) && !parser.isSet(autoOpt)) {
    // A look without changing anything: what is open, on a workspace, saved as a picture after a few seconds (the
    // frames load meanwhile), then exit. Nothing is tracked, solved or saved.
    QTimer::singleShot(4000, &window, [&app, &window, &parser, shotOpt, workspaceOpt] {
      if (parser.isSet(workspaceOpt)) {
        window.showWorkspace(parser.value(workspaceOpt).toInt());
      }
      QTimer::singleShot(3000, &window, [&app, &window, &parser, shotOpt] {
        QApplication::processEvents();
        const QImage shot = window.grab().toImage().convertToFormat(QImage::Format_RGBA8888);
        std::vector<float> pixels(static_cast<std::size_t>(shot.width()) * static_cast<std::size_t>(shot.height()) * 4U);
        for (int y = 0; y < shot.height(); ++y) {
          const uchar* line = shot.constScanLine(y);
          for (int i = 0; i < shot.width() * 4; ++i) {
            pixels[(static_cast<std::size_t>(y) * static_cast<std::size_t>(shot.width()) * 4U) + static_cast<std::size_t>(i)] =
                static_cast<float>(line[i]) / 255.0F;
          }
        }
        const auto written = librecam::write_tagged_pixels(std::filesystem::path(parser.value(shotOpt).toStdWString()),
                                                           shot.width(), shot.height(), pixels);
        std::cout << "status: " << window.statusText().toStdString() << "\n";
        if (!written.ok()) {
          std::cerr << "librecam: " << written.error().message << "\n";
        }
        app.exit(0);
      });
    });
    return app.exec();
  }
  if (parser.isSet(autoOpt)) {
    // After the first step: the instant edits, then any further background steps one by one, then
    // the screenshot and the exit.
    auto later = std::make_shared<std::vector<std::function<void()>>>();
    auto first = std::make_shared<bool>(true);
    QObject::connect(
        &window, &LibreCam::MainWindow::stepFinished, &app,
        [&app, &window, &parser, shotOpt, exportOpt, exporterOpt, undistortedOpt, selectOpt, nudgeOpt, dragOpt, numpadOpt, workspaceOpt, sceneKeyOpt, plateOpt,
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
            if (parser.isSet(workspaceOpt)) {
              window.showWorkspace(parser.value(workspaceOpt).toInt());
            }
            if (parser.isSet(sceneKeyOpt)) {
              const QStringList parts = parser.value(sceneKeyOpt).split(QLatin1Char(','));
              const int key = Qt::Key_0 + parts.value(0).toInt();
              const auto mods = parts.value(1) == QLatin1String("ctrl") ? Qt::ControlModifier : Qt::NoModifier;
              QKeyEvent press(QEvent::KeyPress, key, mods);
              QApplication::sendEvent(window.sceneView(), &press);
            }
            QApplication::processEvents();
            // The screenshot is an output image like any other: through the output guard, tagged as ours, never over an
            // input or a file LibreCam did not make.
            const QImage shot = window.grab().toImage().convertToFormat(QImage::Format_RGBA8888);
            std::vector<float> pixels(static_cast<std::size_t>(shot.width()) * static_cast<std::size_t>(shot.height()) * 4U);
            for (int y = 0; y < shot.height(); ++y) {
              const uchar* line = shot.constScanLine(y);
              for (int i = 0; i < shot.width() * 4; ++i) {
                pixels[(static_cast<std::size_t>(y) * static_cast<std::size_t>(shot.width()) * 4U) + static_cast<std::size_t>(i)] =
                    static_cast<float>(line[i]) / 255.0F;
              }
            }
            const auto shot_written = librecam::write_tagged_pixels(
                std::filesystem::path(parser.value(shotOpt).toStdWString()), shot.width(), shot.height(), pixels);
            if (!shot_written.ok()) {
              std::cerr << "librecam: " << shot_written.error().message << "\n";
            }
          }
          app.exit(0);
        });
    QTimer::singleShot(0, &window, [&window] { window.trackAndSolve(); });
  }
  return app.exec();
}
