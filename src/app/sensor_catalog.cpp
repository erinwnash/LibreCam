#include "sensor_catalog.hpp"

#include <QCoreApplication>
#include <QDir>
#include <QStandardPaths>
#include <algorithm>
#include <filesystem>

#include "librecam/database.hpp"

namespace LibreCam {

namespace {

// Nominal sizes of common film gates and sensor formats (width x height, mm). Makers' actual
// active areas differ a little; the database records are the exact ones.
QList<SensorPreset> standard_formats() {
  const QString group = QObject::tr("Generic formats");
  const QString sensors = QObject::tr("Nominal sensor sizes");
  const QString film = QObject::tr("Nominal film gates");
  const QString digital = QStringLiteral("digital");
  const QString gate = QStringLiteral("film");
  return {
      {group, QObject::tr("Full frame"), 36.0, 24.0, digital, sensors},
      {group, QObject::tr("APS-C"), 23.6, 15.6, digital, sensors},
      {group, QObject::tr("APS-C Canon"), 22.3, 14.9, digital, sensors},
      {group, QObject::tr("Micro Four Thirds"), 17.3, 13.0, digital, sensors},
      {group, QObject::tr("Medium format 44 x 33"), 43.8, 32.9, digital, sensors},
      {group, QObject::tr("Super 35"), 24.89, 18.66, gate, film},
      {group, QObject::tr("Academy 35 mm"), 21.95, 16.0, gate, film},
      {group, QObject::tr("65 mm 5-perf"), 52.48, 23.01, gate, film},
      {group, QObject::tr("Super 16"), 12.52, 7.41, gate, film},
      {group, QObject::tr("16 mm"), 10.26, 7.49, gate, film},
  };
}

// Film gates: the capture area of each film format as Kodak publishes it ("Film Formats for Every Look and Budget",
// https://www.kodak.com/content/products-brochures/Film/Film-Format-Choices-Infographic.pdf). For scanned film the
// filmback is the gate; a scan that crops it (an Academy or anamorphic extraction) uses the cropped size.
QList<SensorPreset> film_formats() {
  const QString kodak = QObject::tr("Kodak (capture areas)");
  const QString film = QStringLiteral("film");
  const QString f35 = QObject::tr("35 mm");
  const QString f65 = QObject::tr("65 mm");
  const QString f16 = QObject::tr("16 mm");
  const QString f8 = QObject::tr("8 mm");
  return {
      {kodak, QObject::tr("4-perf"), 24.90, 18.70, film, f35},
      {kodak, QObject::tr("3-perf"), 24.90, 13.90, film, f35},
      {kodak, QObject::tr("2-perf"), 24.90, 9.35, film, f35},
      {kodak, QObject::tr("8-perf VistaVision"), 37.72, 24.92, film, f35},
      {kodak, QObject::tr("5-perf"), 52.15, 23.07, film, f65},
      {kodak, QObject::tr("15-perf IMAX"), 70.41, 56.62, film, f65},
      {kodak, QObject::tr("Super 16"), 12.42, 7.44, film, f16},
      {kodak, QObject::tr("Super 8"), 5.79, 4.01, film, f8},
      {kodak, QObject::tr("Super 8 extended gate"), 6.30, 4.20, film, f8},
  };
}

// data/sensors next to the program, or in a parent of it (a build tree runs from deep inside it).
std::filesystem::path find_sensor_dir() {
  const char* forced = std::getenv("LIBRECAM_DATA");
  if (forced != nullptr) {
    const std::filesystem::path p = std::filesystem::path(forced) / "sensors";
    if (std::filesystem::is_directory(p)) {
      return p;
    }
  }
  std::filesystem::path dir = QCoreApplication::applicationDirPath().toStdWString();
  for (int up = 0; up < 8 && !dir.empty(); ++up, dir = dir.parent_path()) {
    for (const char* rel : {"data/sensors", "share/librecam/sensors"}) {
      const std::filesystem::path p = dir / rel;
      if (std::filesystem::is_directory(p)) {
        return p;
      }
    }
    if (dir == dir.parent_path()) {
      break;
    }
  }
  return {};
}

}  // namespace

std::vector<std::filesystem::path> databaseDirs() {
  std::vector<std::filesystem::path> dirs;
  const std::filesystem::path sensors = find_sensor_dir();
  if (!sensors.empty()) {
    dirs.push_back(sensors);
    if (const auto lenses = sensors.parent_path() / "lenses"; std::filesystem::is_directory(lenses)) {
      dirs.push_back(lenses);
    }
  }
  const QString own = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + QStringLiteral("/database");
  QDir().mkpath(own);
  dirs.emplace_back(own.toStdWString());
  return dirs;
}

QList<SensorPreset> loadSensorPresets() {
  QList<SensorPreset> presets;
  const std::filesystem::path sensors = find_sensor_dir();
  if (!sensors.empty()) {
    const QString cache_dir = QStandardPaths::writableLocation(QStandardPaths::CacheLocation);
    QDir().mkpath(cache_dir);
    auto db = librecam::Database::open(std::filesystem::path(cache_dir.toStdWString()) / "sensors.sqlite");
    if (db.ok() && db.value().sync({sensors}).ok()) {
      const auto records = db.value().query({});
      if (records.ok()) {
        for (const librecam::DbRecord& r : records.value()) {
          if (r.kind == "lens") {
            continue;
          }
          const auto modes = r.data.find("modes");
          if (modes == r.data.end() || !modes->is_array()) {
            continue;
          }
          for (const auto& mode : *modes) {
            if (!mode.contains("filmback_mm")) {
              continue;
            }
            const auto& fb = mode["filmback_mm"];
            presets.push_back({QString::fromStdString(r.maker), QString::fromStdString(mode.value("name", std::string("mode"))),
                               fb.value("width", 0.0), fb.value("height", 0.0),
                               r.kind == "phone" ? QStringLiteral("phone") : QStringLiteral("digital"),
                               QString::fromStdString(r.model)});
          }
        }
      }
    }
  }
  std::stable_sort(presets.begin(), presets.end(), [](const SensorPreset& a, const SensorPreset& b) {
    return a.maker.compare(b.maker, Qt::CaseInsensitive) < 0;
  });
  presets += standard_formats();
  presets += film_formats();
  return presets;
}

}  // namespace LibreCam
