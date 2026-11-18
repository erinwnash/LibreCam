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
  const QString group = QObject::tr("Standard formats");
  return {
      {group, QObject::tr("Full frame (36 x 24)"), 36.0, 24.0},
      {group, QObject::tr("Super 35 (24.89 x 18.66)"), 24.89, 18.66},
      {group, QObject::tr("Academy 35 mm (21.95 x 16.00)"), 21.95, 16.0},
      {group, QObject::tr("APS-C (23.6 x 15.6)"), 23.6, 15.6},
      {group, QObject::tr("APS-C Canon (22.3 x 14.9)"), 22.3, 14.9},
      {group, QObject::tr("Micro Four Thirds (17.3 x 13.0)"), 17.3, 13.0},
      {group, QObject::tr("Medium format 44 x 33 (43.8 x 32.9)"), 43.8, 32.9},
      {group, QObject::tr("65 mm 5-perf (52.48 x 23.01)"), 52.48, 23.01},
      {group, QObject::tr("Super 16 (12.52 x 7.41)"), 12.52, 7.41},
      {group, QObject::tr("16 mm (10.26 x 7.49)"), 10.26, 7.49},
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
            presets.push_back({QString::fromStdString(r.maker),
                               QString::fromStdString(r.model + ", " + mode.value("name", std::string("mode"))),
                               fb.value("width", 0.0), fb.value("height", 0.0)});
          }
        }
      }
    }
  }
  std::stable_sort(presets.begin(), presets.end(), [](const SensorPreset& a, const SensorPreset& b) {
    return a.maker.compare(b.maker, Qt::CaseInsensitive) < 0;
  });
  presets += standard_formats();
  return presets;
}

}  // namespace LibreCam
