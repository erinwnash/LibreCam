#pragma once

#include <QList>
#include <QString>
#include <filesystem>
#include <vector>

namespace LibreCam {

/// A sensor or film gate size to choose from: the group it is listed under (the maker), a name, and
/// the width and height of the active area in millimetres.
struct SensorPreset {
  QString maker;
  QString name;
  double width_mm = 0.0;
  double height_mm = 0.0;
};

/// The presets: every camera mode in the sensor database (data/sensors, grouped by maker), then a
/// "Standard formats" group of nominal sizes that need no database. Never fails: with no database
/// the standard formats still come back.
[[nodiscard]] QList<SensorPreset> loadSensorPresets();
/// Folders the lens and sensor database is read from: the shipped sensors (and lenses, when present)
/// and the user's own folder (created if needed), whose records sit beside the shipped ones.
[[nodiscard]] std::vector<std::filesystem::path> databaseDirs();

}  // namespace LibreCam
