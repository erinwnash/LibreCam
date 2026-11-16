#pragma once

#include <QList>
#include <QString>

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

}  // namespace LibreCam
