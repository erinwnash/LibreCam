#include <array>

#include "camera_io.hpp"
#include "dcc_emit.hpp"

namespace librecam {

namespace {

constexpr double kMmPerInch = 25.4;

}  // namespace

std::string emit_maya(const DccCamera& cam, const std::string& header,
                      const std::string& lens_note) {
  using camera_io::num;
  std::string t;
  t += "// Camera and tracked points from LibreCam, for Maya. Run it in the Script Editor (MEL).\n";
  t += "// Positions are in scene units; the world is Y up. Rotations are degrees, rotate order "
       "xyz.\n";
  t += "//\n" + header + "//\n";
  t += "// " + lens_note + "\n\n";
  t += "{\n";
  t += "string $cam[] = `camera -name \"LibreCam\" -focalLength " + num(cam.focal_mm) +
       " -horizontalFilmAperture " + num(cam.sensor_width_mm / kMmPerInch) +
       " -verticalFilmAperture " + num(cam.sensor_height_mm / kMmPerInch) + "`;\n";
  t += "string $shape[] = `listRelatives -shapes $cam[0]`;\n";
  t += "setAttr ($shape[0] + \".filmFit\") 1;\n";
  t += "setAttr ($cam[0] + \".rotateOrder\") 0;\n";
  t += "setAttr \"defaultResolution.width\" " + std::to_string(cam.width) + ";\n";
  t += "setAttr \"defaultResolution.height\" " + std::to_string(cam.height) + ";\n";
  t += "setAttr \"defaultResolution.deviceAspectRatio\" " +
       num(static_cast<double>(cam.width) / cam.height) + ";\n";
  constexpr std::array<const char*, 6> kNames = {"translateX", "translateY", "translateZ",
                                                 "rotateX",    "rotateY",    "rotateZ"};
  for (const DccFrame& f : cam.frames) {
    for (int i = 0; i < 6; ++i) {
      const double v = i < 3 ? f.position[i] : dcc_rotation_xyz(f, cam.app)[i - 3];
      t += "setKeyframe -time " + std::to_string(f.frame) + " -attribute \"" +
           kNames[static_cast<std::size_t>(i)] + "\" -value " + num(v) +
           (cam.linear_keys ? " -inTangentType linear -outTangentType linear" : "") + " $cam[0];\n";
    }
  }
  if (dcc_focal_animated(cam)) {  // a zoom: the focal length is keyed on the shape
    for (const DccFrame& f : cam.frames) {
      t += "setKeyframe -time " + std::to_string(f.frame) + " -attribute \"focalLength\" -value " + num(f.focal_mm) +
           (cam.linear_keys ? " -inTangentType linear -outTangentType linear" : "") + " $shape[0];\n";
    }
  }
  t += "playbackOptions -minTime " + std::to_string(cam.frames.front().frame) + " -maxTime " +
       std::to_string(cam.frames.back().frame) + ";\n";
  for (const auto& [id, p] : cam.points) {
    t += "spaceLocator -name \"track_" + std::to_string(id) + "\" -position " + num(p[0]) + " " +
         num(p[1]) + " " + num(p[2]) + ";\n";
  }
  // Moving objects: a keyed group per object, its points as locators under it (relative, so they ride along).
  for (const DccMovingObject& obj : cam.objects) {
    t += "{\n";  // a block per object, so its variables are its own
    t += "string $obj = `group -empty -name \"object_" + obj.name + "\"`;\n";
    t += "string $loc[];\n";
    t += "setAttr ($obj + \".rotateOrder\") 0;\n";
    for (const DccFrame& f : obj.frames) {
      for (int i = 0; i < 6; ++i) {
        const double v = i < 3 ? f.position[i] : dcc_rotation_xyz(f, cam.app)[i - 3];
        t += "setKeyframe -time " + std::to_string(f.frame) + " -attribute \"" + kNames[static_cast<std::size_t>(i)] +
             "\" -value " + num(v) + (cam.linear_keys ? " -inTangentType linear -outTangentType linear" : "") +
             " $obj;\n";
      }
    }
    for (const auto& [id, p] : obj.points) {
      t += "$loc = `spaceLocator -name \"" + obj.name + "_track_" + std::to_string(id) + "\" -position " +
           num(p[0]) + " " + num(p[1]) + " " + num(p[2]) + "`;\n";
      t += "parent -relative $loc[0] $obj;\n";
    }
    t += "}\n";
  }
  t += "}\n";
  return t;
}

}  // namespace librecam
