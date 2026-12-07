#include "camera_io.hpp"
#include "dcc_emit.hpp"

namespace librecam {

std::string emit_blender(const DccCamera& cam, const std::string& header,
                         const std::string& lens_note) {
  using camera_io::num;
  std::string t;
  t += "# Camera and tracked points from LibreCam, for Blender. Run it from the Scripting tab,\n";
  t += "# or with: blender --background --python this_file.py\n";
  t += "# Positions are in scene units; the world is Z up. Rotations are XYZ Euler degrees.\n";
  t += "#\n" + header + "#\n";
  t += "# " + lens_note + "\n\n";
  t += "import math\n\nimport bpy\n\n";
  t += "WIDTH = " + std::to_string(cam.width) + "\nHEIGHT = " + std::to_string(cam.height) + "\n";
  t += "# (frame, location, rotation in degrees)\nFRAMES = [\n";
  for (const DccFrame& f : cam.frames) {
    t += "    (" + std::to_string(f.frame) + ", (" + num(f.position[0]) + ", " +
         num(f.position[1]) + ", " + num(f.position[2]) + "), (" + num(dcc_rotation_xyz(f, cam.app)[0]) + ", " +
         num(dcc_rotation_xyz(f, cam.app)[1]) + ", " + num(dcc_rotation_xyz(f, cam.app)[2]) + ")),\n";
  }
  t += "]\n";
  if (dcc_focal_animated(cam)) {
    t += "# frame -> focal length in mm (a zoom)\nFOCAL = {";
    for (std::size_t i = 0; i < cam.frames.size(); ++i) {
      t += (i == 0 ? "" : ", ") + std::to_string(cam.frames[i].frame) + ": " + num(cam.frames[i].focal_mm);
    }
    t += "}\n";
  }
  t += "# (track id, location)\nPOINTS = [\n";
  for (const auto& [id, p] : cam.points) {
    t += "    (" + std::to_string(id) + ", (" + num(p[0]) + ", " + num(p[1]) + ", " + num(p[2]) +
         ")),\n";
  }
  t += "]\n\n";

  // Lens shift is in fractions of the sensor width and moves the frame, so the optical axis meets
  // the image on the other side: shift_x = (width/2 - cx) / width, shift_y = (cy - height/2) /
  // width.
  const double shift_x = -cam.principal_offset_x_px / cam.width;
  const double shift_y = cam.principal_offset_y_px / cam.width;
  t += "cam_data = bpy.data.cameras.new(\"LibreCam\")\n";
  t += "cam_data.sensor_fit = 'HORIZONTAL'\n";
  t += "cam_data.sensor_width = " + num(cam.sensor_width_mm) + "\n";
  t += "cam_data.lens = " + num(cam.focal_mm) + "\n";
  t += "cam_data.shift_x = " + num(shift_x) + "\n";
  t += "cam_data.shift_y = " + num(shift_y) + "\n";
  t += "cam = bpy.data.objects.new(\"LibreCam\", cam_data)\n";
  t += "bpy.context.collection.objects.link(cam)\n";
  t += "cam.rotation_mode = 'XYZ'\n";
  t += "cam[\"librecam_lens\"] = " + std::string("\"") + "see header comment" + "\"\n\n";
  if (cam.linear_keys) {
    // New keys take the interpolation set in the preferences; linear follows the solved path exactly between frames.
    t += "_prefs = bpy.context.preferences.edit\n";
    t += "_interpolation = _prefs.keyframe_new_interpolation_type\n";
    t += "_prefs.keyframe_new_interpolation_type = 'LINEAR'\n";
  }
  t += "for frame, location, rotation in FRAMES:\n";
  t += "    cam.location = location\n";
  t += "    cam.rotation_euler = tuple(math.radians(a) for a in rotation)\n";
  t += "    cam.keyframe_insert(\"location\", frame=frame)\n";
  t += "    cam.keyframe_insert(\"rotation_euler\", frame=frame)\n";
  if (dcc_focal_animated(cam)) {  // a zoom: the lens is keyed too
    t += "    cam_data.lens = FOCAL[frame]\n";
    t += "    cam_data.keyframe_insert(\"lens\", frame=frame)\n";
  }
  if (cam.linear_keys) {
    t += "_prefs.keyframe_new_interpolation_type = _interpolation\n";
  }
  t += "\n";
  t += "scene = bpy.context.scene\n";
  t += "scene.camera = cam\n";
  t += "scene.render.resolution_x = WIDTH\nscene.render.resolution_y = HEIGHT\n";
  t += "scene.render.pixel_aspect_x = 1.0\nscene.render.pixel_aspect_y = 1.0\n";
  t += "scene.frame_start = FRAMES[0][0]\nscene.frame_end = FRAMES[-1][0]\n\n";
  t += "for track_id, location in POINTS:\n";
  t += "    empty = bpy.data.objects.new(\"track_%d\" % track_id, None)\n";
  t += "    empty.empty_display_type = 'PLAIN_AXES'\n";
  t += "    empty.empty_display_size = 0.05\n";
  t += "    empty.location = location\n";
  t += "    bpy.context.collection.objects.link(empty)\n";
  // Moving objects: a keyed empty per object, its points as empties parented to it (in its own frame).
  if (!cam.objects.empty()) {
    t += "\n# Moving objects: (name, [(frame, location, rotation in degrees)], [(track id, location in the object)])\n";
    t += "OBJECTS = [\n";
    for (const DccMovingObject& obj : cam.objects) {
      t += "    (\"" + obj.name + "\", [\n";
      for (const DccFrame& f : obj.frames) {
        const Eigen::Vector3d r = dcc_rotation_xyz(f, cam.app);
        t += "        (" + std::to_string(f.frame) + ", (" + num(f.position[0]) + ", " + num(f.position[1]) + ", " +
             num(f.position[2]) + "), (" + num(r[0]) + ", " + num(r[1]) + ", " + num(r[2]) + ")),\n";
      }
      t += "    ], [\n";
      for (const auto& [id, p] : obj.points) {
        t += "        (" + std::to_string(id) + ", (" + num(p[0]) + ", " + num(p[1]) + ", " + num(p[2]) + ")),\n";
      }
      t += "    ]),\n";
    }
    t += "]\n";
    if (cam.linear_keys) {
      t += "_prefs.keyframe_new_interpolation_type = 'LINEAR'\n";
    }
    t += "for name, keys, points in OBJECTS:\n";
    t += "    holder = bpy.data.objects.new(\"object_\" + name, None)\n";
    t += "    holder.empty_display_type = 'ARROWS'\n";
    t += "    holder.rotation_mode = 'XYZ'\n";
    t += "    bpy.context.collection.objects.link(holder)\n";
    t += "    for frame, location, rotation in keys:\n";
    t += "        holder.location = location\n";
    t += "        holder.rotation_euler = tuple(math.radians(a) for a in rotation)\n";
    t += "        holder.keyframe_insert(\"location\", frame=frame)\n";
    t += "        holder.keyframe_insert(\"rotation_euler\", frame=frame)\n";
    t += "    for track_id, location in points:\n";
    t += "        empty = bpy.data.objects.new(\"%s_track_%d\" % (name, track_id), None)\n";
    t += "        empty.empty_display_type = 'PLAIN_AXES'\n";
    t += "        empty.empty_display_size = 0.05\n";
    t += "        empty.parent = holder\n";
    t += "        empty.location = location\n";
    t += "        bpy.context.collection.objects.link(empty)\n";
    if (cam.linear_keys) {
      t += "_prefs.keyframe_new_interpolation_type = _interpolation\n";
    }
  }
  return t;
}

}  // namespace librecam
