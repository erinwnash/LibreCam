#include "camera_io.hpp"
#include "dcc_emit.hpp"

namespace librecam {

std::string emit_houdini(const DccCamera& cam, const std::string& header,
                         const std::string& lens_note) {
  using camera_io::num;
  std::string t;
  t += "# Camera and tracked points from LibreCam, for Houdini. Run it in the Python shell or "
       "with\n";
  t += "# hython. Positions are in scene units; the world is Y up. Rotations are degrees in the\n";
  t += "# default 'xyz' rotation order of an object.\n";
  t += "#\n" + header + "#\n";
  t += "# " + lens_note + "\n\n";
  t += "import hou\n\n";
  t += "WIDTH = " + std::to_string(cam.width) + "\nHEIGHT = " + std::to_string(cam.height) + "\n";
  t += "# (frame, tx, ty, tz, rx, ry, rz)\nFRAMES = [\n";
  for (const DccFrame& f : cam.frames) {
    t += "    (" + std::to_string(f.frame);
    for (int i = 0; i < 3; ++i) {
      t += ", " + num(f.position[i]);
    }
    for (int i = 0; i < 3; ++i) {
      t += ", " + num(dcc_rotation_xyz(f, cam.app)[i]);
    }
    t += "),\n";
  }
  t += "]\n# (track id, tx, ty, tz)\nPOINTS = [\n";
  for (const auto& [id, p] : cam.points) {
    t += "    (" + std::to_string(id) + ", " + num(p[0]) + ", " + num(p[1]) + ", " + num(p[2]) +
         "),\n";
  }
  t += "]\n\n";
  t += "obj = hou.node(\"/obj\")\n";
  t += "cam = obj.createNode(\"cam\", \"LibreCam\")\n";
  t += "cam.parm(\"resx\").set(WIDTH)\ncam.parm(\"resy\").set(HEIGHT)\n";
  t += "cam.parm(\"aspect\").set(1.0)\n";
  t += "cam.parm(\"focal\").set(" + num(cam.focal_mm) + ")\n";
  t += "cam.parm(\"aperture\").set(" + num(cam.sensor_width_mm) + ")\n\n";
  t += "for frame, *values in FRAMES:\n";
  t += "    for name, value in zip((\"tx\", \"ty\", \"tz\", \"rx\", \"ry\", \"rz\"), values):\n";
  t += "        key = hou.Keyframe()\n";
  t += "        key.setFrame(frame)\n";
  t += "        key.setValue(value)\n";
  if (cam.linear_keys) {
    t += "        key.setExpression(\"linear()\", hou.exprLanguage.Hscript)\n";
  }
  t += "        cam.parm(name).setKeyframe(key)\n\n";
  if (dcc_focal_animated(cam)) {  // a zoom: the focal length is keyed too
    t += "# (frame, focal length in mm)\nFOCAL = [";
    for (std::size_t i = 0; i < cam.frames.size(); ++i) {
      t += (i == 0 ? "(" : ", (") + std::to_string(cam.frames[i].frame) + ", " + num(cam.frames[i].focal_mm) + ")";
    }
    t += "]\n";
    t += "for frame, value in FOCAL:\n";
    t += "    key = hou.Keyframe()\n";
    t += "    key.setFrame(frame)\n";
    t += "    key.setValue(value)\n";
    if (cam.linear_keys) {
      t += "    key.setExpression(\"linear()\", hou.exprLanguage.Hscript)\n";
    }
    t += "    cam.parm(\"focal\").setKeyframe(key)\n\n";
  }
  t += "for track_id, x, y, z in POINTS:\n";
  t += "    null = obj.createNode(\"null\", \"track_%d\" % track_id)\n";
  t += "    null.parmTuple(\"t\").set((x, y, z))\n";
  t += "    null.setDisplayFlag(True)\n";
  // Moving objects: a keyed null per object, its points as nulls parented to it (in its own frame).
  if (!cam.objects.empty()) {
    t += "\n# Moving objects: (name, [(frame, tx, ty, tz, rx, ry, rz)], [(track id, x, y, z in the object)])\n";
    t += "OBJECTS = [\n";
    for (const DccMovingObject& obj : cam.objects) {
      t += "    (\"" + obj.name + "\", [\n";
      for (const DccFrame& f : obj.frames) {
        const Eigen::Vector3d r = dcc_rotation_xyz(f, cam.app);
        t += "        (" + std::to_string(f.frame) + ", " + num(f.position[0]) + ", " + num(f.position[1]) + ", " +
             num(f.position[2]) + ", " + num(r[0]) + ", " + num(r[1]) + ", " + num(r[2]) + "),\n";
      }
      t += "    ], [\n";
      for (const auto& [id, p] : obj.points) {
        t += "        (" + std::to_string(id) + ", " + num(p[0]) + ", " + num(p[1]) + ", " + num(p[2]) + "),\n";
      }
      t += "    ]),\n";
    }
    t += "]\n";
    t += "for name, keys, points in OBJECTS:\n";
    t += "    holder = obj.createNode(\"null\", \"object_\" + name)\n";
    t += "    for frame, *values in keys:\n";
    t += "        for parm, value in zip((\"tx\", \"ty\", \"tz\", \"rx\", \"ry\", \"rz\"), values):\n";
    t += "            key = hou.Keyframe()\n";
    t += "            key.setFrame(frame)\n";
    t += "            key.setValue(value)\n";
    if (cam.linear_keys) {
      t += "            key.setExpression(\"linear()\", hou.exprLanguage.Hscript)\n";
    }
    t += "            holder.parm(parm).setKeyframe(key)\n";
    t += "    for track_id, x, y, z in points:\n";
    t += "        child = obj.createNode(\"null\", \"%s_track_%d\" % (name, track_id))\n";
    t += "        child.setFirstInput(holder)\n";
    t += "        child.parmTuple(\"t\").set((x, y, z))\n";
  }
  return t;
}

}  // namespace librecam
