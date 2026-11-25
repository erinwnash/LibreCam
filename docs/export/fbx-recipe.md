# FBX through Alembic and Blender

LibreCam does not write FBX. The FBX SDK is proprietary and was ruled out (see
`THIRD_PARTY_NOTICES.md`, licence decisions). If a pipeline needs an FBX, export Alembic and convert it
with your own copy of Blender, which reads Alembic and writes FBX itself.

**Status: not run by the project.** No Blender is installed on the development machine, so the
script has only been checked to compile (`python -m py_compile`). Treat the first conversion as a test:
compare the camera against the plate.

## Steps
1. In LibreCam, File > Export, choose "Alembic (.abc)", pick a folder. This writes `camera.abc` and an
   export report beside it.
2. Run Blender headless:

   ```
   blender --background --python tools/export/alembic_to_fbx_blender.py -- camera.abc camera.fbx
   ```

3. Open `camera.fbx` in the target program and check one frame against the plate.

## What carries over, and what does not
- The camera path, per frame (the script bakes every frame).
- The solved points as empties, if Blender imports the point cloud as empties; it may not. If the
  points are missing, use the Blender script exporter, which writes them as empties directly.
- Not carried: lens distortion (FBX has no lens model; undistort with the STMaps from the lens
  exporter), and the "estimated" flags (read the export report).
- Focal length follows the sensor size in the file. If the sensor size was estimated, the focal length
  in millimetres is only as good as that guess; the report says so.

## Axes
The Alembic file is Y up with the camera looking down -z. The script asks Blender's FBX exporter for
`-Z` forward and `Y` up so the FBX stays in the same convention.
