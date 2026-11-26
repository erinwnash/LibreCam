# Export

Everything that is written out is in the **Export** tab of the right dock (beside Solve, Point inspector and
Distortion). It shows what fits the workspace you are in: 2D tracks in Track, the camera in Solve and QC, the lens
maps and plates in Distortion, and all of them in the Export workspace (Alt+5). The full manual is
[librecam-user-guide.html](librecam-user-guide.html#export).

## Camera

| Exporter | Writes |
|---|---|
| `json`, `csv`, `chan` | camera path, points and lens as plain data, for scripts and other tools |
| `blender`, `maya`, `houdini` | a script that builds the camera and points in that program when you run it there |
| nuke (legacy), id `nuke` | Nuke's classic 3D system: the camera (selected) and an overscan render camera linked to it, the points as one shape in the `LibreCam_locators` group (size and shape knobs, no axes), the ground and proxies as OBJs in `LibreCam_geometry`, ScanlineRender at the overscanned format and the redistort STMap; every path is the full path in the export folder |
| nuke, id `nuke15` | **Nuke 15 and later**, the new USD-based 3D system: the USD stage below read by GeoImport, the camera as a node, ScanlineRender2 and the same lens setup |
| `usd` | a USD stage with the camera, the points, a locator per point and, on a layer of their own, the ground and proxies; `metersPerUnit` follows the scene units |
| `alembic` | an Alembic (Ogawa) archive laid out as the USD stage |

FBX is a recipe through Blender, not an exporter ([fbx-recipe.md](../export/fbx-recipe.md)).

The section sets the frame rate (read from the plate when the files carry it), a frame number offset, the scale for
the 3D-package scripts, the chan rotation order, only the work range, and the **up axis** of the file (Y up for most
packages, or Z up). The world is first levelled to the up you set in QC, so the camera stands the way the scene does;
if up points away from the way the camera is held, the export notes warn that it will come out upside down.
**With the ground and the proxy geometry** (on by default) puts the ground grid, sized as the Ground menu draws it,
and every proxy into the USD, Alembic and Nuke exports, each as an object with its own pivot.

Every export keeps its sidecar files (the export report, the check files, the lens profile) in a `.data` folder
inside the export folder, made when it is not there. What you export (cameras, scripts, maps, JSON data, the OFX
lens file) goes where you point it.

Every export also writes `.data/export_report.json`: what was written, the filmback and lens used, and the
provenance of each: a value you gave is `measured`; a fitted lens, a profile adjusted on this shot, a
guessed sensor size or a scale nobody fixed is `estimated`. A guessed filmback is a candidate from the
image size, not a measurement; give the real one for work that needs it.

## 2D tracks and 3D points

CSV, TSV, JSON, one text file per point, or compositor text (bottom-left origin) for the tracks; CSV, JSON, PLY,
XYZ or OBJ for the solved points. Choose where 2D positions are measured from, only the selected points, and whether
lost and switched-off frames are included.

## Distortion: STMaps, undistorted plates, redistorting

Choose the **overscan** first, as **Pixels on every side**, **Percent of the plate** (10 % makes it 1.1 times as
wide and as tall) or a **Final size**. It applies to the undistort side only: the undistort map and the undistorted
plate are the overscanned size, while the **redistort map and redistorted renders are always the plate's size**, so
they lay straight over the footage.

The overscan is the project's, set on the Distortion page (Automatic, pixels, percent or final size; locked there: **Change...**
to try settings, **Lock** to apply them; new projects start with **Edit > Preferences**); Export shows
it locked, and **Override** uses other values for one export (shown in red). How the maps fit together: the undistort
map makes the **overscanned** image (the plate plus the overscan); the redistort map is the plate's size and reads that
overscanned image (its red and green run 0 to 1 over the overscanned format). So CG for the redistort map is rendered at
the overscanned format, with the camera's filmback grown to match (horizontal and vertical aperture times the
overscanned size over the plate's). With a lens solved, the `usd`, `alembic`, `maya`, `houdini` and `blender` exports carry two cameras: the **plate
camera** (files as named), for renders with the overscan in the EXR **data window** (display window = plate; preferred),
and the **overscan camera** (files named `_overscan`, filmback grown, same focal length), for renderers that can only
render a bigger image. The STMaps are written beside them. Every camera export (and both Nuke scripts) also writes a
**setup sheet**, `<name>_<format>_setup.md`: the solve's values and the load, render and comp steps (Nuke, Fusion,
Flame, After Effects) for that package, from the templates in `src/export/setup_templates`.

* **Write STMaps...**: undistort and redistort maps as 32-bit float EXR (red and green hold the lookup position, 0 to
  1; green counts up from the bottom, as compositors read it), with the OFX parameter file (`lens.ofx.json`) beside them and the lens profile in `.data`.
* **Write the undistorted plate...**: every frame with the lens taken off, at the overscanned size, to render against.
* **Redistort a render...**: a render made on the undistorted plate gets the lens put back, at the plate's size.

## The OFX plugin

`LibreCamLens.ofx` is a lens node for compositors that load OpenFX plugins. It reads the `lens.ofx.json` written
with the STMaps and applies the shot's lens to an image: **Direction** is *Remove lens (undistort)* or *Apply lens
(redistort)*, and **Lens file** is the `lens.ofx.json`. It is the same warp as the STMaps, so the two agree; for a zoom
or focus shot it follows the lens frame by frame, and it scales with a proxy resolution. It appears under the
*LibreCam* group. Install it by copying the `LibreCamLens.ofx.bundle` folder into the host's OFX plugin folder
(on Linux usually `/usr/OFX/Plugins`, on Windows `C:\Program Files\Common Files\OFX\Plugins`, on macOS
`/Library/OFX/Plugins`).

## Scripted

`librecam_gui <plate> --auto --export DIR` (JSON) works offscreen; `docs/ui/window.md` lists the
options.
