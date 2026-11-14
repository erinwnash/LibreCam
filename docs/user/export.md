# Export

**File > Export Camera** lists every exporter, then asks for a folder.

| Exporter | Writes |
|---|---|
| `json`, `csv`, `chan` | camera path, points and lens as plain data, for scripts and other tools |
| `blender`, `maya`, `houdini` | a script that builds the camera and points in that program when you run it there |

Every export also writes `export_report.json`: what was written, the filmback and lens used, and the
provenance of each: a value you gave is `measured`; a fitted lens, a profile adjusted on this shot, a
guessed sensor size or a scale nobody fixed is `estimated`. A guessed filmback is a candidate from the
image size, not a measurement; give the real one for work that needs it.

## For other programs
* Lens: **File > Write Undistorted Plate** and **Redistort a Render** ([lens.md](lens.md)); the shot's
  lens parameters and STMaps are written by the lens export.
* Nuke, USD and Alembic exporters and the OFX plugin are planned (sprint S15, `docs/plan/S15`); FBX
  will be a recipe through Blender, not an exporter.

## Scripted
`librecam_gui <plate> --auto --export DIR` (JSON) works offscreen; `docs/ui/window.md` lists the
options.
