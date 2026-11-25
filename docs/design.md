# LibreCam design

Written 2026-11-09; the decisions below still hold.

## Intent
A free, open-source match-move tracker (3D camera and object solve) whose accuracy matches established professional
trackers on equivalent shots, with a lens and sensor system that never blocks work, and a UI people enjoy using.

The moment that defines success: bring in a tough shot, solve the camera quickly in the UI, and everything just works
and flows.

## Non-goals and anti-goals
Not in the first release: compositing or rendering; cloning any existing tool's UI or file formats; learned detectors
or matchers in the solve path; COLMAP. Later and optional, as plugins: depth estimation, dense reconstruction, meshing.
Neural components stay out of the solve path.

A product that works but still fails:
- accuracy asserted, not measured (no release without the validation gate);
- a UI that feels like a toy, or one so spartan only experts can use it;
- a bright, busy, distracting interface;
- a lens-unknown shot that stops and demands data entry;
- silent assumptions: any guessed value (sensor size, lens model) is visibly flagged.

## Decisions
1. **Sensor and filmback.** A known filmback and lens are entered before solving, because they give the best solves.
   When unknown, the solve goes on from computed estimates, labels them `estimated`, and never blocks.
2. **Undistorted workflow.** The artist works and solves on an undistorted plate. Distortion is taken out of the 2D
   data first, so the core solve sees an ideal pinhole; lens parameters come from a grid, straight lines and/or the
   joint refinement. Exports: linear EXR STMaps and an OFX plugin that applies the same distortion. A pure two-stage
   mode (calibrate, undistort the plate, solve a bare pinhole) is an option.
3. **Data before uncertainty.** Covariance is computed and shown, but measured residuals and curves lead the UI.
4. **Workflow** follows industry-standard ideas from public literature: manual start tracks that hand off to
   auto-tracking and back, per-range enable and disable, error-based stop rules, full key control.
5. **Tracking proxy controls**: channel mix and weighting (RGB, YCbCr, HSV, HSL), desaturation, saturation, band-pass,
   edge detection, per-tracker channel filtering.
6. **Licence**: Apache-2.0 for the core. Qt and PySide6 (LGPL, dynamically linked) are accepted.

## UI
Technical but not dry. A calm, low-chroma dark theme, one restrained accent colour, colour only where it carries
meaning (tracker state, error severity). Readable type; dense when needed.
- **Panes**: any region can be split and hold any panel (viewer, timeline, curves, tracker list, deviation browser,
  3D view, properties, script editor, node graph). Layouts are saved as named workspaces.
- **Viewer overlays**: trackers, boxes, residual vectors, lens grid, survey points, horizon and ground, safe areas,
  each toggleable.
- **Timeline** with tracker lifespans, keys, enabled ranges and solve state.
- **Node graph** for processing only (read, proxy filters, undistort, stabilise, export). The solve stays an explicit,
  inspectable stage.
- **Extensible from Python**: panels, overlays, exporters and tools; the UI has no capability the Python API lacks.
- **Flow**: load, auto-track, solve, inspect the worst trackers, fix, export, with no menu diving.

## Technology
| Area | Choice | Why |
|---|---|---|
| Core | C++20, CMake, vcpkg manifest | Deterministic, bindable |
| Python bindings | nanobind | Smaller and faster than pybind11 |
| Solver | Ceres first; bespoke only if lens-in-loop, spline paths, masking or covariance at scale force it | Fastest route to a correct baseline |
| Poses | Eigen and Sophus | Open source |
| GUI | Qt 6 Widgets with an OpenGL viewport | Panes, theming and polish largely built (`docs/adr/0001-gui-stack.md`) |
| GPU | Vulkan compute behind a thin interface, a CPU reference kernel for each | Portable (`docs/adr/0002-gpu-and-solver.md`) |
| Images and colour | OpenImageIO, OpenColorIO | Industry standard |
| Distortion exchange | OFX plugin and STMap EXR | Open standards |
| Platforms | Linux and Windows; macOS later | Production is Linux; artists also use Windows |

## Risk order
1. Solver accuracy on synthetic ground truth.
2. Lens self-calibration stability.
3. GPU tracker throughput.
4. The GUI and the feel of the flow.
