# Python API

The rule: **the GUI has no capability the Python API lacks.** This page says what the Python module
offers today and, honestly, how far it is from that rule.

<!-- parity: 8/58 -->
The ledger [`command_parity.json`](command_parity.json) lists every GUI command and the Python
function that does the same job, or `null` for a gap. The line above is kept current by
`python tools/api/command_parity.py --update`, and the test fails if the ledger, the module or the
stubs drift apart. `python tools/api/command_parity.py --report` lists the gaps.

## Building the module

The module is optional and built in Release (Python debug libraries are not normally installed); see
`docs/dev/building.md`:

```
python -m pip install nanobind numpy pytest
cmake --preset linux-release -DLIBRECAM_BUILD_PYTHON=ON
cmake --build --preset linux-release --target librecam_python
```

Type stubs are in `src/python/librecam.pyi` (checked against the module source by the parity tool).

## What it offers today

```python
import librecam

librecam.version()                                 # "0.0.3"
librecam.normalize_project(text)                   # validate a project, return canonical JSON
solved_json, summary = librecam.solve(
    project_json,
    loss="none", loss_scale_px=2.0, max_iterations=100, fix_intrinsics=False)
summary["rms_px"], summary["residuals_px"]         # residuals_px is a NumPy array, 2 per observation
```

| Function | What it does |
|---|---|
| `version()` | The library version string. |
| `normalize_project(project_json)` | Validates a project and returns it in canonical form. Unknown fields are kept. Raises `ValueError` on a bad project. |
| `solve(project_json, loss, loss_scale_px, max_iterations, fix_intrinsics)` | Bundle-adjusts a project that has initial poses and points. Returns `(solved_project_json, summary)`. Releases the GIL while solving. |

Errors from the core become Python exceptions at this boundary only: `ValueError` for a bad
argument or project, `RuntimeError` for a solve that failed.

### The shot as an object: `Session`

When the module is built together with the GUI configuration (`-DLIBRECAM_BUILD_GUI=ON
-DLIBRECAM_BUILD_PYTHON=ON`) it also has `librecam.Session`, the same object the window drives:

```python
s = librecam.Session()
s.open("plate/shot.0001.png")
s.track(target_points=60)            # auto-track the sequence
report = s.solve()                   # dict: rms_px, registered_frames, notes, lens ...
s.set_track_weight(12, 0.0)          # 0 = passive point (placed after the solve, not used by it)
s.transform_world(scale=2.0)
scene = s.scene()                    # camera_centres (N x 3), points (M x 3) NumPy arrays
s.export("json", "out/")
s.save("shot.librecam.json")
```

It also has `tracks()`, `add_tracker`, `remove_tracker`, `set_tracker_position`, `merge_tracks`,
`split_track`, `swap_tracks`, `shift_tracks`, `fill_tracks`, `clear_track_curve`, `undo`/`redo`,
`set_survey_points`/`survey_points`, `health()`, `project_json()` and `Session.exporters()`. Failed
steps raise `RuntimeError`. Track and solve release the GIL. In the window, **Scripts > Script
console** runs Python like this in a separate process against a copy of the project.

## What is missing

Much of what the GUI does: per-frame 2D/3D data access, lens calibration and the lens window, the
processing graph, rigs, camera parameter get/set and the rest of the menu commands by id. Each is a C++ library with a tested interface; none has a
binding yet. Binding them is the work that closes the gap, and the ledger is the checklist. When a
binding lands, set its entry in the ledger to the function name in the same commit and add it to
`module.cpp` and the stubs; the tool then verifies all three agree.

Plugins written in Python (panels, overlays, graph nodes) are a separate matter: see
`docs/sdk/README.md`.

## Conventions the bindings follow

- JSON strings in, JSON strings out for project data, so Python never holds a half-built native
  object.
- Arrays are NumPy arrays (`float64`, C order) and owned by Python once returned.
- Long calls release the GIL.
- Names are `snake_case`, units are in the name when they are not the default (`loss_scale_px`).
