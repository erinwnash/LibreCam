# Python API

The rule: **the GUI has no capability the Python API lacks.** This page says what the Python module
offers today and, honestly, how far it is from that rule.

<!-- parity: 1/58 -->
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

librecam.version()                                 # "0.0.1"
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

## What is missing

Almost everything the GUI does: tracking, autotracking, lens calibration, the processing graph,
exporters, rigs, alignment and the rest. Each is a C++ library with a tested interface; none has a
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
