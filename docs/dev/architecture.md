# Architecture

LibreCam is a C++20 library with a thin set of programs around it. The rules that shape it are in
`CONTRIBUTING.md`; this page is the map.

## Principles

- **The core has no UI.** `librecam_core` knows nothing about Qt or windows. Everything the GUI does
  is available as library calls, and so from Python.
- **Accuracy is measured.** Every solver, lens or tracker change is checked against the synthetic
  validation harness; a change that regresses a gated metric does not merge.
- **CPU first.** Every GPU kernel has a CPU twin and a test that compares them.
- **Guesses stay guesses.** A value that was guessed (sensor size, lens model, a prior) is carried as
  `estimated` and shown as such, in files, in the UI and in exports.
- **Deterministic.** The same input, seed and thread count give the same output. No global mutable
  state; types are thread-safe or say they are not.
- **Errors are values.** The core does not throw across its public API; fallible functions return
  `Result<T>`.

## Layout

| Folder | What it holds |
|---|---|
| `src/core` | `librecam_core`: project model, camera and lens models, solver, covariance, priors, image I/O, proxies, the processing graph. Public headers under `include/librecam/`. |
| `src/track` | 2D tracking: template matching, autotracking, corner and marker modes, the tracker error gate. |
| `src/calib` | Lens calibration from grids and ChArUco targets (needs OpenCV), and pooling of profiles. |
| `src/gpu` | The GPU device interface, the CPU reference device and the Vulkan backend, with the kernels. |
| `src/export` | Exporters (JSON, CSV, CHAN, import scripts for 3D packages, STMaps and lens parameters). |
| `src/cli` | The `librecam` command line. Low priority next to the GUI. |
| `src/validate` | `librecam-validate`: runs the solver on synthetic shots and writes metrics. |
| `src/python` | The optional Python module (nanobind). |
| `src/app` | The desktop application: Qt-free logic libraries (one per area) and the Qt shell. |
| `tests` | Catch2 tests mirroring `src/`, plus `tests/support` helpers such as the synthetic scene generator. |
| `tools` | Python: synthetic corpus generators, gates, database validation, hygiene and legal checks. |
| `data` | Lens and sensor databases (YAML, CC0 or compatible). |
| `docs` | Plans (`plan/`, done work in `planDONE/`), schemas, ADRs, format and process docs. |

## The solve

A shot is solved from 2D tracks. The pipeline, in order:

1. **Initial structure** (`sfm`, `two_view`, `global_sfm`): a first camera path and points from the
   tracks alone.
2. **Bundle adjustment** (`problem`, `solver`): Ceres refines cameras, points and, optionally,
   intrinsics and lens parameters together. The problem is built from a `Project`; extra residual
   terms (`solve_terms`: survey points, constraints, smoothness, surfaces) attach to the same
   variables.
3. **Priors** (`prior`, `prior_resolve`): beliefs about parameters, each with a covariance and a
   provenance, combine in information form. The lens and sensor databases supply them; the footage
   can overrule them.
4. **Covariance** (`covariance`, `identifiability`): how well the solve pins each parameter down,
   and plain-language warnings when it does not (low parallax, focal and depth coupled, ...).
5. **Post-processing** (`path_filter`, `path_edit`, `alignment`): smoothing, editing with
   consistency restoration, and placing the world (ground, origin, scale).

Lens models (`lens/`) share one interface: distort, undistort, analytic Jacobians and a validity
domain, all in normalised coordinates, checked by one conformance suite. STMaps are built from the
same models, so what the solver assumes is what the exports contain.

## The processing graph

`graph.hpp` is a directed acyclic graph of nodes with typed ports, a cache keyed by node type,
version, parameters and inputs, and deterministic evaluation. The v1 node library (`graph_nodes.hpp`)
reads images, makes tracking proxies, undistorts, stabilises and writes. Tracking can read from any
graph output (`app/graph/tracking_bridge`), so proxy filters are nodes.

## The application

`src/app` keeps the logic in Qt-free libraries and the widgets thin:

- a **command registry** (`commands/`) gives every action a stable id, a default key and a menu
  place; the GUI, the keymap and Python all go through it;
- **models** (`model/`) hold selection and undo, shared by every panel;
- **panels** are models first (tracker list, deviation browser, health report, lens panel, graph
  editor, rig panel, ...), so each is tested without a display;
- the **job system** (`jobs/`) runs long core calls off the UI thread.

## Extension points

| You can add | How | Where to read |
|---|---|---|
| A lens model | implement `LensModel`, pass the conformance suite, register it | `lens_model.hpp`, `tests/core/lens_*_test.cpp` |
| A graph node | describe ports and a parameter schema, give an image op (C++ or Python) | `app/python/node_plugins.hpp`, `examples/plugins/sample_node.py` |
| An exporter | implement `Exporter` or give a callback, register by id | `export/exporter.hpp` |
| A panel, overlay or tool | register with the panel host | `app/python/panel_host.hpp` |
| A tracker algorithm | not a plugin point yet | |

## Files and formats

See `docs/formats/` for the project file, lens and calibration profiles and the rules for changing
them, and `docs/schema/` for the schemas.
