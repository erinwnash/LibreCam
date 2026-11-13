# Plugin SDK

LibreCam is meant to be extended without rebuilding it. This page says what you can extend, how,
and, because it matters, **what is real today and what is not**.

## Plugin points

| Plugin point | Status | You write | Example |
|---|---|---|---|
| Panel, overlay, tool | host implemented (C++); the Python binding that loads your code is **not built yet** | Python, against `librecam.ui` | [`sample_plugin.py`](../../examples/plugins/sample_plugin.py) |
| Graph node | host implemented (C++); Python binding **not built yet** | Python with NumPy, or C++ | [`sample_node.py`](../../examples/plugins/sample_node.py) |
| Exporter | C++ hook (`CallbackExporter`) implemented; **no Python surface yet** | C++ today | `src/export/include/librecam/export/exporter.hpp` |
| Lens model | C++ interface and conformance suite; registering a model from Python is **not** possible | C++ | `src/core/include/librecam/lens_model.hpp` |
| Tracker algorithm | **not a plugin point yet** | | |

"Status" is the truth of the code, not the plan. The Python examples are run in the test suite
against reference hosts that follow the contract (`tests/python/test_sdk_examples.py`), so they
prove the contract is consistent and the examples are correct against it. They do not prove the
binding exists. When the binding lands, those tests switch to it.

## The rules

1. **Errors are contained.** An exception in a plugin is caught, recorded and shown to the user. It
   never takes the application down. Everything a plugin returns is checked: an image of the wrong
   shape, a parameter out of range or a non-finite pixel is an error, not a crash downstream.
2. **Names carry a namespace.** `myplugin.gamma`, never `gamma`. A name already taken is refused.
3. **Guesses stay guesses.** If your plugin supplies a value it made up, mark it estimated.
4. **Deterministic.** The same inputs and parameters give the same outputs. A graph node's result is
   cached by its inputs, parameters and version, so a node that is not deterministic gives wrong
   results from the cache. Bump a node's `version` when its behaviour changes.
5. **Plugins are not sandboxed.** They run with the user's rights. Install only code you trust
   (`docs/privacy.md`).

## Panels, overlays and tools

A panel is a dockable widget factory registered under an id. An overlay draws vector primitives in
image pixels (lines, rectangles, circles, arrows, labels) and may expose handles to drag. A tool is a
command with an id, a name and an optional shortcut. All three use design-token colour names such as
`accent`, `warning` and `muted`; hex colours are refused so a plugin cannot break the theme.

```python
from librecam.ui import DrawCommand, Overlay, Point2, register_overlay

@register_overlay("myplugin.cross", "Centre cross")
class Cross(Overlay):
    def draw(self, context, out):
        cx, cy = context.image_width / 2, context.image_height / 2
        out.append(DrawCommand(kind="line", a=Point2(0, cy),
                               b=Point2(context.image_width, cy), colour="accent"))
```

The full example, including a panel and a tool, is `examples/plugins/sample_plugin.py`.

## Graph nodes

A node has input and output ports (all images), a **parameter schema** and an image operation. The
schema types are `float`, `int`, `bool`, `string` and `choice`; numbers may have a `min` and `max`;
every parameter has a default. The host fills defaults and checks every value before your function
sees it, so your function can trust its parameters.

Images are NumPy arrays of shape `(height, width, 4)`, dtype `float32`, premultiplied RGBA, origin at
the top left. Your function receives the checked parameters as a dict, then one array per input, and
returns one array per output (a single array for a single output, a tuple otherwise). Return a new
array; the inputs are copies you may modify.

```python
import numpy as np
from librecam_nodes import Param, node

@node("myplugin.gamma", inputs=["in"], outputs=["out"],
      params=[Param("gamma", "float", default=1.0, min=0.1, max=5.0)])
def gamma(params, image):
    out = image.copy()
    out[..., :3] = np.power(np.clip(image[..., :3], 0.0, None), 1.0 / params["gamma"])
    return out
```

The schema is exported to the node inspector as JSON (`NodePluginHost::schema_of`), so the editor
shows your parameters with the right widgets without any UI code from you.

## Exporters

An exporter turns a solved project into files. In C++ implement `Exporter` (an id, a title, the file
extensions, and `run(input, settings)` returning files) or wrap a function in `CallbackExporter`, then
`ExporterRegistry::add`. The framework (`run_export`) writes the files and an **export report**
beside them: which lens model was used and whether the sensor size was known, estimated or typed in
by the user. Your exporter does not have to do anything for that; do add a warning to
`ExportResult::report` for anything else the user should know, and set `target_verified = false`
if your output for a target program has not been checked against a real file from that program.

## Lens models

A lens model maps normalised undistorted coordinates to distorted ones, with analytic Jacobians and
a validity domain, and passes `run_lens_conformance` (round trip, finite-difference Jacobians,
no folding). Copy the shape of `lens/brown_conrady.cpp`. A model is registered in the built-in
registry; a plugin registry for models does not exist yet.

## Where to look

- Architecture overview: `docs/dev/architecture.md`
- Testing your plugin: `docs/dev/testing.md`
- Licences: contributions are Apache-2.0 like the project; a plugin that links other code carries
  that code's licence, which is its author's business and not the project's.
