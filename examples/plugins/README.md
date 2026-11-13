# Plugin examples

Each file here is a complete plugin and a test (`tests/python/test_sdk_examples.py`) loads and runs
it, so none of them can rot unnoticed. The plugin points and their status are in
[docs/sdk/README.md](../../docs/sdk/README.md).

| File | Plugin point | What it shows |
|---|---|---|
| [`sample_plugin.py`](sample_plugin.py) | panel, overlay, tool | A dock panel, a viewport overlay that draws a crosshair with design-token colours, and a tool action. |
| [`sample_node.py`](sample_node.py) | graph node | Two image nodes with parameter schemas and NumPy image operations: a gamma curve and a blend. |

## Running them

A plugin is loaded by the application's plugin host (`PanelHost::loadPluginFile` for panels,
overlays and tools; `NodePluginHost` for nodes). The Python binding that hands plugin code to those
hosts is not built yet, so the tests load the examples through reference hosts written to the same
contract, which run without the GUI:

```
python -I -m pytest tests/python/test_sdk_examples.py
```

## Rules every plugin follows

- Import only from `librecam` (the application provides it) and the Python standard library, plus
  NumPy for image nodes.
- Name what you register with a namespace of your own, `myplugin.gamma`, so it cannot clash with a
  built-in or another plugin.
- Use design-token colour names (`accent`, `warning`, `muted`), never hex values.
- An exception in your plugin is caught, recorded and shown. It does not stop the application, but
  it does stop your plugin's feature, so test your error paths.
- A plugin is code the user chose to run. It is not sandboxed (see `docs/privacy.md`).
