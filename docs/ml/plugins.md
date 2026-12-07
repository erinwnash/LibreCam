# ML plugins: landmarks and head tracking

LibreCam bundles no machine-learning model and links no inference runtime. A model runs in a program you install,
which LibreCam starts as a separate process. LibreCam hands it the frames and takes back what it proposes. That keeps
model licences, runtimes and GPU drivers out of LibreCam, and keeps learned guesses out of the measured solve.

**Scripts > ML Plugins...** lists the installed plugins, runs one on a range of frames, and takes in what it finds.

## What comes back, and where it goes

The first kind of plugin is **landmarks**: named points per frame, such as a face's eye corners, nose and ears, a
car's wheel hubs, or a prop's corners. What it finds is taken in as a proposal:

- **A new object group** for it, never the camera's scene. The camera solve is never fed a learned point unless you
  move it there yourself.
- **A tracker per landmark**, listed as an ML proposal (`Session::ml_proposals`). You gate, delete or retrack these
  as you would any other tracker.
- **Known points.** The landmarks the plugin marks rigid can come with a template: their places on a mean shape,
  such as a mean head in centimetres. Those become known points of the object, so the hard-surface solve places it
  frame by frame, at real scale, even where its tracks alone could not be solved.

**Head tracking** works this way. Rigid landmarks (eye corners, nose bridge, ears) move with the skull. With the
template, Solve gives the head's motion as a rigid object, ready to export to Maya, Blender, Houdini or Nuke with the
camera. Mouth and jaw landmarks are not rigid; leave "only rigid" on unless you want them as plain 2D tracks.

## Licences are checked before a plugin is listed

The manifest names the licence of the plugin's code and of the model's weights, as SPDX identifiers. Both must be
on the permissive list:

> MIT, MIT-0, Apache-2.0, BSD-2-Clause, BSD-3-Clause, ISC, Zlib, 0BSD, CC0-1.0, CC-BY-4.0, CC-BY-3.0, Unlicense,
> MPL-2.0, BSL-1.0, PSF-2.0, Python-2.0, OpenSSL, BlueOak-1.0.0

Anything else is refused, and the dialog says why. That covers non-commercial (NC), no-derivatives (ND),
research-only, custom (`LicenseRef-...`), missing and unknown licences, as well as copyleft licences that nobody has
reviewed for this use.

Weights are never bundled. When the manifest names the model file, the file must be in the plugin's folder. When the
manifest gives the file's SHA-256, the file must match it.

**The check reads what the manifest says. It cannot tell whether that is true.** Read the model card yourself:
checkpoints of one model family often carry different licences. For example, Depth Anything V2's Small checkpoint
is Apache-2.0, while its Base and Large checkpoints are CC-BY-NC-4.0 (`docs/future-roadmap.md` has notes on depth
models).

## Installing a plugin

Put each plugin in its own folder under the plugins folder, which **Open the plugins folder** in the dialog opens:

- Linux: `~/.local/share/LibreCam/LibreCam/ml-plugins/`
- Windows: `%APPDATA%\LibreCam\LibreCam\ml-plugins\`
- Or set the `LIBRECAM_ML_PLUGINS` environment variable to another folder.

`examples/ml/csv_landmarks` is a plugin with no model: it answers from a `landmarks.csv` beside it. Use it to bring
in landmarks from any tool you run yourself, or as the skeleton of a plugin with a real model.

## Protocol

**Manifest** (`librecam-ml.json`):

```json
{ "protocol": 1, "id": "vendor.head_landmarks", "name": "Head landmarks", "kind": "landmarks",
  "command": ["python3", "run.py"], "code_licence": "MIT",
  "model": { "name": "face mesh", "licence": "Apache-2.0", "source": "https://...",
             "file": "models/face.onnx", "sha256": "..." },
  "template_units": "cm",
  "landmarks": [ { "name": "nose_tip", "rigid": true, "template": [0, 0, 2.5] } ] }
```

The command runs in the plugin's folder. A program the folder does not hold is looked up on the PATH.

**Request**: one JSON document on the plugin's standard input.

```json
{ "protocol": 1, "image_width": 1920, "image_height": 1080, "region": null,
  "frames": [ { "frame": 1001, "path": "/shots/sh010/plate.1001.exr" } ] }
```

**Answer**: one JSON document on its standard output. Pixel centres are at whole numbers (as in OpenCV) and y runs
down. An exit code other than 0 means failure, and the plugin's standard error is shown.

```json
{ "protocol": 1, "frames": [ { "frame": 1001, "landmarks": [
    { "name": "nose_tip", "x": 812.4, "y": 430.1, "confidence": 0.93 } ] } ] }
```

An answer that names a landmark the manifest does not list is refused as a whole. Points off the picture, and points
below the confidence you chose, are left out.

## Safety

A plugin is a program, and it runs with your rights (`docs/privacy.md`, "Plugins"). Install only plugins you trust.
LibreCam gives a plugin no network access of its own, but cannot stop a plugin from making connections itself.
