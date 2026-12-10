# Tracking with RoMaV2 (optional)

> **Switched off in current packages.** The window does not offer RoMaV2 and its bridge script is not shipped.
> A build configured with `-DLIBRECAM_ENABLE_ROMAV2=ON` brings both back.

RoMaV2 is a dense neural matcher (MIT licence, https://github.com/Parskatt/RoMaV2). LibreCam can use it as
an alternative autotracker. It finds where every part of one frame lands in the next, so it holds on
through blur, low texture and lighting changes, where a pattern tracker loses points.

LibreCam does not ship RoMaV2, PyTorch or any model weights. You install them into a Python of your own,
and LibreCam runs its small bridge script (`romav2/librecam_romav2.py` next to the program) in that Python.

## Using it

Press **T**, click **Track** in the workflow panel, or choose **Calc > Track** or **Track and Solve**, with no
marquee or lasso region drawn. A window asks how to track:

- **Track**: LibreCam's own autotracker, as before.
- **Track with RoMaV2**: RoMaV2 matches each frame to the next and follows points through them. It keeps
  about as many alive as the target in the workflow panel, spaced like auto-track's points.

Below the two buttons are the Python to run (it is remembered) and a quality setting:

| Quality | What it does |
|---|---|
| Precise (default) | Two passes up to 1280 px and a forward-backward check per point. Most accurate, slowest. |
| Base | One pass at 640 px. |
| Fast | One pass at 512 px. |
| Turbo | One pass at 320 px. Coarse; for previews. |

A region drawn with the marquee or lasso is always tracked with LibreCam's own tracker.

Tracks from RoMaV2 are ordinary tracks named `RoMaV2 <id>`. Review, switch off and solve them like any
other. The trackers already in the project are left as they are, and the new ones are added after them.
The work range is honoured. A point ends where RoMaV2's certainty drops below one half, where it leaves
the plate, or where the match back to the frame before disagrees by more than about a pixel.

## Installing

A CUDA GPU is strongly recommended. On a CPU each frame pair takes many seconds. Use Python 3.10 or newer:

```
python -m venv C:\romav2-env
C:\romav2-env\Scripts\pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128
C:\romav2-env\Scripts\pip install git+https://github.com/Parskatt/RoMaV2
```

Then set **RoMaV2 Python** in the Track window to `C:\romav2-env\Scripts\python.exe`. On Linux, use
`~/romav2-env/bin/python`.

The first run downloads the RoMaV2 weights and the DINOv3 backbone code into your PyTorch cache, so it
needs a network connection and takes a while. Later runs start from the cache.

## Licences

RoMaV2's code is MIT. Its weights build on Meta's DINOv3, which comes under the *DINOv3 License*. That
licence allows commercial use but restricts some uses (military, nuclear, espionage and weapons work, and
anything against trade-control law). When you download the weights, those terms apply to you. LibreCam
neither ships nor redistributes them.

## How it talks to LibreCam

LibreCam starts `python -u librecam_romav2.py` with no shell. It sends a one-line request and then the
tracking image of each frame as 8-bit grey over standard input. Progress and the tracks come back as JSON
lines on standard output. Nothing is written to disk. The protocol is described at the top of the script.
