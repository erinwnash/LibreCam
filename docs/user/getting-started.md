# Getting started

LibreCam works out a camera, and the 3D points it saw, from the footage alone. This page takes you
from a folder of frames to an exported camera. The full manual is
[librecam-user-guide.html](librecam-user-guide.html).

## What you need
* An **image sequence** (frames), not a movie file: open any one frame of the run. Movie decoding is not
  built in yet; convert the clip to frames first.
* Nothing else. A measured lens helps ([lens.md](lens.md)) but is never required.

## First solve
1. **File > Open Sequence** and pick one frame. The colour space and frame rate are taken from the files when they
   say; the window shows the plate and a frame slider.
2. **Calc > Track and Solve** (R). A progress bar runs; **Esc** cancels and leaves the project as it was. If the solve
   finds no pair of frames to start from, it tracks more points and tries once more.
3. Read the result:

![A solved shot: markers on the plate, the track list, the solve health and the 3D view](img/solved.png)

   * Green markers are tracks with a solved 3D point; yellow ones have none yet.
   * **Solve health** (right) gives the RMS reprojection error in pixels, how many frames registered,
     the parallax, and whether a lens was needed. A guessed lens or focal length is marked
     ESTIMATED; nothing is presented as measured unless you gave it.
   * The **3D** view shows the solved points and the camera path. Drag to orbit, wheel to zoom. Bad
     tracks are red.
4. Fix the worst tracks or trim noisy frames ([tracking.md](tracking.md)), then **Shift+S** refines from the solve
   you have.
5. In **QC** (Alt+4), if the scene came out upside down or on its side, set it right with **Up**; move the ground
   live with **Ground**. Scene units are metres unless you change them (File > Project Settings).
6. **File > Save Project** keeps your work (earlier copies go to `<project>.backups`). The **Export** tab writes it
   for another program ([export.md](export.md)).

## Seeing the picture correctly
The toolbar above the plate says what the pixels are encoded as and which display they are shown on
(OpenColorIO's built-in configuration). **Un-tone-mapped** shows the plate as it is, which is right for
tracking. This only changes what you see, not what the tracker reads. Frames stay in the cache until you clear it
(the bin icon in the status bar).

## When something goes wrong
**Help > Report a Problem...** makes a file you can send to the developers (ping@hifx.io). It holds numbers about the
shot, never its pictures or names ([../report/README.md](../report/README.md)).

## A shot to practise on
`python tools/synth/render_plate.py my_shot --frames 24 --k1 -0.1` writes a plate with a known camera
and a little lens distortion. `tools/windows/build_and_test.ps1` does it for you on Windows.

## Where next
[tracking.md](tracking.md) to review and fix tracks, [lens.md](lens.md) for distortion,
[export.md](export.md) to leave the program.
