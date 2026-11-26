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
2. **Calc > Track and Solve** (Ctrl+R). A progress bar runs; **Esc** cancels and leaves the project as it was. If the solve
   finds no pair of frames to start from, it tracks more points and tries once more.
3. Read the result:

![A solved shot: markers on the plate, the track list, the solve health and the 3D view](img/solved.png)

   * Green markers are tracks with a solved 3D point; yellow ones have none yet.
   * **Solve health** (right) gives the RMS reprojection error in pixels, how many frames registered,
     the parallax, and whether a lens was needed. A guessed lens or focal length is marked
     ESTIMATED; nothing is presented as measured unless you gave it.
   * The **3D** view shows the solved points and the camera path. Bad tracks are red. The mouse works as in Maya
     by default (Alt+left orbit, Alt+middle pan, Alt+right dolly, wheel zoom, F frame); right-click >
     **Mouse controls** switches to Nuke or Blender. In the **Camera** view the eye stays on the solved camera:
     wheel and pan zoom and move the picture, plate included, and F or Home fits it again. **Follow selected
     track** (Shift+F, also on the QC/Refine bar) keeps the selected points at the centre while the shot plays.
     Through the camera the plate is shown as shot, with the points, grid and proxies drawn through the solved lens
     (lines bend as the lens bends them) so they sit on it. **Path** on the QC/Refine bar shows or hides the camera
     path. **Undistort** shows the plate with the lens taken out and a straight overlay instead: live this is slow, so
     set up the disk cache on the Distortion page; once cached it is read automatically. Cached frames carry the lens
     they were made with (`librecam:lens`); after a new distortion solve the Distortion page says the cache is out of
     date and offers to recache.
     For smooth playback of a long shot, turn on **Cache the undistorted plate to disk** on the Distortion page
     (EXR, DWAA by default; folder of your choosing). View > Undistorted plate disk cache fills or clears it. In the straight-on views (Front, Side, Top...) a faint grid shows scale;
     right-click to turn it off.
4. Fix the worst tracks or trim noisy frames ([tracking.md](tracking.md)), then **Shift+S** refines from the solve
   you have.
5. In **QC/Refine** (Alt+4), if the scene came out upside down or on its side, set it right with **Up**; move the ground
   live with **Ground**. Scene units are metres unless you change them (File > Project Settings).
6. **File > Save Project** keeps your work (earlier copies go to `<project>.backups`). If the footage moves later,
   **File > Relink Footage...** points the project at it again (it offers this when it cannot find it). The **Export** tab writes it
   for another program ([export.md](export.md)).

## Seeing the picture correctly
The toolbar above the plate says what the pixels are encoded as and which display they are shown on
(OpenColorIO's built-in configuration). **Un-tone-mapped** shows the plate as it is, which is right for
tracking. This only changes what you see, not what the tracker reads. Frames stay in the cache until you clear it
(the bin icon in the status bar).

## Playing the shot
Under the plate: first frame, one frame back, play backwards, play, one frame forward, last frame. **Space** plays and
pauses when the viewer, the frame slider or the timeline has the keyboard (click it first); elsewhere Space is left to
the box you are typing in.

## Number fields
Every number box works the same way. **Up / Down** change the digit at the text cursor (put the cursor after the tens,
the units or a decimal place; just after focusing a box they step its last digit). **Alt + drag** left or right on a
digit scrubs that digit: holding Alt over a box shows a `<.>` cursor. The mouse wheel never changes a value (it
scrolls the panel instead). **Right button + drag** opens a
ladder of steps (10, 1, 0.1, 0.01, 0.001): move up or down to choose one, then left or right to change the value by it.
A plain right click still gives the box's menu.

## Choosing the camera
In the Solve panel, **Sensor** opens the camera list: Digital cameras, Phones and Film, then the maker, the camera and
its shooting formats (twirl a group open, or type in the filter). Picking a format fills the sensor width and height;
typing a size makes it a custom size.

## When something goes wrong
**Help > Report a Problem...** makes a file you can send to the developers (ping@hifx.io). It holds numbers about the
shot, never its pictures or names ([../report/README.md](../report/README.md)).

## A shot to practise on
`python tools/synth/render_plate.py my_shot --frames 24 --k1 -0.1` writes a plate with a known camera
and a little lens distortion. `tools/windows/build_and_test.ps1` does it for you on Windows.

## Where next
[tracking.md](tracking.md) to review and fix tracks, [lens.md](lens.md) for distortion,
[export.md](export.md) to leave the program.
