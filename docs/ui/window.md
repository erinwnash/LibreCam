# The desktop window, from footage to a camera

What `librecam_gui` does today, and how to drive it. Everything here is also available without a
screen (see "Scripted runs").

## Footage to camera

1. **File > Open Sequence** (any frame of an image sequence).
2. **Calc > Load Lens Profile** (optional): a calibration or lens profile file, for example from
   `librecam-grid-check <folder> --scan --profile-out lens.json`. It is a starting point and a soft
   prior, never the answer: a lens that was re-mounted since the grid was shot is allowed to move,
   and the solve says how far it moved.
3. **Calc > Track and Solve** (R). Track (T) and Solve (S) can be run alone. **Esc cancels** a
   running step at its next check and leaves the project as it was.
4. Look at the result: the plate with its markers, the 3D view (orbit by drag, zoom by wheel), the
   solve health, and the track list.
5. **File > Export Camera**, and for CG work **File > Write Undistorted Plate** (float EXR, the lens
   removed) and **File > Redistort a Render** (the lens put back on a render made at the plate's
   size, written to a different folder).

## The track list

One row per track with its frames, range, fit error at the last solve (distance in pixels between
where it was seen and where the solve puts it), weight and state. Select a row (or click its marker)
to see everything known about it: runs of usable frames, the frames you decided (keys), matched,
filled-in, lost and switched-off counts, error (RMS, worst, biggest jump), and match quality.

Editable per track: name, tracking mode, pattern and search size, and **weight**. The weight
multiplies the track's pixel residuals in the solve: 1 is normal, 0.5 doubtful, **0 leaves the track
out of the solve** (it stays in the project). Bad tracks are only reported; nothing is removed for
you. A weight takes effect at the next solve. It is saved with the project (schema 1.4).

## Moving a tracker

Select the track first. Then, on the frame you are looking at:

| Input | Effect |
|---|---|
| Alt + drag | moves it in whole pixels of the plate |
| Ctrl + Alt + drag | moves it in hundredths of a pixel (0.05 px of the plate per pixel of mouse motion) |
| Numpad 1-9 (not 5) | nudges it one pixel; Ctrl with the numpad nudges a tenth of a pixel |
| Ctrl+Z | undoes the last edit |
| Left / Right, Home / End (main keyboard) | step the frame, or go to the first or last |

The edit is one undo step, made when you let go. The **loupe** at the top right of the plate (drag
its title bar to move it; View > Loupe) shows the pixels around the position, magnified, with a cross
at the exact sub-pixel position. An edit makes that frame a **key**: the tracker will not overwrite
it. The frames up to the next keys on either side are marked lost (a dashed red marker) until you
**Track Selected Again** (Shift+T), which follows the feature from your key. If the matcher's own
forward-backward check refuses a frame it stays lost and is shown as such; nothing is guessed.
Editing is off while a step runs and while the plate is shown undistorted. Where a window manager
reserves Alt+drag for moving windows, rebind that in the window manager.

The **timeline** under the slider shows the selected track only: key frames in yellow, matched green,
filled in blue, lost red, switched off hatched; click or drag it to move the current frame.

## Colour

The plate's pixels are shown through the built-in OpenColorIO configuration: pick what the files are
encoded as (sRGB encoded images by default; float EXR and HDR files default to linear), the display,
and the view. "Un-tone-mapped" shows the plate as it is, which is what you want for tracking.
Exposure is in stops, applied in linear light. Colour, luma or a single channel can be shown. This
changes only what you see, not what the tracker reads.

## Scripted runs

`librecam_gui <sequence> --auto` tracks and solves without a user, offscreen if need be
(`QT_QPA_PLATFORM=offscreen`). Options: `--lens-profile FILE`, `--export DIR`, `--undistorted`,
`--screenshot FILE`, `--select ID` (0 is the longest track) with `--nudge DX,DY`,
`--write-undistorted DIR`, and `--redistort-render SPEC --redistort-out DIR`.
