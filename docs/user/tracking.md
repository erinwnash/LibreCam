# Tracking: reviewing and fixing tracks

Every track is an object in the **Tracks** list with its own settings and numbers. Nothing is ever
removed for you: bad tracks are reported, and you decide.

## The list
One row per track: frames, range, **error** (RMS distance in pixels between where the track was seen and
where the solve puts it), weight and state. Click a header to sort; sorting by Error puts the worst first.
Select a row, or click its marker on the plate, to see everything known about it below the list: runs
of usable frames, the frames you decided (keys), matched, filled-in, lost and switched-off counts,
the error (RMS, worst frame, biggest jump) and the match quality.

Editable per track: name, mode (pattern, symmetric marker, corner), pattern and search size, and
**weight**. The weight is how hard the solve leans on the track: 1 is normal, 0.5 doubtful, **0 leaves it
out of the solve** while keeping it in the project. It takes effect at the next solve (S) and is saved
with the project.

## The timeline
Under the slider, a strip shows the selected track only: yellow keys, green matched frames, blue frames
filled in, red lost, hatched switched off. Click or drag it to move the current frame.

## Moving a tracker
Select the track, then on the current frame:

| Input | Effect |
|---|---|
| Alt + drag | moves it in whole pixels |
| Ctrl + Alt + drag | moves it in hundredths of a pixel (0.05 px per pixel of mouse motion) |
| Numpad 1-9 | nudges it one pixel (not 5); with Ctrl, a tenth of a pixel |
| Ctrl + Z | undoes the last edit |

![Editing a tracker: the loupe at the top right shows the pixels around it and a cross at the exact position](img/edit-subpixel.png)

The **loupe** at the top right of the plate shows the pixels around the position magnified, with a cross
at the exact sub-pixel position; drag its title bar to move it, View > Loupe to hide it. An edit makes
that frame a **key** that tracking will not overwrite. The frames between the keys on either side are
shifted with it and shown as filled in (blue) until you press **Shift+T** (Track Selected Again), which
follows the feature from your key. If the matcher refuses a frame it stays lost, shown as a dashed red
marker; nothing is guessed. Editing is off while a step runs and while the plate is shown undistorted.

![A keyed track: yellow keys at the ends, blue frames filled in until it is tracked again](img/edit-tracker.png)

## Placing your own trackers
Click empty plate to place one on the current frame; Track (T) follows it. Delete removes the selected
tracker and what was solved from it; solve again to use the rest.

## Weights, errors and what to do
Sort by Error, look at the worst, step to the frames where its jump is, fix a key or set the weight to
0.5 or 0, then Solve again. The Solve health panel tells you when tracks changed since the last solve.
