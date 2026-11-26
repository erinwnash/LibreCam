# Tracking: reviewing and fixing tracks

The full manual is [librecam-user-guide.html](librecam-user-guide.html#manual).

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
The Tracks dock runs along the bottom of the window. Fold a group open with its arrow and every track gets a row of
its own: yellow keys, green matched frames, blue frames filled in, red lost, hatched switched off. The rows scroll,
and the dock can be dragged down until only the timeline is left. Click or drag it to move the current frame.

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
Click empty plate to place one on the current frame; Track (T) follows it. **Shift+Right** / **Shift+Left** track the
selected points one frame (they never change the selection). Delete removes the selected tracker and what was solved
from it; solve again to use the rest. **Grab** (Shift+G) works on auto-track's points too, so you can take one over and
repair it.

A track never leaves its search box: a match outside it counts as lost and the frame is left for you. A feature that
is lost is looked for again in a box 20 % larger, then 1.8 times the box; single-frame spikes are dropped after each
pass. Running auto-track again adds new features and leaves the existing tracks and the solve alone.

## Selecting
Ctrl+A selects every point. **Shift+Up** grows the selection: each press adds the points in a wider ring around its
centre. **Shift+Down** shrinks it from the outside in, down to the point at the centre. With a region tool (Shift+M,
Shift+L), clicking outside the regions clears them.

## Weights, errors and what to do
Sort by Error, look at the worst, step to the frames where its jump is, fix a key or set the weight to
0.5 or 0, then **Shift+S** to refine from the current solve (or S to solve from scratch). The Solve health panel tells
you when tracks changed since the last solve.

**Calc > Error graph and trim** shows every point's error over the shot under a red limit. With **Add points** put
handles on the limit and drag them, so it is strict where the shot is good and looser where it struggles;
**Select points** picks and moves handles (Shift adds, drag a box), Delete removes them. **Trim** switches off the
frames over the limit and **Refine from this solve** solves again from the solve you have. A trim is one undo
(Ctrl+Z), however many points and frames it took out, and so is a Refine: Ctrl+Z puts back the solve it started from.
When the errors get small and hug the bottom, **Fit to view** (F) scales the graph to them; setting the flat limit
shows the limit in full again.

**Coplanar points.** If some points lie on one flat surface (a wall, the floor, a table top), select four or more and
use **Point > Mark as coplanar** (also **Coplanar** on the QC/Refine bar). Solve and Refine then find that plane and
pull the points onto it, which steadies a weak solve. It needs no measurement and does not move the world. The groups
are listed (and removed) with the other constraints in **Calc > World**; **Point > Clear coplanar groups** removes
them all.
