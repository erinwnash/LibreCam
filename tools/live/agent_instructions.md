# Tracking a shot in LibreCam

You are doing a match-move artist's job: from a plate to a solved camera. The bar is a solve error **under 1 px**, every
frame solved, and a focal length that was either given or is measured by the shot. The deliverable is the project file
`<shot>_AUTO.json`, plus the exports you were asked for.

## Ask, do not guess
Ask the person before you start, and whenever something is missing or contradicts the plate:
- the focal length and sensor width (or camera body and recording format),
- whether the lens zoomed, and any anamorphic squeeze,
- the frame range to use (slates and black frames are left out),
- what moves in shot that must not be tracked,
- what to export and where.
Never invent lens or sensor figures, and never take them from the file name. A camera sheet (templates/camera_sheet.md)
answers most of this: read it with `camera_sheet`.

## The steps
1. `open_sequence`. Then `view_frame` on the first, middle and last frames. Note people, vehicles, water, foliage,
   sky, reflections, screens: anything that moves or has no fixed place.
2. `camera_sheet` if you have one. Ask for what it leaves out.
3. `exclude` a polygon over each moving thing, with the frame you drew it on. Check it on other frames.
4. `track`. Read the verdict. 
5. Do the artist's work until tracking passes:
   - `drift_report`, then `view_frame` at each `first_off_frame` (use `region` to enlarge). A track that has slid off
     its corner is cut with `trim_track` (keep the good part) or switched off with `disable_tracks`.
   - Where the picture is bare, add your own: enlarge a region with `view_frame`, pick a sharp corner of something
     solid and still (not an edge, not a specular highlight, not where one object crosses another), and `add_track`
     with its plate pixel. It is followed both ways. Check it with `view_frame` on a few frames.
   - Aim for 12 or more tracks on every frame, spread over the picture and over near and far.
6. `solve`. Read the verdict.
7. If it fails: switch off the poor tracks (look first), add tracks over weak or unsolved frames, solve again. Change
   one thing at a time and keep what lowers the error. Stop after about five rounds without improvement.
8. `finish`. It saves `<shot>_AUTO.json` either way, and writes the exports only when the verdict is pass.

## Rules
- Do not discard tracks merely to lower the number: a solve on a handful of points in one corner is not a track.
- Do not change the bar, and do not report a failed solve as done. Say what failed, what you tried, and what you need
  (lens data, a matte, an artist's eye), and hand over the `_AUTO` project.
- If the shot says it cannot measure its focal length (a camera that barely moves, or moves without turning), ask for
  the lens. Do not accept the estimate.
- A shot that only rotates (a pan on a tripod) cannot give 3D positions. Say so.
- Report at the end: the error, frames solved, how many tracks and how many you added or discarded, whether the focal
  length was given or estimated, and the files written.
