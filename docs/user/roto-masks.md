# Roto masks: telling the solve what to ignore

A roto mask is a closed bezier shape drawn over something that moves on its own (a person walking through, a
car, a reflection, a flag). Points inside a mask are not used on the frames it covers. A mask can follow the
object by itself, and every point of it can be keyed by hand on any frame.

## Drawing a mask
1. Pick the **Roto mask** tool (**O**, or Masks > Roto Mask Tool).
2. Click on the plate to place corners. Press and drag while placing a point to pull out smooth handles.
3. Click the first point, double-click, or press **Enter** to close the shape. **Backspace** takes back the last
   point; **Escape** drops the shape being drawn.

## Editing and keying
- Drag a point to move it. That keys **only that point** on the frame shown. Other points keep their own keys.
- Click a point to select it and show its handles. Dragging a handle bends the curve, and the opposite handle turns
  with it. Hold **Alt** to move one handle on its own.
- Drag inside a mask to move all of it (every point is keyed on that frame).
- **Ctrl+click** on the outline of the selected mask adds a point there without changing the shape. **Delete**
  removes the selected point (a mask keeps at least three).
- Points are drawn filled where they have a key on the frame shown, and hollow where they are interpolated.
  Between a point's keys it moves smoothly. Before its first key and after its last, it holds.
- Masks > Key All Points Here, Remove Keys Here and Remove Keys After Here work on the selected mask.

Every edit can be undone (Ctrl+Z) and is saved with the project.

## Tracking a mask to its object
Select a mask, go to the frame where it fits, and use Masks > **Track Mask Forward** (Alt+O) or **Track Mask
Backward** (Alt+Shift+O). Corners inside the mask are followed from frame to frame, one motion (perspective, or
affine where there are few corners) is fitted to the ones that agree, and the whole mask, handles included, is
carried by it. Every frame reached is keyed, so a frame where it slips can be fixed by dragging a point, and then
tracked on again from there. Tracking stops, saying why, when the object is lost or covered.

Give the mask some texture to follow: an untextured mask (a blank wall, sky) is refused.

## What a mask does to points
- Auto-track starts no features inside a mask, and a feature that goes behind one stops there. It is picked up
  again on the far side when re-acquire is on.
- After any tracking run, including tracking a single point by hand, the frames where a mask covers a point are
  switched off for the solve. The points stay, so a mask that was wrong can be fixed. Use Frames in the Solve
  (Point menu) to bring frames back.
- Masks > Switch Off Points Inside Masks does the same for every existing point at once.

## Mask settings (Masks menu, selected mask)
- **Mask Starts Here / Mask Ends Here / Mask on Every Frame**: the frames the mask works on.
- **Switch Mask On or Off**: an off mask is drawn grey, dashed, and ignores nothing.
- **Invert Mask**: ignore everything outside the outline instead.
- **Grow Mask...**: let the mask reach a few pixels past its outline, so points on the object's edge count as on
  it.
- **Rename Mask...**, **Delete Mask**.

## From Python
`roto_masks()` (JSON), `add_roto_mask(points, frame, name)`, `update_roto_mask(json)`, `remove_roto_mask(id)`,
`track_roto_mask(id, from_frame, to_frame)`, `roto_covers(frame, x, y)` and `apply_roto_masks()` on the session.
