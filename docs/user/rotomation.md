# Deforming objects and rotomation

Two ways to follow something that does not move as one rigid piece. Both work after the camera is solved, and the
camera is held while they fit. Both are under **Calculate > Deforming Objects and Rotomation**, and both can be
scripted from Python.

## Deforming objects (faces)

A face moves with the head and also moves on it: the jaw opens, the mouth widens, the brows lift. LibreCam treats
it as an object group in two layers:

1. **The rigid motion.** This is the group's solved object, exactly as a hard surface is solved. Points that move
   only with the skull carry it best: eye corners, the bridge of the nose, the ears. When the group came from a
   landmarks plugin, its template points are known points and are already treated as rigid.
2. **The deformation.** Every other point has a rest place on the head, plus a few shared **modes**. A mode is a way
   the points move together, such as the jaw opening. Each frame then gets one weight per mode.

**Solve a Group as Deforming** asks for the group and the number of modes. Use 2 or 3 for speech, and more for a
broad performance, though each extra mode needs more points to pin it down. The result is kept with the project and
can be read from Python (`Session.deforming_group`, `Session.deforming_positions`).

**What one camera can tell.** A point that moves straight along its line of sight does not change the picture. The
depth of the deformation is therefore not measured. It comes from the modes being shared, since the head turning
shows each mode from several sides, and from keeping the weights smooth and small. The result says so
(`depth_estimated`). The picture-plane movement is measured.

The solved points are drawn over the plate, and so is a fitted rig. The result does not update itself when you edit
the tracks afterwards. Solve it again after edits.

## Rotomation (rigs)

A body, an arm or a machine with hinges is a **rig**: joints, each turning about its parent. You load the rig, bind
points to its joints, key the poses you know, and LibreCam fits the rest.

### The rig file

```json
{ "name": "arm",
  "joints": [
    { "name": "shoulder", "parent": -1 },
    { "name": "elbow", "parent": 0, "offset": [0.30, 0, 0],
      "free": [false, false, true], "min": [0, 0, -5], "max": [0, 0, 145], "rest": [0, 0, 10] },
    { "name": "wrist", "parent": 1, "offset": [0.27, 0, 0] } ] }
```

- Joints are listed parents first. The first joint is the root, and its `parent` is -1.
- `offset` is where a joint sits in its parent's frame, in scene units. The offsets set the rig's size, so measure
  them.
- A joint turns by three angles in degrees, X first, then Y, then Z (the "xyz" rotate order). `free` locks an axis,
  which then stays at its `rest` angle. `min` and `max` are the limits of the free axes, and they must hold the rest
  angles.
- The root also moves. Its position is fitted on every frame.

### Binding, keys, fitting

- **Bind Selected Points to a Joint**: the points ride on that joint. Where each sits on the joint is found by the
  fit. From Python you can give it instead (`local`, with `solve_local` false).
- **Key a Joint Here**: the joint's angles on the current frame, held exactly. Keys also start the frames between
  them, so a few keys on hard frames (a fast turn, a joint seen edge-on) help a lot.
- **Fit the Rig**: each frame starts from the keys, and the root starts from where the posed rig best matches the
  points. All frames are then refined together, with a pull towards smooth motion.

**A joint is only measured where its points are seen.** On a frame where none of a joint's points, or the points of
the joints below it, are tracked, the joint stays where the keys put it. The fit lists those frames as
`unmeasured`. Key them, or track more points.

### Python

```python
s.set_rotomation_setup(open("arm.json").read())
s.set_rotomation_key(1012, 1, (0, 0, 60))   # elbow at 60 degrees on frame 1012
fit = json.loads(s.solve_rig())             # rms_px, frames: [{frame, root, angles, unmeasured?}], notes
```

The rig, its bindings, its keys and the last fit are saved with the project (`rotomation` in the project file).
