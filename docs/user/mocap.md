# Markerless mocap

Motion capture from video, made by a learned model, gives a moving skeleton but no camera. LibreCam has the camera:
your track and solve. **Calculate > Markerless Mocap** puts the skeleton into the solved scene, so the body and the
camera export together and line up on the plate.

## What it reads

- **BVH**: a joint hierarchy and its motion. Most markerless capture tools can write it, or have a converter to it.
- **LibreCam mocap JSON**: joint positions per frame, for tools that give positions only. Many tools save a NumPy
  archive of joints shaped (frames, joints, 3). Convert it with `tools/mocap/npz_to_librecam.py`, which needs NumPy:

  ```
  python tools/mocap/npz_to_librecam.py results.npz walk.json --key joints --fps 30 --units m --space camera
  ```

The clip's file is only read. The project remembers where it is.

No body model is used. LibreCam works with the joints alone, so the licence of the model that made the clip does not
travel with LibreCam (check it for your own use of the clip).

## Two kinds of clip

- **Camera clips.** The model placed the body relative to the camera it imagined, which is the usual case for single
  videos. The clip then rides with your solved camera. A picture cannot tell how far away something is, so the
  clip's size comes from its units and is not measured. The result says so.
- **World clips.** The body moves through a space of its own (a gravity-aligned world). LibreCam finds the scale,
  turn and place that put it in your world. The scale is measured when the camera moves enough against the actor.
  When it does not, the result says so; set the units and keep that scale.

## Aligning

1. **Load Mocap Clip.**
2. **Quick Align.** LibreCam projects the clip's joints onto the plate and binds the points that stay on a joint, the
   head, the hands, the feet. It then finds the time offset (the clip need not start on your first frame), the
   rotation and the position, binds more points now that the body is in place, and aligns again.
   - A camera clip needs nothing bound by hand.
   - A world clip needs two or more points bound by hand first: select them and use **Bind Selected Points to a
     Joint**.
3. Check the skeleton drawn over the plate, frame by frame.

**Align with These Bindings** does the same with only the points you bound. It asks what kind of clip it is and how
far to search for the time offset.

**Drift.** Learned capture wanders, mostly in depth. Quick Align corrects it with a smooth offset of the whole body,
frame by frame, kept small. The result reports how large the correction is.

**Points on clothes.** A tracker on a sleeve is not on the elbow joint. The fit tolerates that, and the error of each
point is reported (`track_rms_px` in Python). Unbind a point that does not belong.

## Exporting

**Export Aligned Mocap** writes into an export folder:

- `<name>_mocap.bvh`, for a BVH clip. It is the clip's skeleton, scaled, at one frame per plate frame, carrying the
  alignment on its root. It is in the same axes as the camera exports, Y up (Maya, Houdini, Nuke) or Z up (Blender),
  so it lands on the exported camera. Import it with the package's BVH importer; Blender's importer turns Y up into
  Z up itself, so export Y up for it.
- `<name>_mocap_joints.json`, for any clip: every joint's position per plate frame, in the same axes.

## Python

```python
s.load_mocap("walk.bvh")
a = json.loads(s.quick_align_mocap())    # offset, scale, rms_px, bindings, notes
s.bind_mocap([12, 40], 3)                # bind by hand (joint index from s.mocap_clip_info()["joints"])
a = json.loads(s.align_mocap(space="world", offset=1001, search_frames=30, units_scale=0.01, correct_drift=True))
s.mocap_joint_position(3, 1020)          # a joint in the solved world
s.export_mocap("/shots/sh010/export", "sh010_actor")
```
