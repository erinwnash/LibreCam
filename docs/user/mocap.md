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

  In the Windows package the converter is `bin\mocap
pz_to_librecam.py`.

- **Single-view body trackers** that save `pred_keypoints_3d`, `pred_cam_t`, `pred_keypoints_2d` and `focal_length`
  (one `.npz`, or a folder with one per frame) convert in one step, to a clip and a file of 2D joints. Give the joints'
  names in a text file, one per line with an optional parent name, and the size of the images the tracker saw:

  ```
  python tools/mocap/npz_to_librecam.py outputs/ clip.json --names-file joints.txt --fps 30       --image-size 1920x1080 --keypoints joints2d.json
  ```

  The tracker's own focal length is kept in the clip, and the body is moved to the distance the solved lens implies.

The clip's file is only read. The project remembers where it is.

No body model is used. LibreCam works with the joints alone, so the licence of the model that made the clip does not
travel with LibreCam (check it for your own use of the clip).

## What loading tells you

The status line shows the clip's up axis, the body's height, the units (from the file, or guessed from the skeleton's
size), and how far it travels. Check these first: a wrong unit or axis is the likeliest reason an alignment fails.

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

## 2D joints as points

**Import 2D Joints as Points** takes the 2D joints a tracker saw on the same video. Each arrives already bound to the
clip's joint of the same name, in a group called "mocap points" that never enters the camera solve. They are proposals:
the model's guess, not a measurement. A world clip then needs nothing bound by hand.

## Refining

Alignment moves the body as a whole. **Refine to the Points** then corrects it joint by joint:

- missing joints are filled, one-frame jumps replaced, and (position clips) swapped left and right put back;
- each joint is turned (BVH) or moved (position clips, bone lengths held) so the bound points stay on it;
- a foot that is planted is held still on the floor.

It stays close to the clip where nothing says otherwise. **One camera cannot see movement straight towards or away
from it**, so a limb at the wrong depth stays mostly wrong. In our synthetic tests, jitter, sliding feet, swaps and
jumps improve by three times or more, and a depth drift by only about a tenth. Only joints with points on or below
them are corrected. Binding or aligning again discards the refinement.

## Exporting

**Export Aligned Mocap** writes into an export folder:

- `<name>_mocap.bvh`, for a BVH clip. It is the clip's skeleton, scaled, at one frame per plate frame, carrying the
  alignment on its root. It is in the same axes as the camera exports, Y up (Maya, Houdini, Nuke) or Z up (Blender),
  so it lands on the exported camera. Import it with the package's BVH importer; Blender's importer turns Y up into
  Z up itself, so export Y up for it.
- `<name>_mocap_joints.json`, for any clip: every joint's position per plate frame, in the same axes.
- `<name>_mocap.usda`, for any clip: a USD skeleton and its animation (UsdSkel), in the same axes and units. It has
  no mesh. A position clip's joints move without turning.

All three are the refined motion when there is one.

## A shot to try it on

`tools/mocap/make_demo_shot.py walk.bvh out_folder` makes a synthetic plate, a solved project and a deliberately flawed
tracker output from a BVH performance, with the true joint positions beside them.

## Python

```python
s.load_mocap("walk.bvh")
a = json.loads(s.quick_align_mocap())    # offset, scale, rms_px, bindings, notes
s.bind_mocap([12, 40], 3)                # bind by hand (joint index from s.mocap_clip_info()["joints"])
a = json.loads(s.align_mocap(space="world", offset=1001, search_frames=30, units_scale=0.01, correct_drift=True))
s.import_mocap_keypoints("joints2d.json")
r = json.loads(s.refine_mocap())         # rms_before_px, rms_px, contacts, swaps, spikes, bridged
s.mocap_joint_position(3, 1020)          # a joint in the solved world (refined when it has been)
s.export_mocap("/shots/sh010/export", "sh010_actor")
```
