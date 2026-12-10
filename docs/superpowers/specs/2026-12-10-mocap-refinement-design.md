# Mocap refinement, contacts, 2D keypoints, USD skeleton: design (2026-12-10)

## Intent
Learned markerless capture put onto the solved camera is close but not usable: hands miss, limbs sit at the wrong
depth, feet slide. Correct it against the plate, bring the model's 2D joints in as points, and export it. Inputs are
synthetic for now (with deliberately bad data); no body model is used or shipped.

## Parts, in build order
1. **Clip readout.** On load: up direction, size and units guess, frame rate, root travel. Parser swept over a local
   BVH corpus (test skipped unless `LIBRECAM_MOCAP_CORPUS` is set; the files are never committed or written).
2. **Synthetic harness.** A skeleton, a camera and tracks with known truth, then corruption: similarity, time offset,
   depth drift, joint noise, foot slide, missing joints, left/right swap, outlier frames, wrong focal length.
3. **Refinement** (`mocap_refine.hpp`). After alignment, fit per frame to the bound points:
   - BVH clips: a small rotation correction on each joint (R = R_clip Exp(d)) and a root correction, so rotations
     survive to export. A correction, not the rig's XYZ angles: no gimbal flips or angle limits to fight.
   - Position clips: a correction on each joint position, bone lengths held at the clip's median.
   - Both: pulled towards the clip and towards smooth change; each point's place on its joint is solved, held small.
4. **Foot contact.** Planted frames found from foot speed and height; the foot held still on them.
5. **2D keypoints** ("librecam-keypoints" JSON): points on a moving object group (never in the camera solve), already
   bound to joints, confidence as weight, marked estimated, rescaled to the plate's size.
6. **Converter.** Single-view body output (`.npz` per frame or stacked: 3D keypoints, camera translation, 2D
   keypoints, focal length) to mocap JSON plus keypoints JSON. Joint names from a file.
7. **Focal length.** A camera clip carrying the model's focal length has its depth rescaled by solved / model.
8. **USD skeleton** (`.usda`, our own writer): Skeleton and SkelAnimation in the camera export's axes and units.
9. Rig and deforming points drawn over the plate; Quick Align faster on long shots; docs.

## Not doing
No body model or mesh, no FBX (proprietary SDK), no network use, no change to the camera solve.

## Accuracy gates
On the corrupted harness, refinement must beat alignment alone in joint error against truth; on a clean clip it
must not be worse.
