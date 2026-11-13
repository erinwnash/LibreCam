# Calibration images from a public dataset (Zenodo 16728769)

Real images of a calibration pattern, used only to check the plumbing of grid detection and lens
calibration. It is not a source of defaults, priors or thresholds. See "Why only one camera" below.

| | |
|---|---|
| Title | Camera Calibration Dataset with Two Scenarios: Fixed Camera and Fixed Pattern |
| Authors | Yuqi Han, Qi Cai, Yuanxin Wu (Shanghai Jiao Tong University) |
| Record | https://zenodo.org/records/16728769 |
| Licence | Creative Commons Attribution 4.0 International (CC-BY 4.0), as stated on the record |
| Archive | `dataset_v1.zip`, 6.7 GB, 1,101 members |
| Local copy | `data/plates/zenodo-16728769/` (gitignored; never committed) |

## What is kept and what is junk

Only the **Sony Alpha 6400** members are fetched (303 files, about 2.4 GB):

- `fixed_camera_multi_pattern_poses`: camera stationary, pattern at many poses.
- `fixed_pattern_multi_view`: pattern stationary, camera moved.

Every other member (two GoPro modes and a 360 camera, 789 members) is flagged **junk** in
`data/plates/zenodo-16728769/MANIFEST.json` and is not downloaded. Do not fetch or use them.

## What the images are

Both scenarios show a 28 x 21 square checkerboard (27 x 20 inner corners) on a 6000 x 4000
frame: a handheld board with a fixed camera (`fixed_camera_multi_pattern_poses`) and a mounted
board with a moving camera (`fixed_pattern_multi_view`). The board size was found by trial.

## Plumbing check result (2026-11-14)

`librecam-grid-check` (detection on frames reduced 3x, corners mapped back to full size, then
`calibrate_grid`, Brown-Conrady) on each scenario independently:

| | Mounted board | Handheld board |
|---|---|---|
| Boards detected | 73 of 77 | 215 of 224 |
| fx / fy (px) | 4011.8 / 4012.1 | 4008.1 / 4007.3 |
| cx, cy (px) | 3023.0, 1918.8 | 3028.0, 1918.0 |
| k1, k2 | -0.0524, +0.0532 | -0.0475, +0.0439 |
| p1, p2 | -0.00482, +0.00278 | -0.00476, +0.00311 |
| RMS (px, full size) | 0.705 | 0.600 |

Two independent sets of photographs of the same lens agree on focal length to 0.1% and on the
distortion terms to a few thousandths. That checks the plumbing, not the accuracy: the record
gives no true coefficients. Both sets also put the principal point about 80 px above the image
centre; that is consistent, but whether it is the lens or the method is not established here.
It took about 23 minutes in total (release build); detection dominates.

## Why only one camera

The other three are cheap action and 360 cameras: large, irregular distortion, rolling shutter and
stitching. Tuning to them would say little about cinema lenses, where distortion is mild and the
accuracy needed is sub-pixel. The record also gives no true distortion coefficients, so results
are compared with our own calibration for self-consistency (fixed-pattern against fixed-camera),
not with ground truth.

## How it was fetched

`tools/data/fetch_zip_members.py` reads the zip's file list from its tail with range requests,
classifies every member, and downloads only the kept ones with a CRC check:

    python3 tools/data/fetch_zip_members.py \
        "https://zenodo.org/records/16728769/files/dataset_v1.zip?download=1" \
        data/plates/zenodo-16728769 --keep "/Sony Alpha 6400/" --workers 6

## Attribution

Han, Y., Cai, Q., Wu, Y. Camera Calibration Dataset with Two Scenarios: Fixed Camera and Fixed
Pattern. Zenodo, 2025. CC-BY 4.0. Recorded in `THIRD_PARTY_NOTICES.md`.
