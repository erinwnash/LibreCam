# Batch tracking

`librecam batch` tracks and solves many plates from one run file, saving each project where the file
says. It is meant for overnight runs and for a folder of shots that should all be tracked the same way.

```
librecam batch runfile.json [--force] [--only NAME]... [--dry-run] [--summary FILE] [--stop-on-error]
```

Each job is carried out like `librecam run` (or `librecam track` when its solve is switched off), with the
robust tracking set on by default. The progress of every job goes to a log beside its project; one line per
job goes to the console, and `<runfile>.summary.json` records the whole run.

Exit codes: 0 every job finished or was skipped, 1 some finished but did not converge or tracked nothing,
2 usage error, 3 a job failed or the run file could not be read.

## What the robust tracking does

* **Occlusion.** A feature that is hidden for a while (a person or a car crossing it) is looked for on the
  far side and picked up again where it reappears. The hidden frames get no result: nothing is
  interpolated.
* **Keeping stocked.** Features are started whenever fewer than the target are alive, so a shot keeps its
  point count as features leave the frame or are lost.
* **Forward, then backward.** After the forward run, every feature that began along the way is followed
  back to the first frame, so late features cover the early frames too.
* **Vetting.** Each new feature is then tracked both ways between its ends and compared with itself. A
  feature whose two directions disagree by more than `vet_px` (default 1.5 px at HD, scaled with the image
  width) is switched off: weight 0, kept in the project, never deleted.
* **Moving objects.** Before the solve, tracks that move by themselves (they leave the epipolar geometry
  the rest of the scene shares, over many frame pairs) are switched off: the whole track, or just the stretch
  of frames where it moves. Parallax is never mistaken for independent motion. If more than 45 % of the
  tracks would be switched off, the camera model cannot be trusted (a nodal pan, a mostly moving scene) and
  nothing is switched off.
* **Mattes.** An occluding matte sequence (white where something moves in front of the scene) keeps features
  from starting under it and gives a feature behind it no result there.

Anything switched off is only switched off: it can be switched back on in the desktop application.

## The run file

JSON (comments allowed) or XML with the same content: a `defaults` block and a list of `jobs`. A job's
settings are the defaults with its own on top, object by object. A file with `images` and no `jobs` is one job.

```json
{
  "version": 1,
  "defaults": {
    "output_dir": ".autotracking",
    "fit_lens": true,
    "tracking": { "target_points": 100, "robust": true },
    "solve": { "enabled": true, "loss": "cauchy" }
  },
  "jobs": [
    { "name": "ww001", "images": "D:/shots/ww001/ww001.%04d.exr", "first": 1, "last": 113 },
    { "images": "D:/shots/ww002/ww002.%04d.exr", "tracking": { "target_points": 250 } }
  ]
}
```

The same in XML:

```xml
<librecam_batch version="1">
  <defaults output_dir=".autotracking" fit_lens="true">
    <tracking target_points="100" robust="true"/>
    <solve enabled="true" loss="cauchy"/>
  </defaults>
  <job name="ww001" images="D:/shots/ww001/ww001.%04d.exr" first="1" last="113"/>
  <job images="D:/shots/ww002/ww002.%04d.exr"><tracking target_points="250"/></job>
</librecam_batch>
```

XML attributes are the keys. `true`/`false`, whole numbers and decimals are typed; names, paths, ids and the
loss name stay text. `defaults`, `tracking` and `solve` are elements, each `job` is a job, each
`<export id="..."/>` adds to `exports`.

### Job keys

| key | meaning |
|---|---|
| `images` | **required.** A folder, a pattern (`shot.%04d.exr`, `shot.####.exr`) or one file of the sequence. Relative paths are taken from the run file's folder. |
| `name` | names the project and the log; default is the shot name taken from `images`. |
| `enabled` | `false` leaves the job out (default `true`). |
| `first`, `last` | frame range to use; leave a slate or handles out. |
| `output_dir` | where the project is saved. Default `.autotracking`, **relative to the plate's own folder**. An absolute folder is used as it is. `{dir}` (the plate's folder) and `{name}` can be used. |
| `output_name` | the project's file name, default `{name}.librecam.json`. |
| `overwrite` | run again even when the project already exists (default `false`; `--force` does it for a whole run). |
| `focal_px` | focal length in pixels, when known (otherwise estimated and marked as such). |
| `lens_profile` | a measured lens profile file. |
| `fit_lens` | estimate lens distortion after the first solve (default `true`). |
| `matte` | an occluding matte sequence (any frame of it). |
| `exports` | reserved: exporter ids to run after the solve (for example the 2D points for a compositor). They are accepted and listed in the summary, and run once those exporters exist. |

### `tracking`

| key | meaning |
|---|---|
| `target_points` | features to keep alive; sizes and spacing follow the image size, as in the desktop application. |
| `robust` | the four switches below at once (default `true`); each can be set on its own to override it. |
| `reacquire` | pick a feature up again after something crosses it. |
| `back_pass` | follow features that began late back to the start. |
| `vet_px` | a number of pixels, or `"auto"` (1.5 px at HD); `0` turns the vetting off. |
| `moving` | switch off tracks that move by themselves before the solve. |
| `sensitivity`, `min_distance_px`, `min_track_length`, `pattern_half`, `search_half`, `image_scale`, `search_interval`, `seed` | as for `librecam track`; anything given wins over `target_points`. |

### `solve`

`enabled` (default `true`), `loss` (`cauchy` default, `huber`, `tukey`, `none`), `loss_scale`, `max_iterations`,
`threads`, `fix_intrinsics`, `remove_bad` (as for `librecam run`).

Unknown keys are not fatal; they are listed as warnings so a typo is seen. A wrong type, a job without images,
`first` after `last`, or two jobs that would write the same project is an error that names the job.

## The wizard and the crawler

`tools/batch` is a separate Python utility (standard library only; Python 3.9 or newer with Tk) that finds plates and
writes run files:

```
python -m librecam_batch gui                       # the wizard: find plates, settings, review and run
python -m librecam_batch crawl D:/shots -o run.json     # find plates below a folder and write a run file
python -m librecam_batch crawl D:/shots -o run.xml --skip-head 2
python -m librecam_batch convert run.json run.xml
python -m librecam_batch run run.json --librecam path/to/librecam
```

The crawler groups files by folder, the text before the frame number and the extension, skips folders
whose names start with a dot (such as `.autotracking`), and starts each plate's range at its longest
unbroken run, which leaves a stray slate frame out.
