# Hard-shot corpus v1

`corpus_hard.json` lists synthetic shots that each target one named way a solver fails. A corpus of
easy shots cannot tell a good solver from a lucky one; these are the shots that separate them.

| Case | Targets |
|---|---|
| `pure_pan` | no parallax: a general solver finds no initial pair and invents depth |
| `planar_orbit`, `planar_dolly` | a plane in view: homography ambiguity, depth and focal length trade off |
| `low_parallax` | a distant scene: rays are almost parallel |
| `long_drift` | a long shot: drift accumulates unless the whole shot is solved together |
| `heavy_turnover` | short tracks over a long shot: weak links between distant frames |
| `zoom` | the focal length changes during the shot |
| `rolling_shutter` | rows are exposed at different times: fast motion shears the image |

Each case records `targets_failure`, the generator settings, the pipeline options a user would set
for it (a zoom is flagged as a variable focal length, a rolling shutter comes with its readout), the
metrics that are meaningful for it, and the thresholds the S07 gate (`tools/gate/run_s07_gate.py`)
holds the solver to. Thresholds are recorded by `--calibrate` from the solver as it stands, with a
margin, so a change that makes a case worse fails the gate.

```
python -I tools/synth/synth_hard.py --list
python -I tools/synth/synth_hard.py --case pure_pan --out /tmp/pan
python tools/gate/run_s07_gate.py
```

## How a real failure becomes a regression case

1. **Keep the evidence.** A shot that failed in the field is saved with its tracks (not necessarily
   the images). Note what went wrong in one sentence: "no pose for frames 40 to 90 once the
   foreground leaves", not "it broke".
2. **Name the failure mode.** Is it missing parallax, a plane, short tracks, a changing lens, a
   shutter? If it is a new mode, that is the case's `targets_failure`.
3. **Reproduce it synthetically.** Find generator settings that make the same failure: a far
   `depth_scale`, `planar`, a short `turnover`, a `zoom` curve, a large `readout_frac`. If the
   generator cannot, extend `synth_v2.py` or this module first, with a test; the synthetic case is
   what makes the regression exact (the truth is known).
4. **Add the case.** Give it an id, a seed, the settings, any pipeline options, the metrics that
   mean something for it. Run `python tools/gate/run_s07_gate.py --calibrate` only after the fix
   works, and say in the commit message which failure it records and why the thresholds are what
   they are.
5. **Keep the real shot out of the repository** unless it is CC0 or CC-BY and small
   (`docs/corpus/real_plates.md` explains the policy). The synthetic twin is what ships.

A case is never deleted because it is hard. If it cannot be solved yet, mark `expected_to_solve`
false with a reason: the gate then reports it without counting it against the success rate, and the
case stays a standing target.
