# S07 gate results

Written by `tools/gate/run_s07_gate.py`. Hard-shot corpus `tools/synth/corpus_hard.json`, robust pipeline, tracks only.

Success rate **100%** (target 85%).

| Case | Status | Worst metric (value / limit) |
|---|---|---|
| pure_pan | pass | rel_rotation_mean_deg 0.004823 / 0.02 |
| planar_orbit | pass | abs_rotation_mean_deg 0.03871 / 0.05807 |
| planar_dolly | pass | rel_rotation_mean_deg 0.03858 / 0.05787 |
| low_parallax | pass | abs_rotation_mean_deg 0.3358 / 0.5037 |
| long_drift | pass | rel_rotation_mean_deg 0.02682 / 0.04022 |
| heavy_turnover | pass | rel_rotation_mean_deg 0.04853 / 0.07264 |
| zoom | pass | abs_rotation_mean_deg 0.341 / 0.5115 |
| rolling_shutter | pass | rel_rotation_mean_deg 0.04045 / 0.06068 |
