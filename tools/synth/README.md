# Synthetic shot generators

`synth_v0.py` writes a deterministic pinhole shot (no rendering): `project.json` is the solver input
(camera guess + 2D tracks), `truth.json` holds exact poses, points and settings.

```
python synth_v0.py --seed 1 --frames 100 --points 200 --noise 0.3 --out out_dir
python -I -m pytest test_synth_v0.py
```

Geometry and noise use independent seed streams, so changing `--noise` never changes the geometry.
Later versions (`synth_v1`, `synth_v2`) add scenarios, lenses and rolling shutter.
