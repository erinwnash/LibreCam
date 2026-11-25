# GPU performance baselines

Written by `python tools/bench/gpu_bench.py --record` and read by `tools/bench/gpu_bench.py` (the
regression check) and `tools/gate/run_s06_gate.py` (the S06 gate). Edit only through those tools,
except the `gate` section.

A hardware class is `<device>/<build>`. The check fails only when a figure is more than 30 %
below its baseline. Figures are best of three runs; the CPU rows use fewer trackers because the
CPU twin is the slow reference.

Debug builds only until there is a UI, so the recorded classes are debug classes. A GPU class is
recorded the first time the benchmark runs on that hardware (`--record`); until then the gate
reports "no baseline" for it instead of passing silently.

```json
{
  "classes": {
    "cpu/debug": {
      "klt_trackers_per_s": 639.036,
      "warp_megapixels_per_s": 4.002,
      "zncc_trackers_per_s": 120.877
    }
  },
  "gate": {
    "interactive_fps": 10,
    "interactive_trackers_per_frame": 5000,
    "throughput_required": false
  }
}
```

## Notes

- `throughput_required` is false until a reference machine is chosen. While false, a run on a
  software Vulkan device reports throughput as NOT MEASURED and passes; a run on a real GPU is
  always held to the interactive threshold.

- an earlier step (throwaway, release build, GeForce RTX 2080 Ti, 5000 trackers, 21x21 pattern, +-8
  search) measured 2.79 million trackers/s for the scan kernel alone and 8.94e-07 largest score
  difference from the CPU. That is the expectation for the production ZNCC kernel, not a
  baseline: the production path adds host-side refinement and uploads.
