"""Checks of the distortion-adjust gate that need no build: the corpus and the synthetic anamorphic lens."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_distortion_adjust_gate as gate  # noqa: E402
import synth_v2  # noqa: E402  (put on the path by the gate module)


def test_corpus_covers_both_families_and_every_scenario():
    shots = gate.build_corpus()
    assert len(shots) == len(gate.NOMINAL) * len(gate.SCENARIOS) * gate.SEEDS_PER_CELL
    assert {s["family"] for s in shots} == set(gate.NOMINAL)
    assert len({s["id"] for s in shots}) == len(shots)
    for s in shots:
        assert len(s["lens_params"]) == len(synth_v2.LENS_LAYOUT[s["family"]][1])


def test_anamorphic_lens_of_the_corpus_bends_the_diagonal_differently():
    shot = next(s for s in gate.build_corpus() if s["family"] == "anamorphic")
    x = np.array([0.4, 0.4 / np.sqrt(2.0)])
    y = np.array([0.0, 0.4 / np.sqrt(2.0)])
    dx, dy = synth_v2.distort_anamorphic(shot["lens_params"], x, y)
    assert np.all(np.isfinite(dx)) and np.all(np.isfinite(dy))
    # the x gain differs between the axis and the diagonal at the same radius: not a purely radial lens
    assert abs(dx[0] / x[0] - dx[1] / x[1]) > 1e-4


def test_anamorphic_with_no_terms_is_the_identity():
    params = synth_v2.default_parameters("anamorphic")
    x = np.linspace(-0.5, 0.5, 7)
    y = np.linspace(-0.3, 0.3, 7)
    dx, dy = synth_v2.apply_lens("anamorphic", params, x, y)
    assert np.allclose(dx, x) and np.allclose(dy, y)


def test_missing_binary_is_a_setup_error(tmp_path):
    assert gate.main(["--validate-bin", str(tmp_path / "nope.exe")]) == 2
