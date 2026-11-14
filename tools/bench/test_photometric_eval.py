"""Tests for the decision rule of the photometric evaluation (chunk 13D)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import photometric_eval as pe  # noqa: E402


def row(bc, ac, br, ar, case="x"):
    return {"case": case, "before_centre": bc, "after_centre": ac, "before_rot": br, "after_rot": ar}


def test_three_clear_gains_and_no_harm_is_go():
    rows = [row(1, 0.7, 1, 0.7)] * 3 + [row(1, 0.95, 1, 1.0)]
    assert pe.judge(rows)[0]


def test_two_gains_is_not_enough():
    rows = [row(1, 0.7, 1, 0.7)] * 2 + [row(1, 1.0, 1, 1.0)] * 2
    go, reasons = pe.judge(rows)
    assert not go and "only 2 of 4" in reasons[0]


def test_a_gain_in_one_error_only_does_not_count():
    rows = [row(1, 0.7, 1, 1.0)] * 4
    assert not pe.judge(rows)[0]


def test_any_case_made_clearly_worse_is_no_go_even_with_enough_gains():
    rows = [row(1, 0.5, 1, 0.5)] * 3 + [row(1, 1.2, 1, 1.0, case="bad")]
    go, reasons = pe.judge(rows)
    assert not go and any("bad" in r for r in reasons)
