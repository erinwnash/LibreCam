"""tools/mocap/npz_to_librecam.py on single-view body outputs: one stacked file and a folder with one file per frame
(with a leading axis of people) give the same clip, and arrays that do not agree with each other are called out."""

import json
import sys
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "mocap"))
import npz_to_librecam as converter  # noqa: E402

FRAMES, JOINTS, FOCAL, SIZE = 6, 4, 900.0, (1280, 720)


def outputs():
    rng = np.random.default_rng(3)
    relative = rng.uniform(-0.5, 0.5, (FRAMES, JOINTS, 3))
    relative[:, 0] = 0.0
    cam_t = np.array([[0.1 * f, 0.0, 4.0] for f in range(FRAMES)])
    placed = relative + cam_t[:, None]
    seen = placed[..., :2] / placed[..., 2:] * FOCAL + np.array([SIZE[0] / 2, SIZE[1] / 2])
    return {"pred_keypoints_3d": relative, "pred_cam_t": cam_t, "pred_keypoints_2d": seen,
            "focal_length": np.full(FRAMES, FOCAL)}


def convert(tmp_path, source, name):
    names = tmp_path / "joints.txt"
    names.write_text("pelvis\nhead pelvis\nleft_wrist pelvis\nright_wrist pelvis\n", encoding="utf-8")
    clip, flat = tmp_path / f"{name}.json", tmp_path / f"{name}_2d.json"
    assert converter.main([str(source), str(clip), "--names-file", str(names), "--fps", "30", "--image-size",
                           "1280x720", "--keypoints", str(flat)]) == 0
    return json.loads(clip.read_text()), json.loads(flat.read_text())


def test_stacked_and_per_frame_files_agree(tmp_path, capsys):
    data = outputs()
    np.savez(tmp_path / "stacked.npz", **data)
    folder = tmp_path / "frames"
    folder.mkdir()
    for f in range(FRAMES):
        # One person among two, as a detector writes them; the second is someone else.
        np.savez(folder / f"{f:04d}.npz",
                 **{k: np.stack([v[f], np.zeros_like(v[f])]) for k, v in data.items()})
    whole, whole_2d = convert(tmp_path, tmp_path / "stacked.npz", "whole")
    split, split_2d = convert(tmp_path, folder, "split")
    assert np.allclose(whole["frames"], split["frames"])
    assert np.allclose(whole_2d["frames"], split_2d["frames"])
    assert whole["focal_px"] == split["focal_px"] == FOCAL
    assert whole["space"] == "camera" and whole["joints"][1] == {"name": "head", "parent": 0}
    assert "WARNING" not in capsys.readouterr().err


def test_a_misread_translation_is_called_out(tmp_path, capsys):
    data = outputs()
    data["pred_cam_t"] = np.tile([0.8, 0.0, 0.1], (FRAMES, 1))  # as a weak-perspective [scale, x, y] would look
    np.savez(tmp_path / "wrong.npz", **data)
    convert(tmp_path, tmp_path / "wrong.npz", "wrong")
    assert "WARNING" in capsys.readouterr().err
