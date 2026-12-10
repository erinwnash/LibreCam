"""librecam_mcp.py --headless: the MCP protocol over a session with no window, end to end from frames to an export."""

import json
import subprocess
import sys
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")

REPO = Path(__file__).resolve().parents[2]
SERVER = REPO / "tools" / "live" / "librecam_mcp.py"


def module_dir():
    found = sorted(REPO.glob("build/*/src/python/Release/librecam*.pyd")) + sorted(
        REPO.glob("build/*/src/python/librecam*.so"))
    if not found:
        pytest.skip("the librecam module is not built")
    return found[-1].parent


def talk(requests, *args):
    lines = "".join(json.dumps({"jsonrpc": "2.0", "id": i, "method": m, "params": p}) + "\n"
                    for i, (m, p) in enumerate(requests, 1))
    done = subprocess.run([sys.executable, str(SERVER), *args], input=lines, capture_output=True, text=True,
                          timeout=600, check=False)
    assert done.returncode == 0, done.stderr
    # Every line of stdout is protocol: native printing must not leak into it.
    return [json.loads(line) for line in done.stdout.splitlines()]


def call(name, **arguments):
    return ("tools/call", {"name": name, "arguments": arguments})


def test_headless_lists_its_tools_and_reports_errors(tmp_path):
    answers = talk([("initialize", {}), ("tools/list", {}), call("open_sequence", spec=str(tmp_path / "nothing"))],
                   "--headless", "--module-dir", str(module_dir()))
    names = [t["name"] for t in answers[1]["result"]["tools"]]
    assert {"guide", "camera_sheet", "open_sequence", "view_frame", "track", "add_track", "solve", "finish"} <= set(names)
    assert "run_python" not in names
    assert answers[2]["result"]["isError"]


def test_headless_loads_a_project(tmp_path):
    project = tmp_path / "shot.json"
    project.write_text(json.dumps({
        "schema_version": "1.4",
        "camera": {"image_width": 64, "image_height": 48, "fx": 60, "fy": 60, "cx": 32, "cy": 24, "source": "known"},
        "tracks": [{"id": 1, "obs": [[1, 10, 10], [2, 11, 10]]}],
    }), encoding="utf-8")
    out = tmp_path / "out"
    answers = talk([("initialize", {}), call("load_project", path=str(project)),
                    call("finish", folder=str(out), shot="sh 01"), call("exporters")],
                   "--headless", "--module-dir", str(module_dir()))
    assert json.loads(answers[1]["result"]["content"][0]["text"])["tracks"] == 1
    finished = json.loads(answers[2]["result"]["content"][0]["text"])
    assert (out / "sh_01_AUTO.json").is_file()  # saved even when there is no solve to export
    assert finished["verdict"]["verdict"] == "fail" and "exports_skipped" in finished
    assert "json" in answers[3]["result"]["content"][0]["text"]
