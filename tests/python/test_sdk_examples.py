"""Every example in examples/plugins runs (chunk 12K).

The Python binding that hands plugin code to the application's hosts is not built yet, so the
examples are run through reference hosts: the node reference in tests/app/node_plugin_test.py and
the panel reference in tests/app/python_panel_test.py, both written to the contract in
docs/sdk/README.md. These tests prove each example is correct against that contract and that the
README tells the truth about which examples exist.
"""
from __future__ import annotations

import importlib.util
from pathlib import Path
import re
import sys
import types

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
EXAMPLES = REPO / "examples" / "plugins"
SDK = REPO / "docs" / "sdk" / "README.md"
APP_TESTS = REPO / "tests" / "app"

MODULE_KEYS = ("librecam", "librecam.ui", "librecam_ui", "librecam_nodes")


def load_reference(name: str):
    """Import a reference test module without leaving its fake `librecam` modules behind."""
    saved = {k: sys.modules.get(k) for k in MODULE_KEYS}
    spec = importlib.util.spec_from_file_location(f"sdk_ref_{name}", APP_TESTS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    try:
        spec.loader.exec_module(module)
        installed = {k: sys.modules.get(k) for k in MODULE_KEYS}
    finally:
        for key, value in saved.items():
            if value is None:
                sys.modules.pop(key, None)
            else:
                sys.modules[key] = value
    return module, installed


@pytest.fixture(scope="module")
def node_reference():
    module, _ = load_reference("node_plugin_test")
    return module


@pytest.fixture(scope="module")
def panel_reference():
    return load_reference("python_panel_test")


def example_files():
    return sorted(p for p in EXAMPLES.glob("*.py"))


def test_there_are_examples_for_the_implemented_plugin_points():
    names = {p.name for p in example_files()}
    assert {"sample_plugin.py", "sample_node.py"} <= names


@pytest.mark.parametrize("path", example_files(), ids=lambda p: p.name)
def test_every_example_compiles(path):
    compile(path.read_text(encoding="utf-8"), str(path), "exec")


def test_every_example_is_listed_in_the_examples_readme_and_back():
    readme = (EXAMPLES / "README.md").read_text(encoding="utf-8")
    listed = set(re.findall(r"\]\(([\w.]+\.py)\)", readme))
    assert listed == {p.name for p in example_files()}


def test_the_sdk_page_links_to_every_example():
    page = SDK.read_text(encoding="utf-8")
    for path in example_files():
        assert f"examples/plugins/{path.name}" in page, path.name


def test_the_sdk_page_is_honest_about_status():
    page = SDK.read_text(encoding="utf-8")
    assert "not built yet" in page
    assert "not a plugin point yet" in page.lower()


# -- sample_node.py -----------------------------------------------------------------------------

def test_sample_node_runs_against_the_node_contract(node_reference, monkeypatch):
    ref = node_reference
    module = types.ModuleType("librecam_nodes")
    module.Param = ref.Param
    module.node = ref.node
    monkeypatch.setitem(sys.modules, "librecam_nodes", module)
    ref._pending.clear()

    host = ref.NodePluginHost()
    assert host.load_plugin(EXAMPLES / "sample_node.py"), host.errors
    assert sorted(host.nodes) == ["sample.blend", "sample.gamma"]

    image = np.full((4, 6, 4), 0.25, dtype=np.float32)
    outputs, err = host.run("sample.gamma", {"gamma": 2.0}, image)
    assert err is None
    assert outputs[0][0, 0, 0] == pytest.approx(0.5)
    assert outputs[0][0, 0, 3] == pytest.approx(0.25)  # alpha untouched
    other = np.full((4, 6, 4), 0.75, dtype=np.float32)
    mixed, err = host.run("sample.blend", {"mode": "mix", "amount": 0.5}, image, other)
    assert err is None and mixed[0][0, 0, 0] == pytest.approx(0.5)

    # The README's promise: bad parameters are errors, not crashes.
    assert host.run("sample.gamma", {"gamma": 99.0}, image)[0] is None


# -- sample_plugin.py ---------------------------------------------------------------------------

def test_sample_plugin_runs_against_the_panel_contract(panel_reference, monkeypatch):
    ref, installed = panel_reference
    for key, value in installed.items():
        if value is not None:
            monkeypatch.setitem(sys.modules, key, value)
    host = ref.PanelHost()
    assert host.load_plugin(EXAMPLES / "sample_plugin.py"), host.last_error
    assert host.is_panel_registered("sample.custom_panel")
    assert host.create_panel_widget("sample.custom_panel") is not None
    assert host.is_overlay_registered("sample.custom_overlay")
    commands = host.draw_overlays(ref.OverlayContext(image_width=1920, image_height=1080))
    assert any(c.kind == "line" and c.colour == "accent" for c in commands)
    assert any(c.kind == "circle" and c.colour == "warning" for c in commands)
    assert host.is_tool_registered("sample.tool")
    assert host.execute_tool("sample.tool")


def test_example_colours_are_tokens_not_hex():
    for path in example_files():
        assert not re.search(r"#[0-9a-fA-F]{6}\b", path.read_text(encoding="utf-8")), path.name


def test_examples_namespace_what_they_register():
    sample_node = (EXAMPLES / "sample_node.py").read_text(encoding="utf-8")
    sample_plugin = (EXAMPLES / "sample_plugin.py").read_text(encoding="utf-8")
    for name in re.findall(r'@node\(\s*"([^"]+)"', sample_node):
        assert "." in name
    for name in re.findall(r'@register_\w+\("([^"]+)"', sample_plugin):
        assert "." in name
